/*
 * Copyright (C) 2014 Pavel Kirienko <pavel.kirienko@gmail.com>
 */

#include <uavcan_hpmicro_mcan/clock.hpp>
#include <uavcan_hpmicro_mcan/thread.hpp>
#include "internal.hpp"

#if UAVCAN_HPMICRO_TIMER_NUMBER

# include <nuttx/arch.h>
# include <nuttx/irq.h>
# include <arch/board/board.h>
# include <board_config.h>

#include <cassert>
#include <math.h>
#include <drivers/drv_hrt.h>

#include "hpm_soc_ip.h"
#include "hpm_clock_drv.h"
#include "hpm_ptpc_drv.h"

namespace uavcan_hpmicro_mcan
{
namespace clock
{
namespace
{

Mutex mutex;

bool initialized = false;

bool utc_set = false;
bool utc_locked = false;
uavcan::uint32_t utc_jump_cnt = 0;
UtcSyncParams utc_sync_params;
float utc_prev_adj = 0;
float utc_rel_rate_ppm = 0;
float utc_rel_rate_error_integral = 0;
uavcan::uint32_t nominal_addend = 0;
uavcan::MonotonicTime prev_utc_adj_at;

hrt_abstime monotonic_epoch = 0;

}


void init()
{
	CriticalSectionLocker lock;

	if (initialized) {
		return;
	}

# if UAVCAN_HPMICRO_NUTTX
	/* PTPC0 is the sole UTC clock, also captured by every MCAN TSU.
	 * Initialize it here, before either UTC adjustment or CAN interface init;
	 * an interface restart must never reset this shared clock. Monotonic
	 * deadlines use PX4 HRT, without claiming a BDShot sampling GPTMR. */
	clock_add_to_group(clock_ptpc, 0);
	ptpc_config_t ptpc_config;
	ptpc_get_default_config(HPM_PTPC, &ptpc_config);
	ptpc_config.src_frequency = clock_get_frequency(clock_ptpc);
	ptpc_config.capture_keep = false;
	/* Despite the SDK field name, CTRL0.FINE_COARSE_SEL=1 is fine mode:
	 * SS_INCR is applied on ADDEND overflow. Leave headroom above nominal
	 * so both positive and negative frequency corrections are possible. */
	ptpc_config.coarse_increment = true;

	if (ptpc_init(HPM_PTPC, PTPC_PTPC_0, &ptpc_config) != status_success) {
		PANIC();
	}

	const uavcan::uint32_t step = (1000000000ULL + ptpc_config.src_frequency - 1U)
				    / ptpc_config.src_frequency + 1U;
	if (step > 255U) {
		PANIC();
	}

	ptpc_disable_timer(HPM_PTPC, PTPC_PTPC_0);
	ptpc_set_ns_counter_step(HPM_PTPC, PTPC_PTPC_0, step);
	nominal_addend = (1000000000ULL << 32) / (uavcan::uint64_t(ptpc_config.src_frequency) * step);
	HPM_PTPC->PTPC[PTPC_PTPC_0].ADDEND = nominal_addend;
	(void)ptpc_init_timer_with_initial(HPM_PTPC, PTPC_PTPC_0, 1U, 0U, ptpc_counting_increment);
	ptpc_enable_timer(HPM_PTPC, PTPC_PTPC_0);
	monotonic_epoch = hrt_absolute_time();

# endif
	initialized = true;
}

/* Caller holds the critical section. TIMEH/TIMEL are live registers, so
 * retry if the nanosecond counter rolled over between the two reads. */
static uavcan::uint64_t sampleUtcFromCriticalSection()
{
	uavcan::uint32_t sec;
	uavcan::uint32_t ns;

	do {
		sec = ptpc_get_timestamp_second(HPM_PTPC, PTPC_PTPC_0);
		ns = ptpc_get_timestamp_ns(HPM_PTPC, PTPC_PTPC_0);
	} while (sec != ptpc_get_timestamp_second(HPM_PTPC, PTPC_PTPC_0));

	return uavcan::uint64_t(sec) * 1000000ULL + ns / 1000U;
}

static void setHardwareUtc(uavcan::uint64_t usec)
{
	/* Reserve zero for "UTC unknown", including a negative step at startup. */
	usec = uavcan::max(usec, uavcan::uint64_t(1));
	(void)ptpc_init_timer_with_initial(HPM_PTPC, PTPC_PTPC_0,
					  usec / 1000000ULL, (usec % 1000000ULL) * 1000U,
					  ptpc_counting_increment);
}

void setUtc(uavcan::UtcTime time)
{
	MutexLocker mlocker(mutex);
	UAVCAN_ASSERT(initialized);

	{
		CriticalSectionLocker locker;
		setHardwareUtc(time.toUSec());
		HPM_PTPC->PTPC[PTPC_PTPC_0].ADDEND = nominal_addend;
		utc_set = true;
	}

	utc_locked = false;
	utc_jump_cnt++;
	utc_prev_adj = 0;
	utc_rel_rate_ppm = 0;
	utc_rel_rate_error_integral = 0;
	prev_utc_adj_at = getMonotonic();
}

uavcan::uint64_t getUtcUSecFromCanInterrupt()
{
	return utc_set ? sampleUtcFromCriticalSection() : 0;
}

uavcan::MonotonicTime getMonotonic()
{
	return uavcan::MonotonicTime::fromUSec(hrt_absolute_time() - monotonic_epoch);
}

uavcan::UtcTime getUtc()
{
	if (utc_set) {
		uavcan::uint64_t usec = 0;
		{
			CriticalSectionLocker locker;
			usec = sampleUtcFromCriticalSection();
		}
		return uavcan::UtcTime::fromUSec(usec);
	}

	return uavcan::UtcTime();
}

static float lowpass(float xold, float xnew, float corner, float dt)
{
	const float tau = 1.F / corner;
	return (dt * xnew + tau * xold) / (dt + tau);
}

static void updateRatePID(uavcan::UtcDuration adjustment)
{
	const uavcan::MonotonicTime ts = getMonotonic();
	const float dt = float((ts - prev_utc_adj_at).toUSec()) / 1e6F;
	if (dt <= 0.F) {
		return;
	}

	prev_utc_adj_at = ts;
	const float adj_usec = float(adjustment.toUSec());

	/*
	 * Target relative rate in PPM
	 * Positive to go faster
	 */
	const float target_rel_rate_ppm = adj_usec * utc_sync_params.offset_p;

	/*
	 * Current relative rate in PPM
	 * Positive if the local clock is faster
	 */
	const float new_rel_rate_ppm = (utc_prev_adj - adj_usec) / dt; // rate error in [usec/sec], which is PPM
	utc_prev_adj = adj_usec;
	utc_rel_rate_ppm = lowpass(utc_rel_rate_ppm, new_rel_rate_ppm, utc_sync_params.rate_error_corner_freq, dt);

	const float rel_rate_error = target_rel_rate_ppm - utc_rel_rate_ppm;

	if (dt > 10) {
		utc_rel_rate_error_integral = 0;

	} else {
		utc_rel_rate_error_integral += rel_rate_error * dt * utc_sync_params.rate_i;
		utc_rel_rate_error_integral =
			uavcan::max(utc_rel_rate_error_integral, -utc_sync_params.max_rate_correction_ppm);
		utc_rel_rate_error_integral =
			uavcan::min(utc_rel_rate_error_integral, utc_sync_params.max_rate_correction_ppm);
	}

	/*
	 * Rate controller
	 */
	float total_rate_correction_ppm = rel_rate_error + utc_rel_rate_error_integral;
	total_rate_correction_ppm = uavcan::max(total_rate_correction_ppm, -utc_sync_params.max_rate_correction_ppm);
	total_rate_correction_ppm = uavcan::min(total_rate_correction_ppm, utc_sync_params.max_rate_correction_ppm);

	{
		CriticalSectionLocker locker;
		/* Correct the PTPC oscillator itself: hardware frame captures and
		 * getUtc() see the same smoothly disciplined UTC timebase. */
		const double addend = double(nominal_addend) * (1.0 + double(total_rate_correction_ppm) / 1e6);
		HPM_PTPC->PTPC[PTPC_PTPC_0].ADDEND = static_cast<uavcan::uint32_t>(
			uavcan::max(1.0, uavcan::min(addend, double(0xFFFFFFFFUL))));
	}

//    syslog("$ adj=%f   rel_rate=%f   rel_rate_eint=%f   tgt_rel_rate=%f   ppm=%f\n",
//              adjUAVCAN_STM32H7_NUTTX_usec, utc_rel_rate_ppm, utc_rel_rate_error_integral, target_rel_rate_ppm,
// total_rate_correction_ppm);
}

void adjustUtc(uavcan::UtcDuration adjustment)
{
	MutexLocker mlocker(mutex);
	UAVCAN_ASSERT(initialized);

	if (adjustment.getAbs() > utc_sync_params.min_jump || !utc_set) {
		const uavcan::int64_t adj_usec = adjustment.toUSec();

		{
			CriticalSectionLocker locker;

			/* Before UTC is known, an initial adjustment establishes its epoch,
			 * not an offset from PTPC's arbitrary nonzero startup seed. */
			const uavcan::uint64_t now = utc_set ? sampleUtcFromCriticalSection() : 0;

			if (adj_usec < 0 && adjustment.getAbs().toUSec() >= uavcan::int64_t(now)) {
				setHardwareUtc(1);

			} else if (!utc_set) {
				setHardwareUtc(uavcan::uint64_t(adj_usec));

			} else {
				const uavcan::uint64_t magnitude = adjustment.getAbs().toUSec();
				(void)ptpc_update_timer(HPM_PTPC, PTPC_PTPC_0,
							magnitude / 1000000ULL, (magnitude % 1000000ULL) * 1000U,
							adj_usec < 0 ? ptpc_counting_decrement : ptpc_counting_increment);
			}

			utc_set = true;
			HPM_PTPC->PTPC[PTPC_PTPC_0].ADDEND = nominal_addend;
		}

		utc_locked = false;
		utc_jump_cnt++;
		utc_prev_adj = 0;
		utc_rel_rate_ppm = 0;
		utc_rel_rate_error_integral = 0;
		prev_utc_adj_at = getMonotonic();

	} else {
		updateRatePID(adjustment);

		if (!utc_locked) {
			utc_locked =
				(std::abs(utc_rel_rate_ppm) < utc_sync_params.lock_thres_rate_ppm) &&
				(std::abs(utc_prev_adj) < float(utc_sync_params.lock_thres_offset.toUSec()));
		}
	}
}

float getUtcRateCorrectionPPM()
{
	MutexLocker mlocker(mutex);
	return float((double(HPM_PTPC->PTPC[PTPC_PTPC_0].ADDEND) / double(nominal_addend) - 1.0) * 1e6);
}

uavcan::uint32_t getUtcJumpCount()
{
	MutexLocker mlocker(mutex);
	return utc_jump_cnt;
}

bool isUtcLocked()
{
	MutexLocker mlocker(mutex);
	return utc_locked;
}

UtcSyncParams getUtcSyncParams()
{
	MutexLocker mlocker(mutex);
	return utc_sync_params;
}

void setUtcSyncParams(const UtcSyncParams &params)
{
	MutexLocker mlocker(mutex);
	// Add some sanity check
	utc_sync_params = params;
}

} // namespace clock

SystemClock &SystemClock::instance()
{
	static union SystemClockStorage {
		uavcan::uint8_t buffer[sizeof(SystemClock)];
		long long _aligner_1;
		long double _aligner_2;
	} storage;

	SystemClock *const ptr = reinterpret_cast<SystemClock *>(storage.buffer);

	if (!clock::initialized) {
		MutexLocker mlocker(clock::mutex);
		clock::init();
		new (ptr)SystemClock();
	}

	return *ptr;
}

} // namespace uavcan_hpmicro_mcan


#endif
