/*
 * Copyright (C) 2026 HPMicro
 */

#pragma once

#include <nuttx/config.h>
#include <uavcan_hpmicro_mcan/build_config.hpp>
#include <uavcan_hpmicro_mcan/thread.hpp>
#include <uavcan/driver/can.hpp>
#include <uavcan_hpmicro_mcan/uavcan_hpmicro_mcan.hpp>
#include "hpm_mcan_drv.h"

namespace uavcan_hpmicro_mcan
{
	namespace hpmicro_mcan
	{
	/*
	 * Per-instance table.  Each entry is compiled in iff the matching
	 // CONFIG_HPM_CANx Kconfig option is enabled — that's the single source
	 * of truth for which MCANs this driver should talk to.  Add a new MCAN
	 * by adding an entry here and one block in uc_hpmicro_mcan.cpp's
	 * initOnce() for IRQ attachment; remove one by deleting both.
	 */
	MCAN_Type *const Can[] = {
#if defined(HPM_MCAN0) && CONFIG_HPM_CAN0
		reinterpret_cast<MCAN_Type *>(HPM_MCAN0),
#endif
#if defined(HPM_MCAN1) && CONFIG_HPM_CAN1
		reinterpret_cast<MCAN_Type *>(HPM_MCAN1),
#endif
#if defined(HPM_MCAN2) && CONFIG_HPM_CAN2
		reinterpret_cast<MCAN_Type *>(HPM_MCAN2),
#endif
#if defined(HPM_MCAN3) && CONFIG_HPM_CAN3
		reinterpret_cast<MCAN_Type *>(HPM_MCAN3),
#endif
#if defined(HPM_MCAN4) && CONFIG_HPM_CAN4
		reinterpret_cast<MCAN_Type *>(HPM_MCAN4),
#endif
#if defined(HPM_MCAN5) && CONFIG_HPM_CAN5
		reinterpret_cast<MCAN_Type *>(HPM_MCAN5),
#endif
#if defined(HPM_MCAN6) && CONFIG_HPM_CAN6
		reinterpret_cast<MCAN_Type *>(HPM_MCAN6),
#endif
#if defined(HPM_MCAN7) && CONFIG_HPM_CAN7
		reinterpret_cast<MCAN_Type *>(HPM_MCAN7),
#endif
	};

	constexpr unsigned int CanCount = sizeof(Can) / sizeof(Can[0]);

	/*
	 * Map a MCAN base address to its index in Can[].  Used by the IRQ
	 * handlers to figure out which iface their events belong to without
	 * hardcoding MCAN instance → iface-index mappings per board.
	 */
	inline int findCanIndex(MCAN_Type *base)
	{
		for (unsigned int i = 0; i < CanCount; ++i) {
			if (Can[i] == base) {
				return static_cast<int>(i);
			}
		}
		return -1;
	}
}
constexpr unsigned long M_CAN_ID_TYPE_EXTENDED_BIT = (1U << 30); /* use_ext_id position in MCAN frame word 0 */
constexpr unsigned long M_CAN_RTR_BIT              = (1U << 29); /* rtr position */
constexpr unsigned long M_CAN_ESI_BIT              = (1U << 31); /* error_state_indicator position */
/**
 * M_CAN message RAM layout defaults for this driver.
 * Sized for typical UAVCAN traffic at 1 Mbps.
 */
enum : uint8_t {
	MCAN_RXFIFO0_ELEM_COUNT       = 16,
	MCAN_TX_FIFO_ELEM_COUNT       = 8,
	MCAN_TX_EVT_FIFO_ELEM_COUNT   = 8,
	MCAN_STD_FILTER_ELEM_COUNT    = 16,
	MCAN_EXT_FILTER_ELEM_COUNT    = 16,
};
/**
 * MCAN IR bits used by this driver. Aliased here so the .cpp does not need
 * to pull in hpm_mcan_regs.h through the public header.
 */
enum : uint32_t {
	MCAN_IR_RF0N = (1U << 0),  /*!< RX FIFO 0 new message */
	MCAN_IR_TFE  = (1U << 6),  /*!< TX FIFO empty */
	MCAN_IR_TEFN = (1U << 11), /*!< TX event FIFO new entry */
	MCAN_IR_BO   = (1U << 25), /*!< Bus-off */
	MCAN_IR_PEA  = (1U << 27), /*!< Protocol error in arbitration phase */
	MCAN_IR_PED  = (1U << 28), /*!< Protocol error in data phase */
};
/* Alias for compat with mcan_drv.h which already provides mcan_init etc. */
/**
 * Driver error codes.
 * These values can be returned from driver functions negated.
 */
//static const uavcan::int16_t ErrUnknown               = 1000; ///< Reserved for future use
static const uavcan::int16_t ErrNotImplemented          = 1001; ///< Feature not implemented
static const uavcan::int16_t ErrInvalidBitRate          = 1002; ///< Bit rate not supported
static const uavcan::int16_t ErrLogic                   = 1003; ///< Internal logic error
static const uavcan::int16_t ErrUnsupportedFrame        = 1004; ///< Frame not supported (e.g. RTR, CAN FD, etc)
static const uavcan::int16_t ErrCCCrCSANotSet           = 1005; ///< CSA bit of the CCCR register is not 1
static const uavcan::int16_t ErrCCCrCSANotCleared       = 1006; ///< CSA bit of the CCCR register is not 0
static const uavcan::int16_t ErrBitRateNotDetected      = 1007; ///< Auto bit rate detection could not be finished
static const uavcan::int16_t ErrFilterNumConfigs        = 1008; ///< Number of filters is more than supported
static const uavcan::int16_t ErrCCCrINITNotSet          = 1000; ///< INIT bit of the CCCR register is not 1
static const uavcan::int16_t ErrCCCrINITNotCleared      = 1010; ///< INIT bit of the CCCR register is not 0

/**
 * RX queue item.
 * The application shall not use this directly.
 */
struct CanRxItem {
	uavcan::uint64_t utc_usec;
	uavcan::CanFrame frame;
	uavcan::CanIOFlags flags;
	CanRxItem()
		: utc_usec(0)
		, flags(0)
	{ }
};

/**
 * Single CAN iface.
 * The application shall not use this directly.
 */
class CanIface : public uavcan::ICanIface, uavcan::Noncopyable
{
	class RxQueue
	{
		CanRxItem *const buf_;
		const uavcan::uint8_t capacity_;
		uavcan::uint8_t in_;
		uavcan::uint8_t out_;
		uavcan::uint8_t len_;
		uavcan::uint32_t overflow_cnt_;

		void registerOverflow();

	public:
		RxQueue(CanRxItem *buf, uavcan::uint8_t capacity)
			: buf_(buf)
			, capacity_(capacity)
			, in_(0)
			, out_(0)
			, len_(0)
			, overflow_cnt_(0)
		{ }

		void push(const uavcan::CanFrame &frame, const uint64_t &utc_usec, uavcan::CanIOFlags flags);
		void pop(uavcan::CanFrame &out_frame, uavcan::uint64_t &out_utc_usec, uavcan::CanIOFlags &out_flags);

		void reset();

		unsigned getLength() const { return len_; }

		uavcan::uint32_t getOverflowCount() const { return overflow_cnt_; }
	};

	struct Timings {
		uavcan::uint16_t prescaler;
		uavcan::uint8_t sjw;
		uavcan::uint8_t bs1;
		uavcan::uint8_t bs2;

		Timings()
			: prescaler(0)
			, sjw(0)
			, bs1(0)
			, bs2(0)
		{ }
	};

	struct TxItem {
		uavcan::MonotonicTime deadline;
		uavcan::CanFrame frame;
		uavcan::uint8_t index;
		uavcan::uint8_t hardware_index;
		bool pending;
		bool cancel_requested;
		bool loopback;
		bool abort_on_error;

		TxItem()
			: index(0)
			, hardware_index(0)
			, pending(false)
			, cancel_requested(false)
			, loopback(false)
			, abort_on_error(false)
		{ }
	};

	/**
	 * M_CAN has no separate "secondary transmit buffer" with 8 slots.
	 * We use the TX FIFO for transmission and treat each FIFO element as
	 * one TX slot. The same constant is kept so callers can iterate.
	 */
	enum { NumTxMailboxes = MCAN_TX_FIFO_ELEM_COUNT };
	/* An EFF-wildcard rule needs one element in each hardware filter bank. */
	enum { NumFilters     = MCAN_EXT_FILTER_ELEM_COUNT };

	RxQueue rx_queue_;
	/*
	 * The peripheral base address is fixed at construction time for
	 * simple builds (one MCAN per iface).  When the driver is configured
	 * to use a different MCAN instance than the default `Can[0]`, the
	 * init() helper reassigns this pointer using `select_can()`.  The
	 * pointer is therefore NOT const — see CanIface::select_can().
	 */
	MCAN_Type *can_;
	mcan_config_t can_config_;
	mcan_filter_elem_t std_filters_[MCAN_STD_FILTER_ELEM_COUNT];
	mcan_filter_elem_t ext_filters_[MCAN_EXT_FILTER_ELEM_COUNT];
	uavcan::uint64_t error_cnt_;
	/*
	 * error_cnt_ decomposition (read by getErrorCount()):
	 *   error_cnt_ = lost_rx_frames_ + timed_out_tx_cnt_
	 * Note that served_aborts_cnt_ is tracked separately because abort-on-error
	 * frames are a protocol-mandated behaviour (the uavcan stack sets
	 * CanIOFlagAbortOnError on every broadcast), not a driver fault.
	 */
	uavcan::uint32_t lost_rx_frames_;
	uavcan::uint32_t timed_out_tx_cnt_;
	uavcan::uint32_t served_aborts_cnt_;
	BusEvent &update_event_;
	TxItem pending_tx_[NumTxMailboxes];
	uavcan::uint8_t peak_tx_mailbox_index_;
	const uavcan::uint8_t self_index_;
	bool had_activity_;
	bool bus_off_logged_;             /*!< log "bus-off" only once per session */
	/* Tracks occupied software slots. TX event markers identify the exact slot;
	 * cancellation must retain it until hardware completion has been resolved. */
	uavcan::uint8_t tx_fifo_[NumTxMailboxes];  ///< Circular buffer storing pending_tx_ slot indices
	uavcan::uint8_t tx_fifo_head_;             ///< Dequeue pointer
	uavcan::uint8_t tx_fifo_tail_;             ///< Enqueue pointer
	uavcan::uint8_t tx_fifo_len_;              ///< Current number of entries in the FIFO
	/* Counter incremented on every TX interrupt, for debug purposes */
	volatile uavcan::uint32_t tx_irq_cnt_;
	uavcan::uint32_t bitrate_;
	uavcan::uint64_t last_tx_ts_usec_;
	/*
	 * Cached fields needed by mcan_ts_to_us() to convert a hardware
	 * timestamp into microseconds.  Populated in init() from
	 * can_config_.  ahb_freq_hz is the peripheral bus clock feeding
	 * the TSU; for the PTPC timebase path (which is the one we use) it
	 * is unused at runtime but still kept here so the helper remains
	 * mode-agnostic.
	 */
	uavcan::uint32_t ts_counter_prescaler_;
	uavcan::uint32_t ts_tsu_prescaler_;
	uavcan::uint32_t ts_ahb_freq_hz_;
	/** Scratch buffer for reading TX event FIFO entries. */
	mcan_tx_event_fifo_elem_t tx_evt_;
	int computeTimings(uavcan::uint32_t target_bitrate, Timings &out_timings);

	void txFifoRemove(uavcan::uint8_t slot);
	void requestTxCancellation(uavcan::uint8_t slot, bool timed_out);

	virtual uavcan::int16_t send(const uavcan::CanFrame &frame, uavcan::MonotonicTime tx_deadline,
				     uavcan::CanIOFlags flags);

	virtual uavcan::int16_t receive(uavcan::CanFrame &out_frame, uavcan::MonotonicTime &out_ts_monotonic,
					uavcan::UtcTime &out_ts_utc, uavcan::CanIOFlags &out_flags);

	virtual uavcan::int16_t configureFilters(const uavcan::CanFilterConfig *filter_configs,
			uavcan::uint16_t num_configs);

	virtual uavcan::uint16_t getNumFilters() const { return NumFilters; }

	uint32_t init_can_clock(MCAN_Type *ptr);

public:
	/*
	 * Read-only accessor for the IRQ dispatcher so it can map an MCAN
	 * base address back to the iface that owns it.
	 */
	MCAN_Type *get_can() const { return can_; }

	/**
	 * Convert an M_CAN hardware timestamp into microseconds.  See the
	 * matching free function in the .cpp for the three modes handled.
	 */
	uavcan::uint64_t mcan_ts_to_us(const mcan_timestamp_value_t &ts) const;

	/*
	 * Reassign the underlying peripheral.  Must be called exactly once,
	 * before init(), to bind this iface to a non-default MCAN instance
	 * (e.g. MCAN4 when only one iface is enabled and the user wants the
	 * MCAN4 pins instead of MCAN0's).  After init() the pointer is
	 * effectively read-only.
	 */
	void select_can(MCAN_Type *can) { can_ = can; }

	enum { MaxRxQueueCapacity = 64 };

	enum OperatingMode {
		NormalMode,
		SilentMode
	};

	CanIface(MCAN_Type *can, BusEvent &update_event, uavcan::uint8_t self_index,
		 CanRxItem *rx_queue_buffer, uavcan::uint8_t rx_queue_capacity)
		: rx_queue_(rx_queue_buffer, rx_queue_capacity)
		, can_(can)
		, error_cnt_(0)
		, lost_rx_frames_(0)
		, timed_out_tx_cnt_(0)
		, served_aborts_cnt_(0)
		, update_event_(update_event)
		, peak_tx_mailbox_index_(0)
		, self_index_(self_index)
		, had_activity_(false)
		, bus_off_logged_(false)
		, tx_fifo_head_(0)
		, tx_fifo_tail_(0)
		, tx_fifo_len_(0)
		, tx_irq_cnt_(0)
		, last_tx_ts_usec_(0ULL)
		, ts_counter_prescaler_(0)
		, ts_tsu_prescaler_(0)
		, ts_ahb_freq_hz_(0)
	{
		UAVCAN_ASSERT(self_index_ < UAVCAN_HPMICRO_NUM_IFACES);
		bitrate_ = 0;
	}

	/**
	 * Initializes the hardware CAN controller.
	 * Assumes:
	 *   - Iface clock is enabled
	 *   - Iface has been resetted via RCC
	 *   - Caller will configure NVIC by itself
	 */
	int init(const uavcan::uint32_t bitrate, const OperatingMode mode);

	/** Cache the bitrate so RX timestamping can convert M_CAN bit-tick timestamps to µs. */
	void set_bitrate(uavcan::uint32_t bitrate) { bitrate_ = bitrate; }

	/** TX event FIFO event handler (called from IRQ). */
	void handleTxInterrupt(uavcan::uint8_t message_marker, uavcan::uint64_t tx_ts_usec);

	/** Drain TX events before reclaiming cancelled slots. Requires IRQ exclusion. */
	void serviceTxCompletions();

	/** RX FIFO event handler (called from IRQ). Drains all pending RX messages. */
	void handleRxInterrupt(uavcan::uint8_t iface_index);

	void handleError(const mcan_protocol_status_t &ps, const mcan_error_count_t &ec,
			   uavcan::uint32_t lost_frames);

	void handleBusOff();

	/**
	 * Periodic error maintenance and rearming of coalesced protocol error IRQs.
	 * Called from select() with interrupts excluded.
	 */
	void pollErrorFlagsFromISR();
	bool tryRecoverFromBusOff();   /*!< Manual CCCR.INIT dance (no CCCR.BOC on HPM6E80) */

	void discardTimedOutTxMailboxes(uavcan::MonotonicTime current_time);

	bool canAcceptNewTxFrame(const uavcan::CanFrame &frame) const;
	bool isRxBufferEmpty() const;

	/**
	 * Number of RX frames lost due to queue overflow.
	 * This is an atomic read, it doesn't require a critical section.
	 */
	uavcan::uint32_t getRxQueueOverflowCount() const { return rx_queue_.getOverflowCount(); }

	/**
	 * Total number of hardware failures and other kinds of errors (e.g. queue overruns).
	 * May increase continuously if the interface is not connected to the bus.
	 */
	virtual uavcan::uint64_t getErrorCount() const;

	/**
	 * Number of times the driver exercised library's requirement to abort transmission on first error.
	 * This is an atomic read, it doesn't require a critical section.
	 * See @ref uavcan::CanIOFlagAbortOnError.
	 */
	uavcan::uint32_t getVoluntaryTxAbortCount() const { return served_aborts_cnt_; }

	/**
	 * Number of RX frames dropped because the M_CAN RX FIFO 0 was full at the
	 * moment a new frame arrived.  Indicates either a too-shallow FIFO
	 * configuration or that the RX ISR is being starved.
	 */
	uavcan::uint32_t getLostRxFrameCount() const { return lost_rx_frames_; }

	/**
	 * Number of TX frames dropped because their tx_deadline expired before the
	 * driver could transmit them.  Counts only frames that were already accepted
	 * into the software FIFO; frames rejected at send() time are not counted.
	 */
	uavcan::uint32_t getTimedOutTxCount() const { return timed_out_tx_cnt_; }

	/**
	 * Returns the number of frames pending in the RX queue.
	 * This is intended for debug use only.
	 */
	unsigned getRxQueueLength() const;

	/**
	 * Whether this iface had at least one successful IO since the previous call of this method.
	 * This is designed for use with iface activity LEDs.
	 */
	bool hadActivity();

	/**
	 * Peak number of TX mailboxes used concurrently since initialization.
	 * Range is [1, NumTxMailboxes].
	 * Value at max suggests that priority inversion could be taking place.
	 */
	uavcan::uint8_t getPeakNumTxMailboxesUsed() const { return uavcan::uint8_t(peak_tx_mailbox_index_ + 1); }
};

/**
 * CAN driver, incorporates all available CAN ifaces.
 * Please avoid direct use, prefer @ref CanInitHelper instead.
 */
class CanDriver : public uavcan::ICanDriver, uavcan::Noncopyable
{
	BusEvent update_event_;
	CanIface if0_;
#if UAVCAN_HPMICRO_NUM_IFACES > 1
	CanIface if1_;
#endif
#if UAVCAN_HPMICRO_NUM_IFACES > 2
	CanIface if2_;
#endif
#if UAVCAN_HPMICRO_NUM_IFACES > 3
	CanIface if3_;
#endif
#if UAVCAN_HPMICRO_NUM_IFACES > 4
	CanIface if4_;
#endif
#if UAVCAN_HPMICRO_NUM_IFACES > 5
	CanIface if5_;
#endif
#if UAVCAN_HPMICRO_NUM_IFACES > 6
	CanIface if6_;
#endif
#if UAVCAN_HPMICRO_NUM_IFACES > 7
	CanIface if7_;
#endif
	uint8_t num_ifaces_ = 0;
	uint32_t enabledInterfaces_;

	virtual uavcan::int16_t select(uavcan::CanSelectMasks &inout_masks,
				       const uavcan::CanFrame * (& pending_tx)[uavcan::MaxCanIfaces],
				       uavcan::MonotonicTime blocking_deadline);

	static void initOnce();

public:
	template <unsigned RxQueueCapacity>
	CanDriver(CanRxItem(&rx_queue_storage)[UAVCAN_HPMICRO_NUM_IFACES][RxQueueCapacity])
		: update_event_(*this)
		, if0_(hpmicro_mcan::Can[0], update_event_, 0, rx_queue_storage[0], RxQueueCapacity)
#if UAVCAN_HPMICRO_NUM_IFACES > 1
		, if1_(hpmicro_mcan::Can[1], update_event_, 1, rx_queue_storage[1], RxQueueCapacity)
#endif
#if UAVCAN_HPMICRO_NUM_IFACES > 2
		, if2_(hpmicro_mcan::Can[2], update_event_, 2, rx_queue_storage[2], RxQueueCapacity)
#endif
#if UAVCAN_HPMICRO_NUM_IFACES > 3
		, if3_(hpmicro_mcan::Can[3], update_event_, 3, rx_queue_storage[3], RxQueueCapacity)
#endif
#if UAVCAN_HPMICRO_NUM_IFACES > 4
		, if4_(hpmicro_mcan::Can[4], update_event_, 4, rx_queue_storage[4], RxQueueCapacity)
#endif
#if UAVCAN_HPMICRO_NUM_IFACES > 5
		, if5_(hpmicro_mcan::Can[5], update_event_, 5, rx_queue_storage[5], RxQueueCapacity)
#endif
#if UAVCAN_HPMICRO_NUM_IFACES > 6
		, if6_(hpmicro_mcan::Can[6], update_event_, 6, rx_queue_storage[6], RxQueueCapacity)
#endif
#if UAVCAN_HPMICRO_NUM_IFACES > 7
		, if7_(hpmicro_mcan::Can[7], update_event_, 7, rx_queue_storage[7], RxQueueCapacity)

#endif
		, num_ifaces_(UAVCAN_HPMICRO_NUM_IFACES)
		, enabledInterfaces_(0xF)
	{
		uavcan::StaticAssert < (RxQueueCapacity <= CanIface::MaxRxQueueCapacity) >::check();
	}

	/**
	 * This function returns select masks indicating which interfaces are available for read/write.
	 */
	uavcan::CanSelectMasks makeSelectMasks(const uavcan::CanFrame * (& pending_tx)[uavcan::MaxCanIfaces]) const;

	/**
	 * Whether there's at least one interface where receive() would return a frame.
	 */
	bool hasReadableInterfaces() const;

	/**
	 * Returns zero if OK.
	 * Returns negative value if failed (e.g. invalid bitrate).
	 */
	int init(const uavcan::uint32_t bitrate, const CanIface::OperatingMode mode, const uavcan::uint32_t EnabledInterfaces);

	virtual CanIface *getIface(uavcan::uint8_t iface_index);

	virtual uavcan::uint8_t getNumIfaces() const { return UAVCAN_HPMICRO_NUM_IFACES; }

	/**
	 * Whether at least one iface had at least one successful IO since previous call of this method.
	 * This is designed for use with iface activity LEDs.
	 */
	bool hadActivity();

	BusEvent &updateEvent() { return update_event_; }
};

/**
 * Helper class.
 * Normally only this class should be used by the application.
 * 145 usec per Extended CAN frame @ 1 Mbps, e.g. 32 RX slots * 145 usec --> 4.6 msec before RX queue overruns.
 */
template <unsigned RxQueueCapacity = 128>
class CanInitHelper
{
	CanRxItem queue_storage_[UAVCAN_HPMICRO_NUM_IFACES][RxQueueCapacity];

public:
	enum { BitRateAutoDetect = 0 };

	CanDriver driver;
	uint32_t enabledInterfaces_;

	CanInitHelper(const uavcan::uint32_t EnabledInterfaces = 0x7) :
		driver(queue_storage_),
		enabledInterfaces_(EnabledInterfaces)
	{ }

	/**
	 * This overload simply configures the provided bitrate.
	 * Auto bit rate detection will not be performed.
	 * Bitrate value must be positive.
	 * @return  Negative value on error; non-negative on success. Refer to constants Err*.
	 */
	int init(uavcan::uint32_t bitrate)
	{
		return driver.init(bitrate, CanIface::NormalMode, enabledInterfaces_);
	}

	/**
	 * This function can either initialize the driver at a fixed bit rate, or it can perform
	 * automatic bit rate detection. For theory please refer to the CiA application note #801.
	 *
	 * @param delay_callable    A callable entity that suspends execution for strictly more than one second.
	 *                          The callable entity will be invoked without arguments.
	 *                          @ref getRecommendedListeningDelay().
	 *
	 * @param inout_bitrate     Fixed bit rate or zero. Zero invokes the bit rate detection process.
	 *                          If auto detection was used, the function will update the argument
	 *                          with established bit rate. In case of an error the value will be undefined.
	 *
	 * @return                  Negative value on error; non-negative on success. Refer to constants Err*.
	 */
	int init(uavcan::uint32_t &inout_bitrate = BitRateAutoDetect)
	{
		if (inout_bitrate > 0) {
			return driver.init(inout_bitrate, CanIface::NormalMode, enabledInterfaces_);

		} else {
			static const uavcan::uint32_t StandardBitRates[] = {
				1000000,
				500000,
				250000,
				125000
			};

			for (uavcan::uint8_t br = 0; br < sizeof(StandardBitRates) / sizeof(StandardBitRates[0]); br++) {
				inout_bitrate = StandardBitRates[br];

				const int res = driver.init(inout_bitrate, CanIface::SilentMode, enabledInterfaces_);

				usleep(1000000);

				if (res >= 0) {
					for (uavcan::uint8_t iface = 0; iface < driver.getNumIfaces(); iface++) {
						if (!driver.getIface(iface)->isRxBufferEmpty()) {
							// Re-initializing in normal mode
							return driver.init(inout_bitrate, CanIface::NormalMode, enabledInterfaces_);
						}
					}
				}
			}

			return -ErrBitRateNotDetected;
		}
	}

	/**
	 * Use this value for listening delay during automatic bit rate detection.
	 */
	static uavcan::MonotonicDuration getRecommendedListeningDelay()
	{
		return uavcan::MonotonicDuration::fromMSec(1050);
	}
};

}
