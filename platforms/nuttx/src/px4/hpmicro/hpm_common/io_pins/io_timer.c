/****************************************************************************
 *
 *   Copyright (C) 2024 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

/**
 * @file io_timer.c
 *
 */

#include <px4_platform_common/px4_config.h>
#include <systemlib/px4_macros.h>

#include <nuttx/arch.h>
#include <nuttx/irq.h>

#include <sys/types.h>
#include <stdbool.h>

#include <assert.h>
#include <debug.h>
#include <time.h>
#include <queue.h>
#include <errno.h>
#include <string.h>
#include <stdio.h>

#include <arch/board/board.h>
#include <drivers/drv_pwm_output.h>
#include <drivers/drv_hrt.h>
#include <px4_platform_common/log.h>

#include <px4_arch/io_timer.h>

#include <hpm_gpio.h>
#include "hpm_trgm_drv.h"
#include "hpm_clock_drv.h"

/*
 * Weak default for the per-PWM-timer sample-clock array used by the
 * bidirectional-DShot oversampling RX. Boards that need oversampling
 * define their own strong version in timer_config.cpp; this default
 * (all zeros -> "no sample timer") lets other boards link cleanly
 * even when the dshot driver is compiled in.
 */
__attribute__((weak)) const bdshot_sample_timer_t bdshot_sample_timers[MAX_IO_TIMERS] = {
	[0 ... (MAX_IO_TIMERS - 1)] = { .sample_gptmr_base = 0, .sample_gptmr_ch = 0,
					  .sample_clock = 0, .dmamux_src = 0 }
};
#if defined(CONFIG_ARCH_CHIP_HPM6E80_SDK) || defined(CONFIG_ARCH_CHIP_HPM5361_SDK)
#  define HPM_PWM_USE_V2 1
#else
#  define HPM_PWM_USE_V2 0
#endif

#if HPM_PWM_USE_V2
#  include "hpm_pwmv2_drv.h"
#else
#  include "hpm_pwm_drv.h"
#endif

#if defined(CONFIG_HPM_PWM0)
static int io_timer_handler0(int irq, void *context, void *arg);
#endif
#if defined(CONFIG_HPM_PWM1)
static int io_timer_handler1(int irq, void *context, void *arg);
#endif
#if defined(CONFIG_HPM_PWM2)
static int io_timer_handler2(int irq, void *context, void *arg);
#endif
#if defined(CONFIG_HPM_PWM3)
static int io_timer_handler3(int irq, void *context, void *arg);
#endif

#if !defined(BOARD_PWM_FREQ)
#define BOARD_PWM_FREQ 1000000
#endif

#if !defined(BOARD_ONESHOT_FREQ)
#define BOARD_ONESHOT_FREQ 8000000
#endif

#define PWM_CMP_SHADOW_CH 23
#define PWM_CH_TRGM_NOT_USED 0xFF
#define PWM_OUT_CH8 8

/* PWMv2: SHADOW_VAL is a 28-entry shared pool used by both CNT reload and CMP compare.
 * Reserve SHADOW_VAL[22] for the timer counter reload value to avoid colliding with
 * the per-channel shadow registers (channels use SHADOW_VAL[2*N+1 .. 2*N+2]).
 * Note: SDK's PWMV2_SHADOW_INDEX() uses token-pasting so we hardcode the literal
 * PWMV2_SHADOW_VAL_22 at the use sites. */

//                                                                NotUsed   PWMOut  PWMIn Capture OneShot Trigger Dshot LED PPS Other
io_timer_channel_allocation_t channel_allocations[IOTimerChanModeSize] = { UINT16_MAX,   0,  0,  0, 0, 0, 0, 0, 0, 0 };

typedef uint8_t io_timer_allocation_t; /* big enough to hold MAX_IO_TIMERS */

io_timer_channel_allocation_t timer_allocations[MAX_IO_TIMERS] = { };

#if !defined(BOARD_HAS_NO_CAPTURE)

/* Stats and handlers are only useful for Capture */

typedef struct channel_stat_t {
	uint32_t            isr_cout;
	uint32_t            overflows;
} channel_stat_t;

static channel_stat_t io_timer_channel_stats[MAX_TIMER_IO_CHANNELS];

static struct channel_handler_entry {
	channel_handler_t callback;
	void              *context;
} channel_handlers[MAX_TIMER_IO_CHANNELS];
#endif // !defined(BOARD_HAS_NO_CAPTURE)


static int io_timer_handler(uint16_t timer_index)
{
#if !defined(BOARD_HAS_NO_CAPTURE)
	/* Read the count at the time of the interrupt */

	uint16_t count = rCNT(timer_index);

	/* Read the HRT at the time of the interrupt */

	hrt_abstime now = hrt_absolute_time();

	const io_timers_t *tmr = &io_timers[timer_index];

	/* What is pending and enabled? */

	uint16_t statusr = rSR(timer_index);
	uint16_t enabled = rDIER(timer_index) & GTIM_SR_CCIF;

	/* Iterate over the timer_io_channels table */

	uint32_t first_channel_index = io_timers_channel_mapping.element[timer_index].first_channel_index;
	uint32_t last_channel_index = first_channel_index + io_timers_channel_mapping.element[timer_index].channel_count;

	for (unsigned chan_index = first_channel_index; chan_index < last_channel_index; chan_index++) {

		uint16_t masks = timer_io_channels[chan_index].masks;

		/* Do we have an enabled channel */

		if (enabled & masks) {


			if (statusr & masks & GTIM_SR_CCIF) {

				io_timer_channel_stats[chan_index].isr_cout++;

				/* Call the client to read the CCxR etc and clear the CCxIF */

				if (channel_handlers[chan_index].callback) {
					channel_handlers[chan_index].callback(channel_handlers[chan_index].context, tmr,
									      chan_index, &timer_io_channels[chan_index],
									      now, count);
				}
			}

			if (statusr & masks & GTIM_SR_CCOF) {

				/* Error we has a second edge before we cleared CCxR */

				io_timer_channel_stats[chan_index].overflows++;
			}
		}
	}

	/* Clear all the SR bits for interrupt enabled channels only */

	rSR(timer_index) = ~(statusr & (enabled | enabled << 8));
#endif // !defined(BOARD_HAS_NO_CAPTURE)
	return 0;
}

#if defined(CONFIG_HPM_PWM0)
int io_timer_handler0(int irq, void *context, void *arg)
{
	return io_timer_handler(0);
}
#endif

#if defined(CONFIG_HPM_PWM1)
int io_timer_handler1(int irq, void *context, void *arg)
{
	return io_timer_handler(1);
}
#endif

#if defined(CONFIG_HPM_PWM2)
int io_timer_handler2(int irq, void *context, void *arg)
{
	return io_timer_handler(2);
}
#endif

#if defined(CONFIG_HPM_PWM3)
int io_timer_handler3(int irq, void *context, void *arg)
{
	return io_timer_handler(3);
}
#endif

static inline int validate_timer_index(unsigned timer)
{
	return (timer < MAX_IO_TIMERS && io_timers[timer].base != 0) ? 0 : -EINVAL;
}

int io_timer_allocate_timer(unsigned timer, io_timer_channel_mode_t mode)
{
	int ret = -EINVAL;

	if (validate_timer_index(timer) == 0) {
		// check if timer is unused or already set to the mode we want
		if (timer_allocations[timer] == IOTimerChanMode_NotUsed || timer_allocations[timer] == mode) {
			timer_allocations[timer] = mode;
			ret = 0;

		} else {
			ret = -EBUSY;
		}
	}

	return ret;
}

int io_timer_unallocate_timer(unsigned timer)
{
	int ret = -EINVAL;

	if (validate_timer_index(timer) == 0) {
		timer_allocations[timer] = IOTimerChanMode_NotUsed;
		ret = 0;
	}

	return ret;
}

static inline int channels_timer(unsigned channel)
{
	return timer_io_channels[channel].timer_index;
}

static uint32_t get_timer_channels(unsigned timer)
{
	uint32_t channels = 0;
	static uint32_t channels_cache[MAX_IO_TIMERS] = {0};

	if (validate_timer_index(timer) < 0) {
		return channels;

	} else {
		if (channels_cache[timer] == 0) {
			/* Gather the channel bits that belong to the timer */

			uint32_t first_channel_index = io_timers_channel_mapping.element[timer].first_channel_index;
			uint32_t last_channel_index = first_channel_index + io_timers_channel_mapping.element[timer].channel_count;

			for (unsigned chan_index = first_channel_index; chan_index < last_channel_index; chan_index++) {
				channels |= 1 << chan_index;
			}

			/* cache them */

			channels_cache[timer] = channels;
		}
	}

	return channels_cache[timer];
}

int io_timer_validate_channel_index(unsigned channel)
{
	int rv = -EINVAL;

	if (channel < MAX_TIMER_IO_CHANNELS) {

		/* test timer for validity */

		if (io_timers[channels_timer(channel)].base != 0) {
			rv = 0;
		}
	}

	return rv;
}

uint32_t io_timer_channel_get_gpio_output(unsigned channel)
{
	if (io_timer_validate_channel_index(channel) != 0) {
		return 0;
	}

	return (timer_io_channels[channel].gpio_out & (GPIO_PORT_MASK | GPIO_PIN_MASK)) |
	       (GPIO_OUTPUT | GPIO_PUSHPULL | GPIO_OUTPUT_CLEAR);
}

uint32_t io_timer_channel_get_as_pwm_input(unsigned channel)
{
	if (io_timer_validate_channel_index(channel) != 0) {
		return 0;
	}

	return timer_io_channels[channel].gpio_in;
}

int io_timer_get_mode_channels(io_timer_channel_mode_t mode)
{
	if (mode < IOTimerChanModeSize) {
		return channel_allocations[mode];
	}

	return 0;
}

int io_timer_get_channel_mode(unsigned channel)
{
	io_timer_channel_allocation_t bit = 1 << channel;

	for (int mode = IOTimerChanMode_NotUsed; mode < IOTimerChanModeSize; mode++) {
		if (bit & channel_allocations[mode]) {
			return mode;
		}
	}

	return -1;
}

static int reallocate_channel_resources(uint32_t channels, io_timer_channel_mode_t mode,
					io_timer_channel_mode_t new_mode)
{
	/* If caller mode is not based on current setting adjust it */

	if ((channels & channel_allocations[IOTimerChanMode_NotUsed]) == channels) {
		mode = IOTimerChanMode_NotUsed;
	}

	/* Remove old set of channels from original */

	channel_allocations[mode] &= ~channels;

	/* Will this change ?*/

	uint32_t before = channel_allocations[new_mode] & channels;

	/* add in the new set */

	channel_allocations[new_mode] |= channels;

	/* Indicate a mode change */

	return before ^ channels;
}

__EXPORT int io_timer_allocate_channel(unsigned channel, io_timer_channel_mode_t mode)
{
	irqstate_t flags = px4_enter_critical_section();
	int existing_mode = io_timer_get_channel_mode(channel);
	int ret = -EBUSY;

	if (existing_mode <= IOTimerChanMode_NotUsed || existing_mode == (int)mode) {
		io_timer_channel_allocation_t bit = 1 << channel;
		channel_allocations[IOTimerChanMode_NotUsed] &= ~bit;
		channel_allocations[mode] |= bit;
		ret = 0;
	}

	px4_leave_critical_section(flags);

	return ret;
}


int io_timer_unallocate_channel(unsigned channel)
{
	int mode = io_timer_get_channel_mode(channel);

	if (mode > IOTimerChanMode_NotUsed) {
		io_timer_channel_allocation_t bit = 1 << channel;
		channel_allocations[mode] &= ~bit;
		channel_allocations[IOTimerChanMode_NotUsed] |= bit;
	}

	return mode;
}

static int allocate_channel(unsigned channel, io_timer_channel_mode_t mode)
{
	int rv = -EINVAL;

	if (mode != IOTimerChanMode_NotUsed) {
		rv = io_timer_validate_channel_index(channel);

		if (rv == 0) {
			rv = io_timer_allocate_channel(channel, mode);
		}
	}

	return rv;
}

static int timer_set_rate(unsigned timer, unsigned rate)
{
	/* configure the timer to update at the desired rate */

	uint32_t reload = (clock_get_frequency(io_timers[timer].clock_name) / rate) - 1;
#if HPM_PWM_USE_V2
	PWMV2_Type *pwm_x = (PWMV2_Type *)io_timers[timer].base;
	pwmv2_shadow_register_unlock(pwm_x);

	/* Use HPM_PWMV2_RELOAD_SHADOW_IDX for the counter reload value. Previously
	 * SHADOW_VAL[0] was used here, which collided with the shadow register that
	 * channel 0's CMP[0] (rising edge) reads — every io_timer_set_ccr(0, ...)
	 * call would clobber CNT[0].reload_work with the rising-edge compare value (0),
	 * causing the counter to get stuck at 0 and producing no PWM output.
	 *
	 * Note: SDK's PWMV2_SHADOW_INDEX() uses token-pasting so we use the underlying
	 * PWMV2_SHADOW_VAL_<N> leaf macro directly here. */
	pwmv2_set_shadow_val(pwm_x, PWMV2_SHADOW_VAL_22, reload, 0, false);
	pwmv2_counter_select_data_offset_from_shadow_value(pwm_x, pwm_counter_0,
			PWMV2_SHADOW_VAL_22);
	pwmv2_counter_burst_disable(pwm_x, pwm_counter_0);
	/* On HPM PWMv2, CMP[0..3] is hardwired to counter 0 and CMP[4..7] is hardwired to
	 * counter 1 (for indices < 16). 4 channels on the same timer therefore need both
	 * counters to be set up — otherwise channels whose CMP index lands in the [4..7]
	 * window never see a reload event and their CMP shadow never updates. */
	pwmv2_counter_select_data_offset_from_shadow_value(pwm_x, pwm_counter_1,
			PWMV2_SHADOW_VAL_22);
	pwmv2_counter_burst_disable(pwm_x, pwm_counter_1);
	/* 用 on_shlk：本函数末尾的 pwmv2_shadow_register_lock 会立即把 reload 值搬进 CNT_RELOAD_WORK。
	 * CNT_RELOAD_WORK 复位值是 0，若用 on_reload 则需要一次 reload 事件才能更新，而 counter
	 * 关闭时不会产生 reload 事件，导致第一次 enable 后 reload=0、counter 卡死。 */
	pwmv2_set_reload_update_time(pwm_x, pwm_counter_0, pwm_reload_update_on_shlk);
	pwmv2_set_reload_update_time(pwm_x, pwm_counter_1, pwm_reload_update_on_shlk);

	/* Note: do NOT touch CMP[0]/SHADOW_VAL[1] here. PWMv2 reloads the counter naturally
	 * at CNT_RELOAD_WORK; we don't need an extra "period-end" compare. Worse, configuring
	 * CMP[0] here also overwrites the channel-0 CMP[0] source that io_timer_channel_init
	 * is about to set, so the two pieces of code keep fighting each other. */

	pwmv2_shadow_register_lock(pwm_x);
#else
	pwm_cmp_config_t cmp_config = {0};

	pwm_set_reload((PWM_Type *)io_timers[timer].base, 0, reload);

	cmp_config.mode = pwm_cmp_mode_output_compare;
	cmp_config.cmp = reload;
	cmp_config.update_trigger = pwm_shadow_register_update_on_modify;
	pwm_load_cmp_shadow_on_match((PWM_Type *)io_timers[timer].base, PWM_CMP_SHADOW_CH, &cmp_config);

#endif

	return 0;
}

static inline void io_timer_set_oneshot_mode(unsigned timer, int changed_channels)
{
#if HPM_PWM_USE_V2
	PWMV2_Type *pwm_x = (PWMV2_Type *)io_timers[timer].base;

	pwmv2_enable_shadow_lock_feature(pwm_x);
	pwmv2_shadow_register_unlock(pwm_x);

	/* Use the reserved reload shadow index — same reasoning as in timer_set_rate(). */
	/* OneShot reload should NOT be 0xFFFFFF: counter reads bits 31:8 of SHADOW_VAL as
	 * 24-bit reload, so 0xFFFFFF gives period = 0xFFFFFF/clock ≈ 84ms at 200MHz.
	 * With trigger at ~800Hz that means counter cycles naturally only every
	 * 84ms regardless of TRGM pulses → pulses at 12Hz instead of trigger rate.
	 * Pick a reload that gives ~1ms counter period so each trigger cycle yields
	 * one pulse. */
	const uint32_t oneshot_reload = clock_get_frequency(io_timers[timer].clock_name) / 1000U - 1U;
	pwmv2_set_shadow_val(pwm_x, PWMV2_SHADOW_VAL_22, oneshot_reload, 0, false);
	pwmv2_counter_select_data_offset_from_shadow_value(pwm_x, pwm_counter_0,
			PWMV2_SHADOW_VAL_22);
	pwmv2_set_reload_update_time(pwm_x, pwm_counter_0, pwm_reload_update_on_shlk);
	pwmv2_counter_burst_disable(pwm_x, pwm_counter_0);

	pwmv2_counter_enable_reload_by_trig(pwm_x, pwm_counter_0);
	pwmv2_set_counter_reload_trigmux_index(pwm_x, pwm_counter_0, 0);
#else
	pwm_set_reload((PWM_Type *)io_timers[timer].base, 0, 0xFFFFFF);
#endif

	for (unsigned channel = 0; changed_channels != 0 &&  channel < MAX_TIMER_IO_CHANNELS; channel++) {
		if (changed_channels & (1 << channel)) {
#if HPM_PWM_USE_V2
			pwmv2_cmp_config_t cmp_config = { 0 };
			uint8_t cmp_idx0 = channel * 2;
			uint8_t cmp_idx1 = channel * 2 + 1;

			cmp_config.cmp              = 0xFFFFFF;
			cmp_config.cmp_source       = cmp_value_from_shadow_val;
			cmp_config.cmp_source_index = cmp_idx0 + 1;
			cmp_config.update_trigger   = pwm_shadow_register_update_on_shlk;
			pwmv2_config_cmp(pwm_x, cmp_idx0, &cmp_config);

			cmp_config.cmp_source_index = cmp_idx1 + 1;
			pwmv2_config_cmp(pwm_x, cmp_idx1, &cmp_config);
#else

			pwm_cmp_config_t cmp_config = { 0 };

			cmp_config.mode = pwm_cmp_mode_output_compare;
			cmp_config.cmp = 0xFFFFFF;
			cmp_config.update_trigger = pwm_shadow_register_update_on_shlk;
			pwm_config_cmp((PWM_Type *)io_timers[timer].base, channel * 2,  &cmp_config);
			pwm_config_cmp((PWM_Type *)io_timers[timer].base, channel * 2 + 1,  &cmp_config);
#endif
			changed_channels &= ~(1 << channel);
		}
	}
#if HPM_PWM_USE_V2
	pwmv2_issue_shadow_register_lock_event(pwm_x);
#else
	pwm_issue_shadow_register_lock_event((PWM_Type *)io_timers[timer].base);
#endif
}

static inline void io_timer_set_PWM_mode(unsigned timer, int changed_channels)
{
#if HPM_PWM_USE_V2
	PWMV2_Type *pwm_x = (PWMV2_Type *)io_timers[timer].base;
	/* PWM 模式走自然 reload；若之前进入过 oneshot 模式，需关闭 trigger reload，否则
	 * counter 不会在 reload 值处自动重载，PWM 输出会停在某次 set_ccr 之后的状态 */
	pwmv2_counter_disable_reload_by_trig(pwm_x, pwm_counter_0);
#else
	(void)timer;
#endif
	for (unsigned channel = 0; changed_channels != 0 &&  channel < MAX_TIMER_IO_CHANNELS; channel++) {
		if (changed_channels & (1 << channel)) {
#if HPM_PWM_USE_V2
			pwmv2_cmp_config_t cmp_config = { 0 };
			uint8_t cmp_idx0 = channel * 2;
			uint8_t cmp_idx1 = channel * 2 + 1;

			cmp_config.mode             = 0;   /* output compare（PWMv2 中该字段实际被忽略） */
			cmp_config.cmp              = 0xFFFFFF;
			cmp_config.cmp_source       = cmp_value_from_shadow_val;
			cmp_config.cmp_source_index = cmp_idx0;   /* 比较值取自影子寄存器 */
			cmp_config.update_trigger   = pwm_shadow_register_update_on_reload; /* 对应 PWMv1 的 on_hw_event */
			pwmv2_config_cmp(pwm_x, cmp_idx0, &cmp_config);

			cmp_config.cmp_source_index = cmp_idx1;
			pwmv2_config_cmp(pwm_x, cmp_idx1, &cmp_config);
#else
			pwm_cmp_config_t cmp_config = { 0 };

			cmp_config.mode = pwm_cmp_mode_output_compare;
			cmp_config.cmp = 0xFFFFFF;
			cmp_config.update_trigger = pwm_shadow_register_update_on_hw_event;
			pwm_config_cmp((PWM_Type *)io_timers[timer].base, channel * 2,  &cmp_config);
			pwm_config_cmp((PWM_Type *)io_timers[timer].base, channel * 2 + 1,  &cmp_config);
#endif

			changed_channels &= ~(1 << channel);

		}
	}
}

void io_timer_trigger(unsigned channels_mask)	/* Trigger all timer's channels in Oneshot mode */
{
	int oneshots = io_timer_get_mode_channels(IOTimerChanMode_OneShot) & channels_mask;

	if (oneshots == 0) {
		/* PWM mode — nothing to do */
		return;
	}
	{
		struct {
			uint32_t base;
			uint32_t trgm_base;
#if HPM_PWM_USE_V2
			uint8_t  trgm_output;
#endif
		} action_cache[MAX_IO_TIMERS] = {0};

		int actions = 0;

		for (int timer = 0; timer < MAX_IO_TIMERS && io_timers[timer].base != 0; timer++) {
			if (action_cache[actions].base == 0) {
				action_cache[actions].base = io_timers[timer].base;
				action_cache[actions].trgm_base = io_timers[timer].trgm_base;
#if HPM_PWM_USE_V2
				action_cache[actions].trgm_output = io_timers[timer].trgm_output;
#endif

			} else if (action_cache[actions].base != io_timers[timer].base) {
				actions++;
				action_cache[actions].base = io_timers[timer].base;
				action_cache[actions].trgm_base = io_timers[timer].trgm_base;
#if HPM_PWM_USE_V2
				action_cache[actions].trgm_output = io_timers[timer].trgm_output;
#endif
			}
		}

		/* Now do them all with the shortest delay in between */

		irqstate_t flags = px4_enter_critical_section();

		for (actions = 0; actions < MAX_IO_TIMERS && action_cache[actions].base != 0; actions++) {
#if HPM_PWM_USE_V2
			PWMV2_Type *pwm_x  = (PWMV2_Type *)action_cache[actions].base;
			TRGM_Type  *trgm_x = (TRGM_Type  *)action_cache[actions].trgm_base;

			pwmv2_issue_shadow_register_lock_event(pwm_x);

			trgm_output_update_source(trgm_x, action_cache[actions].trgm_output,
			                          HPM_TRGM0_INPUT_SRC_VDD);
			trgm_output_update_source(trgm_x, action_cache[actions].trgm_output,
			                          HPM_TRGM0_INPUT_SRC_VSS);
#else
			pwm_issue_shadow_register_lock_event((PWM_Type *)action_cache[actions].base);

			trgm_output_update_source((TRGM_Type *)action_cache[actions].trgm_base, TRGM_TRGOCFG_PWM_SYNCI, 1);
			trgm_output_update_source((TRGM_Type *)action_cache[actions].trgm_base, TRGM_TRGOCFG_PWM_SYNCI, 0);
#endif
		}

		px4_leave_critical_section(flags);
	}

}

int io_timer_init_timer(unsigned timer, io_timer_channel_mode_t mode)
{
	if (validate_timer_index(timer) != 0) {
		return -EINVAL;
	}

	io_timer_channel_mode_t previous_mode = timer_allocations[timer];
	int rv = io_timer_allocate_timer(timer, mode);

	/* Do this only once per timer */
	if (rv == 0 && previous_mode == IOTimerChanMode_NotUsed) {

		irqstate_t flags = px4_enter_critical_section();

		/* enable the timer clock before we try to talk to it */
		clock_add_to_group((clock_name_t)io_timers[timer].clock_name, 0);
#if HPM_PWM_USE_V2
		PWMV2_Type *pwm_x = (PWMV2_Type *)io_timers[timer].base;
		/* disable the timer (stop all counters in this PWMv2 instance) */
		pwmv2_disable_multi_counter_sync(pwm_x, 0x0F);

		/* PWM 模式走自然 reload；oneshot 模式所需的 trigger reload 由 io_timer_set_oneshot_mode 单独开启 */
		pwmv2_counter_disable_reload_by_trig(pwm_x, pwm_counter_0);

		/* use shadow registers so oneshot config can be issued by lock event */
		pwmv2_enable_shadow_lock_feature(pwm_x);

		trgm_output_t cfg = {0};
		cfg.invert = 0;
		cfg.type   = trgm_output_same_as_input;     /* 由软件直接驱动电平 */
		cfg.input  = HPM_TRGM0_INPUT_SRC_VSS;       /* 默认低 */
		trgm_output_config((TRGM_Type *)io_timers[timer].trgm_base,
				io_timers[timer].trgm_output, &cfg);
#else
		/* disable and configure the timer */
		pwm_stop_counter((PWM_Type *)io_timers[timer].base);

		/* enable reload when synci assert */
		pwm_enable_reload_at_synci((PWM_Type *)io_timers[timer].base);
#endif
		/*
		 * Note we do the Standard PWM Out init here
		 * default to updating at 50Hz
		 */

		timer_set_rate(timer, 50);

		/*
		 * Note that the timer is left disabled with IRQ subs installed
		 * and active but DEIR bits are not set.
		 */
		xcpt_t handler;

		switch (io_timers[timer].base) {
#if defined(CONFIG_HPM_PWM0)
		case HPM_PWM0_BASE: handler = io_timer_handler0; break;
#endif

#if defined(CONFIG_HPM_PWM1)
		case HPM_PWM1_BASE: handler = io_timer_handler1; break;
#endif

#if defined(CONFIG_HPM_PWM2)
		case HPM_PWM2_BASE: handler = io_timer_handler2; break;
#endif

#if defined(CONFIG_HPM_PWM3)
		case HPM_PWM3_BASE: handler = io_timer_handler3; break;
#endif

		default:
			handler = NULL;
			rv = -EINVAL;
			break;
		}

		if (handler) {
			irq_attach(io_timers[timer].vectorno, handler, NULL);
			up_enable_irq(io_timers[timer].vectorno);
		}

		px4_leave_critical_section(flags);
	}

	return rv;

}

int io_timer_set_pwm_rate(unsigned timer, unsigned rate)
{
	/* Change only a timer that is owned by pwm or one shot */
	if (timer_allocations[timer] != IOTimerChanMode_PWMOut && timer_allocations[timer] != IOTimerChanMode_OneShot) {
		return -EINVAL;
	}

	/* Get the channel bits that belong to the timer and are in PWM or OneShot mode */

	uint32_t channels = get_timer_channels(timer) & (io_timer_get_mode_channels(IOTimerChanMode_OneShot) |
			    io_timer_get_mode_channels(IOTimerChanMode_PWMOut));

	/* Request to use OneShot ?*/

	if (PWM_RATE_ONESHOT == rate) {

		/* Request to use OneShot
		 */
		int changed_channels = reallocate_channel_resources(channels, IOTimerChanMode_PWMOut, IOTimerChanMode_OneShot);

		/* Did the allocation change */
		if (changed_channels) {
			io_timer_set_oneshot_mode(timer, changed_channels);
		}

	} else {

		/* Request to use PWM
		 */
		int changed_channels = reallocate_channel_resources(channels, IOTimerChanMode_OneShot, IOTimerChanMode_PWMOut);

		timer_set_rate(timer, rate);

		if (changed_channels) {
			io_timer_set_PWM_mode(timer, changed_channels);
		}
	}

	return OK;

}

int io_timer_channel_init(unsigned channel, io_timer_channel_mode_t mode,
			  channel_handler_t channel_handler, void *context)
{
	if (io_timer_validate_channel_index(channel) != 0) {
		return -EINVAL;
	}

	uint32_t gpio = 0;

	/* figure out the GPIO config first */

	switch (mode) {

	case IOTimerChanMode_OneShot:
	case IOTimerChanMode_PWMOut:
	case IOTimerChanMode_Trigger:
		gpio = timer_io_channels[channel].gpio_out;
		break;

	case IOTimerChanMode_PWMIn:
	case IOTimerChanMode_Capture:
		return -EINVAL;
		break;

	case IOTimerChanMode_NotUsed:
		break;

	default:
		return -EINVAL;
	}

	irqstate_t flags = px4_enter_critical_section(); // atomic channel allocation and hw config

	int previous_mode = io_timer_get_channel_mode(channel);
	int rv = allocate_channel(channel, mode);
	unsigned timer = channels_timer(channel);

	if (rv == 0) {
		/* Try to reserve & initialize the timer - it will only do it once */

		rv = io_timer_init_timer(timer, mode);

		if (rv != 0 && previous_mode == IOTimerChanMode_NotUsed) {
			/* free the channel if it was not used before */
			io_timer_unallocate_channel(channel);
		}
	}

	/* Valid channel should now be reserved in new mode */

	if (rv == 0) {

		/* Set up IO */
		if (gpio) {
			px4_arch_configgpio(gpio);

			/* Config Trgm */

			if (timer_io_channels[channel].trgm_px != PWM_CH_TRGM_NOT_USED) {
				// configure TRGM input
				trgm_output_t trgm_config;

				trgm_config.invert = false;
				trgm_config.type = trgm_output_same_as_input;
#if HPM_PWM_USE_V2
				trgm_config.input = HPM_TRGM0_INPUT_SRC_PWM0_TRGO_0 + (timer_io_channels[channel].timer_channel - PWM_OUT_CH8);
#else
				trgm_config.input = (timer_io_channels[channel].timer_channel - PWM_OUT_CH8) + HPM_TRGM0_INPUT_SRC_PWM0_CH8REF;    /* Only ch8 ~ ch23 should be use trigmux */
#endif
				trgm_output_config((TRGM_Type *)io_timers[timer].trgm_base, (uint8_t)timer_io_channels[channel].trgm_px, &trgm_config);
			}
		}

		/* configure the channel */
#if HPM_PWM_USE_V2
		PWMV2_Type *pwm_x = (PWMV2_Type *)io_timers[timer].base;

		pwmv2_cmp_config_t cmp_config[2] = {0};
		pwmv2_config_t pwm_config;

		pwmv2_get_default_config(&pwm_config);
		pwm_config.enable_output = true;
		/* pwmv2_config_pwm() overwrites PWM[i].CFG1 entirely, including FORCE_TIME.
		 * The default (force_trigger = pwm_force_immediately) would re-enable the
		 * FORCE_MODE shadow register, whose reset value is 0 ("force output 0") —
		 * pinning every PWM channel low regardless of CMP events. Disable force so
		 * the output follows the compare events instead. */
		pwm_config.force_trigger = pwm_force_none;

		cmp_config[0].mode = 0;	/* output compare（PWMv2 中该字段实际被忽略，但保留以匹配 pwmv1 的 enum 值） */
		cmp_config[0].cmp = 0xFFFFFF;
		cmp_config[0].cmp_source = cmp_value_from_shadow_val;
		/* +1 offset matches io_timer_set_oneshot_mode() and keeps channel shadows away
		 * from the reserved reload shadow index. */
		cmp_config[0].cmp_source_index = (uint8_t)(channel * 2 + 1);

		cmp_config[1].mode = 0;
		cmp_config[1].cmp = 0xFFFFFF;
		cmp_config[1].cmp_source = cmp_value_from_shadow_val;
		cmp_config[1].cmp_source_index = (uint8_t)(channel * 2 + 2);

		if (mode == IOTimerChanMode_PWMOut) {
			cmp_config[0].update_trigger = pwm_shadow_register_update_on_reload;
			cmp_config[1].update_trigger = pwm_shadow_register_update_on_reload;
		} else {
			cmp_config[0].update_trigger = pwm_shadow_register_update_on_shlk;
			cmp_config[1].update_trigger = pwm_shadow_register_update_on_shlk;
		}

		if (status_success != pwmv2_setup_waveform(pwm_x, timer_io_channels[channel].timer_channel, &pwm_config,
							   channel * 2, &cmp_config[0], 2)) {
			printf("failed to setup waveform\n");
		}

		/* FORCE_MODE shadow resets to 0 ("force output 0"). Even with FORCE_TIME = no_force,
		 * some PWMv2 revisions still let FORCE_WORK drive the output polarity/state. Write
		 * "no_force" into the shadow and issue shlk to transfer it into FORCE_WORK.
		 *
		 * NOTE: pwmv2_force_output() does NOT unlock WORK_CTRL0 itself, and the previous
		 * shlk inside pwmv2_config_cmp() auto-cleared SHADOW_UNLOCK — so without re-unlocking
		 * here, the FORCE_MODE write is silently dropped (FORCE_WORK stays at 0).
		 */
		pwmv2_shadow_register_unlock(pwm_x);
		pwmv2_force_output(pwm_x, (uint8_t)timer_io_channels[channel].timer_channel,
				   pwm_force_output_no_force, false);
		pwmv2_issue_shadow_register_lock_event(pwm_x);

#if !defined(BOARD_HAS_NO_CAPTURE)
		channel_handlers[channel].callback = channel_handler;
		channel_handlers[channel].context = context;
		pwmv2_enable_cmp_irq(pwm_x, (uint8_t)timer_io_channels[channel].timer_channel);
#endif
#else
		pwm_cmp_config_t cmp_config[2] = {0};
		pwm_config_t pwm_config;

		pwm_get_default_pwm_config((PWM_Type *)io_timers[timer].base, &pwm_config);
		pwm_config.enable_output = true;

		cmp_config[0].mode = pwm_cmp_mode_output_compare;
		cmp_config[0].cmp = 0xFFFFFF;
		if (mode == IOTimerChanMode_PWMOut) {
			cmp_config[0].update_trigger = pwm_shadow_register_update_on_hw_event;
		} else {
			cmp_config[0].update_trigger = pwm_shadow_register_update_on_shlk;
		}

		cmp_config[1].mode = pwm_cmp_mode_output_compare;
		cmp_config[1].cmp = 0xFFFFFF;
		if (mode == IOTimerChanMode_PWMOut) {
			cmp_config[1].update_trigger = pwm_shadow_register_update_on_hw_event;
		} else {
			cmp_config[1].update_trigger = pwm_shadow_register_update_on_shlk;
		}

		/*
		 * config pwm
		 */
		if (status_success != pwm_setup_waveform((PWM_Type *)io_timers[timer].base, timer_io_channels[channel].timer_channel, &pwm_config, channel * 2, &cmp_config[0], 2)) {
			printf("failed to setup waveform\n");
		}


#if !defined(BOARD_HAS_NO_CAPTURE)
		channel_handlers[channel].callback = channel_handler;
		channel_handlers[channel].context = context;
		pwm_enable_irq((PWM_Type *)io_timers[timer].base, PWM_IRQ_CMP(timer_io_channels[channel].timer_channel));
#endif
#endif
	}

	px4_leave_critical_section(flags);

	return rv;

}

int io_timer_set_enable(bool state, io_timer_channel_mode_t mode, io_timer_channel_allocation_t masks)
{
	switch (mode) {
	case IOTimerChanMode_NotUsed:
	case IOTimerChanMode_PWMOut:
	case IOTimerChanMode_OneShot:
	case IOTimerChanMode_Trigger:
		break;

	case IOTimerChanMode_PWMIn:
	case IOTimerChanMode_Capture:
	default:
		return -EINVAL;
	}

	/* Was the request for all channels in this mode ?*/

	if (masks == IO_TIMER_ALL_MODES_CHANNELS) {

		/* Yes - we provide them */

		masks = channel_allocations[mode];

	} else {

		/* No - caller provided mask */

		/* Only allow the channels in that mode to be affected */

		masks &= channel_allocations[mode];

	}

	if (masks) {
		struct {
			uint32_t base;
			uint32_t trgm_base;
#if HPM_PWM_USE_V2
			uint8_t  trgm_output;
#endif
			uint32_t io_index;
			uint32_t gpios[MAX_TIMER_IO_CHANNELS];
		} action_cache[MAX_IO_TIMERS];

		unsigned int actions = 0;
		memset(action_cache, 0, sizeof(action_cache));

		for (int timer = 0; timer < MAX_IO_TIMERS && io_timers[timer].base != 0; timer++) {
			if (action_cache[actions].base == 0) {
				action_cache[actions].base = io_timers[timer].base;
				action_cache[actions].trgm_base = io_timers[timer].trgm_base;
#if HPM_PWM_USE_V2
				action_cache[actions].trgm_output = io_timers[timer].trgm_output;
#endif
			} else if (action_cache[actions].base != io_timers[timer].base) {
				actions++;
				action_cache[actions].base = io_timers[timer].base;
				action_cache[actions].trgm_base = io_timers[timer].trgm_base;
#if HPM_PWM_USE_V2
				action_cache[actions].trgm_output = io_timers[timer].trgm_output;
#endif
			}
		}

		int chan_index = 0;

		for (actions = 0; actions < MAX_IO_TIMERS; actions++) {
			if (action_cache[actions].base == 0) {
				// All have been processed
				break;
			}

			for (; masks != 0 && chan_index < MAX_TIMER_IO_CHANNELS; chan_index++) {

				if (masks & (1 << chan_index)) {

					if (io_timers[timer_io_channels[chan_index].timer_index].base != action_cache[actions].base) {
						break;
					}

					masks &= ~(1 << chan_index);

					action_cache[actions].gpios[action_cache[actions].io_index++] = timer_io_channels[chan_index].gpio_out;
				}
			}
		}

		irqstate_t flags = px4_enter_critical_section();

		for (actions = 0; actions < arraySize(action_cache); actions++) {
			if (action_cache[actions].base == 0) {
				break;
			}

			for (unsigned int index = 0; index < action_cache[actions].io_index; index++) {
				if (action_cache[actions].gpios[index]) {
					px4_arch_configgpio(action_cache[actions].gpios[index]);
				}
			}
#if HPM_PWM_USE_V2
			PWMV2_Type *pwm_x = (PWMV2_Type *)action_cache[actions].base;
			TRGM_Type  *trgm  = (TRGM_Type *)action_cache[actions].trgm_base;
			/* 产生一个 TRIG_IN 脉冲，触发该 PWMv2 计数器重新装载 */
			trgm_output_update_source(trgm, action_cache[actions].trgm_output, 1);
			trgm_output_update_source(trgm, action_cache[actions].trgm_output, 0);

			/* 使能 PWMv2 计数器（等价于 PWMv1 的 pwm_start_counter） */
			pwmv2_enable_counter(pwm_x, pwm_counter_0);
			pwmv2_enable_counter(pwm_x, pwm_counter_1);
			/* pwmv2_enable_counter() 只让计数器开始计时；真正开始输出 waveform 还需要写
			 * CNT_GLBCFG.CNT_SW_START（一次性 write-only, auto clear, "at next reload point"）。
			 * 没这一步的话 PWM 状态机永远停在 idle，输出一直拉低。 */
			pwmv2_start_pwm_output(pwm_x, pwm_counter_0);
			pwmv2_start_pwm_output(pwm_x, pwm_counter_1);
#else
			trgm_output_update_source((TRGM_Type *)action_cache[actions].trgm_base, TRGM_TRGOCFG_PWM_SYNCI, 1);
			trgm_output_update_source((TRGM_Type *)action_cache[actions].trgm_base, TRGM_TRGOCFG_PWM_SYNCI, 0);
			pwm_start_counter((PWM_Type *)action_cache[actions].base);
#endif
		}

		px4_leave_critical_section(flags);
	}

	return 0;

}

int io_timer_set_ccr(unsigned channel, uint16_t value)     // value in 1us, oneshot125 should be div8
{
	int rv = io_timer_validate_channel_index(channel);
	int mode = io_timer_get_channel_mode(channel);
	int timer = channels_timer(channel);
	unsigned int ccr;

	if (rv == 0) {
		if ((mode != IOTimerChanMode_PWMOut) &&
		    (mode != IOTimerChanMode_OneShot) &&
		    (mode != IOTimerChanMode_Dshot) &&
		    (mode != IOTimerChanMode_Trigger)) {

			rv = -EIO;

		} else {
			/* configure the channel */
			if (mode == IOTimerChanMode_OneShot) {
				ccr = (uint32_t)value * (clock_get_frequency(io_timers[timer].clock_name) / BOARD_ONESHOT_FREQ);
			} else {
				ccr = (uint32_t)value * (clock_get_frequency(io_timers[timer].clock_name) / BOARD_PWM_FREQ);
			}
#if HPM_PWM_USE_V2
			PWMV2_Type *pwm_x = (PWMV2_Type *)io_timers[timer].base;
			pwmv2_shadow_register_unlock(pwm_x);
			/* +1/+2 offset matches the CMP sources set by io_timer_channel_init() and
			 * io_timer_set_oneshot_mode(); previously the rising-edge value (0) was
			 * being written into SHADOW_VAL[0] which doubles as CNT[0] reload value. */
			pwmv2_set_shadow_val(pwm_x, (uint8_t)(channel * 2 + 1), 0,   0, false);
			pwmv2_set_shadow_val(pwm_x, (uint8_t)(channel * 2 + 2), ccr, 0, false);
			pwmv2_shadow_register_lock(pwm_x);
#else
			pwm_cmp_update_cmp_value((PWM_Type *)io_timers[timer].base, channel * 2, 0, 0);
			pwm_cmp_update_cmp_value((PWM_Type *)io_timers[timer].base, channel * 2+ 1, ccr , 0);
#endif
		}
	}

	return rv;

}

uint16_t io_channel_get_ccr(unsigned channel)     // return value in 1us
{
	uint32_t value = 0;
	int timer = channels_timer(channel);

	if (io_timer_validate_channel_index(channel) == 0) {
		int mode = io_timer_get_channel_mode(channel);

		if ((mode == IOTimerChanMode_PWMOut) ||
		    (mode == IOTimerChanMode_OneShot) ||
		    (mode == IOTimerChanMode_Trigger)) {
#if HPM_PWM_USE_V2
			PWMV2_Type *pwm_x = (PWMV2_Type *)io_timers[timer].base;
			value = pwmv2_get_cmp_working_status(pwm_x, (uint8_t)(channel * 2 + 1)) >> 8;
#else
			value = pwm_cmp_get_cmp_value((PWM_Type *)io_timers[timer].base, channel * 2 + 1);
#endif
			if (mode == IOTimerChanMode_OneShot) {
				value = value / (clock_get_frequency(io_timers[timer].clock_name) / BOARD_ONESHOT_FREQ);
			} else {
				value = value / (clock_get_frequency(io_timers[timer].clock_name) / BOARD_PWM_FREQ);
			}
		}
	}

	return value;

}

uint32_t io_timer_get_group(unsigned timer)
{
	return get_timer_channels(timer);

}
