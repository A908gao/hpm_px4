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
#  ifdef BOARD_ONESHOT_TRIGGER_GPTMR
#    include "hpm_gptmr_drv.h"
#  endif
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
/* Track output enables separately from ownership so disabling one output
 * does not stop a counter shared with another enabled output. */
static io_timer_channel_allocation_t enabled_channels;

#if HPM_PWM_USE_V2
static uint16_t oneshot_staged_value[MAX_TIMER_IO_CHANNELS];
static hrt_abstime oneshot_next_trigger[MAX_IO_TIMERS];
#endif

#if HPM_PWM_USE_V2 && defined(BOARD_ONESHOT_TRIGGER_GPTMR)
static bool oneshot_gptmr_ready;
#endif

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
	irqstate_t flags = px4_enter_critical_section();
	int mode = io_timer_get_channel_mode(channel);

	if (mode > IOTimerChanMode_NotUsed) {
		io_timer_channel_allocation_t bit = 1 << channel;
		enabled_channels &= ~bit;
		channel_allocations[mode] &= ~bit;
		channel_allocations[IOTimerChanMode_NotUsed] |= bit;
	}

	px4_leave_critical_section(flags);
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

#if HPM_PWM_USE_V2
/* Output channels 0..7 use fixed pairs of CMPs. Keep all PWMv2 paths in
 * hardware-channel space, even when logical outputs are reordered or span
 * multiple PWM instances. Channel shadows occupy 1..16; reload uses 22. */
static inline uint8_t io_timer_cmp_index(unsigned channel)
{
	return timer_io_channels[channel].timer_channel * 2u;
}

/* PWMv2 硬件把 CMP[0..3] 固定连到 counter0、[4..7] 到 counter1、[8..11] 到 counter2、
 * [12..15] 到 counter3（CMP index < 16 时 CMP_CFG.CMP_CNT 字段被忽略，见 SDK 寄存器注释）。
 * 每个通道占 CMP[2*ch] 与 CMP[2*ch+1]，因此通道 ch 由 counter (ch/2) 驱动。
 * 本函数把通道位掩码转换成受影响的 counter 位掩码（bit N 对应 pwm_counter_N）。 */
static inline uint8_t io_timer_counter_mask(uint32_t channels_mask)
{
	uint8_t counter_mask = 0;

	for (unsigned ch = 0; channels_mask != 0 && ch < MAX_TIMER_IO_CHANNELS; ch++) {
		if (channels_mask & (1u << ch)) {
			counter_mask |= 1u << (timer_io_channels[ch].timer_channel / 2u);
			channels_mask &= ~(1u << ch);
		}
	}

	return counter_mask;
}

#ifdef BOARD_ONESHOT_TRIGGER_GPTMR
static void io_timer_setup_oneshot_trigger(unsigned timer)
{
	if (io_timers[timer].base != BOARD_ONESHOT_TRIGGER_PWM_BASE) {
		return;
	}

	TRGM_Type *trgm = (TRGM_Type *)io_timers[timer].trgm_base;
	trgm_output_t route = { .type = trgm_output_same_as_input, .input = HPM_TRGM0_INPUT_SRC_VSS };
	trgm_output_config(trgm, io_timers[timer].trgm_output, &route);
	oneshot_gptmr_ready = false;

	clock_add_to_group(BOARD_ONESHOT_TRIGGER_CLOCK, 0);
	const uint32_t ticks = clock_get_frequency(BOARD_ONESHOT_TRIGGER_CLOCK) / 1000000u;

	if (ticks == 0) {
		return;
	}

	GPTMR_Type *gptmr = BOARD_ONESHOT_TRIGGER_GPTMR;
	const unsigned channel = BOARD_ONESHOT_TRIGGER_CHANNEL;
	gptmr_channel_config_t cfg;
	gptmr_channel_get_default_config(gptmr, &cfg);
	cfg.enable_opmode = true;
	cfg.cmp_initial_polarity_high = false;
	cfg.cmp[0] = 2;
	cfg.cmp[1] = cfg.cmp[0] + ticks;
	cfg.reload = cfg.cmp[1] + 4;
	gptmr_stop_counter(gptmr, channel);

	if (gptmr_channel_config(gptmr, channel, &cfg, false) != status_success) {
		return;
	}

	gptmr_channel_reset_count(gptmr, channel);
	/* A fixed source feeds one rising edge into the PWM reload logic. */
	route.input = BOARD_ONESHOT_TRIGGER_SOURCE;
	route.type = trgm_output_pulse_at_input_rising_edge;
	fenceiorw();
	trgm_output_config(trgm, io_timers[timer].trgm_output, &route);
	oneshot_gptmr_ready = true;
}
#endif
#endif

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
	/* Reload config is per-counter; cover every counter that drives this timer's
	 * channels. counter = channel/2 (CMP[0..3]->cnt0, [4..7]->cnt1, ...). */
	uint8_t counter_mask = io_timer_counter_mask(get_timer_channels(timer));

	for (pwm_counter_t counter = pwm_counter_0; counter <= pwm_counter_3; counter++) {
		if (!(counter_mask & (1u << counter))) {
			continue;
		}

		pwmv2_counter_select_data_offset_from_shadow_value(pwm_x, counter, PWMV2_SHADOW_VAL_22);
		pwmv2_counter_burst_disable(pwm_x, counter);
		/* 用 on_shlk：本函数末尾的 pwmv2_shadow_register_lock 会立即把 reload 值搬进 CNT_RELOAD_WORK。
		 * CNT_RELOAD_WORK 复位值是 0，若用 on_reload 则需要一次 reload 事件才能更新，而 counter
		 * 关闭时不会产生 reload 事件，导致第一次 enable 后 reload=0、counter 卡死。 */
		pwmv2_set_reload_update_time(pwm_x, counter, pwm_reload_update_on_shlk);
	}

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
	uint8_t counter_mask = io_timer_counter_mask((uint32_t)changed_channels);
	pwmv2_disable_multi_counter_sync(pwm_x, counter_mask);
	pwmv2_reset_multi_counter_sync(pwm_x, counter_mask);

	pwmv2_enable_shadow_lock_feature(pwm_x);
	pwmv2_shadow_register_unlock(pwm_x);

	/* Use the reserved reload shadow index — same reasoning as in timer_set_rate(). */
	/* OneShot keeps the counter running continuously and reloads it only from
	 * TRIG_IN0. Make the natural reload period as long as possible so it cannot
	 * fire inside a control cycle: a short (1 ms) reload produced a second,
	 * unsynchronised pulse per cycle on top of the trigger pulse (observed as
	 * paired pulses on the LA). */
	const uint32_t oneshot_reload = 0xFFFFFFu;
	pwmv2_set_shadow_val(pwm_x, PWMV2_SHADOW_VAL_22, oneshot_reload, 0, false);
	/* OneShot trigger reload is per-counter: every channel switched to OneShot
	 * needs its counter (channel/2) armed on TRIG_IN0, otherwise channels on
	 * counter1/2/3 never reload from the trigger and free-run on natural reload. */
	for (pwm_counter_t counter = pwm_counter_0; counter <= pwm_counter_3; counter++) {
		if (!(counter_mask & (1u << counter))) {
			continue;
		}

		pwmv2_counter_select_data_offset_from_shadow_value(pwm_x, counter, PWMV2_SHADOW_VAL_22);
		pwmv2_set_reload_update_time(pwm_x, counter, pwm_reload_update_on_shlk);
		/* Continuous output: the counter runs between triggers and only reloads
		 * on TRIG_IN0. Each reload fires CMP0(=0) to set the pin high and
		 * CMP1(=ccr) to clear it, giving exactly one pulse per trigger. Burst
		 * mode (CNT_BURST=0) is deliberately NOT used here: with a one-shot
		 * burst the output state machine stops after the first period and
		 * depends on CNT_SW_START being re-armed each cycle, which is fragile
		 * at the reload-point timing. */
		pwmv2_counter_burst_disable(pwm_x, counter);
		pwmv2_counter_start_trigger_disable(pwm_x, counter);
		pwmv2_counter_enable_reload_by_trig(pwm_x, counter);
		pwmv2_set_counter_reload_trigmux_index(pwm_x, counter, 0);
	}
#else
	pwm_set_reload((PWM_Type *)io_timers[timer].base, 0, 0xFFFFFF);
#endif

	for (unsigned channel = 0; changed_channels != 0 &&  channel < MAX_TIMER_IO_CHANNELS; channel++) {
		if (changed_channels & (1 << channel)) {
#if HPM_PWM_USE_V2
			pwmv2_cmp_config_t cmp_config = { 0 };
			uint8_t cmp_idx0 = io_timer_cmp_index(channel);
			uint8_t cmp_idx1 = cmp_idx0 + 1u;

			cmp_config.cmp              = 0;
			cmp_config.cmp_source       = cmp_value_from_shadow_val;
			cmp_config.cmp_source_index = cmp_idx0 + 1;
			cmp_config.update_trigger   = pwm_shadow_register_update_on_shlk;
			pwmv2_config_cmp(pwm_x, cmp_idx0, &cmp_config);

			cmp_config.cmp_source_index = cmp_idx1 + 1;
			pwmv2_config_cmp(pwm_x, cmp_idx1, &cmp_config);
			oneshot_staged_value[channel] = 0;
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
#ifdef BOARD_ONESHOT_TRIGGER_GPTMR
	io_timer_setup_oneshot_trigger(timer);
#endif

	/* A live PWM-to-OneShot switch must resume the armed counters. */
	uint8_t active = counter_mask & io_timer_counter_mask(enabled_channels & get_timer_channels(timer));

	if (active != 0u) {
		pwm_x->CNT_GLBCFG |= PWMV2_CNT_GLBCFG_TIMER_ENABLE_SET(active)
				    | PWMV2_CNT_GLBCFG_CNT_SW_START_SET(active);
	}
#else
	pwm_issue_shadow_register_lock_event((PWM_Type *)io_timers[timer].base);
#endif
}

static inline void io_timer_set_PWM_mode(unsigned timer, int changed_channels)
{
#if HPM_PWM_USE_V2
	PWMV2_Type *pwm_x = (PWMV2_Type *)io_timers[timer].base;
	/* PWM 模式走自然 reload；若之前进入过 oneshot 模式，需关闭 trigger reload，否则
	 * counter 不会在 reload 值处自动重载，PWM 输出会停在某次 set_ccr 之后的状态。
	 * 与 set_oneshot_mode 对称：只对本次切回 PWM 的通道所在的 counter 关闭。 */
	uint8_t counter_mask = io_timer_counter_mask((uint32_t)changed_channels);
	pwmv2_disable_multi_counter_sync(pwm_x, counter_mask);

	for (pwm_counter_t counter = pwm_counter_0; counter <= pwm_counter_3; counter++) {
		if (counter_mask & (1u << counter)) {
			pwmv2_counter_disable_reload_by_trig(pwm_x, counter);
			pwmv2_counter_start_trigger_disable(pwm_x, counter);
			pwmv2_counter_burst_disable(pwm_x, counter);
		}
	}
#else
	(void)timer;
#endif
	for (unsigned channel = 0; changed_channels != 0 &&  channel < MAX_TIMER_IO_CHANNELS; channel++) {
		if (changed_channels & (1 << channel)) {
#if HPM_PWM_USE_V2
			pwmv2_cmp_config_t cmp_config = { 0 };
			uint8_t cmp_idx0 = io_timer_cmp_index(channel);
			uint8_t cmp_idx1 = cmp_idx0 + 1u;

			cmp_config.mode             = 0;   /* output compare（PWMv2 中该字段实际被忽略） */
			cmp_config.cmp              = 0xFFFFFF;
			cmp_config.cmp_source       = cmp_value_from_shadow_val;
			/* shadow index = CMP index + 1. Must match io_timer_channel_init(),
			 * io_timer_set_oneshot_mode() and io_timer_set_ccr(): all of them write
			 * SHADOW_VAL[hw_channel*2+1]/[hw_channel*2+2]. Using the CMP index directly
			 * here pointed CMP[2N]/[2N+1] at the wrong shadows and corrupted the
			 * duty cycle when switching back from OneShot to PWM mode. */
			cmp_config.cmp_source_index = cmp_idx0 + 1;
			cmp_config.update_trigger   = pwm_shadow_register_update_on_reload; /* 对应 PWMv1 的 on_hw_event */
			pwmv2_config_cmp(pwm_x, cmp_idx0, &cmp_config);

			cmp_config.cmp_source_index = cmp_idx1 + 1;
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
#if HPM_PWM_USE_V2
	/* Return enabled outputs to continuous PWM after leaving single-burst mode. */
	uint8_t active = counter_mask & io_timer_counter_mask(enabled_channels & get_timer_channels(timer));
	if (active != 0u) {
		pwmv2_reset_multi_counter_sync(pwm_x, active);
		pwm_x->CNT_GLBCFG |= PWMV2_CNT_GLBCFG_TIMER_ENABLE_SET(active)
				    | PWMV2_CNT_GLBCFG_CNT_SW_START_SET(active);
	}
#endif
}

void io_timer_trigger(unsigned channels_mask)	/* Trigger all timer's channels in Oneshot mode */
{
	irqstate_t flags = px4_enter_critical_section();
	uint32_t oneshots = io_timer_get_mode_channels(IOTimerChanMode_OneShot)
			    & channels_mask & enabled_channels;

	for (unsigned timer = 0; timer < MAX_IO_TIMERS; timer++) {
		uint32_t channels = get_timer_channels(timer) & oneshots;
		if (channels == 0u) {
			continue;
		}

#if HPM_PWM_USE_V2
		if (hrt_absolute_time() < oneshot_next_trigger[timer]) {
			/* Keep the new widths staged for the next eligible update. */
			continue;
		}

		/* TRIG_IN0 reloads every OneShot counter on this timer, including
		 * those with enabled outputs outside the caller's channel mask. */
		const uint32_t enabled_oneshots = get_timer_channels(timer) & enabled_channels
						 & io_timer_get_mode_channels(IOTimerChanMode_OneShot);
		uint16_t max_value = 0;

		for (uint32_t pending = enabled_oneshots; pending != 0u; pending &= pending - 1u) {
			unsigned channel = __builtin_ctz(pending);
			if (oneshot_staged_value[channel] > max_value) {
				max_value = oneshot_staged_value[channel];
			}
		}

		/* Round up the pulse width; the CCR conversion rounds down. */
		const uint32_t pulse_us = ((uint64_t)max_value * 1000000u + BOARD_ONESHOT_FREQ - 1u)
					  / BOARD_ONESHOT_FREQ;
		PWMV2_Type *pwm_x = (PWMV2_Type *)io_timers[timer].base;
		TRGM_Type *trgm_x = (TRGM_Type *)io_timers[timer].trgm_base;

		/* set_ccr() staged the pulse widths into the shadow registers but left
		 * them unlocked for OneShot. A single lock event here commits the whole
		 * frame atomically. The TRGM pulse below is routed to TRIG_IN0, which
		 * reloads each active counter to 0 at the next reload point; CMP0(=0)
		 * then sets the pin high and CMP1(=ccr) clears it. The counter keeps
		 * running continuously afterwards, so no CNT_SW_START / reset / dynamic
		 * reload rewrite is needed — those belonged to the burst-start attempt
		 * that could leave the output stuck low. */
		pwmv2_issue_shadow_register_lock_event(pwm_x);
		fenceiorw();
#ifdef BOARD_ONESHOT_TRIGGER_GPTMR
		if (oneshot_gptmr_ready && io_timers[timer].base == BOARD_ONESHOT_TRIGGER_PWM_BASE) {
			gptmr_stop_counter(BOARD_ONESHOT_TRIGGER_GPTMR, BOARD_ONESHOT_TRIGGER_CHANNEL);
			gptmr_channel_reset_count(BOARD_ONESHOT_TRIGGER_GPTMR, BOARD_ONESHOT_TRIGGER_CHANNEL);
			gptmr_start_counter(BOARD_ONESHOT_TRIGGER_GPTMR, BOARD_ONESHOT_TRIGGER_CHANNEL);

		} else
#endif
		{
			trgm_output_update_source(trgm_x, io_timers[timer].trgm_output, HPM_TRGM0_INPUT_SRC_VDD);
			fenceiorw();
			up_udelay(1); /* Give the PWM clock domain time to sample TRIG_IN0. */
			trgm_output_update_source(trgm_x, io_timers[timer].trgm_output, HPM_TRGM0_INPUT_SRC_VSS);
		}
		fenceiorw();
		/* Leave a low interval before reloading, including HRT quantization. */
		oneshot_next_trigger[timer] = hrt_absolute_time() + pulse_us + 2u;
#else
		pwm_issue_shadow_register_lock_event((PWM_Type *)io_timers[timer].base);
		trgm_output_update_source((TRGM_Type *)io_timers[timer].trgm_base, TRGM_TRGOCFG_PWM_SYNCI, 1);
		trgm_output_update_source((TRGM_Type *)io_timers[timer].trgm_base, TRGM_TRGOCFG_PWM_SYNCI, 0);
#endif
	}
	px4_leave_critical_section(flags);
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

		/* PWM 模式走自然 reload；oneshot 模式所需的 trigger reload 由 io_timer_set_oneshot_mode 单独开启。
		 * 初始化时关闭该 timer 所有通道对应 counter 的 trigger reload。 */
		uint8_t counter_mask = io_timer_counter_mask(get_timer_channels(timer));

		for (pwm_counter_t counter = pwm_counter_0; counter <= pwm_counter_3; counter++) {
			if (counter_mask & (1u << counter)) {
				pwmv2_counter_disable_reload_by_trig(pwm_x, counter);
			}
		}

		/* use shadow registers so oneshot config can be issued by lock event */
		pwmv2_enable_shadow_lock_feature(pwm_x);

		trgm_output_t cfg = {0};
		cfg.invert = 0;
		/* Software-driven level: io_timer_trigger() toggles TRIGOSEL between
		 * VDD and VSS, so the output is a real high pulse that TRIG_IN0 can
		 * sample. pulse_at_input_rising_edge would try to detect an edge on
		 * the selected constant source instead, which is fragile for a
		 * back-to-back VDD/VSS write and can produce no reload pulse at all. */
		cfg.type   = trgm_output_same_as_input;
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
		if (mode == IOTimerChanMode_OneShot) {
			io_timer_set_oneshot_mode(timer, get_timer_channels(timer));
		}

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
	irqstate_t flags = px4_enter_critical_section();
	/* Keep the timer's original allocation while switching output protocols.
	 * up_pwm_servo_init() allocates PWMOut before setting OneShot rates, and
	 * uses PWMOut again on restart. The channel allocations below record the
	 * current protocol; changing timer ownership here would reject that init. */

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

	px4_leave_critical_section(flags);
	return OK;

}

int io_timer_channel_init(unsigned channel, io_timer_channel_mode_t mode,
			  channel_handler_t channel_handler, void *context)
{
	if (io_timer_validate_channel_index(channel) != 0) {
		return -EINVAL;
	}

#if HPM_PWM_USE_V2
	/* CMP[0..15] and PWM[0..7] are the fixed output-capable channels. */
	if (timer_io_channels[channel].timer_channel >= 8u) {
		return -EINVAL;
	}
#endif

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
		cmp_config[0].cmp_source_index = io_timer_cmp_index(channel) + 1u;

		cmp_config[1].mode = 0;
		cmp_config[1].cmp = 0xFFFFFF;
		cmp_config[1].cmp_source = cmp_value_from_shadow_val;
		cmp_config[1].cmp_source_index = io_timer_cmp_index(channel) + 2u;

		if (mode == IOTimerChanMode_PWMOut) {
			cmp_config[0].update_trigger = pwm_shadow_register_update_on_reload;
			cmp_config[1].update_trigger = pwm_shadow_register_update_on_reload;
		} else {
			cmp_config[0].update_trigger = pwm_shadow_register_update_on_shlk;
			cmp_config[1].update_trigger = pwm_shadow_register_update_on_shlk;
		}

		if (status_success != pwmv2_setup_waveform(pwm_x, timer_io_channels[channel].timer_channel, &pwm_config,
							   io_timer_cmp_index(channel), &cmp_config[0], 2)) {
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
		/* Outputs stay muted until io_timer_set_enable() explicitly arms them. */
		pwm_config.enable_output = false;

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

	irqstate_t flags = px4_enter_critical_section();

	io_timer_channel_allocation_t previous_enabled = enabled_channels;
	if (masks == IO_TIMER_ALL_MODES_CHANNELS) {
		masks = channel_allocations[mode];
	} else {
		masks &= channel_allocations[mode];
	}

	if (state) {
		enabled_channels |= masks;
	} else {
		enabled_channels &= ~masks;
	}

	for (unsigned timer = 0; timer < MAX_IO_TIMERS; timer++) {
		uint32_t group = get_timer_channels(timer);
		uint32_t selected = group & masks;
		if (selected == 0u) {
			continue;
		}

#if HPM_PWM_USE_V2
		PWMV2_Type *pwm_x = (PWMV2_Type *)io_timers[timer].base;
#else
		PWM_Type *pwm = (PWM_Type *)io_timers[timer].base;
		TRGM_Type *trgm = (TRGM_Type *)io_timers[timer].trgm_base;
#endif

		for (unsigned channel = 0; channel < MAX_TIMER_IO_CHANNELS; channel++) {
			if (!(selected & (1u << channel))) {
				continue;
			}

			if (state) {
				px4_arch_configgpio(timer_io_channels[channel].gpio_out);
			}
#if HPM_PWM_USE_V2
			pwm_channel_t output = (pwm_channel_t)timer_io_channels[channel].timer_channel;
			if (state) {
				pwmv2_channel_enable_output(pwm_x, output);
			} else {
				pwmv2_channel_disable_output(pwm_x, output);
			}
#else
			uint8_t output = timer_io_channels[channel].timer_channel;

			if (output < PWM_SOC_PWM_MAX_COUNT) {
				if (state) {
					pwm_enable_output(pwm, output);
				} else {
					pwm_disable_output(pwm, output);
				}
			} else if (timer_io_channels[channel].trgm_px != PWM_CH_TRGM_NOT_USED) {
				uint32_t pin_mask = 1u << timer_io_channels[channel].trgm_px;

				if (state) {
					trgm_enable_io_output(trgm, pin_mask);
				} else {
					trgm_disable_io_output(trgm, pin_mask);
				}
			}
#endif
		}

#if HPM_PWM_USE_V2
		uint8_t selected_counters = io_timer_counter_mask(selected);
		if (state) {
			uint8_t starting = selected_counters & ~io_timer_counter_mask(previous_enabled & group);
			pwm_x->CNT_GLBCFG |= PWMV2_CNT_GLBCFG_TIMER_ENABLE_SET(starting);
			/* Start the PWM output state machine for all modes including OneShot.
			 * The counter runs continuously; each pulse is produced by a TRIG_IN0
			 * reload in io_timer_trigger(). Deferring this to a CNT_SW_START in
			 * trigger() was fragile (start takes effect only at the next reload
			 * point) and could leave the output stuck low. */
			pwmv2_start_pwm_output_sync(pwm_x, starting);
		} else {
			uint8_t stopping = selected_counters & ~io_timer_counter_mask(enabled_channels & group);
			pwmv2_disable_multi_counter_sync(pwm_x, stopping);
		}
#else
		if (state && (previous_enabled & group) == 0u) {
			trgm_output_update_source(trgm, TRGM_TRGOCFG_PWM_SYNCI, 1);
			trgm_output_update_source(trgm, TRGM_TRGOCFG_PWM_SYNCI, 0);
			pwm_start_counter(pwm);
		} else if (!state && (enabled_channels & group) == 0u) {
			pwm_stop_counter(pwm);
		}
#endif
	}

	px4_leave_critical_section(flags);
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
			 * io_timer_set_oneshot_mode(); indices use the hardware output channel.
			 * Previously the rising-edge value (0) was
			 * being written into SHADOW_VAL[0] which doubles as CNT[0] reload value. */
			pwmv2_set_shadow_val(pwm_x, io_timer_cmp_index(channel) + 1u, 0,   0, false);
			pwmv2_set_shadow_val(pwm_x, io_timer_cmp_index(channel) + 2u, ccr, 0, false);
			if (mode == IOTimerChanMode_OneShot) {
				oneshot_staged_value[channel] = value;

			} else {
				pwmv2_shadow_register_lock(pwm_x);
			}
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
			value = pwmv2_get_cmp_working_status(pwm_x, io_timer_cmp_index(channel) + 1u) >> 8;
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
