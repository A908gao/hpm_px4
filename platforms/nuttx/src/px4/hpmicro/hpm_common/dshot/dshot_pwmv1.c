/****************************************************************************
 *
 * Copyright (C) 2024 PX4 Development Team. All rights reserved.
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

#include <px4_platform_common/px4_config.h>
#include <px4_platform_common/micro_hal.h>
#include <px4_platform_common/log.h>
#include <px4_platform_common/time.h>
#include <px4_arch/io_timer.h>
#include <drivers/drv_dshot.h>
#include <drivers/drv_hrt.h>
#include <string.h>
#include <nuttx/arch.h>
#include <nuttx/irq.h>
#include <nuttx/clock.h>
#include <nuttx/semaphore.h>

#include <arch/board/board.h>
#include "hpm_pwm_drv.h"
#include "hpm_trgm_drv.h"
#include "hpm_clock_drv.h"
#include "hpm_gptmr_drv.h"
#include "hpm_dma_drv.h"
#include "hpm_dmamux_drv.h"
#include "hpm_dma_mgr.h"
#include "hpm_soc.h"
#include "hpm_misc.h"
#include "hpm_gpiom_drv.h"

/*
 * PWMv1 DMA routing: the TRGM source base is CMP9 (CMP10–12 follow it),
 * and the DMAMUX source base is MOTx_0.
 * Boards can define DSHOT_PWM_DMA_OVERRIDE and provide their own map.
 */
struct dshot_pwm_dma_t {
	PWM_Type *pwm;
	uint8_t trgm_src_base;
	uint8_t mot_src_base;
};

#ifndef DSHOT_PWM_DMA_OVERRIDE
static const struct dshot_pwm_dma_t dshot_pwm_dma_map[] = {
#if defined(HPM_PWM0) && defined(HPM_TRGM0_DMA_SRC_PWM0_CMP9) && defined(HPM_DMA_SRC_MOT0_0)
	{HPM_PWM0, HPM_TRGM0_DMA_SRC_PWM0_CMP9, HPM_DMA_SRC_MOT0_0},
#endif
#if defined(HPM_PWM1) && defined(HPM_TRGM1_DMA_SRC_PWM1_CMP9) && defined(HPM_DMA_SRC_MOT1_0)
	{HPM_PWM1, HPM_TRGM1_DMA_SRC_PWM1_CMP9, HPM_DMA_SRC_MOT1_0},
#endif
#if defined(HPM_PWM2) && defined(HPM_TRGM2_DMA_SRC_PWM2_CMP9) && defined(HPM_DMA_SRC_MOT2_0)
	{HPM_PWM2, HPM_TRGM2_DMA_SRC_PWM2_CMP9, HPM_DMA_SRC_MOT2_0},
#endif
#if defined(HPM_PWM3) && defined(HPM_TRGM3_DMA_SRC_PWM3_CMP9) && defined(HPM_DMA_SRC_MOT3_0)
	{HPM_PWM3, HPM_TRGM3_DMA_SRC_PWM3_CMP9, HPM_DMA_SRC_MOT3_0},
#endif
};

static const unsigned dshot_pwm_dma_map_count =
	sizeof(dshot_pwm_dma_map) / sizeof(dshot_pwm_dma_map[0]);
#endif /* DSHOT_PWM_DMA_OVERRIDE */

static const struct dshot_pwm_dma_t *dshot_find_pwm(PWM_Type *pwm)
{
	for (unsigned i = 0; i < dshot_pwm_dma_map_count; i++) {
		if (dshot_pwm_dma_map[i].pwm == pwm) {
			return &dshot_pwm_dma_map[i];
		}
	}
	return NULL;
}

uint8_t dshot_get_trgm_dma_src(PWM_Type *pwm, uint8_t sub_ch)
{
	if (sub_ch >= 4u) {
		return 0xFF;
	}

	const struct dshot_pwm_dma_t *cfg = dshot_find_pwm(pwm);
	if (cfg == NULL) {
		return 0xFF;
	}

	return (uint8_t)(cfg->trgm_src_base + sub_ch);
}

uint8_t dshot_get_mot_dma_src_base(PWM_Type *pwm)
{
	const struct dshot_pwm_dma_t *cfg = dshot_find_pwm(pwm);
	if (cfg == NULL) {
		return 0xFF;
	}

	return cfg->mot_src_base;
}

#define DSHOT_FRAME_BITS            16u
#define DSHOT_THROTTLE_POSITION     5u
#define DSHOT_TELEMETRY_POSITION    4u
#define NIBBLES_SIZE                4u
#define DSHOT_NUMBER_OF_NIBBLES     3u
/* One leading guard and two trailing guards. DMA writes CMP shadow registers:
 * at the final transfer, the first trailing guard must already be active. */
#define DSHOT_BUFFER_SIZE           (DSHOT_FRAME_BITS + 3u)

#define DSHOT_MAX_CHANNELS          MAX_TIMER_IO_CHANNELS
#define DSHOT_MAX_CH_PER_TIMER      4u

/* bidirectional DShot telemetry capture (oversampling, PWMV1 + DMAV1) */
#define DSHOT_TELEMETRY_BITS        21u  /* eRPM frame: 1 start bit + 20 GCR bits */
#define DSHOT_TELEMETRY_GCR_NIBBLES 4u
#define DSHOT_BD_OVERSAMPLE_RATIO   6u   /* 6 samples per reply bit */
#define DSHOT_MAX_START_CANDIDATES  1u   /* single frame start: no multi-start search */
#define DSHOT_BD_SAMPLE_WINDOW_US   80u  /* deadtime + reply + margin (default only; dshot_freq_duty_ctx overrides per speed) */
#define DSHOT_BD_RX_BUF_SIZE        1024u /* one 32-bit GPIO read per sample, max for DShot150 window */
#define DSHOT_BD_DEADTIME_US        35u  /* 30us direction switch + 5us margin */
#define DSHOT_BD_TX_TIMEOUT_US      15u
#define DSHOT_DMA_ABORT_POLL_LIMIT  1000u
#define DSHOT_RX_STOP_POLL_LIMIT    32u
#define DSHOT_BD_ONLINE_TIMEOUT_US  100000u

/* Optional RX frame/error counters and error-rate reporting. */
#ifndef DSHOT_BD_RX_ERROR_STATS
#define DSHOT_BD_RX_ERROR_STATS     1
#endif

/* Store runtime state, DMA buffers and lookup data in DLM. The board linker
 * layout reserves space; startup clears fast_ram.bss and copies fast_ram.init. */
#define DSHOT_STATE_STORAGE __attribute__((section(".fast_ram.bss.dshot_state"), aligned(8)))
#define DSHOT_DMA_STORAGE   __attribute__((section(".fast_ram.bss.dshot_dma"), aligned(8)))
#define DSHOT_CONST_STORAGE __attribute__((section(".fast_ram.init.dshot"), aligned(8)))

typedef enum {
	DSHOT_DECODE_OK = 0,
	DSHOT_DECODE_GCR,
	DSHOT_DECODE_CRC,
	DSHOT_DECODE_SHORT,
	DSHOT_DECODE_GAP,
} dshot_decode_result_t;

static const uint8_t s_sub_ch_cmp_start[DSHOT_MAX_CH_PER_TIMER] DSHOT_CONST_STORAGE = {0, 2, 4, 6};
static const uint8_t s_sub_ch_cmp_trig[DSHOT_MAX_CH_PER_TIMER] DSHOT_CONST_STORAGE = {9, 10, 11, 12};
#define DSHOT_CMP_SHADOW_MATCH  8u

typedef struct {
    uint32_t pwm_freq_KHz;
    uint32_t t0h_ns;
    uint32_t t1h_ns;
    /* Capture starts in the final TX DMA callback after releasing the pins.
     * Keep the same conservative dead-zone/reply windows as PWMv2; outgoing
     * TX pulses must never enter the single-start telemetry decoder. */
    uint32_t sample_window_us;
} dshot_freq_duty_list;

static dshot_freq_duty_list dshot_freq_duty_ctx[4] = {
    {150,  2500, 5000,  330u},   /* DShot150  */
    {300,  1250, 2500,  220u},   /* DShot300  */
    {600,   625, 1250,  170u},   /* DShot600  */
    {1200,  313,  625,   110u},  /* DShot1200 */
};

typedef struct {
	volatile uint32_t *oe_clear;
	uint32_t           oe_mask;
	volatile uint32_t *func_ctl;
	volatile uint32_t *gpiom_assign;
	uint32_t output_func_ctl;
	uint32_t output_pin_select;
} bdshot_pin_release_t;

static inline void dshot_gpio_split(uint32_t pinset, GPIO_Type **out_gpio, uint8_t *out_port)
{
	GPIO_Type *gpio_ptr = HPM_GPIO0;
	*out_port = (uint8_t)((pinset & GPIO_PORT_MASK) >> GPIO_PORT_SHIFT);

	switch (pinset & GPIO_CONTROLLER_MASK) {
#ifdef HPM_GPIO1
	case GPIO1:
		gpio_ptr = HPM_GPIO1;
		break;
#endif
#ifdef HPM_FGPIO
	case FGPIO:
		gpio_ptr = HPM_FGPIO;
		break;
#endif
	default:
		break;
	}

	*out_gpio = gpio_ptr;
}

#if DSHOT_BD_RX_ERROR_STATS
typedef struct {
	uint32_t frames;
	uint32_t errors;
} bdshot_rx_stats_t;
#endif

typedef struct {
	bool     initialized;
	uint16_t frame_data;
	bool     tx_pending;

	int32_t  erpm;
	bool     erpm_ready;      /* a decode attempt completed this cycle */
	bool     erpm_valid;      /* the attempt produced a valid eRPM reply */
	hrt_abstime last_ok_us;   /* last successful reply decode (0 = never), for online detection */
#if DSHOT_BD_RX_ERROR_STATS
	bdshot_rx_stats_t rx_stats; /* final decode results since the last status read */
#endif
} dshot_channel_t;

/* DMAv1 keeps request selection in CTRL, unlike DMAv2's CHANREQCTRL.
 * Each motor has its own DMA channel and validated register image. */
typedef struct {
	uint32_t src_addr;
	uint32_t dst_addr;
	uint32_t transize;
	uint32_t ctrl;
	uint32_t intstatus_clr;
} dshot_tx_dma_t;

typedef struct {
	PWM_Type       *pwm;
	TRGM_Type      *trgm;
	uint32_t        trgm_synci_out;
	uint32_t        clk_freq;
	uint32_t        reload;
	uint32_t        t0h;
	uint32_t        t1h;
	bool            configured;

	uint8_t         num_sub_ch;
	uint32_t        px4_ch_mask;
	uint8_t         px4_ch_ofs[DSHOT_MAX_CH_PER_TIMER];

	dma_resource_t       dma_res[DSHOT_MAX_CH_PER_TIMER];
	dshot_tx_dma_t       tx_dma[DSHOT_MAX_CH_PER_TIMER];
	uint16_t             tx_frame_data[DSHOT_MAX_CH_PER_TIMER];
	uint8_t              tx_buf_valid_mask;
	uint8_t              dma_alloc_mask;
	uint32_t             dma_req_mask;
	bool                 sem_initialized;

	sem_t            dma_sem;
	volatile uint8_t active_sub_mask;
	volatile uint8_t dma_done_mask;

	bool            timer_claimed;

	/* bidirectional DShot telemetry capture (oversampling, PWMV1 + DMAV1) */
	bool            bdshot_enabled;
	volatile bool   rx_active;
	uint32_t        dshot_freq;
	volatile hrt_abstime dir_switch_time;
	volatile hrt_abstime tx_start_time;      /* set at PWM counter start (Phase 2 crit section) */

	/* Finish the preceding capture before rearming. Decode its buffer after
	 * starting the next TX/capture pair in the other buffer. */
	volatile uint8_t  rx_buf_idx;        /* buffer the in-flight frame captures into */
	uint8_t         rx_decode_buf;       /* buffer holding the capture awaiting decode */
	uint32_t        rx_decode_count;     /* valid samples in rx_decode_buf */
	bool            rx_decode_pending;

	/* sample clock + sample DMA + sample buffer geometry */
	GPTMR_Type     *sample_gptmr;
	uint8_t         sample_gptmr_ch;
	uint8_t         sample_dmamux_src;
	uint32_t        bd_sample_ticks;         /* sample period in GPTMR ticks (SDK writes reload-1) */
	uint32_t        bd_samples_per_bit;      /* integer sppb */
	uint32_t        bd_samples_per_bit_q8;   /* real sppb x256 (e.g. 6.06 -> 1551) */
	uint32_t        bd_rx_count;             /* samples per frame */

	dma_resource_t       sample_dma;          /* ONE sample DMA shared by all motors on this timer */
	bool                 sample_abort_pending;
	volatile bool        sample_dma_terminated;

	/* which GPIO controller + port the timer module's motors live on */
	GPIO_Type      *rx_gpio;
	uint8_t         rx_port;
	uint8_t         rx_pin_bit[DSHOT_MAX_CH_PER_TIMER];

	/* precomputed direction-switch register images (ISR timing path) */
	bdshot_pin_release_t release[DSHOT_MAX_CH_PER_TIMER];

	/* pre-computed DMA register images (one per sample arm) */
	uint32_t sample_src_addr;
	uint32_t sample_dst_addr;
	uint32_t sample_transize;
	uint32_t sample_ctrl;
	uint32_t sample_intstatus_clr;
} dshot_timer_t;

static dshot_channel_t dshot_channels[DSHOT_MAX_CHANNELS] DSHOT_STATE_STORAGE;

/* CPU/ISR state only: DMA never reads or writes this structure. DLM BSS is
 * cleared by startup before up_dshot_init() calls dshot_timer_deinit(), so
 * semaphore state cannot retain stale pointers across a warm reset. */
static dshot_timer_t dshot_timers[MAX_IO_TIMERS] DSHOT_STATE_STORAGE;

static uint32_t s_dma_buf[MAX_IO_TIMERS][DSHOT_MAX_CH_PER_TIMER][DSHOT_BUFFER_SIZE]
	DSHOT_DMA_STORAGE;

/* CPU accesses DLM directly, without data-cache maintenance. DMA addresses
 * still go through core_local_mem_to_sys_address(): HPM6300's SDK deliberately
 * uses identity mapping, while other SoCs may require a system-bus alias. */
static uint32_t s_rx_sample_buf[MAX_IO_TIMERS][2][DSHOT_BD_RX_BUF_SIZE]
	DSHOT_DMA_STORAGE;

/* Explicit table placement avoids a compiler-generated switch lookup table
 * in XIP Flash on the per-nibble decode path. 0xff marks invalid GCR codes. */
static const uint8_t s_bdshot_gcr_nibbles[32] DSHOT_CONST_STORAGE = {
	0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff,
	0xff, 0x09, 0x0a, 0x0b, 0xff, 0x0d, 0x0e, 0x0f,
	0xff, 0xff, 0x02, 0x03, 0xff, 0x05, 0x06, 0x07,
	0xff, 0x00, 0x08, 0x01, 0xff, 0x04, 0x0c, 0xff,
};


static bool s_bdshot_enabled;

static void dshot_timer_deinit(uint8_t timer_index);
static int  dshot_timer_init(uint8_t timer_index, unsigned dshot_freq);
static uint8_t dshot_cancel_transfers(dshot_timer_t *t);
static void bdshot_sample_dma_terminal(DMA_Type *base, uint32_t channel, void *arg);

/* Channels 8 and above are reference outputs routed through TRGM, not
 * entries in the eight-element PWMCFG array. */
static void dshot_set_output(dshot_timer_t *t, uint8_t sub_ch, bool enable)
{
	uint8_t px4_ch = t->px4_ch_ofs[sub_ch];
	uint8_t output = timer_io_channels[px4_ch].timer_channel;

	if (output < PWM_SOC_PWM_MAX_COUNT) {
		if (enable) {
			pwm_enable_output(t->pwm, output);
		} else {
			pwm_disable_output(t->pwm, output);
		}

	} else if (t->trgm != NULL && timer_io_channels[px4_ch].trgm_px != 0xFFu) {
		uint32_t mask = 1u << timer_io_channels[px4_ch].trgm_px;

		if (enable) {
			trgm_enable_io_output(t->trgm, mask);
		} else {
			trgm_disable_io_output(t->trgm, mask);
		}
	}
}

static uint8_t nibbles_from_mapped(uint8_t mapped)
{
	return mapped < sizeof(s_bdshot_gcr_nibbles) ? s_bdshot_gcr_nibbles[mapped] : 0xffu;
}

static uint32_t bdshot_gcr_to_period(uint32_t v, bool *gcr_valid)
{
	if (gcr_valid) {
		*gcr_valid = false;
	}

	uint32_t gcr = v ^ (v >> 1);
	uint32_t data = 0;

	for (uint8_t i = 0; i < DSHOT_TELEMETRY_GCR_NIBBLES; i++) {
		uint8_t nibble = nibbles_from_mapped((uint8_t)(gcr & 0x1Fu));

		if (nibble == 0xFFu) {
			return 0;
		}

		data |= (uint32_t)nibble << (4 * i);
		gcr >>= 5;
	}

	/* all GCR nibbles decoded cleanly: failure from here on is value-level */
	if (gcr_valid) {
		*gcr_valid = true;
	}

	uint32_t crc      = data & 0xFu;
	uint32_t payload  = (data & 0xFFF0u) >> 4;
	uint32_t calc_crc = (~(payload ^ (payload >> 4) ^ (payload >> 8))) & 0x0Fu;

	if (crc != calc_crc) {
		return 0;
	}

	uint32_t shift = (data & 0xE000u) >> 13;
	return ((data & 0x1FF0u) >> 4) << shift;
}

static void compute_bd_rx_params(uint32_t clk_freq, unsigned dshot_freq,
				 uint32_t sample_window_us,
				 uint32_t *out_sample_ticks,
				 uint32_t *out_sample_count)
{
	uint32_t reply_freq  = ((uint32_t)dshot_freq * 5u) / 4u;
	uint32_t sample_freq = (uint32_t)DSHOT_BD_OVERSAMPLE_RATIO * reply_freq;
	uint32_t ticks = clk_freq / sample_freq;

	if (ticks < 4u) {
		ticks = 4u;
	}

	uint32_t sample_period_ns = (uint64_t)(ticks) * 1000000000ULL / clk_freq;
	uint64_t count_64 = (uint64_t)sample_window_us * 1000ULL / sample_period_ns;

	if (count_64 < 32u) {
		count_64 = 32u;
	}

	if (count_64 > DSHOT_BD_RX_BUF_SIZE) {
		count_64 = DSHOT_BD_RX_BUF_SIZE;
	}

	/* gptmr_channel_config() writes reload - 1 to the RLD register, so pass
	 * the full period here to get exactly `ticks` clocks per sample. */
	*out_sample_ticks = ticks;
	*out_sample_count = (uint32_t)count_64;
}

static uint32_t decode_telemetry_packet(const uint32_t *edge_time,
					uint16_t edge_count, uint32_t samples_per_bit_q8,
					uint32_t sample_count, uint8_t *fail_reason)
{
	if (fail_reason) {
		*fail_reason = DSHOT_DECODE_OK;
	}

	if (edge_count < 3 || samples_per_bit_q8 == 0) {
		if (fail_reason) {
			*fail_reason = DSHOT_DECODE_SHORT;
		}

		return 0;
	}

	/* A complete frame occupies 21 bit periods. If the capture ends before
	 * that, padding the missing bits would fabricate data: reject it. */
	uint32_t frame_samples = (uint32_t)(((uint64_t)DSHOT_TELEMETRY_BITS * samples_per_bit_q8) >> 8);

	/* Allow one sample of rounding slack at the end of the capture. */
	if (frame_samples == 0u || (uint64_t)sample_count + 1u < (uint64_t)edge_time[0] + frame_samples) {
		if (fail_reason) {
			*fail_reason = DSHOT_DECODE_SHORT;
		}

		return 0;
	}

	/* Every append below is capped at 21 bits, so a 32-bit accumulator is
	 * sufficient even when the final GPIO run extends into trailing idle. */
	uint32_t value = 0;
	uint32_t shifted = 0;
	uint32_t prev = edge_time[0];
	uint8_t  cur = 1;

	/* Decode exactly one frame starting at edge_time[0] (the frame start
	 * located by bdshot_extract_all()). Do not scan shifted windows: a 4-bit
	 * CRC is far too weak to select a frame start, and a shifted window can
	 * decode garbage (e.g. 64128us) from a frame whose real CRC failed. */
	for (uint16_t i = 1; i < edge_count; i++) {
		if (shifted >= DSHOT_TELEMETRY_BITS) {
			break;
		}

		uint32_t delta = edge_time[i] - prev;
		/* delta samples / sppb in Q8: bits = (delta<<8) / sppb_q8 */
		uint32_t bits = ((delta << 8) + samples_per_bit_q8 / 2u) / samples_per_bit_q8;

		/* The reply is followed by idle. If a run crosses the 21-bit frame
		 * end, it is the trailing idle (possibly ended by a post-frame
		 * edge). Keep only the bits up to the frame end and stop; do not
		 * reject it as a GAP. */
		if (shifted + bits > DSHOT_TELEMETRY_BITS) {
			uint32_t need = DSHOT_TELEMETRY_BITS - shifted;

			value = (value << need) | (cur ? ((1u << need) - 1u) : 0u);

			shifted = DSHOT_TELEMETRY_BITS;
			break;
		}

		if (bits > 8) {
			/* GCR data runs are at most 8 bit periods. A longer run cannot
			 * be part of the 21-bit frame. The start has already been
			 * validated, so do not re-anchor inside the capture: reject. */
			if (fail_reason) {
				*fail_reason = DSHOT_DECODE_GAP;
			}

			return 0;
		}

		/* sub-0.5-bit interval: sampling jitter/glitches are 1-2 samples
		 * (<0.35 bit at 6x oversampling), while a genuine 1-bit run can
		 * jitter down to ~4 samples (~0.66 bit). The old 0.8-bit threshold
		 * dropped legitimate jittered 1-bit runs and corrupted the frame. */
		if (((uint64_t)(delta << 8)) * 2u < (uint64_t)samples_per_bit_q8) {
			/* sampling jitter near an edge or direction-switch bounce.
				* Ignore (keep prev). */
			continue;
		}

		value = (value << bits) | (cur ? ((1u << bits) - 1u) : 0u);

		shifted += bits;
		cur ^= 1;
		prev = edge_time[i];
	}

	/* ArduPilot parity: at most two trailing bits may have no closing edge.
	 * A longer missing tail means the frame is incomplete; padding it would
	 * fabricate GCR data and only invite a 4-bit CRC collision. */
	if (shifted < DSHOT_TELEMETRY_BITS) {
		uint32_t tail = DSHOT_TELEMETRY_BITS - shifted;

		if (tail > 2u) {
			if (fail_reason) {
				*fail_reason = DSHOT_DECODE_SHORT;
			}

			return 0;
		}

		/* Extend the final run with its own level: no new edge, which is
		 * the electrical equivalent of ArduPilot shifting zeros into its
		 * edge-coded GCR word. */
		value = (value << tail) | (cur ? ((1u << tail) - 1u) : 0u);
	}

	/* Only the window aligned with the frame start is valid. If a run crossed
	 * the frame boundary, keep its first 21 bits and ignore the idle tail. */
	uint32_t v = value & 0x1FFFFFu;
	bool gcr_ok = false;
	uint32_t period = bdshot_gcr_to_period(v, &gcr_ok);

	if (!gcr_ok) {
		if (fail_reason) {
			*fail_reason = DSHOT_DECODE_GCR;
		}

	} else if (period == 0u) {
		if (fail_reason) {
			*fail_reason = DSHOT_DECODE_CRC;
		}
	}

	return period;
}


typedef struct {
	uint8_t  start_count;
	uint16_t edge_cnt;
	uint32_t starts[DSHOT_MAX_START_CANDIDATES];
	uint32_t edges[64];
} bdshot_extracted_t;

static bool bdshot_extract_all(dshot_timer_t *t, const uint32_t *samples, uint32_t count,
			       bool limit_scan, bdshot_extracted_t out[])
{
	typedef struct {
		uint32_t mask;
		uint32_t cand_idx;
		uint32_t run;
		bool     record_edges;
		uint8_t  lvl;
		bool     pending_edge;
		uint32_t raw_start;
		uint8_t raw_lvl;
	} ch_state_t;

	ch_state_t ch[DSHOT_MAX_CH_PER_TIMER];
	const uint8_t num_sub_ch = t->num_sub_ch;
	const uint32_t initial_sample = samples[0];
	const uint32_t first_sample = count > 1u ? samples[1] : 0u;
	/* ArduPilot-style start qualification: one high sample before the falling
	 * edge is enough to mark idle. The old 9-bit idle requirement (~54 samples
	 * at DShot600) dropped frames whenever idle jitter broke the run. The
	 * 4-sample low-run filter below still rejects single-sample glitches. */
	const uint32_t min_high = 1u;
	const uint32_t window = ((DSHOT_TELEMETRY_BITS + 2u) * t->bd_samples_per_bit_q8 + 255u) >> 8;
	uint32_t pin_mask = 0;
	uint32_t missing_starts = (1u << num_sub_ch) - 1u;
	uint32_t latest_start = 0;
	bool truncated = false;

	for (uint8_t sc = 0; sc < num_sub_ch; sc++) {
		ch[sc].mask         = (uint32_t)1u << t->rx_pin_bit[sc];
		pin_mask          |= ch[sc].mask;
		ch[sc].lvl          = (initial_sample & ch[sc].mask) ? 1u : 0u;
		ch[sc].cand_idx     = 0;
		ch[sc].pending_edge = false;
		ch[sc].run          = 0;
		ch[sc].record_edges = false;
		/* Sample 0 initializes only the level, not idle qualification. */
		ch[sc].raw_start    = 1u;
		ch[sc].raw_lvl      = (first_sample & ch[sc].mask) ? 1u : 0u;
		out[sc].start_count = 0;
		out[sc].edge_cnt    = 0;
	}

	/* Read the GPIO port once per sample, carrying the first changed word
	 * into the next span. Unrelated GPIO bits do not split a span. Each
	 * filter runs only when its own lane changes, or at the final flush. */
	uint32_t next_sample = first_sample & pin_mask;

	for (uint32_t i = 1; i <= count;) {
		const bool flush = i == count;
		uint32_t w = next_sample;
		uint32_t end = i;

		if (!flush) {
			end = i + 1u;

			while (end < count) {
				next_sample = samples[end] & pin_mask;

				if (next_sample != w) {
					break;
				}

				end++;
			}
		}

		for (uint8_t sc = 0; sc < num_sub_ch; sc++) {
			ch_state_t *c = &ch[sc];
			uint8_t b = (w & c->mask) ? 1u : 0u;

			if (!flush && b == c->raw_lvl) {
				continue;
			}

			const uint32_t start = c->raw_start;
			const uint32_t span = i - start;
			uint8_t next_lvl = b;
			b = c->raw_lvl;
			c->raw_start = i;
			c->raw_lvl = next_lvl;

			if (span == 0u) {
				continue;
			}

			const uint32_t high_before = c->run;
			const bool record_before = c->record_edges;

			if (b) {
				c->run += span;

				if (c->run >= min_high) {
					c->record_edges = true;
				}

			} else if (span >= 4u) {
				/* Complete raw runs alternate levels. A short low glitch
				 * leaves the accumulated high run intact. */
				if (c->run >= min_high && out[sc].start_count < DSHOT_MAX_START_CANDIDATES) {
					out[sc].starts[out[sc].start_count++] = start;

					if (limit_scan && out[sc].start_count == 1u) {
						missing_starts &= ~(1u << sc);

						if (start > latest_start) {
							latest_start = start;
						}

						if (missing_starts == 0u) {
							uint32_t scan_end = latest_start + window;

							/* All raw_start values are <= i. Keep the
							 * final boundary ahead of them for a safe flush. */
							if (scan_end > i && scan_end < count) {
								count = scan_end;
								truncated = true;

								if (end > count) {
									end = count;
								}
							}

							limit_scan = false;
						}
					}
				}

				c->run = 0;
			}

			/* The previous raw run has the opposite level, so any unconfirmed
			 * edge from it is cancelled. Each complete run needs just one
			 * four-sample test, with no per-sample candidate age/state. */
			c->pending_edge = false;

			if (b != c->lvl) {
				if (span >= 4u) {
					/* Qualify at sample four, not at the end of a long run. */
					bool record_at_confirm = record_before || (b && high_before + 4u >= min_high);

					if (record_at_confirm
					    && out[sc].edge_cnt < (uint16_t)(sizeof(out[sc].edges) / sizeof(out[sc].edges[0]))) {
						out[sc].edges[out[sc].edge_cnt++] = start;
					}

					c->lvl = b;

				} else {
					c->cand_idx = start;
					c->pending_edge = true;
				}
			}
		}

		if (flush) {
			break;
		}

		i = end;
	}

	for (uint8_t sc = 0; sc < num_sub_ch; sc++) {
		ch_state_t *c = &ch[sc];

		/* A run that reaches the end of the capture was never terminated and
		 * is not a frame-start candidate (it is the trailing idle). */
		if (c->record_edges && c->pending_edge
		    && out[sc].edge_cnt < (uint16_t)(sizeof(out[sc].edges) / sizeof(out[sc].edges[0]))) {
			out[sc].edges[out[sc].edge_cnt++] = c->cand_idx;
		}
	}

	return truncated;
}


static uint32_t decode_candidate_start(dshot_timer_t *t,
				       const uint32_t *edges, uint16_t edge_cnt,
				       uint32_t start, uint32_t sample_count,
				       uint8_t *fail_reason)
{
	uint16_t kept = 0;

	while (kept < edge_cnt && edges[kept] < start) {
		kept++;
	}

	if (kept >= edge_cnt || edges[kept] != start) {
		return 0;
	}

	if (edge_cnt - kept < 3 || sample_count - (start - 1u) < 4u) {
		return 0;
	}

	/* The start bit is a full reply bit. In the 500 MS/s LA capture, valid
	 * start low runs are >=1.35us, while real pre-frame glitches are
	 * <0.5us. Reject a first low run shorter than 0.75 bit; this can only
	 * drop a candidate, it cannot fabricate an eRPM. */
	uint32_t start_low = edges[kept + 1] - edges[kept];

	if ((uint64_t)start_low * 12u * 256u
	    < (uint64_t)t->bd_samples_per_bit_q8 * 9u) {
		return 0;
	}

	const uint32_t *e = edges + kept;
	uint16_t ec = (uint16_t)(edge_cnt - kept);

	/* One start, one timebase, one decode. No ±1/256 retry: a 4-bit CRC is
	 * too weak to select among timebase-shifted windows, so re-decoding a
	 * failed frame could only fabricate a false eRPM. */
	return decode_telemetry_packet(e, ec, t->bd_samples_per_bit_q8,
				       sample_count, fail_reason);
}

static void bdshot_decode_oversample(dshot_timer_t *t, const uint32_t *samples,
				     uint32_t sample_count)
{
	bdshot_extracted_t ext[DSHOT_MAX_CH_PER_TIMER];
	const uint8_t num_sub_ch = t->num_sub_ch;
	hrt_abstime valid_frame_time = 0;

	if (sample_count >= 4) {
		bdshot_extract_all(t, samples, sample_count, true, ext);
	}

	for (uint8_t sc = 0; sc < num_sub_ch; sc++) {
		uint8_t px4_ch = t->px4_ch_ofs[sc];
		dshot_channels[px4_ch].erpm_valid = false;

		if (sample_count < 4) {
			dshot_channels[px4_ch].erpm = 0;
			dshot_channels[px4_ch].erpm_ready = true;
			continue;
		}

		uint32_t period = 0;

		/* One frame start, one decode, no rescan. Scanning later start
		 * candidates or retrying a shifted timebase lets a 4-bit CRC
		 * collision fabricate a false eRPM; a failed frame is dropped. */
		if (ext[sc].start_count > 0u) {
			period = decode_candidate_start(t, ext[sc].edges, ext[sc].edge_cnt,
							ext[sc].starts[0], sample_count, NULL);
		}

		if (period == 0) {
			dshot_channels[px4_ch].erpm = 0;

		} else {
			dshot_channels[px4_ch].erpm_valid = true;

			if (period == 65408u) {
				dshot_channels[px4_ch].erpm = 0;

			} else {
				dshot_channels[px4_ch].erpm = (int32_t)((1000000 * 60 / 100 + period / 2) / period);
			}

			if (valid_frame_time == 0u) {
				valid_frame_time = hrt_absolute_time();
			}

			dshot_channels[px4_ch].last_ok_us = valid_frame_time;
		}

		dshot_channels[px4_ch].erpm_ready = true;
	}

#if DSHOT_BD_RX_ERROR_STATS
	/* Count each lane's final result once per capture. One critical section
	 * per capture keeps status snapshot/reset atomic for all lanes without
	 * entering/leaving a critical section for every motor. */
	irqstate_t flags = px4_enter_critical_section();

	for (uint8_t sc = 0; sc < num_sub_ch; sc++) {
		dshot_channel_t *channel = &dshot_channels[t->px4_ch_ofs[sc]];
		channel->rx_stats.frames++;
		channel->rx_stats.errors += !channel->erpm_valid;
	}

	px4_leave_critical_section(flags);
#endif
}

static int setup_dshot_oversample_rx(uint8_t timer_index, unsigned dshot_freq, uint32_t sample_window_us)
{
	dshot_timer_t *t = &dshot_timers[timer_index];

	if (bdshot_sample_timers[timer_index].sample_gptmr_base == 0) {
		PX4_ERR("DShot: timer %u has no sample timer in bdshot_sample_timers[]", timer_index);
		return -1;
	}

	t->sample_gptmr     = (GPTMR_Type *)bdshot_sample_timers[timer_index].sample_gptmr_base;
	t->sample_gptmr_ch  = bdshot_sample_timers[timer_index].sample_gptmr_ch;
	t->sample_dmamux_src = bdshot_sample_timers[timer_index].dmamux_src;

	GPIO_Type *ref_gpio = NULL;
	uint8_t    ref_port = 0xFFu;
	bool       ref_set  = false;

	for (uint8_t sc = 0; sc < t->num_sub_ch; sc++) {
		uint8_t px4_ch = t->px4_ch_ofs[sc];
		GPIO_Type *gpio_ptr;
		uint8_t port;

		dshot_gpio_split(timer_io_channels[px4_ch].gpio_out, &gpio_ptr, &port);

		if (!ref_set) {
			ref_gpio = gpio_ptr;
			ref_port = port;
			ref_set  = true;

		} else if (gpio_ptr != ref_gpio || port != ref_port) {
			PX4_ERR("DShot BD: timer %u motor %u on different GPIO port, oversampling needs a single port",
				timer_index, px4_ch);
			return -1;
		}

		t->rx_pin_bit[sc] = (uint8_t)((timer_io_channels[px4_ch].gpio_out & GPIO_PIN_MASK) >> GPIO_PIN_SHIFT);

		bdshot_pin_release_t *r = &t->release[sc];
		uint8_t pin = t->rx_pin_bit[sc];

		r->oe_clear     = &gpio_ptr->OE[port].CLEAR;
		r->oe_mask      = 1u << pin;
		r->func_ctl     = &HPM_IOC->PAD[port * 32u + pin].FUNC_CTL;
		r->gpiom_assign = &HPM_GPIOM->ASSIGN[port].PIN[pin];

		/* Establish the output/pad state once, including RX hysteresis on
		 * supported IOC versions. Only mux fields change on each frame. */
		uint32_t gpio_out = timer_io_channels[px4_ch].gpio_out;
#ifdef IOC_PAD_PAD_CTL_HYS_SET
		gpio_out |= GPIO_SMT;
#endif

		if (px4_arch_configgpio(gpio_out) < 0) {
			PX4_ERR("DShot: timer %u motor %u: output GPIO setup failed", timer_index, px4_ch);
			return -1;
		}

		r->output_func_ctl = *r->func_ctl;
		r->output_pin_select = *r->gpiom_assign & GPIOM_ASSIGN_PIN_SELECT_MASK;
	}

	t->rx_gpio = ref_gpio;
	t->rx_port = ref_port;

	clock_name_t sample_clock = (clock_name_t)bdshot_sample_timers[timer_index].sample_clock;
	clock_add_to_group(sample_clock, 0);
	uint32_t gptmr_clk = clock_get_frequency(sample_clock);

	if (gptmr_clk == 0u) {
		PX4_ERR("DShot: timer %u: sample clock has zero frequency", timer_index);
		return -1;
	}

	compute_bd_rx_params(gptmr_clk, dshot_freq, sample_window_us,
			     &t->bd_sample_ticks, &t->bd_rx_count);

	uint32_t reply_freq = ((uint32_t)dshot_freq * 5u) / 4u;

	/* use the actual (integer-divided) sample rate, not the nominal 6x rate */
	uint32_t actual_sample_freq = gptmr_clk / t->bd_sample_ticks;
	t->bd_samples_per_bit = (actual_sample_freq + reply_freq / 2u) / reply_freq;

	if (t->bd_samples_per_bit == 0u) {
		t->bd_samples_per_bit = 1u;
	}

	/* actual sample period is bd_sample_ticks clocks (SDK stores period - 1) */
	uint64_t sppb_q8_64 = ((uint64_t)gptmr_clk << 8)
			      / ((uint64_t)t->bd_sample_ticks * reply_freq);
	t->bd_samples_per_bit_q8 = (uint32_t)sppb_q8_64;

	if (t->bd_samples_per_bit_q8 == 0u) {
		t->bd_samples_per_bit_q8 = t->bd_samples_per_bit << 8;
	}

	/* sample clock GPTMR: free-running, reload = sample period, DMA on reload.
	 * bd_sample_ticks is the full period; the SDK applies the -1 for RLD. */
	gptmr_channel_config_t gptmr_cfg;
	gptmr_channel_get_default_config(t->sample_gptmr, &gptmr_cfg);
	gptmr_cfg.mode              = gptmr_work_mode_no_capture;
	gptmr_cfg.dma_request_event = gptmr_dma_request_on_reload;
	gptmr_cfg.reload            = t->bd_sample_ticks;
	gptmr_channel_config(t->sample_gptmr, t->sample_gptmr_ch, &gptmr_cfg, false);

	if (status_success != dma_mgr_request_specified_resource(&t->sample_dma, HPM_HDMA)) {
		PX4_ERR("DShot: timer %u: sample dma request failed", timer_index);
		return -1;
	}

	dmamux_config(HPM_DMAMUX, t->sample_dma.channel,
		      (uint8_t)t->sample_dmamux_src, true);

	DMA_Type *base = t->sample_dma.base;
	uint8_t   ch   = t->sample_dma.channel;

	dma_channel_config_t sample_cfg = {0};
	dma_channel_config_t *cfg = &sample_cfg;
	dma_default_channel_config(base, cfg);
	cfg->priority       = DMA_CHANNEL_PRIORITY_HIGH;
	cfg->src_addr       = core_local_mem_to_sys_address(
					      0, (uint32_t)&t->rx_gpio->DI[t->rx_port].VALUE);
	cfg->src_width      = DMA_TRANSFER_WIDTH_WORD;
	cfg->src_mode       = DMA_HANDSHAKE_MODE_HANDSHAKE;
	cfg->src_addr_ctrl  = DMA_ADDRESS_CONTROL_FIXED;
	cfg->src_burst_size = DMA_NUM_TRANSFER_PER_BURST_1T;
	cfg->dst_addr       = core_local_mem_to_sys_address(
					      0, (uint32_t)&s_rx_sample_buf[timer_index][0][0]);
	cfg->dst_width      = DMA_TRANSFER_WIDTH_WORD;
	cfg->dst_addr_ctrl  = DMA_ADDRESS_CONTROL_INCREMENT;
	cfg->dst_mode       = DMA_HANDSHAKE_MODE_NORMAL;
	cfg->linked_ptr     = 0;
	cfg->size_in_byte   = t->bd_rx_count * sizeof(uint32_t);
	/* Keep normal RX completion IRQs masked; latch abnormal termination. */
	cfg->interrupt_mask = DMA_INTERRUPT_MASK_ALL & ~(DMA_INTERRUPT_MASK_ABORT | DMA_INTERRUPT_MASK_ERROR);
	dma_mgr_install_chn_tc_callback(&t->sample_dma, bdshot_sample_dma_terminal, t);
	dma_mgr_install_chn_abort_callback(&t->sample_dma, bdshot_sample_dma_terminal, t);
	dma_mgr_install_chn_error_callback(&t->sample_dma, bdshot_sample_dma_terminal, t);

	/* Validate once, initialize LLPOINTER/high words, and cache the SDK's
	 * DMAv1 control image. Capture completion interrupts stay masked. */
	if (status_success != dma_setup_channel(base, ch, cfg, false)) {
		PX4_ERR("DShot: timer %u: sample DMA setup failed", timer_index);
		return -1;
	}

	t->sample_src_addr      = base->CHCTRL[ch].SRCADDR;
	t->sample_dst_addr      = base->CHCTRL[ch].DSTADDR;
	t->sample_transize      = base->CHCTRL[ch].TRANSIZE;
	t->sample_intstatus_clr = (DMA_INTSTATUS_TC_SET(1) | DMA_INTSTATUS_ABORT_SET(1)
				   | DMA_INTSTATUS_ERROR_SET(1)) << ch;
	t->sample_ctrl          = base->CHCTRL[ch].CTRL | DMA_CHCTRL_CTRL_ENABLE_MASK;

	t->bdshot_enabled = true;
	t->rx_active      = false;

	return 0;
}

static void bdshot_sample_dma_terminal(DMA_Type *base, uint32_t channel, void *arg)
{
	(void)base;
	(void)channel;
	((dshot_timer_t *)arg)->sample_dma_terminated = true;
}

static void bdshot_arm_sample_dma(dshot_timer_t *t)
{
	irqstate_t flags = px4_enter_critical_section();

	DMA_Type *base = t->sample_dma.base;
	uint8_t   ch   = t->sample_dma.channel;

	base->CHCTRL[ch].SRCADDR  = t->sample_src_addr;
	base->CHCTRL[ch].DSTADDR  = t->sample_dst_addr
				    + (uint32_t)t->rx_buf_idx * (DSHOT_BD_RX_BUF_SIZE * sizeof(uint32_t));
	base->CHCTRL[ch].TRANSIZE = t->sample_transize;
	base->CHCTRL[ch].LLPOINTER = 0;
#if DMA_SUPPORT_64BIT_ADDR
	base->CHCTRL[ch].SRCADDRH = 0;
	base->CHCTRL[ch].DSTADDRH = 0;
	base->CHCTRL[ch].LLPOINTERH = 0;
#endif
	base->INTSTATUS           = t->sample_intstatus_clr;
	fencerw();
	base->CHCTRL[ch].CTRL     = t->sample_ctrl;
	t->sample_abort_pending = false;
	t->sample_dma_terminated = false;

	px4_leave_critical_section(flags);
}

static void dshot_arm_tx_dma(dshot_timer_t *t, uint8_t sub_ch)
{
	dma_resource_t *res = &t->dma_res[sub_ch];
	const dshot_tx_dma_t *image = &t->tx_dma[sub_ch];
	DMA_Type *base = res->base;
	uint8_t ch = res->channel;

	/* PWM requests and the counter are stopped by the caller. DMAv1's
	 * request selection is part of the cached CTRL word, not a separate
	 * CHANREQCTRL register. All buffer/peripheral addresses are 32-bit. */
	base->CHCTRL[ch].SRCADDR = image->src_addr;
	base->CHCTRL[ch].DSTADDR = image->dst_addr;
	base->CHCTRL[ch].TRANSIZE = image->transize;
	base->CHCTRL[ch].LLPOINTER = 0;
#if DMA_SUPPORT_64BIT_ADDR
	base->CHCTRL[ch].SRCADDRH = 0;
	base->CHCTRL[ch].DSTADDRH = 0;
	base->CHCTRL[ch].LLPOINTERH = 0;
#endif
	base->INTSTATUS = image->intstatus_clr;
	fencerw();
	base->CHCTRL[ch].CTRL = image->ctrl;
}

static void dshot_abort_enabled_dma(DMA_Type *base, uint8_t channel)
{
	/* CHABORT is write-only. The SDK helper uses |=, which reads an
	 * undefined value and can abort unrelated channels. The hardware also
	 * requires that abort bits are written only for enabled channels. */
	uint32_t mask = (1u << channel) & base->CHEN;

	if (mask != 0u) {
		base->CHABORT = DMA_CHABORT_CHABORT_SET(mask);
		fencerw();
	}
}

/* Cancellation only: leave request clocks available until abort settles.
 * Bound the wait and fall back to the SDK channel-disable operation. */
static void dshot_stop_dma(DMA_Type *base, uint8_t channel, bool abort_pending)
{
	if (dma_channel_is_enable(base, channel)) {
		if (!abort_pending) {
			dshot_abort_enabled_dma(base, channel);
		}

		for (unsigned retry = 0; retry < DSHOT_DMA_ABORT_POLL_LIMIT; retry++) {
			if (!dma_channel_is_enable(base, channel)) {
				break;
			}
		}
	}

	dma_disable_channel(base, channel);
	fencerw();
	dma_clear_transfer_status(base, channel);
}

static void bdshot_switch_to_input(dshot_timer_t *t)
{
	uint32_t bit_period_cycles = t->clk_freq / t->dshot_freq;
	volatile uint32_t delay = bit_period_cycles / 5u;

	while (delay-- > 0) {
	}

	for (uint8_t sc = 0; sc < t->num_sub_ch; sc++) {
		if (!(t->active_sub_mask & (1u << sc))) {
			continue;
		}

		const bdshot_pin_release_t *r = &t->release[sc];

		*r->oe_clear = r->oe_mask;
		*r->func_ctl = 0u;
		*r->gpiom_assign = (*r->gpiom_assign & ~(GPIOM_ASSIGN_PIN_SELECT_MASK))
				   | GPIOM_ASSIGN_PIN_SELECT_SET(gpiom_soc_gpio0);
	}

	t->dir_switch_time = hrt_absolute_time();
	t->rx_active       = true;
}

static void bdshot_restore_outputs(dshot_timer_t *t)
{
	irqstate_t flags = px4_enter_critical_section();

	for (uint8_t sc = 0; sc < t->num_sub_ch; sc++) {
		const bdshot_pin_release_t *r = &t->release[sc];
		*r->gpiom_assign = (*r->gpiom_assign & ~GPIOM_ASSIGN_PIN_SELECT_MASK)
				   | r->output_pin_select;
		*r->func_ctl = r->output_func_ctl;
	}

	px4_leave_critical_section(flags);
}

/* Unlike PWMv2, all per-lane TX channels must finish before the frame can
 * release its buffers. An early trigger never overwrites an in-flight TX. */
static bool bdshot_prepare_async_frame(dshot_timer_t *t)
{
	irqstate_t flags = px4_enter_critical_section();

	if (t->active_sub_mask != 0u) {
		uint32_t frame_tx_us = (DSHOT_BUFFER_SIZE * 1000000u) / t->dshot_freq;

		if (hrt_absolute_time() - t->tx_start_time < frame_tx_us + DSHOT_BD_TX_TIMEOUT_US) {
			px4_leave_critical_section(flags);
			return false;
		}

		/* Mute outputs while draining DMA, then restore only lanes that
		 * were enabled before recovery, as in the PWMv2 timeout path. */
		uint8_t output_mask = dshot_cancel_transfers(t);
		bdshot_restore_outputs(t);

		for (uint8_t sc = 0; sc < t->num_sub_ch; sc++) {
			if (output_mask & (1u << sc)) {
				dshot_set_output(t, sc, true);
			}
		}

		px4_leave_critical_section(flags);
		return false;
	}

	bool rx_active = t->rx_active;
	px4_leave_critical_section(flags);

	if (!rx_active) {
		for (uint8_t sc = 0; sc < DSHOT_MAX_CH_PER_TIMER; sc++) {
			if ((t->dma_alloc_mask & (1u << sc))
			    && dma_channel_is_enable(t->dma_res[sc].base, t->dma_res[sc].channel)) {
				return false;
			}
		}

		if (dma_channel_is_enable(t->sample_dma.base, t->sample_dma.channel)) {
			return false;
		}
	}

	return true;
}

static bool bdshot_stop_sample_dma(dshot_timer_t *t)
{
	DMA_Type *base = t->sample_dma.base;
	const uint8_t ch = t->sample_dma.channel;
	const uint32_t terminal = DMA_CHANNEL_STATUS_TC | DMA_CHANNEL_STATUS_ABORT | DMA_CHANNEL_STATUS_ERROR;
	irqstate_t flags = px4_enter_critical_section();
	const bool enabled = dma_channel_is_enable(base, ch);
	bool stopped = t->sample_dma_terminated || (dma_check_transfer_status(base, ch) & terminal);

	/* The shared DMA ISR can clear a masked TC. A naturally disabled
	 * channel with no transfers left has finished; a forced disable has not. */
	if (!t->sample_abort_pending && !enabled && dma_get_remaining_transfer_size(base, ch) == 0) {
		stopped = true;
	}

	if (enabled) {
		if (!stopped && !t->sample_abort_pending) {
			dma_enable_channel_interrupt(base, ch, DMA_INTERRUPT_MASK_TERMINAL_COUNT);
			dshot_abort_enabled_dma(base, ch);
			t->sample_abort_pending = true;
		}

		/* Disable in this update: an abort alone may accept more requests.
		 * Leave GPTMR running until any in-flight handshake has terminated. */
		dma_disable_channel(base, ch);
		fencerw();

		for (unsigned i = 0; !stopped && i < DSHOT_RX_STOP_POLL_LIMIT; i++) {
			stopped = (dma_check_transfer_status(base, ch) & terminal) != 0;
		}
	}

	t->sample_dma_terminated = stopped;
	const bool ready = stopped && !dma_channel_is_enable(base, ch);
	px4_leave_critical_section(flags);
	return ready;
}

static bool bdshot_finish_capture_and_restore(dshot_timer_t *t)
{
	if (!t->rx_active) {
		return true;
	}

	uint32_t frame_us = (DSHOT_TELEMETRY_BITS * 1000000) / (t->dshot_freq * 5u / 4u);
	hrt_abstime deadtime = (hrt_abstime)(DSHOT_BD_DEADTIME_US + frame_us);

	/* dir_switch_time is written from the TX DMA ISR; read it atomically
	 * with respect to the ISR on 32-bit targets. */
	irqstate_t read_flags = px4_enter_critical_section();
	hrt_abstime dir_switch_time = t->dir_switch_time;
	px4_leave_critical_section(read_flags);

	if ((hrt_absolute_time() - dir_switch_time) < deadtime) {
		return false;
	}

	if (!bdshot_stop_sample_dma(t)) {
		return false;
	}

	gptmr_stop_counter(t->sample_gptmr, t->sample_gptmr_ch);
	t->sample_abort_pending = false;
	dma_clear_transfer_status(t->sample_dma.base, t->sample_dma.channel);

	uint8_t tidx = (uint8_t)(t - dshot_timers);
	uint32_t buf_base = core_local_mem_to_sys_address(
				0, (uint32_t)&s_rx_sample_buf[tidx][t->rx_buf_idx][0]);
	uint32_t dst_addr = t->sample_dma.base->CHCTRL[t->sample_dma.channel].DSTADDR;
	uint32_t written  = (dst_addr >= buf_base) ? (dst_addr - buf_base) / 4u : 0u;

	if (written > t->bd_rx_count) {
		written = t->bd_rx_count;
	}

	t->rx_decode_buf     = t->rx_buf_idx;
	t->rx_decode_count   = written;
	t->rx_decode_pending = true;
	t->rx_active         = false;

	bdshot_restore_outputs(t);
	return true;
}

static void bdshot_decode_pending(dshot_timer_t *t)
{
	if (!t->rx_decode_pending) {
		return;
	}

	t->rx_decode_pending = false;
	bdshot_decode_oversample(t, s_rx_sample_buf[(uint8_t)(t - dshot_timers)][t->rx_decode_buf],
				 t->rx_decode_count);
}

static void dshot_dma_tc_callback(DMA_Type *ptr, uint32_t channel, void *user_data)
{
	dshot_timer_t *tmr = (dshot_timer_t *)user_data;

	if (tmr == NULL || !tmr->configured || tmr->active_sub_mask == 0) {
		return;
	}

	uint8_t completed = 0;

	for (uint8_t sc = 0; sc < tmr->num_sub_ch; sc++) {
		if (!(tmr->active_sub_mask & (1u << sc))) {
			continue;
		}

		if (tmr->dma_res[sc].base != ptr || tmr->dma_res[sc].channel != channel) {
			continue;
		}

		completed = 1u << sc;
		break;
	}

	if (completed == 0u) {
		return;
	}

	tmr->dma_done_mask |= completed;

	if (tmr->dma_done_mask != tmr->active_sub_mask) {
		return;
	}

	if (tmr->bdshot_enabled) {
		if (!tmr->rx_active) {
			bdshot_switch_to_input(tmr);
		}

		/* The last lane's TC ends the frame. Keep the existing pin-release
		 * guard, then stop PWM before starting the independent sample timer.
		 * The sample DMA is already armed, but TX pulses must not enter its
		 * buffer and become the single accepted RX start. */
		pwm_disable_dma_request(tmr->pwm, tmr->dma_req_mask);
		pwm_stop_counter(tmr->pwm);
		gptmr_channel_reset_count(tmr->sample_gptmr, tmr->sample_gptmr_ch);
		gptmr_start_counter(tmr->sample_gptmr, tmr->sample_gptmr_ch);
		tmr->active_sub_mask = 0;
		tmr->dma_done_mask = 0;

	} else {
		/* The first trailing guard has already latched at reload. Stop here
		 * rather than letting scheduler latency extend the PWM burst. */
		pwm_stop_counter(tmr->pwm);
		pwm_disable_dma_request(tmr->pwm, tmr->dma_req_mask);
		tmr->dma_done_mask = 0;
		nxsem_post(&tmr->dma_sem);
	}
}

static void reset_pwm_counter(dshot_timer_t *t)
{
#if PWM_SOC_TIMER_RESET_SUPPORT
	pwm_timer_reset(t->pwm);
#endif
	pwm_set_start_count(t->pwm, 0, 0);

	pwm_enable_reload_at_synci(t->pwm);
	trgm_output_update_source(t->trgm, t->trgm_synci_out, 0);
	trgm_output_update_source(t->trgm, t->trgm_synci_out, 1);
	trgm_output_update_source(t->trgm, t->trgm_synci_out, 0);
	t->pwm->GCR &= ~(PWM_GCR_RLDSYNCEN_MASK | PWM_GCR_XRLDSYNCEN_MASK);
}

static uint16_t dshot_compute_frame(uint16_t throttle, bool telemetry, bool invert_crc)
{
	uint16_t packet = throttle << DSHOT_THROTTLE_POSITION;
	packet |= ((uint16_t)telemetry & 0x01u) << DSHOT_TELEMETRY_POSITION;

	uint16_t cs = packet >> NIBBLES_SIZE;
	uint16_t ck = 0;

	for (unsigned i = 0; i < DSHOT_NUMBER_OF_NIBBLES; i++) {
		ck ^= (cs & 0x0Fu);
		cs >>= NIBBLES_SIZE;
	}

	if (invert_crc) {
		ck = (~ck) & 0x0Fu;
	}

	packet |= (ck & 0x0Fu);

	return packet;
}

static void dshot_fill_dma_buffer(uint32_t *buf, uint16_t frame_data,
				  uint32_t t0h, uint32_t t1h)
{
	uint16_t packet = frame_data;

	/* Every data slot is overwritten below; clear only the three guards. */
	buf[0] = 0;
	buf[DSHOT_FRAME_BITS + 1u] = 0;
	buf[DSHOT_FRAME_BITS + 2u] = 0;

	for (uint8_t i = 1; i <= DSHOT_FRAME_BITS; i++) {
		uint32_t raw_cmp = (packet & 0x8000) ? t1h : t0h;
		buf[i] = PWM_CMP_CMP_SET(raw_cmp);
		packet <<= 1;
	}
}

int up_dshot_init(uint32_t channel_mask, unsigned dshot_freq,
		  bool enable_bidirectional_dshot)
{
	/* Reject an unsupported bidirectional configuration before touching any
	 * hardware or driver state: falling back silently to one-way DShot would
	 * leave the caller waiting for eRPM replies that can never arrive.
	 * Returning an empty channel mask (0) makes DShot.cpp take its existing
	 * "no outputs initialized" path and request_stop() the module. */
	if (enable_bidirectional_dshot && channel_mask != 0) {
		if (dshot_freq != 300000u && dshot_freq != 600000u) {
			PX4_ERR("DShot: bidirectional mode supports only DShot300/DShot600, requested %u Hz; refusing configuration",
				(unsigned)dshot_freq);

			for (uint8_t ti = 0; ti < MAX_IO_TIMERS; ti++) {
				dshot_timer_deinit(ti);
			}

			memset(dshot_channels, 0, sizeof(dshot_channels));
			memset(dshot_timers, 0, sizeof(dshot_timers));
			s_bdshot_enabled = false;
			return 0;
		}

		for (unsigned ch = 0; ch < DSHOT_MAX_CHANNELS; ch++) {
			if (!(channel_mask & (1u << ch))) {
				continue;
			}

			uint8_t t = timer_io_channels[ch].timer_index;

			if (t >= MAX_IO_TIMERS || !io_timers[t].base) {
				continue;
			}

			if (bdshot_sample_timers[t].sample_gptmr_base == 0) {
				PX4_ERR("DShot: timer %u has no sample timer for bidirectional mode; refusing configuration",
					t);

				for (uint8_t ti = 0; ti < MAX_IO_TIMERS; ti++) {
					dshot_timer_deinit(ti);
				}

				memset(dshot_channels, 0, sizeof(dshot_channels));
				memset(dshot_timers, 0, sizeof(dshot_timers));
				s_bdshot_enabled = false;
				return 0;
			}
		}
	}

	s_bdshot_enabled = enable_bidirectional_dshot;

	for (uint8_t t = 0; t < MAX_IO_TIMERS; t++) {
		dshot_timer_deinit(t);
	}

	memset(dshot_channels, 0, sizeof(dshot_channels));
	memset(dshot_timers, 0, sizeof(dshot_timers));

	for (uint8_t t = 0; t < MAX_IO_TIMERS; t++) {
		for (uint8_t sc = 0; sc < DSHOT_MAX_CH_PER_TIMER; sc++) {
			dshot_timers[t].px4_ch_ofs[sc] = 0xFF;
		}
	}

	for (unsigned ch = 0; ch < DSHOT_MAX_CHANNELS; ch++) {
		if (!(channel_mask & (1u << ch))) {
			continue;
		}

		uint8_t t = timer_io_channels[ch].timer_index;

		if (t >= MAX_IO_TIMERS || !io_timers[t].base) {
			continue;
		}

		/* claim the output channel so no other module can reuse it */
		if (io_timer_allocate_channel(ch, IOTimerChanMode_Dshot) != 0) {
			PX4_WARN("DShot: channel %u already in use", ch);
			continue;
		}

		dshot_timer_t *tmr = &dshot_timers[t];

		if (tmr->num_sub_ch >= DSHOT_MAX_CH_PER_TIMER) {
			PX4_ERR("DShot: timer %u: too many channels", t);
			io_timer_unallocate_channel(ch);   /* 回滚上面刚申请的通道 */
			continue;
		}

		uint8_t sub_ch = tmr->num_sub_ch;

		tmr->px4_ch_ofs[sub_ch] = (uint8_t)ch;
		tmr->px4_ch_mask       |= (1u << ch);
		tmr->num_sub_ch++;

		dshot_channels[ch].initialized = true;
		px4_arch_configgpio(timer_io_channels[ch].gpio_out);
	}

	uint32_t initialized_mask = 0;

	for (uint8_t t = 0; t < MAX_IO_TIMERS; t++) {
		if (dshot_timers[t].num_sub_ch == 0) {
			continue;
		}

		if (dshot_timer_init(t, dshot_freq) < 0) {
			PX4_ERR("DShot: timer %u init failed", t);

			for (uint8_t sc = 0; sc < dshot_timers[t].num_sub_ch; sc++) {
				uint8_t ch = dshot_timers[t].px4_ch_ofs[sc];

				if (ch < DSHOT_MAX_CHANNELS) {
					dshot_channels[ch].initialized = false;
				}
			}

			dshot_timer_deinit(t);
			continue;
		}

		initialized_mask |= dshot_timers[t].px4_ch_mask;
	}

	return (int)(channel_mask & initialized_mask);
}

static int dshot_timer_init(uint8_t timer_index, unsigned dshot_freq)
{
	dshot_timer_t  *t   = &dshot_timers[timer_index];
	PWM_Type       *pwm = (PWM_Type *)io_timers[timer_index].base;
	TRGM_Type      *trgm = (TRGM_Type *)io_timers[timer_index].trgm_base;

	if (io_timer_allocate_timer(timer_index, IOTimerChanMode_Dshot) != 0) {
		PX4_ERR("DShot: timer %u already in use", timer_index);
		return -1;
	}

	t->timer_claimed = true;

	/* up_dshot_init() validates the bidirectional configuration (rate and
	 * sample timer) before this point, so it is guaranteed usable here. */
	bool bdshot_capable = s_bdshot_enabled;

	t->pwm  = pwm;
	t->trgm = trgm;
	t->trgm_synci_out = TRGM_TRGOCFG_PWM_SYNCI;
	t->active_sub_mask = 0;
	t->tx_buf_valid_mask = 0;
	t->dshot_freq = dshot_freq;

	clock_add_to_group((clock_name_t)io_timers[timer_index].clock_name, 0);

	t->clk_freq = clock_get_frequency((clock_name_t)io_timers[timer_index].clock_name);

	if (dshot_freq == 0 || t->clk_freq < dshot_freq) {
		PX4_ERR("DShot: timer %u: invalid freq %u Hz (clk %lu Hz)",
			timer_index, dshot_freq, (unsigned long)t->clk_freq);
		return -1;
	}

	t->reload   = t->clk_freq / dshot_freq - 1;

	t->t0h = 0;
	t->t1h = 0;

	uint32_t sample_window_us = DSHOT_BD_SAMPLE_WINDOW_US;
	for (uint8_t i = 0; i < (uint8_t)(sizeof(dshot_freq_duty_ctx) / sizeof(dshot_freq_duty_ctx[0])); i++) {
		if (dshot_freq == (unsigned)dshot_freq_duty_ctx[i].pwm_freq_KHz * 1000u) {
			t->t0h = (uint32_t)((uint64_t)dshot_freq_duty_ctx[i].t0h_ns * t->clk_freq / 1000000000ULL);
			t->t1h = (uint32_t)((uint64_t)dshot_freq_duty_ctx[i].t1h_ns * t->clk_freq / 1000000000ULL);
			sample_window_us = dshot_freq_duty_ctx[i].sample_window_us;
			break;
		}
	}

	if (!t->t0h || !t->t1h) {
		PX4_ERR("DShot: timer %u: unsupported freq %u Hz", timer_index, dshot_freq);
		return -1;
	}

	nxsem_init(&t->dma_sem, 0, 0);
	t->sem_initialized = true;

	pwm_stop_counter(pwm);
	reset_pwm_counter(t);

	pwm_config_t pwm_cfg = {0};
	pwm_get_default_pwm_config(pwm, &pwm_cfg);
	pwm_cfg.enable_output          = true;
	pwm_cfg.dead_zone_in_half_cycle = 0;
	/* Ordinary DShot idles low. Invert only for bidirectional DShot,
	 * which idles high, as selected by enable_bidirectional_dshot. */
	pwm_cfg.invert_output          = bdshot_capable;

	pwm_set_reload(pwm, 0, t->reload);
	pwm_set_start_count(pwm, 0, 0);

	for (uint8_t sc = 0; sc < t->num_sub_ch; sc++) {
		uint8_t          px4_ch     = t->px4_ch_ofs[sc];
		uint8_t          out_pin    = timer_io_channels[px4_ch].timer_channel;
		uint32_t         ch_idx     = s_sub_ch_cmp_start[sc];
		pwm_cmp_config_t cmp_cfg[2] = {0};

		cmp_cfg[0].mode           = pwm_cmp_mode_output_compare;
		cmp_cfg[0].cmp            = 0;
		cmp_cfg[0].update_trigger = pwm_shadow_register_update_on_modify;

		cmp_cfg[1].mode           = pwm_cmp_mode_output_compare;
		cmp_cfg[1].cmp            = 0;
		cmp_cfg[1].update_trigger = pwm_shadow_register_update_on_hw_event;

		if (status_success != pwm_setup_waveform(pwm, out_pin, &pwm_cfg,
							 (uint8_t)ch_idx,
							 cmp_cfg, 2)) {
			PX4_ERR("DShot: waveform failed timer %u ch %u",
				timer_index, px4_ch);
			return -1;
		}
	}

	for (uint8_t sc = 0; sc < t->num_sub_ch; sc++) {
		uint8_t px4_ch = t->px4_ch_ofs[sc];

		if (timer_io_channels[px4_ch].trgm_px == 0xFFu) {
			continue;
		}

		trgm_output_t trgm_config;

		trgm_config.invert = false;
		trgm_config.type   = trgm_output_same_as_input;
		trgm_config.input  = (uint8_t)(timer_io_channels[px4_ch].timer_channel - 8u)
				     + HPM_TRGM0_INPUT_SRC_PWM0_CH8REF;
		trgm_output_config(trgm, timer_io_channels[px4_ch].trgm_px, &trgm_config);
		trgm_enable_io_output(trgm, 1u << timer_io_channels[px4_ch].trgm_px);

		trgm_filter_t trgm_filter;

		trgm_filter.invert        = false;
		trgm_filter.sync          = false;
		trgm_filter.mode          = trgm_filter_mode_delay;
		trgm_filter.filter_length = 1;
		trgm_filter_config(trgm, timer_io_channels[px4_ch].trgm_px, &trgm_filter);
	}

	pwm_cmp_config_t sha_cmp = {0};
	sha_cmp.mode           = pwm_cmp_mode_output_compare;
	sha_cmp.cmp            = t->reload;
	sha_cmp.update_trigger = pwm_shadow_register_update_on_modify;
	pwm_load_cmp_shadow_on_match(pwm, DSHOT_CMP_SHADOW_MATCH, &sha_cmp);

	pwm_issue_shadow_register_lock_event(pwm);

	for (uint8_t sc = 0; sc < t->num_sub_ch; sc++) {
		pwm_cmp_config_t trig_cmp = {0};
		trig_cmp.mode = pwm_cmp_mode_output_compare;
		trig_cmp.update_trigger = pwm_shadow_register_update_on_modify;

		trig_cmp.cmp = 2 + 2 * sc;

		pwm_config_cmp(pwm, s_sub_ch_cmp_trig[sc], &trig_cmp);
	}

	for (uint8_t sc = 0; sc < t->num_sub_ch; sc++) {
		uint8_t dma_src = dshot_get_trgm_dma_src(pwm, sc);

		if (dma_src == 0xFF) {
			PX4_ERR("DShot: PWM %p sub_ch %u has no TRGM DMA src", pwm, sc);
			return -1;
		}

		trgm_dma_request_config(trgm, sc, dma_src);
	}

	uint32_t dma_req_mask = 0;

	for (uint8_t sc = 0; sc < t->num_sub_ch; sc++) {
		dma_req_mask |= (1UL << s_sub_ch_cmp_trig[sc]);
	}

	pwm_disable_dma_request(pwm, dma_req_mask);
	t->dma_req_mask = dma_req_mask;

	for (uint8_t sc = 0; sc < t->num_sub_ch; sc++) {
		/* all DMA (output and telemetry capture) runs on HDMA */
		if (status_success != dma_mgr_request_specified_resource(&t->dma_res[sc], HPM_HDMA)) {
			PX4_ERR("DShot: timer %u: dma resource request failed", timer_index);
			return -1;
		}

		t->dma_alloc_mask |= (1u << sc);

		uint8_t mot_src_base = dshot_get_mot_dma_src_base(pwm);

		if (mot_src_base == 0xFF) {
			PX4_ERR("DShot: PWM %p has no MOT DMA src", pwm);
			return -1;
		}

		dmamux_config(HPM_DMAMUX, t->dma_res[sc].channel,
			      (uint8_t)(mot_src_base + sc), true);

		uint32_t cmp_data_idx = s_sub_ch_cmp_start[sc] + 1;
		uint32_t dst_addr = (uint32_t)core_local_mem_to_sys_address(
			0, (uint32_t)&pwm->CMP[cmp_data_idx]);

		dma_channel_config_t config = {0};
		dma_channel_config_t *cfg = &config;

		dma_default_channel_config(t->dma_res[sc].base, cfg);

		cfg->src_addr       = (uint32_t)core_local_mem_to_sys_address(
			0, (uint32_t)&s_dma_buf[timer_index][sc][0]);
		cfg->src_width      = DMA_TRANSFER_WIDTH_WORD;
		cfg->src_mode       = DMA_HANDSHAKE_MODE_NORMAL;
		cfg->src_addr_ctrl  = DMA_ADDRESS_CONTROL_INCREMENT;
		cfg->src_burst_size = DMA_NUM_TRANSFER_PER_BURST_1T;
		cfg->dst_addr       = dst_addr;
		cfg->dst_width      = DMA_TRANSFER_WIDTH_WORD;
		cfg->dst_addr_ctrl  = DMA_ADDRESS_CONTROL_FIXED;
		cfg->dst_mode       = DMA_HANDSHAKE_MODE_HANDSHAKE;
		cfg->linked_ptr     = 0;
		cfg->size_in_byte   = DSHOT_BUFFER_SIZE * 4;
		/* Only TC is unmasked below, before caching the register image. */
		cfg->interrupt_mask = DMA_INTERRUPT_MASK_ALL;

		DMA_Type *base = t->dma_res[sc].base;
		uint8_t ch = t->dma_res[sc].channel;

		if (status_success != dma_setup_channel(base, ch, cfg, false)) {
			PX4_ERR("DShot: timer %u lane %u: TX DMA setup failed", timer_index, sc);
			return -1;
		}

		dma_enable_channel_interrupt(base, ch, DMA_INTERRUPT_MASK_TERMINAL_COUNT);
		dshot_tx_dma_t *image = &t->tx_dma[sc];
		image->src_addr = base->CHCTRL[ch].SRCADDR;
		image->dst_addr = base->CHCTRL[ch].DSTADDR;
		image->transize = base->CHCTRL[ch].TRANSIZE;
		image->ctrl = base->CHCTRL[ch].CTRL | DMA_CHCTRL_CTRL_ENABLE_MASK;
		image->intstatus_clr = (DMA_INTSTATUS_TC_SET(1) | DMA_INTSTATUS_ABORT_SET(1)
				       | DMA_INTSTATUS_ERROR_SET(1)) << ch;
	}

	for (uint8_t sc = 0; sc < t->num_sub_ch; sc++) {
		dma_mgr_install_chn_tc_callback(&t->dma_res[sc], dshot_dma_tc_callback, t);
	}

	up_enable_irq(HPM_IRQn_HDMA);

	if (bdshot_capable) {
		if (setup_dshot_oversample_rx(timer_index, dshot_freq, sample_window_us) < 0) {
			PX4_ERR("DShot: timer %u: oversample RX setup failed", timer_index);
			return -1;
		}
	}

	t->configured = true;

	return 0;
}

/* Reject late callbacks, mute outputs, drain DMA with request clocks running,
 * then stop the clocks. Also handles partially initialized timers. */
static uint8_t dshot_cancel_transfers(dshot_timer_t *t)
{
	irqstate_t flags = px4_enter_critical_section();
	t->active_sub_mask = 0;
	t->dma_done_mask = 0;
	uint8_t output_mask = 0;

	if (t->pwm != NULL) {
		for (uint8_t sc = 0; sc < t->num_sub_ch; sc++) {
			uint8_t px4_ch = t->px4_ch_ofs[sc];
			uint8_t output = timer_io_channels[px4_ch].timer_channel;
			bool enabled = output < PWM_SOC_PWM_MAX_COUNT
				       ? (t->pwm->PWMCFG[output] & PWM_PWMCFG_OEN_MASK) != 0u
				       : (t->trgm != NULL && timer_io_channels[px4_ch].trgm_px != 0xFFu
					  && (t->trgm->GCR & (1u << timer_io_channels[px4_ch].trgm_px)) != 0u);

			if (enabled) {
				output_mask |= 1u << sc;
			}

			dshot_set_output(t, sc, false);
		}
	}

	for (uint8_t sc = 0; sc < DSHOT_MAX_CH_PER_TIMER; sc++) {
		if ((t->dma_alloc_mask & (1u << sc)) && t->dma_res[sc].base != NULL) {
			if (t->pwm != NULL && dma_channel_is_enable(t->dma_res[sc].base, t->dma_res[sc].channel)) {
				pwm_enable_dma_request(t->pwm, t->dma_req_mask);
				pwm_start_counter(t->pwm);
			}

			dshot_stop_dma(t->dma_res[sc].base, t->dma_res[sc].channel, false);
		}
	}

	if (t->pwm != NULL) {
		pwm_disable_dma_request(t->pwm, t->dma_req_mask);
		pwm_stop_counter(t->pwm);
	}

	if (t->sample_dma.base != NULL) {
		/* The sample DMA may be armed while a missed TX callback has
		 * left GPTMR stopped. Supply requests for cancellation too. */
		if (t->sample_gptmr != NULL && dma_channel_is_enable(t->sample_dma.base, t->sample_dma.channel)) {
			gptmr_start_counter(t->sample_gptmr, t->sample_gptmr_ch);
		}

		dshot_stop_dma(t->sample_dma.base, t->sample_dma.channel, t->sample_abort_pending);
	}

	if (t->sample_gptmr != NULL) {
		gptmr_stop_counter(t->sample_gptmr, t->sample_gptmr_ch);
	}

	t->sample_abort_pending = false;
	t->rx_active = false;
	t->rx_decode_pending = false;
	px4_leave_critical_section(flags);
	return output_mask;
}

static void dshot_timer_deinit(uint8_t timer_index)
{
	dshot_timer_t *t = &dshot_timers[timer_index];
	irqstate_t flags = px4_enter_critical_section();
	t->configured = false;
	dshot_cancel_transfers(t);
	px4_leave_critical_section(flags);

	for (uint8_t sc = 0; sc < t->num_sub_ch; sc++) {
		uint8_t px4_ch = t->px4_ch_ofs[sc];
		uint8_t ch_idx = s_sub_ch_cmp_start[sc];

		if (t->pwm != NULL) {
			dshot_set_output(t, sc, false);
			pwm_update_raw_cmp_edge_aligned(t->pwm, (uint8_t)(ch_idx + 1), 0);
		}

		/* Leave the pad in the default high-impedance state instead of
		 * leaving it muxed to a stopped PWM output. */
		px4_arch_unconfiggpio(timer_io_channels[px4_ch].gpio_out);
	}

	if (t->pwm != NULL) {
		pwm_issue_shadow_register_lock_event(t->pwm);
	}

	if (t->sem_initialized) {
		nxsem_destroy(&t->dma_sem);
		t->sem_initialized = false;
	}

	if (t->pwm != NULL && t->dma_req_mask != 0) {
		pwm_disable_dma_request(t->pwm, t->dma_req_mask);
		t->dma_req_mask = 0;
	}

	for (uint8_t sc = 0; sc < DSHOT_MAX_CH_PER_TIMER; sc++) {
		if (!(t->dma_alloc_mask & (1u << sc))) {
			continue;
		}

		if (t->dma_res[sc].base) {
			uint8_t mot_src_base = (t->pwm != NULL) ? dshot_get_mot_dma_src_base(t->pwm) : 0xFFu;

			if (mot_src_base != 0xFF) {
				dmamux_config(HPM_DMAMUX, t->dma_res[sc].channel,
					      (uint8_t)(mot_src_base + sc), false);
			}

			dma_mgr_release_resource(&t->dma_res[sc]);
			t->dma_res[sc].base = NULL;
		}

		t->dma_alloc_mask &= ~(1u << sc);
	}

	/* A failed RX setup may have allocated DMA before bdshot_enabled. */
	if (t->sample_dma.base != NULL) {
		dmamux_config(HPM_DMAMUX, t->sample_dma.channel,
			      t->sample_dmamux_src, false);
		dma_mgr_release_resource(&t->sample_dma);
		t->sample_dma.base = NULL;

		if (t->sample_gptmr != NULL) {
			gptmr_stop_counter(t->sample_gptmr, t->sample_gptmr_ch);
		}

		t->bdshot_enabled = false;
	}

	/* Release IO ownership only after all pin/peripheral cleanup. */
	if (t->timer_claimed) {
		io_timer_unallocate_timer(timer_index);
		t->timer_claimed = false;
	}

	for (uint8_t sc = 0; sc < t->num_sub_ch; sc++) {
		io_timer_unallocate_channel(t->px4_ch_ofs[sc]);
	}

	t->pwm = NULL;
	t->trgm = NULL;
	t->sample_gptmr = NULL;
	t->dma_req_mask = 0;
	t->bdshot_enabled = false;
	t->num_sub_ch = 0;
	t->px4_ch_mask = 0;
}

void dshot_motor_data_set(unsigned channel, uint16_t throttle, bool telemetry)
{
	if (channel >= DSHOT_MAX_CHANNELS || !dshot_channels[channel].initialized) {
		return;
	}

	uint8_t timer_index = timer_io_channels[channel].timer_index;
	bool invert_crc = (timer_index < MAX_IO_TIMERS) && dshot_timers[timer_index].bdshot_enabled;

	/* Inverted CRC selects bidirectional eRPM; the UART telemetry request
	 * remains independently controlled by the upper-layer scheduler. */
	uint16_t packet = dshot_compute_frame(throttle, telemetry, invert_crc);

	dshot_channels[channel].frame_data = packet;
	dshot_channels[channel].tx_pending = true;
}

void up_dshot_trigger(void)
{
	dshot_timer_t *start_tmrs[MAX_IO_TIMERS];
	uint8_t start_count = 0;

	for (uint8_t timer_index = 0; timer_index < MAX_IO_TIMERS; timer_index++) {
		dshot_timer_t *t = &dshot_timers[timer_index];

		if (!t->configured) {
			continue;
		}

		if (t->bdshot_enabled) {
			const bool frame_ready = bdshot_prepare_async_frame(t);
			const bool capture_finished = bdshot_finish_capture_and_restore(t);

			if (!frame_ready || !capture_finished) {
				continue;
			}
		}

		uint8_t tx_mask = 0;

		if (t->bdshot_enabled) {
			tx_mask = (uint8_t)((1u << t->num_sub_ch) - 1);

			for (uint8_t sc = 0; sc < t->num_sub_ch; sc++) {
				dshot_channels[t->px4_ch_ofs[sc]].tx_pending = false;
			}

		} else {
			for (uint8_t sc = 0; sc < t->num_sub_ch; sc++) {
				uint8_t px4_ch = t->px4_ch_ofs[sc];

				if (dshot_channels[px4_ch].tx_pending) {
					tx_mask |= (1u << sc);
					dshot_channels[px4_ch].tx_pending = false;
				}
			}
		}

		if (!tx_mask) {
			continue;
		}

		if (!t->bdshot_enabled) {
			while (nxsem_trywait(&t->dma_sem) == 0) {
			}
		}

		/* Prevent peripheral handshakes while any lane is being rearmed. */
		pwm_disable_dma_request(t->pwm, t->dma_req_mask);

		if (t->bdshot_enabled) {
			t->rx_buf_idx ^= 1u;
			bdshot_arm_sample_dma(t);
		}

		t->active_sub_mask = tx_mask;
		t->dma_done_mask   = 0;

		pwm_stop_counter(t->pwm);
		/* PWMv1 reset does not stop the counter; keep the explicit stop. */
		reset_pwm_counter(t);

		for (uint8_t sc = 0; sc < t->num_sub_ch; sc++) {
			if (!(tx_mask & (1u << sc))) {
				continue;
			}

			uint8_t px4_ch = t->px4_ch_ofs[sc];

			uint16_t frame_data = dshot_channels[px4_ch].frame_data;

			/* DMA reads but never modifies the source buffer. Reuse identical
			 * packets without rewriting 19 AHB SRAM words per lane. The valid
			 * mask is cleared by initialization along with the timer state. */
			if (!(t->tx_buf_valid_mask & (1u << sc)) || t->tx_frame_data[sc] != frame_data) {
				dshot_fill_dma_buffer(s_dma_buf[timer_index][sc], frame_data, t->t0h, t->t1h);
				t->tx_frame_data[sc] = frame_data;
				t->tx_buf_valid_mask |= 1u << sc;
			}

			dshot_arm_tx_dma(t, sc);
		}

		pwm_enable_dma_request(t->pwm, t->dma_req_mask);
		/* Do not restart a deferred timer based on its old active mask. */
		start_tmrs[start_count++] = t;
	}

	irqstate_t flags = px4_enter_critical_section();
	hrt_abstime tx_now = hrt_absolute_time();

	for (uint8_t i = 0; i < start_count; i++) {
		start_tmrs[i]->pwm->GCR |= PWM_GCR_CEN_MASK;

		if (start_tmrs[i]->bdshot_enabled) {
			start_tmrs[i]->dir_switch_time = tx_now;
			start_tmrs[i]->tx_start_time   = tx_now;
		}
	}

	px4_leave_critical_section(flags);

	/* TX is now running on all timers (driven by PWM+DMA hardware).
	 * Decode the previous capture while the frame goes out, so that a slow
	 * decode can never delay the TX start. The switch back to input happens
	 * in the TX DMA TC interrupt, independent of this thread. */
	for (uint8_t timer_index = 0; timer_index < MAX_IO_TIMERS; timer_index++) {
		dshot_timer_t *t = &dshot_timers[timer_index];

		if (t->configured && t->bdshot_enabled) {
			bdshot_decode_pending(t);
		}
	}

	for (uint8_t timer_index = 0; timer_index < MAX_IO_TIMERS; timer_index++) {
		dshot_timer_t *t = &dshot_timers[timer_index];

		if (!t->configured || t->bdshot_enabled || !t->active_sub_mask) {
			continue;
		}

		if (nxsem_tickwait(&t->dma_sem, MSEC2TICK(10)) < 0) {
			PX4_ERR("DShot: timer %u DMA timeout", timer_index);

			for (uint8_t sc = 0; sc < t->num_sub_ch; sc++) {
				if (!(t->active_sub_mask & (1u << sc))) {
					continue;
				}

				dma_mgr_disable_channel(&t->dma_res[sc]);
			}
		}

		pwm_disable_dma_request(t->pwm, t->dma_req_mask);
		pwm_stop_counter(t->pwm);
		t->active_sub_mask = 0;
	}
}

int up_dshot_arm(bool armed)
{
	for (uint8_t timer_index = 0; timer_index < MAX_IO_TIMERS; timer_index++) {
		dshot_timer_t *t = &dshot_timers[timer_index];

		if (!t->configured) {
			continue;
		}

		if (armed) {
			if (!t->bdshot_enabled) {
				pwm_start_counter(t->pwm);
			}

			for (uint8_t sc = 0; sc < t->num_sub_ch; sc++) {
				dshot_set_output(t, sc, true);
			}

		} else {
			dshot_cancel_transfers(t);

			if (t->bdshot_enabled) {
				bdshot_restore_outputs(t);
			}

			for (uint8_t sc = 0; sc < t->num_sub_ch; sc++) {
				uint8_t ch_idx = s_sub_ch_cmp_start[sc];

				dshot_set_output(t, sc, false);

				pwm_update_raw_cmp_edge_aligned(t->pwm,
					(uint8_t)(ch_idx + 1), 0);
			}

			pwm_issue_shadow_register_lock_event(t->pwm);
		}
	}

	return 0;
}


int up_bdshot_num_erpm_ready(void)
{
	int num_ready = 0;

	for (unsigned ch = 0; ch < DSHOT_MAX_CHANNELS; ch++) {
		if (dshot_channels[ch].initialized && dshot_channels[ch].erpm_ready) {
			num_ready++;
		}
	}

	return num_ready;
}

int up_bdshot_get_erpm(uint8_t channel, int *erpm)
{
	if (channel >= DSHOT_MAX_CHANNELS || !dshot_channels[channel].initialized) {
		return -1;
	}

	uint8_t timer_index = timer_io_channels[channel].timer_index;

	if (!dshot_timers[timer_index].bdshot_enabled) {
		return -1;
	}

	/* Do not hand out a value that was not produced by a frame since the
	 * last read: the upper layer compares a global ready count against the
	 * number of active motors, so a not-ready channel must fail here. */
	if (!dshot_channels[channel].erpm_ready) {
		return -1;
	}

	bool valid = dshot_channels[channel].erpm_valid;
	dshot_channels[channel].erpm_ready = false;

	/* A rejected frame must not be published as a valid 0 eRPM. */
	if (!valid) {
		return -1;
	}

	*erpm = dshot_channels[channel].erpm;

	return 0;
}

int up_bdshot_channel_status(uint8_t channel)
{
	if (channel >= DSHOT_MAX_CHANNELS || !dshot_channels[channel].initialized) {
		return 0;
	}

	if (!dshot_timers[timer_io_channels[channel].timer_index].bdshot_enabled) {
		return 0;
	}

	if (dshot_channels[channel].last_ok_us == 0) {
		return 0;
	}

	return (hrt_absolute_time() - dshot_channels[channel].last_ok_us) < DSHOT_BD_ONLINE_TIMEOUT_US ? 1 : 0;
}

void up_bdshot_status(void)
{
#if DSHOT_BD_RX_ERROR_STATS
	bdshot_rx_stats_t stats[DSHOT_MAX_CHANNELS];
	irqstate_t flags = px4_enter_critical_section();

	/* Start the next measurement interval before logging, so frames received
	 * while printing belong to the next status read and cannot be lost. */
	for (unsigned ch = 0; ch < DSHOT_MAX_CHANNELS; ch++) {
		stats[ch] = dshot_channels[ch].rx_stats;
		dshot_channels[ch].rx_stats.frames = 0;
		dshot_channels[ch].rx_stats.errors = 0;
	}

	px4_leave_critical_section(flags);
#endif

	PX4_INFO("dshot driver stats:");

	if (s_bdshot_enabled) {
		PX4_INFO("Bidirectional DShot enabled");
#if DSHOT_BD_RX_ERROR_STATS
		PX4_INFO("RX error rates since last status; counters reset for next interval");
#endif
	}

	for (uint8_t timer_index = 0; timer_index < MAX_IO_TIMERS; timer_index++) {
		const dshot_timer_t *t = &dshot_timers[timer_index];

		if (t->num_sub_ch == 0) {
			continue;
		}

		PX4_INFO("Timer %u: %u channel(s)%s", timer_index, t->num_sub_ch,
			 t->bdshot_enabled ? ", bidirectional" : "");

		for (uint8_t sc = 0; sc < t->num_sub_ch; sc++) {
			uint8_t px4_ch = t->px4_ch_ofs[sc];

			if (px4_ch >= DSHOT_MAX_CHANNELS || !dshot_channels[px4_ch].initialized) {
				continue;
			}

			PX4_INFO("  Motor %u: erpm %ld, %s", px4_ch,
				 (long)dshot_channels[px4_ch].erpm,
				 up_bdshot_channel_status(px4_ch) ? "online" : "no reply");

#if DSHOT_BD_RX_ERROR_STATS
			if (t->bdshot_enabled) {
				const bdshot_rx_stats_t *rx = &stats[px4_ch];

				if (rx->frames != 0u) {
					/* Integer arithmetic keeps floating point out of status.
					 * Units are 0.001 percent; round to the nearest unit. */
					uint32_t rate = (uint32_t)(((uint64_t)rx->errors * 100000u + rx->frames / 2u) / rx->frames);
					PX4_INFO("    RX: frames %lu, errors %lu, error rate %lu.%03lu%%",
						 (unsigned long)rx->frames, (unsigned long)rx->errors,
						 (unsigned long)(rate / 1000u), (unsigned long)(rate % 1000u));

				} else {
					PX4_INFO("    RX: frames 0, errors 0, error rate N/A (no samples)");
				}
			}
#endif
		}
	}
}
