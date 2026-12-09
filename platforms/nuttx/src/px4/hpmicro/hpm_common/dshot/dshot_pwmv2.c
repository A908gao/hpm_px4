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

/**
 * @file dshot_pwmv2.c
 * PWMv2/DMAv2 hardware port of dshot_pwmv1.c. Bidirectional TX completes in the
 * DMA callback while GPIO oversampling captures the telemetry reply.
 * Initialization policy, telemetry validation and public status semantics
 * follow the PWMv1 driver.
 */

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
#include "hpm_soc.h"
#include "hpm_misc.h"
#include "hpm_pwmv2_drv.h"
#include "hpm_trgm_drv.h"
#include "hpm_clock_drv.h"
#include "hpm_gptmr_drv.h"
#include "hpm_gpio_drv.h"
#include "hpm_gpiom_drv.h"

#ifndef HPMSOC_HAS_HPMSDK_DMAV2
#define HPMSOC_HAS_HPMSDK_DMAV2
#endif
#include "hpm_dma_mgr.h"

#define DSHOT_FRAME_BITS            16u
#define DSHOT_THROTTLE_POSITION     5u
#define DSHOT_TELEMETRY_POSITION    4u
#define NIBBLES_SIZE                4u
#define DSHOT_NUMBER_OF_NIBBLES     3u
/* Same leading guard + data + two trailing guards as PWMv1. */
#define DSHOT_BUFFER_SIZE           (DSHOT_FRAME_BITS + 3u)
#define DSHOT_MAX_CHANNELS          MAX_TIMER_IO_CHANNELS
#define DSHOT_MAX_CH_PER_TIMER      4u
#define DSHOT_TELEMETRY_BITS        21u
#define DSHOT_TELEMETRY_GCR_NIBBLES 4u
#define DSHOT_BD_OVERSAMPLE_RATIO   6u
#define DSHOT_MAX_START_CANDIDATES  1u   /* single frame start: no multi-start search */
#define DSHOT_BD_SAMPLE_WINDOW_US   80u
#define DSHOT_BD_RX_BUF_SIZE        1024u
#define DSHOT_BD_DEADTIME_US        35u
#define DSHOT_BD_ONLINE_TIMEOUT_US  100000u

#define DSHOT_BD_TX_TIMEOUT_US      15u
#define DSHOT_DMA_ABORT_POLL_LIMIT  1000u
#define DSHOT_RX_STOP_POLL_LIMIT    32u

/* Optional RX frame/error counters and error-rate reporting. */
#ifndef DSHOT_BD_RX_ERROR_STATS
#define DSHOT_BD_RX_ERROR_STATS     1
#endif

/* One FIXBURST DMA channel writes all four falling-edge shadow slots.
 * CMP16 triggers near the start of each period; reload latches the values
 * on the next period. CNT_BURST=N runs N+1 periods, absorbing that pipeline
 * delay. At the final DMA completion the first trailing guard is active. */
#define DSHOT_V2_BURST_WORDS        4u
#define DSHOT_V2_DMA_WORDS          (DSHOT_BUFFER_SIZE * DSHOT_V2_BURST_WORDS)
#define DSHOT_V2_CNT_BURST          DSHOT_BUFFER_SIZE
#define DSHOT_V2_DMA_CHN            pwm_dma_0
#define DSHOT_V2_OUTPUT_CHANNELS    8u
#define DSHOT_V2_TRIG_CMP           16u
#define DSHOT_V2_TRIG_SHADOW        20u
#define DSHOT_V2_TRIG_CMP_VALUE     8u
#define DSHOT_V2_RISING_SHADOW_BASE DSHOT_V2_BURST_WORDS
#define DSHOT_RELOAD_SHADOW_INDEX   PWMV2_SHADOW_VAL_22

typedef enum {
	DSHOT_DECODE_OK = 0,
	DSHOT_DECODE_GCR,
	DSHOT_DECODE_CRC,
	DSHOT_DECODE_SHORT,
	DSHOT_DECODE_GAP,
} dshot_decode_result_t;

typedef struct {
	uint32_t pwm_freq_KHz;
	uint32_t t0h_ns;
	uint32_t t1h_ns;
	uint32_t sample_window_us;
} dshot_freq_duty_list;

static dshot_freq_duty_list dshot_freq_duty_ctx[4] = {
	{150, 2500, 5000, 330u},
	{300, 1250, 2500, 220u},
	{600, 625, 1250, 170u},
	{1200, 313, 625, 110u},
};

typedef struct {
	volatile uint32_t *oe_clear;
	uint32_t oe_mask;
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
	bool initialized;
	uint16_t frame_data;
	bool tx_pending;
	int32_t erpm;
	bool erpm_ready;
	bool erpm_valid;
	hrt_abstime last_ok_us;
#if DSHOT_BD_RX_ERROR_STATS
	bdshot_rx_stats_t rx_stats; /* final decode results since the last status read */
#endif
} dshot_channel_t;

typedef struct {
	PWMV2_Type *pwm;
	TRGM_Type *trgm;
	uint32_t clk_freq;
	uint32_t reload;
	uint32_t t0h;
	uint32_t t1h;
	bool configured;
	uint8_t num_sub_ch;
	uint32_t px4_ch_mask;
	uint8_t px4_ch_ofs[DSHOT_MAX_CH_PER_TIMER];
	/* Unlike PWMv1, one DMA completion represents all active lanes. */
	dma_resource_t dma_res;
	dma_channel_config_t dma_cfg;
	uint32_t tx_src_addr;
	uint32_t tx_dst_addr;
	uint32_t tx_transize;
	uint32_t tx_chanreqctrl;
	uint32_t tx_ctrl;
	uint8_t tx_trgm_dma_out;
	uint8_t tx_dmamux_src;
#if defined(HPM_IP_FEATURE_DMAV2_BYTE_ORDER_SWAP) && (HPM_IP_FEATURE_DMAV2_BYTE_ORDER_SWAP == 1)
	uint32_t tx_swap_table;
#endif
	bool dma_allocated;
	bool sem_initialized;
	sem_t dma_sem;
	volatile uint8_t active_sub_mask;
	bool timer_claimed;
	bool bdshot_enabled;
	volatile bool rx_active;
	uint32_t dshot_freq;
	volatile hrt_abstime dir_switch_time;
	volatile hrt_abstime tx_start_time;
	volatile uint8_t rx_buf_idx;
	uint8_t rx_decode_buf;
	uint32_t rx_decode_count;
	bool rx_decode_pending;
	GPTMR_Type *sample_gptmr;
	uint8_t sample_gptmr_ch;
	uint8_t sample_dmamux_src;
	uint32_t bd_sample_ticks;
	uint32_t bd_samples_per_bit;
	uint32_t bd_samples_per_bit_q8;
	uint32_t bd_rx_count;
	dma_resource_t sample_dma;
	dma_channel_config_t sample_cfg;
	bool sample_abort_pending;
	volatile bool sample_dma_terminated;
	GPIO_Type *rx_gpio;
	uint8_t rx_port;
	uint8_t rx_pin_bit[DSHOT_MAX_CH_PER_TIMER];
	bdshot_pin_release_t release[DSHOT_MAX_CH_PER_TIMER];
	uint32_t sample_src_addr;
	uint32_t sample_dst_addr;
	uint32_t sample_transize;
	uint32_t sample_chanreqctrl;
	uint32_t sample_ctrl;
} dshot_timer_t;

static dshot_channel_t dshot_channels[DSHOT_MAX_CHANNELS];

/* The context is CPU/ISR-only. DMA accesses the separate TX/RX buffers via
 * core_local_mem_to_sys_address(). Use DLM on the validated HPM6E80 path;
 * other PWMv2 targets retain their original buffer placement. */
#if defined(CONFIG_ARCH_CHIP_HPM6E80_SDK)
#define DSHOT_STATE_SECTION ".fast_ram.bss"
#define DSHOT_TX_SECTION    ".fast_ram.bss"
#define DSHOT_RX_SECTION    ".fast_ram.bss"
#else
#define DSHOT_STATE_SECTION ".noncacheable.bss"
#define DSHOT_TX_SECTION    ".ahb_sram"
#define DSHOT_RX_SECTION    ".ahb_sram"
#endif

ATTR_PLACE_AT_WITH_ALIGNMENT(DSHOT_STATE_SECTION, 8) dshot_timer_t dshot_timers[MAX_IO_TIMERS];
static uint32_t s_dma_buf[MAX_IO_TIMERS][DSHOT_V2_DMA_WORDS]
	__attribute__((section(DSHOT_TX_SECTION), aligned(32)));

static uint32_t s_rx_sample_buf[MAX_IO_TIMERS][2][DSHOT_BD_RX_BUF_SIZE]
	__attribute__((section(DSHOT_RX_SECTION), aligned(32)));

/* Match PWMv1: explicit DLM lookup data avoids a compiler-generated switch
 * table in XIP Flash. Startup copies .fast_ram.init.* from its Flash image. */
#define DSHOT_CONST_STORAGE __attribute__((section(".fast_ram.init.dshot"), aligned(8)))
static const uint8_t s_bdshot_gcr_nibbles[32] DSHOT_CONST_STORAGE = {
	0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff,
	0xff, 0x09, 0x0a, 0x0b, 0xff, 0x0d, 0x0e, 0x0f,
	0xff, 0xff, 0x02, 0x03, 0xff, 0x05, 0x06, 0x07,
	0xff, 0x00, 0x08, 0x01, 0xff, 0x04, 0x0c, 0xff,
};

static bool s_bdshot_enabled;
static void dshot_timer_deinit(uint8_t timer_index);
static int dshot_timer_init(uint8_t timer_index, unsigned dshot_freq);
static uint8_t dshot_cancel_transfers(dshot_timer_t *t);
static void bdshot_sample_dma_terminal(DMA_Type *base, uint32_t channel, void *arg);

static int dshot_pwm_index(PWMV2_Type *pwm)
{
	if (pwm == HPM_PWM0) { return 0; }
	if (pwm == HPM_PWM1) { return 1; }
#ifdef HPM_PWM2
	if (pwm == HPM_PWM2) { return 2; }
#endif
#ifdef HPM_PWM3
	if (pwm == HPM_PWM3) { return 3; }
#endif
	return -1;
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

	/* The SDK writes reload - 1; pass the full period, just like PWMv1. */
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

	uint32_t frame_samples = (uint32_t)(((uint64_t)DSHOT_TELEMETRY_BITS * samples_per_bit_q8) >> 8);

	if (frame_samples == 0u || (uint64_t)sample_count + 1u < (uint64_t)edge_time[0] + frame_samples) {
		if (fail_reason) {
			*fail_reason = DSHOT_DECODE_SHORT;
		}

		return 0;
	}

	/* The append paths below cap the accumulated frame at 21 bits. */
	uint32_t value = 0;
	uint32_t shifted = 0;
	uint32_t prev = edge_time[0];
	uint8_t cur = 1;

	/* Only decode the validated start. Never repair CRC by shifting windows. */
	for (uint16_t i = 1; i < edge_count; i++) {
		if (shifted >= DSHOT_TELEMETRY_BITS) {
			break;
		}

		uint32_t delta = edge_time[i] - prev;
		uint32_t numerator = (delta << 8) + samples_per_bit_q8 / 2u;
		uint32_t bits = numerator / samples_per_bit_q8;

		if (shifted + bits > DSHOT_TELEMETRY_BITS) {
			uint32_t need = DSHOT_TELEMETRY_BITS - shifted;

			value = (value << need) | (cur ? ((1u << need) - 1u) : 0u);

			shifted = DSHOT_TELEMETRY_BITS;
			break;
		}

		if (bits > 8) {
			if (fail_reason) {
				*fail_reason = DSHOT_DECODE_GAP;
			}

			return 0;
		}

		if (((uint64_t)(delta << 8)) * 2u < (uint64_t)samples_per_bit_q8) {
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
	uint8_t start_count;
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
		bool record_edges;
		uint8_t lvl;
		bool pending_edge;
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

	t->sample_gptmr = (GPTMR_Type *)bdshot_sample_timers[timer_index].sample_gptmr_base;
	t->sample_gptmr_ch = bdshot_sample_timers[timer_index].sample_gptmr_ch;
	t->sample_dmamux_src = bdshot_sample_timers[timer_index].dmamux_src;
	GPIO_Type *ref_gpio = NULL;
	uint8_t ref_port = 0xFFu;
	bool ref_set = false;

	for (uint8_t sc = 0; sc < t->num_sub_ch; sc++) {
		uint8_t px4_ch = t->px4_ch_ofs[sc];
		GPIO_Type *gpio_ptr;
		uint8_t port;
		dshot_gpio_split(timer_io_channels[px4_ch].gpio_out, &gpio_ptr, &port);

		if (!ref_set) {
			ref_gpio = gpio_ptr;
			ref_port = port;
			ref_set = true;

		} else if (gpio_ptr != ref_gpio || port != ref_port) {
			PX4_ERR("DShot BD: timer %u motor %u on different GPIO port, oversampling needs a single port",
				timer_index, px4_ch);
			return -1;
		}

		t->rx_pin_bit[sc] = (uint8_t)((timer_io_channels[px4_ch].gpio_out & GPIO_PIN_MASK) >> GPIO_PIN_SHIFT);
		bdshot_pin_release_t *r = &t->release[sc];
		uint8_t pin = t->rx_pin_bit[sc];
		r->oe_clear = &gpio_ptr->OE[port].CLEAR;
		r->oe_mask = 1u << pin;
		r->func_ctl = &HPM_IOC->PAD[port * 32u + pin].FUNC_CTL;
		r->gpiom_assign = &HPM_GPIOM->ASSIGN[port].PIN[pin];

		/* Configure the same output/pad state formerly rebuilt every frame,
		 * including RX hysteresis, then cache the mux fields changed by RX.
		 * PAD_CTL is not modified by bdshot_switch_to_input(). */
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
	uint32_t actual_sample_freq = gptmr_clk / t->bd_sample_ticks;
	t->bd_samples_per_bit = (actual_sample_freq + reply_freq / 2u) / reply_freq;

	if (t->bd_samples_per_bit == 0u) {
		t->bd_samples_per_bit = 1u;
	}

	uint64_t sppb_q8_64 = ((uint64_t)gptmr_clk << 8)
			      / ((uint64_t)t->bd_sample_ticks * reply_freq);
	t->bd_samples_per_bit_q8 = (uint32_t)sppb_q8_64;

	if (t->bd_samples_per_bit_q8 == 0u) {
		t->bd_samples_per_bit_q8 = t->bd_samples_per_bit << 8;
	}

	gptmr_channel_config_t gptmr_cfg;
	gptmr_channel_get_default_config(t->sample_gptmr, &gptmr_cfg);
	gptmr_cfg.mode = gptmr_work_mode_no_capture;
	gptmr_cfg.dma_request_event = gptmr_dma_request_on_reload;
	gptmr_cfg.reload = t->bd_sample_ticks;
	gptmr_channel_config(t->sample_gptmr, t->sample_gptmr_ch, &gptmr_cfg, false);

	if (status_success != dma_mgr_request_specified_resource(&t->sample_dma, HPM_HDMA)) {
		PX4_ERR("DShot: timer %u: sample dma request failed", timer_index);
		return -1;
	}

	dmamux_config(HPM_DMAMUX, DMA_SOC_CHN_TO_DMAMUX_CHN(t->sample_dma.base, t->sample_dma.channel),
		      t->sample_dmamux_src, true);
	dma_channel_config_t *cfg = &t->sample_cfg;
	dma_default_channel_config(t->sample_dma.base, cfg);
	cfg->priority = DMA_CHANNEL_PRIORITY_HIGH;
	cfg->src_addr = core_local_mem_to_sys_address(0, (uint32_t)&t->rx_gpio->DI[t->rx_port].VALUE);
	cfg->src_width = DMA_TRANSFER_WIDTH_WORD;
	cfg->src_mode = DMA_HANDSHAKE_MODE_HANDSHAKE;
	cfg->src_addr_ctrl = DMA_ADDRESS_CONTROL_FIXED;
	cfg->src_burst_size = DMA_NUM_TRANSFER_PER_BURST_1T;
	cfg->dst_addr = core_local_mem_to_sys_address(0, (uint32_t)&s_rx_sample_buf[timer_index][0][0]);
	cfg->dst_width = DMA_TRANSFER_WIDTH_WORD;
	cfg->dst_addr_ctrl = DMA_ADDRESS_CONTROL_INCREMENT;
	cfg->dst_mode = DMA_HANDSHAKE_MODE_NORMAL;
	cfg->linked_ptr = 0;
	cfg->size_in_byte = t->bd_rx_count * sizeof(uint32_t);
	/* Keep normal RX completion and half-transfer IRQs masked. */
	cfg->interrupt_mask = DMA_INTERRUPT_MASK_ALL & ~(DMA_INTERRUPT_MASK_ABORT | DMA_INTERRUPT_MASK_ERROR);
	dma_mgr_install_chn_tc_callback(&t->sample_dma, bdshot_sample_dma_terminal, t);
	dma_mgr_install_chn_abort_callback(&t->sample_dma, bdshot_sample_dma_terminal, t);
	dma_mgr_install_chn_error_callback(&t->sample_dma, bdshot_sample_dma_terminal, t);

	/* DMAv2 has separate LLPOINTER and CHANREQCTRL registers. */
	if (status_success != dma_setup_channel(t->sample_dma.base, t->sample_dma.channel, cfg, false)) {
		PX4_ERR("DShot: timer %u: sample dma setup failed", timer_index);
		return -1;
	}

	uint8_t ch = t->sample_dma.channel;
	t->sample_src_addr = cfg->src_addr;
	t->sample_dst_addr = cfg->dst_addr;
	t->sample_transize = cfg->size_in_byte >> cfg->src_width;
	t->sample_chanreqctrl = DMAV2_CHCTRL_CHANREQCTRL_SRCREQSEL_SET(ch)
			       | DMAV2_CHCTRL_CHANREQCTRL_DSTREQSEL_SET(ch);
	t->sample_ctrl = DMAV2_CHCTRL_CTRL_INFINITELOOP_SET(0)
			 | DMAV2_CHCTRL_CTRL_HANDSHAKEOPT_SET(cfg->handshake_opt)
			 | DMAV2_CHCTRL_CTRL_BURSTOPT_SET(cfg->burst_opt)
			 | DMAV2_CHCTRL_CTRL_PRIORITY_SET(cfg->priority)
			 | DMAV2_CHCTRL_CTRL_SRCBURSTSIZE_SET(cfg->src_burst_size)
			 | DMAV2_CHCTRL_CTRL_SRCWIDTH_SET(cfg->src_width)
			 | DMAV2_CHCTRL_CTRL_DSTWIDTH_SET(cfg->dst_width)
			 | DMAV2_CHCTRL_CTRL_SRCMODE_SET(cfg->src_mode)
			 | DMAV2_CHCTRL_CTRL_DSTMODE_SET(cfg->dst_mode)
			 | DMAV2_CHCTRL_CTRL_SRCADDRCTRL_SET(cfg->src_addr_ctrl)
			 | DMAV2_CHCTRL_CTRL_DSTADDRCTRL_SET(cfg->dst_addr_ctrl)
			 | DMAV2_CHCTRL_CTRL_SRC_FIXBURST_SET(cfg->en_src_burst_in_fixed_trans)
			 | DMAV2_CHCTRL_CTRL_DST_FIXBURST_SET(cfg->en_dst_burst_in_fixed_trans)
			 | cfg->interrupt_mask
			 | DMAV2_CHCTRL_CTRL_ENABLE_MASK;
	t->bdshot_enabled = true;
	t->rx_active = false;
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
	uint8_t ch = t->sample_dma.channel;
	base->CHCTRL[ch].SRCADDR = t->sample_src_addr;
	base->CHCTRL[ch].DSTADDR = t->sample_dst_addr
				 + (uint32_t)t->rx_buf_idx * (DSHOT_BD_RX_BUF_SIZE * sizeof(uint32_t));
	base->CHCTRL[ch].TRANSIZE = t->sample_transize;
	base->CHCTRL[ch].LLPOINTER = 0;
	base->CHCTRL[ch].CHANREQCTRL = t->sample_chanreqctrl;
	dma_clear_transfer_status(base, ch);
	base->CHCTRL[ch].CTRL = t->sample_ctrl;
	t->sample_abort_pending = false;
	t->sample_dma_terminated = false;
	px4_leave_critical_section(flags);
}

static void dshot_arm_tx_dma(dshot_timer_t *t)
{
	DMA_Type *base = t->dma_res.base;
	uint8_t ch = t->dma_res.channel;
	/* PWM requests are disabled by the caller. Reload the same register
	 * image validated by the SDK at init, with TC IRQ enabled in CTRL. */
	base->CHCTRL[ch].SRCADDR = t->tx_src_addr;
	base->CHCTRL[ch].DSTADDR = t->tx_dst_addr;
	base->CHCTRL[ch].TRANSIZE = t->tx_transize;
	base->CHCTRL[ch].LLPOINTER = 0;
	base->CHCTRL[ch].CHANREQCTRL = t->tx_chanreqctrl;
#if defined(HPM_IP_FEATURE_DMAV2_BYTE_ORDER_SWAP) && (HPM_IP_FEATURE_DMAV2_BYTE_ORDER_SWAP == 1)
	base->CHCTRL[ch].SWAPTABLE = t->tx_swap_table;
#endif
	dma_clear_transfer_status(base, ch);
	/* Publish the completed frame before DMA can read it from DLM.
	 * reset_pwm_counter() fences before packing, not after these writes. */
	fencerw();
	base->CHCTRL[ch].CTRL = t->tx_ctrl;
}

static void dshot_abort_enabled_dma(DMA_Type *base, uint8_t channel)
{
	/* CHABORT is write-only. Never read/modify/write it or request an abort
	 * for a channel that is already disabled. */
	uint32_t mask = (1u << channel) & base->CHEN;

	if (mask != 0u) {
		base->CHABORT = DMAV2_CHABORT_CHABORT_SET(mask);
		fencerw();
	}
}

/* Cancellation only, not the normal asynchronous RX finish path. Keep the
 * request source running while waiting for abort. Bound the polling and use
 * the SDK channel-disable operation if abort has not finished in that time. */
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
	t->rx_active = true;
}

static void bdshot_restore_outputs(dshot_timer_t *t)
{
	irqstate_t flags = px4_enter_critical_section();

	for (uint8_t sc = 0; sc < t->num_sub_ch; sc++) {
		const bdshot_pin_release_t *r = &t->release[sc];
		/* Match hpm_config_gpio(): restore controller selection before PWM
		 * muxing, without overwriting the other GPIOM assignment fields.
		 * GPIO OE stays cleared: PWM is driven through the alternate mux. */
		*r->gpiom_assign = (*r->gpiom_assign & ~GPIOM_ASSIGN_PIN_SELECT_MASK) | r->output_pin_select;
		*r->func_ctl = r->output_func_ctl;
	}

	px4_leave_critical_section(flags);
}

/* Check ownership before touching either TX data or the current RX buffer.
 * An early trigger is deferred; a missed TC uses the bounded cancel path. */
static bool bdshot_prepare_async_frame(dshot_timer_t *t)
{
	irqstate_t flags = px4_enter_critical_section();

	if (t->active_sub_mask != 0u) {
		uint32_t frame_tx_us = ((DSHOT_V2_CNT_BURST + 1u) * 1000000u) / t->dshot_freq;

		if (hrt_absolute_time() - t->tx_start_time < frame_tx_us + DSHOT_BD_TX_TIMEOUT_US) {
			px4_leave_critical_section(flags);
			return false;
		}

		/* Mute pins before draining DMA, so recovery clocks cannot transmit
		 * another throttle pulse. Preserve output enables for the next frame;
		 * cancel on disarm/deinit deliberately does not restore them. */
		uint8_t output_mask = dshot_cancel_transfers(t);
		bdshot_restore_outputs(t);

		for (uint8_t sc = 0; sc < t->num_sub_ch; sc++) {
			if (output_mask & (1u << sc)) {
				pwmv2_channel_enable_output(t->pwm,
					(pwm_channel_t)timer_io_channels[t->px4_ch_ofs[sc]].timer_channel);
			}
		}

		px4_leave_critical_section(flags);
		return false;
	}

	bool rx_active = t->rx_active;
	px4_leave_critical_section(flags);

	/* A completed/aborted channel must have relinquished the buffer before
	 * register images are rewritten. CHABORT itself is asynchronous. */
	if (!rx_active && (dma_channel_is_enable(t->dma_res.base, t->dma_res.channel)
			   || dma_channel_is_enable(t->sample_dma.base, t->sample_dma.channel))) {
		return false;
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
	irqstate_t read_flags = px4_enter_critical_section();
	hrt_abstime dir_switch_time = t->dir_switch_time;
	px4_leave_critical_section(read_flags);

	if ((hrt_absolute_time() - dir_switch_time) < deadtime) {
		/* Keep the pending reply intact when the caller arrives too early. */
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
	uint32_t written = (dst_addr >= buf_base) ? (dst_addr - buf_base) / 4u : 0u;

	if (written > t->bd_rx_count) {
		written = t->bd_rx_count;
	}

	t->rx_decode_buf = t->rx_buf_idx;
	t->rx_decode_count = written;
	t->rx_decode_pending = true;
	t->rx_active = false;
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

	if (tmr->dma_res.base != ptr || tmr->dma_res.channel != channel) {
		return;
	}

	/* A FIXBURST transfer completes all active lanes together. */
	if (tmr->bdshot_enabled) {
		if (!tmr->rx_active) {
			bdshot_switch_to_input(tmr);
		}

		/* Finish TX here instead of polling in up_dshot_trigger(). Pin
		 * release and the existing guard delay happen before stopping PWM. */
		pwmv2_disable_dma_at_compare_point(tmr->pwm, DSHOT_V2_DMA_CHN);
		pwmv2_disable_multi_counter_sync(tmr->pwm, 0x0F);
		/* The sample DMA is already armed, but no requests may occur until
		 * all lanes are released. Otherwise TX pulses can become the single
		 * accepted RX start and hide the ESC's actual reply. */
		gptmr_channel_reset_count(tmr->sample_gptmr, tmr->sample_gptmr_ch);
		gptmr_start_counter(tmr->sample_gptmr, tmr->sample_gptmr_ch);
		tmr->active_sub_mask = 0;

	} else {
		pwmv2_disable_multi_counter_sync(tmr->pwm, 0x0F);
		nxsem_post(&tmr->dma_sem);
	}
}

static void reset_pwm_counter(dshot_timer_t *t)
{
	pwmv2_disable_multi_counter_sync(t->pwm, 0x0F);
	pwmv2_reset_multi_counter_sync(t->pwm, 0x0F);
	fencerw();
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

static void dshot_fill_dma_buffer(uint32_t *buf, uint8_t sub_ch, uint16_t frame_data,
				  uint32_t t0h, uint32_t t1h)
{
	uint16_t packet = frame_data;

	/* Data slots are overwritten below; only the leading guard and two
	 * trailing guards need clearing for an active lane. */
	buf[sub_ch] = 0;
	buf[(DSHOT_FRAME_BITS + 1u) * DSHOT_V2_BURST_WORDS + sub_ch] = 0;
	buf[(DSHOT_FRAME_BITS + 2u) * DSHOT_V2_BURST_WORDS + sub_ch] = 0;

	for (uint8_t i = 1; i <= DSHOT_FRAME_BITS; i++) {
		uint32_t raw_cmp = (packet & 0x8000) ? t1h : t0h;
		buf[i * DSHOT_V2_BURST_WORDS + sub_ch] = raw_cmp << 8;
		packet <<= 1;
	}
}

int up_dshot_init(uint32_t channel_mask, unsigned dshot_freq,
		  bool enable_bidirectional_dshot)
{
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
				PX4_ERR("DShot: timer %u has no sample timer for bidirectional mode; refusing configuration", t);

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

		if (timer_io_channels[ch].timer_channel >= DSHOT_V2_OUTPUT_CHANNELS) {
			PX4_ERR("DShot: channel %u has invalid PWMv2 output %u", ch,
				(unsigned)timer_io_channels[ch].timer_channel);
			continue;
		}

		if (io_timer_allocate_channel(ch, IOTimerChanMode_Dshot) != 0) {
			PX4_WARN("DShot: channel %u already in use", ch);
			continue;
		}

		dshot_timer_t *tmr = &dshot_timers[t];

		if (tmr->num_sub_ch >= DSHOT_MAX_CH_PER_TIMER) {
			PX4_ERR("DShot: timer %u: too many channels", t);
			io_timer_unallocate_channel(ch);
			continue;
		}

		uint8_t sub_ch = tmr->num_sub_ch;
		tmr->px4_ch_ofs[sub_ch] = (uint8_t)ch;
		tmr->px4_ch_mask |= (1u << ch);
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
	dshot_timer_t *t = &dshot_timers[timer_index];
	PWMV2_Type *pwm = (PWMV2_Type *)io_timers[timer_index].base;
	TRGM_Type *trgm = (TRGM_Type *)io_timers[timer_index].trgm_base;
	int pwm_idx = dshot_pwm_index(pwm);

	if (pwm_idx < 0) {
		PX4_ERR("DShot: timer %u has unknown PWMv2 instance", timer_index);
		return -1;
	}

	if (io_timer_allocate_timer(timer_index, IOTimerChanMode_Dshot) != 0) {
		PX4_ERR("DShot: timer %u already in use", timer_index);
		return -1;
	}

	t->timer_claimed = true;
	bool bdshot_capable = s_bdshot_enabled;
	t->pwm = pwm;
	t->trgm = trgm != NULL ? trgm : HPM_TRGM0;
	/* Each PWM owns a different TRGM DMA output/MOT request. HPM6E80's
	 * PWM instances share TRGM0, so a single hardcoded slot is not sufficient. */
	t->tx_trgm_dma_out = (uint8_t)(TRGM_DMACFG_0 + pwm_idx);
	t->tx_dmamux_src = (uint8_t)(HPM_DMA_SRC_MOT_0 + pwm_idx);
	t->active_sub_mask = 0;
	t->dshot_freq = dshot_freq;
	clock_add_to_group((clock_name_t)io_timers[timer_index].clock_name, 0);
	t->clk_freq = clock_get_frequency((clock_name_t)io_timers[timer_index].clock_name);

	if (dshot_freq == 0 || t->clk_freq < dshot_freq) {
		PX4_ERR("DShot: timer %u: invalid freq %u Hz (clk %lu Hz)",
			timer_index, dshot_freq, (unsigned long)t->clk_freq);
		return -1;
	}

	t->reload = t->clk_freq / dshot_freq - 1;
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
	pwmv2_disable_multi_counter_sync(pwm, 0x0F);
	reset_pwm_counter(t);
	pwmv2_config_t pwm_cfg = {0};
	pwmv2_get_default_config(&pwm_cfg);
	pwm_cfg.enable_output = true;
	pwm_cfg.force_trigger = pwm_force_none;
	pwm_cfg.dead_zone_in_half_cycle = 0;
	pwm_cfg.invert_output = bdshot_capable;
	pwmv2_shadow_register_unlock(pwm);
	pwmv2_set_shadow_val(pwm, DSHOT_RELOAD_SHADOW_INDEX, t->reload, 0, false);
	pwmv2_set_shadow_val(pwm, DSHOT_V2_TRIG_SHADOW, DSHOT_V2_TRIG_CMP_VALUE, 0, false);

	for (uint8_t c = 0; c < DSHOT_MAX_CH_PER_TIMER; c++) {
		pwmv2_counter_select_data_offset_from_shadow_value(pwm, (pwm_counter_t)c, DSHOT_RELOAD_SHADOW_INDEX);
		pwmv2_set_reload_update_time(pwm, (pwm_counter_t)c, pwm_reload_update_on_shlk);
		pwmv2_set_counter_burst(pwm, (pwm_counter_t)c, DSHOT_V2_CNT_BURST);
	}

	for (uint8_t sc = 0; sc < t->num_sub_ch; sc++) {
		pwmv2_set_shadow_val(pwm, DSHOT_V2_RISING_SHADOW_BASE + sc, 0, 0, false);
		uint8_t px4_ch = t->px4_ch_ofs[sc];
		uint8_t out_pin = timer_io_channels[px4_ch].timer_channel;
		pwmv2_cmp_config_t cmp_cfg[2] = {0};
		cmp_cfg[0].mode = 0;
		cmp_cfg[0].cmp = 0;
		cmp_cfg[0].cmp_source = cmp_value_from_shadow_val;
		cmp_cfg[0].cmp_source_index = DSHOT_V2_RISING_SHADOW_BASE + sc;
		cmp_cfg[0].update_trigger = pwm_shadow_register_update_on_shlk;
		cmp_cfg[1].mode = 0;
		cmp_cfg[1].cmp = 0;
		cmp_cfg[1].cmp_source = cmp_value_from_shadow_val;
		cmp_cfg[1].cmp_source_index = sc;
		cmp_cfg[1].update_trigger = pwm_shadow_register_update_on_reload;

		/* DMA lanes are packed into shadow slots 0..3, but each physical
		 * PWM output is wired to its own CMP pair. Do not use the packed
		 * lane number for the CMP index when the requested mask has gaps. */
		if (status_success != pwmv2_setup_waveform(pwm, (pwm_channel_t)out_pin, &pwm_cfg,
							  (uint8_t)(2u * out_pin), cmp_cfg, 2)) {
			PX4_ERR("DShot: waveform failed timer %u ch %u", timer_index, px4_ch);
			return -1;
		}
	}

	pwmv2_select_cmp_source(pwm, DSHOT_V2_TRIG_CMP, cmp_value_from_shadow_val, DSHOT_V2_TRIG_SHADOW);
	pwmv2_cmp_update_trig_time(pwm, DSHOT_V2_TRIG_CMP, pwm_shadow_register_update_on_shlk);
	pwmv2_cmp_select_counter(pwm, DSHOT_V2_TRIG_CMP, pwm_counter_0);

	for (uint8_t sc = 0; sc < t->num_sub_ch; sc++) {
		uint8_t out_pin = timer_io_channels[t->px4_ch_ofs[sc]].timer_channel;
		pwmv2_force_output(pwm, (pwm_channel_t)out_pin, pwm_force_output_no_force, false);
	}

	pwmv2_shadow_register_unlock(pwm);
	pwmv2_shadow_register_lock(pwm);
	pwmv2_shadow_register_unlock(pwm);

	if (status_success != dma_mgr_request_specified_resource(&t->dma_res, HPM_HDMA)) {
		PX4_ERR("DShot: timer %u: dma resource request failed", timer_index);
		return -1;
	}

	t->dma_allocated = true;
	trgm_dma_request_config(t->trgm, t->tx_trgm_dma_out,
			       (uint8_t)(HPM_TRGM0_DMA_SRC_PWM0_REQ0 + pwm_idx * 4u + (uint8_t)DSHOT_V2_DMA_CHN));
	dmamux_config(HPM_DMAMUX, DMA_SOC_CHN_TO_DMAMUX_CHN(t->dma_res.base, t->dma_res.channel),
		      t->tx_dmamux_src, true);
	dma_channel_config_t *cfg = &t->dma_cfg;
	dma_default_channel_config(t->dma_res.base, cfg);
	cfg->priority = DMA_CHANNEL_PRIORITY_HIGH;
	cfg->src_addr = core_local_mem_to_sys_address(0, (uint32_t)&s_dma_buf[timer_index][0]);
	cfg->src_width = DMA_TRANSFER_WIDTH_WORD;
	cfg->src_mode = DMA_HANDSHAKE_MODE_NORMAL;
	cfg->src_addr_ctrl = DMA_ADDRESS_CONTROL_INCREMENT;
	cfg->burst_opt = DMA_SRC_BURST_OPT_STANDAND_SIZE;
	cfg->src_burst_size = DMA_NUM_TRANSFER_PER_BURST_4T;
	cfg->en_src_burst_in_fixed_trans = false;
	cfg->dst_addr = core_local_mem_to_sys_address(0, (uint32_t)&pwm->SHADOW_VAL[0]);
	cfg->dst_width = DMA_TRANSFER_WIDTH_WORD;
	cfg->dst_mode = DMA_HANDSHAKE_MODE_HANDSHAKE;
	cfg->dst_addr_ctrl = DMA_ADDRESS_CONTROL_INCREMENT;
	cfg->en_dst_burst_in_fixed_trans = true;
	cfg->handshake_opt = DMA_HANDSHAKE_OPT_ONE_BURST;
	cfg->linked_ptr = 0;
	cfg->size_in_byte = DSHOT_V2_DMA_WORDS * sizeof(uint32_t);
	/* Only the TX completion callback is used. Keep HALF/ABORT/ERROR masked;
	 * TC alone is unmasked below, before caching the register image. */
	cfg->interrupt_mask = DMA_INTERRUPT_MASK_ALL;

	/* Validate once and let the SDK construct the hardware-specific image,
	 * including FIXBURST and optional byte-swap fields. Do not start TX. */
	if (status_success != dma_setup_channel(t->dma_res.base, t->dma_res.channel, cfg, false)) {
		PX4_ERR("DShot: timer %u: TX DMA setup failed", timer_index);
		return -1;
	}

	DMA_Type *dma = t->dma_res.base;
	uint8_t dma_ch = t->dma_res.channel;
	dma_enable_channel_interrupt(dma, dma_ch, DMA_INTERRUPT_MASK_TERMINAL_COUNT);
	t->tx_src_addr = dma->CHCTRL[dma_ch].SRCADDR;
	t->tx_dst_addr = dma->CHCTRL[dma_ch].DSTADDR;
	t->tx_transize = dma->CHCTRL[dma_ch].TRANSIZE;
	t->tx_chanreqctrl = dma->CHCTRL[dma_ch].CHANREQCTRL;
	t->tx_ctrl = dma->CHCTRL[dma_ch].CTRL | DMAV2_CHCTRL_CTRL_ENABLE_MASK;
#if defined(HPM_IP_FEATURE_DMAV2_BYTE_ORDER_SWAP) && (HPM_IP_FEATURE_DMAV2_BYTE_ORDER_SWAP == 1)
	t->tx_swap_table = dma->CHCTRL[dma_ch].SWAPTABLE;
#endif

	/* Use the existing DMA manager IRQ, like PWMv1; never replace a shared ISR. */
	dma_mgr_install_chn_tc_callback(&t->dma_res, dshot_dma_tc_callback, t);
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

/* Reject late callbacks and mute outputs first, drain/disable DMA with its
 * request clocks available, then stop those clocks. Return the previous lane
 * enables so TX-timeout recovery can restore only outputs that were enabled.
 * Also used on partial initialization failures: check each resource. */
static uint8_t dshot_cancel_transfers(dshot_timer_t *t)
{
	irqstate_t flags = px4_enter_critical_section();
	t->active_sub_mask = 0;
	uint8_t output_mask = 0;

	if (t->pwm != NULL) {
		for (uint8_t sc = 0; sc < t->num_sub_ch; sc++) {
			pwm_channel_t output = (pwm_channel_t)timer_io_channels[t->px4_ch_ofs[sc]].timer_channel;

			if (t->pwm->PWM[output].CFG1 & PWMV2_PWM_CFG1_HIGHZ_EN_N_MASK) {
				output_mask |= 1u << sc;
			}

			pwmv2_channel_disable_output(t->pwm, output);
		}
	}

	if (t->dma_allocated && t->dma_res.base != NULL) {
		if (t->pwm != NULL && dma_channel_is_enable(t->dma_res.base, t->dma_res.channel)) {
			pwmv2_enable_dma_at_compare_point(t->pwm, DSHOT_V2_DMA_CHN, DSHOT_V2_TRIG_CMP);
			pwmv2_enable_counter(t->pwm, pwm_counter_0);
		}

		dshot_stop_dma(t->dma_res.base, t->dma_res.channel, false);
	}

	if (t->pwm != NULL) {
		pwmv2_disable_dma_at_compare_point(t->pwm, DSHOT_V2_DMA_CHN);
		pwmv2_disable_multi_counter_sync(t->pwm, 0x0F);
	}

	if (t->sample_dma.base != NULL) {
		/* RX DMA is armed before TX starts. On a missed TX callback GPTMR
		 * may never have started; supply requests for that cancellation too. */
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

	if (t->pwm != NULL) {
		pwmv2_disable_multi_counter_sync(t->pwm, 0x0F);
	}

	for (uint8_t sc = 0; sc < t->num_sub_ch; sc++) {
		uint8_t px4_ch = t->px4_ch_ofs[sc];

		if (t->pwm != NULL) {
			pwmv2_channel_disable_output(t->pwm, (pwm_channel_t)timer_io_channels[px4_ch].timer_channel);
			pwmv2_set_shadow_val(t->pwm, sc, 0, 0, false);
		}

		px4_arch_unconfiggpio(timer_io_channels[px4_ch].gpio_out);
	}

	if (t->pwm != NULL) {
		pwmv2_shadow_register_lock(t->pwm);
		pwmv2_shadow_register_unlock(t->pwm);
	}

	if (t->sem_initialized) {
		nxsem_destroy(&t->dma_sem);
		t->sem_initialized = false;
	}

	if (t->pwm != NULL) {
		pwmv2_disable_dma_at_compare_point(t->pwm, DSHOT_V2_DMA_CHN);
	}

	if (t->dma_allocated) {
		if (t->dma_res.base) {
			dmamux_config(HPM_DMAMUX, DMA_SOC_CHN_TO_DMAMUX_CHN(t->dma_res.base, t->dma_res.channel),
				      t->tx_dmamux_src, false);
			dma_mgr_release_resource(&t->dma_res);
		}

		t->dma_allocated = false;
	}

	if (t->sample_dma.base != NULL) {
		dmamux_config(HPM_DMAMUX, DMA_SOC_CHN_TO_DMAMUX_CHN(t->sample_dma.base, t->sample_dma.channel),
			      t->sample_dmamux_src, false);
		dma_mgr_release_resource(&t->sample_dma);
		t->sample_dma.base = NULL;

		if (t->sample_gptmr != NULL) {
			gptmr_stop_counter(t->sample_gptmr, t->sample_gptmr_ch);
		}

		t->bdshot_enabled = false;
	}

	/* Keep the IO claims until all hardware/pin cleanup is complete. After
	 * release, invalidate handles so a repeated deinit cannot stop a timer
	 * that has since been allocated to another driver. */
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
	t->dma_res.base = NULL;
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
	/* Bidirectional eRPM is selected by the inverted checksum. Preserve the
	 * independent UART telemetry request chosen by the upper-layer scheduler. */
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

		/* Bidirectional TC never posts this semaphore. It belongs solely
		 * to the synchronous unidirectional completion path. */
		if (!t->bdshot_enabled) {
			while (nxsem_trywait(&t->dma_sem) == 0) {
			}
		}

		/* Disable the PWMv2 request source before re-arming its shared DMA. */
		pwmv2_disable_dma_at_compare_point(t->pwm, DSHOT_V2_DMA_CHN);

		if (t->bdshot_enabled) {
			t->rx_buf_idx ^= 1u;
			bdshot_arm_sample_dma(t);
		}

		t->active_sub_mask = tx_mask;
		/* reset_pwm_counter() already stops the counters before reset. */
		reset_pwm_counter(t);
		pwmv2_shadow_register_unlock(t->pwm);

		/* FIXBURST always writes four slots. Unselected lanes must remain idle. */
		uint32_t *buf = s_dma_buf[timer_index];

		for (uint8_t sc = 0; sc < DSHOT_V2_BURST_WORDS; sc++) {
			if (sc >= t->num_sub_ch || !(tx_mask & (1u << sc))) {
				/* Clear every slot, including stale data from an earlier
				 * frame, for inactive and unconfigured hardware lanes. */
				for (uint8_t i = 0; i < DSHOT_BUFFER_SIZE; i++) {
					buf[i * DSHOT_V2_BURST_WORDS + sc] = 0;
				}

				continue;
			}

			uint8_t px4_ch = t->px4_ch_ofs[sc];
			dshot_fill_dma_buffer(buf, sc,
					      dshot_channels[px4_ch].frame_data, t->t0h, t->t1h);
		}

		dshot_arm_tx_dma(t);
		pwmv2_enable_dma_at_compare_point(t->pwm, DSHOT_V2_DMA_CHN, DSHOT_V2_TRIG_CMP);
		/* Only this call's newly armed timers may start. A deferred timer
		 * can still have an active mask belonging to its preceding TX. */
		start_tmrs[start_count++] = t;
	}

	irqstate_t flags = px4_enter_critical_section();
	hrt_abstime tx_now = hrt_absolute_time();

	for (uint8_t i = 0; i < start_count; i++) {
		/* Counter enable and output start must be atomic on PWMv2. */
		pwmv2_enable_multi_counter_sync(start_tmrs[i]->pwm, 0x0F);
		pwmv2_start_pwm_output_sync(start_tmrs[i]->pwm, 0x0F);

		if (start_tmrs[i]->bdshot_enabled) {
			start_tmrs[i]->dir_switch_time = tx_now;
			start_tmrs[i]->tx_start_time = tx_now;
		}
	}

	px4_leave_critical_section(flags);

	/* Decode the previous capture after starting TX, exactly as on PWMv1.
	 * The DMA manager's TC callback handles the direction switch. Every
	 * pending capture is decoded; the feedback rate follows the output rate. */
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
			dma_mgr_disable_channel(&t->dma_res);
		}

		pwmv2_disable_multi_counter_sync(t->pwm, 0x0F);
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
			/* Async bidirectional PWM starts only with a prepared TX/capture
			 * pair, not with stale DMA state left over from a previous arm. */
			if (!t->bdshot_enabled) {
				irqstate_t flags = px4_enter_critical_section();
				pwmv2_enable_multi_counter_sync(t->pwm, 0x0F);
				pwmv2_start_pwm_output_sync(t->pwm, 0x0F);
				px4_leave_critical_section(flags);
			}

			for (uint8_t sc = 0; sc < t->num_sub_ch; sc++) {
				uint8_t px4_ch = t->px4_ch_ofs[sc];
				pwmv2_channel_enable_output(t->pwm, (pwm_channel_t)timer_io_channels[px4_ch].timer_channel);
			}

		} else {
			dshot_cancel_transfers(t);

			if (t->bdshot_enabled) {
				bdshot_restore_outputs(t);
			}

			for (uint8_t sc = 0; sc < t->num_sub_ch; sc++) {
				uint8_t px4_ch = t->px4_ch_ofs[sc];
				pwmv2_channel_disable_output(t->pwm, (pwm_channel_t)timer_io_channels[px4_ch].timer_channel);
				pwmv2_set_shadow_val(t->pwm, sc, 0, 0, false);
			}

			pwmv2_shadow_register_lock(t->pwm);
			pwmv2_shadow_register_unlock(t->pwm);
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

	if (!dshot_channels[channel].erpm_ready) {
		return -1;
	}

	bool valid = dshot_channels[channel].erpm_valid;
	dshot_channels[channel].erpm_ready = false;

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
	PX4_INFO("DShot driver status:");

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
