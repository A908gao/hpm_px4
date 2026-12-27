/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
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
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 * LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 * CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

/**
 * @file adc.cpp
 *
 * Driver for the HPMicro ADC12 and ADC16.
 *
 * Low-rate oneshot ("bus mode") sampling for things like battery
 * voltage and current sense.  It talks to the SDK ADC drivers
 * directly and bypasses the NuttX ADC driver, the same way the
 * STM32/NXP arch ADC drivers do.
 */

#include <board_config.h>
#include <drivers/drv_adc.h>
#include <drivers/drv_hrt.h>
#include <px4_platform_common/log.h>

#include <errno.h>
#include <stdint.h>

#include <chip.h>
#include <hpm_adc16_drv.h>
#include <hpm_clock_drv.h>

#if defined(CONFIG_ARCH_CHIP_HPM6750_SDK)
#include <hpm_adc12_drv.h>
extern "C" void board_init_adc12_pins(void);

static bool is_adc12(uint32_t base_address)
{
	return base_address == HPM_ADC0_BASE || base_address == HPM_ADC1_BASE || base_address == HPM_ADC2_BASE;
}
#endif

/* Bitmask of configured PX4 channel IDs across the board's ADC inputs. */

static uint32_t configured_channels;
static uint32_t initialized_base;

/* Board hook that muxes the ADC pins as analog inputs (the NuttX ADC driver
 * is not used, so nothing else calls it).
 */
extern "C" void board_init_adc16_pins(void);

static int init_adc(uint32_t base_address)
{
	clock_name_t adc_clock;

	if (base_address == HPM_ADC0_BASE) {
		adc_clock = clock_adc0;
	}
#ifdef HPM_ADC1_BASE
	else if (base_address == HPM_ADC1_BASE) {
		adc_clock = clock_adc1;
	}
#endif
#ifdef HPM_ADC2_BASE
	else if (base_address == HPM_ADC2_BASE) {
		adc_clock = clock_adc2;
	}
#endif
#ifdef HPM_ADC3_BASE
	else if (base_address == HPM_ADC3_BASE) {
		adc_clock = clock_adc3;
	}
#endif
	else {
		return -EINVAL;
	}

	/* Mux the analog pads before enabling the peripheral. */
#if defined(CONFIG_ARCH_CHIP_HPM6750_SDK)
	if (is_adc12(base_address)) {
		board_init_adc12_pins();

	} else
#endif
	{
		board_init_adc16_pins();
	}

	if (clock_set_adc_source(adc_clock, clk_adc_src_ahb0) != status_success) {
		PX4_ERR("ADC clock source configuration failed");
		return -EIO;
	}

	clock_add_to_group(adc_clock, 0);
	const uint32_t adc_source_hz = clock_get_frequency(adc_clock);

	if (adc_source_hz == 0) {
		PX4_ERR("ADC input clock is zero");
		return -EIO;
	}

#if defined(CONFIG_ARCH_CHIP_HPM6750_SDK)
	if (is_adc12(base_address)) {
		adc12_config_t cfg{};
		adc12_get_default_config(&cfg);
		cfg.diff_sel = adc12_sample_signal_single_ended;
		cfg.adc_clk_div = adc12_clock_divider_8;
		return adc12_init(reinterpret_cast<ADC12_Type *>(base_address), &cfg) == status_success ? 0 : -EIO;
	}
#endif

	adc16_config_t cfg;

	adc16_get_default_config(&cfg);
	cfg.res         = adc16_res_16_bits;
	cfg.conv_mode   = adc16_conv_mode_oneshot;
	cfg.adc_clk_div = adc16_clock_divider_4;
	cfg.wait_dis    = true; /* non-blocking bus read, sample() polls VALID */
	cfg.sel_sync_ahb = true;

	if (adc16_init((ADC16_Type *)base_address, &cfg) != status_success) {
		return -EIO;
	}

#if defined(ADC_SOC_BUSMODE_ENABLE_CTRL_SUPPORT) && ADC_SOC_BUSMODE_ENABLE_CTRL_SUPPORT
	adc16_enable_oneshot_mode((ADC16_Type *)base_address);
#endif
	return 0;
}

int px4_arch_adc_init(uint32_t base_address)
{
	if (initialized_base != 0) {
		return initialized_base == base_address ? 0 : -EBUSY;
	}

	int ret = init_adc(base_address);

	if (ret != 0) {
		return ret;
	}

#if defined(BOARD_ADC12_CHANNELS)
	if (base_address == SYSTEM_ADC_BASE && base_address != BOARD_ADC12_BASE) {
		ret = init_adc(BOARD_ADC12_BASE);

		if (ret != 0) {
			return ret;
		}
	}
#endif
#if defined(BOARD_ADC1_CHANNELS)
	if (base_address == SYSTEM_ADC_BASE && base_address != BOARD_ADC1_BASE) {
		ret = init_adc(BOARD_ADC1_BASE);

		if (ret != 0) {
			return ret;
		}
	}
#endif

	configured_channels = 0;
	initialized_base = base_address;
	return 0;
}

void px4_arch_adc_uninit(uint32_t base_address)
{
	/* Nothing to do: leave the ADC clocked, it is only used here */

	(void)base_address;
}

uint32_t px4_arch_adc_sample(uint32_t base_address, unsigned channel)
{
	if (initialized_base == 0 || base_address != initialized_base || channel >= 32) {
		return UINT32_MAX;
	}

	const uint32_t channel_bit = 1u << channel;
#if defined(BOARD_ADC12_CHANNELS)
	if (base_address == SYSTEM_ADC_BASE && (BOARD_ADC12_CHANNELS & channel_bit)) {
		base_address = BOARD_ADC12_BASE;
	}
#endif
#if defined(BOARD_ADC1_CHANNELS)
	if (base_address == SYSTEM_ADC_BASE && (BOARD_ADC1_CHANNELS & channel_bit)) {
		base_address = BOARD_ADC1_BASE;
	}
#endif

#if defined(CONFIG_ARCH_CHIP_HPM6750_SDK)
	const bool adc12 = is_adc12(base_address);

	if (adc12 ? ADC12_IS_CHANNEL_INVALID(channel) : ADC16_IS_CHANNEL_INVALID(channel)) {
#else
	if (ADC16_IS_CHANNEL_INVALID(channel)) {
#endif
		return UINT32_MAX;
	}

	/* Configure the channel on first use */

	if (!(configured_channels & channel_bit)) {
		hpm_stat_t status;
#if defined(CONFIG_ARCH_CHIP_HPM6750_SDK)
		if (adc12) {
			adc12_channel_config_t ch_cfg;
			adc12_get_channel_default_config(&ch_cfg);
			ch_cfg.ch = channel;
			ch_cfg.sample_cycle = 20;
			status = adc12_init_channel(reinterpret_cast<ADC12_Type *>(base_address), &ch_cfg);

		} else
#endif
		{
			adc16_channel_config_t ch_cfg;
			adc16_get_channel_default_config(&ch_cfg);
			ch_cfg.ch = channel;
			ch_cfg.sample_cycle = 20;
			status = adc16_init_channel((ADC16_Type *)base_address, &ch_cfg);
		}

		if (status != status_success) {
			return UINT32_MAX;
		}

		configured_channels |= channel_bit;
	}

	/* In oneshot ("bus") mode, reading BUS_RESULT[ch] triggers a
	 * conversion.  With WAIT_DIS set the read does not stall the bus,
	 * so the first read(s) may report no valid data while the
	 * conversion is still in progress. Bound by elapsed time rather than
	 * ten CPU-speed-dependent reads, which may finish before conversion.
	 */

	uint16_t result = 0;
	const auto read_result = [&]() {
#if defined(CONFIG_ARCH_CHIP_HPM6750_SDK)
		if (adc12) {
			return adc12_get_oneshot_result(reinterpret_cast<ADC12_Type *>(base_address), channel, &result);
		}
#endif
		return adc16_get_oneshot_result((ADC16_Type *)base_address, channel, &result);
	};
	const auto scale_result = [&]() -> uint32_t {
#if defined(CONFIG_ARCH_CHIP_HPM6750_SDK)
		// adc_report has one full count for all channels.
		if (adc12 && !is_adc12(initialized_base)) {
			return static_cast<uint32_t>(result) << 4;
		}
#endif
		return result;
	};

	/* Start/consume the bus-mode conversion before starting its deadline.
	 * If preempted before this MMIO access, no conversion has started yet.
	 * A deadline measured before that access could already have expired
	 * when the first real conversion is only just beginning.
	 */
	if (read_result() == status_success) {
		return scale_result();
	}

	const hrt_abstime started = hrt_absolute_time();

	do {
		if (read_result() == status_success) {
			return scale_result();
		}
	} while (hrt_elapsed_time(&started) < 50);

	/* A high-priority task can preempt the ADC worker after a failed read.
	 * On return the wall-clock deadline may have expired even though VALID
	 * is now set. Check once more before declaring a hardware timeout.
	 * Do not peek BUS_RESULT for diagnostics: reading it consumes VALID.
	 */
	if (read_result() == status_success) {
		return scale_result();
	}

	return UINT32_MAX;
}

float px4_arch_adc_reference_v(void)
{
#ifdef BOARD_ADC_POS_REF_V
	return BOARD_ADC_POS_REF_V;
#else
	return 3.3f;
#endif
}

uint32_t px4_arch_adc_temp_sensor_mask(void)
{
	return 0;
}

uint32_t px4_arch_adc_dn_fullcount(void)
{
#if defined(CONFIG_ARCH_CHIP_HPM6750_SDK)
	if (is_adc12(initialized_base)) {
		return 1u << 12;
	}
	#endif
	return 1 << 16; /* 16 bit ADC */
}
