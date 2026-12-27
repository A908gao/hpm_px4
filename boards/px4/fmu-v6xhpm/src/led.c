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
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be used
 *    to endorse or promote products derived from this software without
 *    specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR
 * A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT
 * OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
 * SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT
 * LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE,
 * DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY
 * THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 * (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

/**
 * @file led.c
 *
 * FMU v6X HPM RGB LED backend. Pins are active-low.
 */

#include <px4_platform_common/px4_config.h>

#include <stdbool.h>
#include <stdint.h>

#include "board_config.h"

#include <arch/board/board.h>
#include <drivers/drv_board_led.h>
#include <hpm_gpio.h>

static const uint32_t g_ledmap_on[] = {
	GPIO_LED_BLUE_ON,   /* LED_BLUE  */
	GPIO_LED_RED_ON,    /* LED_RED   */
	0,                  /* LED_SAFETY, owned by safety_button */
	GPIO_LED_GREEN_ON,  /* LED_GREEN */
};

static const uint32_t g_ledmap_off[] = {
	GPIO_LED_BLUE_OFF,
	GPIO_LED_RED_OFF,
	0,
	GPIO_LED_GREEN_OFF,
};

__EXPORT void led_init(void)
{
	for (size_t l = 0; l < sizeof(g_ledmap_off) / sizeof(g_ledmap_off[0]); l++) {
		if (g_ledmap_off[l] != 0) {
			hpm_config_gpio(g_ledmap_off[l]);
		}
	}
}

__EXPORT void led_on(int led)
{
	if (led >= 0 && led < (int)(sizeof(g_ledmap_on) / sizeof(g_ledmap_on[0]))
	    && g_ledmap_on[led] != 0) {
		hpm_config_gpio(g_ledmap_on[led]);
	}
}

__EXPORT void led_off(int led)
{
	if (led >= 0 && led < (int)(sizeof(g_ledmap_off) / sizeof(g_ledmap_off[0]))
	    && g_ledmap_off[led] != 0) {
		hpm_config_gpio(g_ledmap_off[led]);
	}
}

__EXPORT void led_toggle(int led)
{
	if (led >= 0 && led < (int)(sizeof(g_ledmap_on) / sizeof(g_ledmap_on[0]))
	    && g_ledmap_on[led] != 0) {
		/* Active-low: output high means the LED is off. */
		bool pin_high = hpm_gpio_read(g_ledmap_off[led]);
		hpm_config_gpio(pin_high ? g_ledmap_on[led] : g_ledmap_off[led]);
	}
}
