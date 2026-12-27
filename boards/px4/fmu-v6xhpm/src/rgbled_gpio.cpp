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
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
 * OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF
 * THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH
 * DAMAGE.
 *
 ****************************************************************************/

/**
 * @file rgbled_gpio.cpp
 *
 * Drive the FMU RGB LED from led_control. The LEDs are active-low GPIO.
 */

#include <lib/led/led.h>
#include <px4_platform_common/module.h>
#include <px4_platform_common/px4_work_queue/ScheduledWorkItem.hpp>

#include <hpm_gpio.h>

#include "board_config.h"

class RGBLEDGPIO : public ModuleBase<RGBLEDGPIO>, public px4::ScheduledWorkItem
{
public:
	RGBLEDGPIO() : ScheduledWorkItem(MODULE_NAME, px4::wq_configurations::lp_default) {}
	~RGBLEDGPIO() override { ScheduleClear(); }

	static int task_spawn(int argc, char *argv[]);
	static int custom_command(int argc, char *argv[]) { return print_usage("unknown command"); }
	static int print_usage(const char *reason = nullptr);

	int print_status() override;
	bool init();

private:
	void Run() override;
	void set_rgb(bool r, bool g, bool b);

	LedController _led_controller;
	bool _r{false};
	bool _g{false};
	bool _b{false};
};

void RGBLEDGPIO::set_rgb(bool r, bool g, bool b)
{
	_r = r;
	_g = g;
	_b = b;
	px4_arch_configgpio(r ? GPIO_LED_RED_ON : GPIO_LED_RED_OFF);
	px4_arch_configgpio(g ? GPIO_LED_GREEN_ON : GPIO_LED_GREEN_OFF);
	px4_arch_configgpio(b ? GPIO_LED_BLUE_ON : GPIO_LED_BLUE_OFF);
}

bool RGBLEDGPIO::init()
{
	set_rgb(false, false, false);
	ScheduleNow();
	return true;
}

void RGBLEDGPIO::Run()
{
	if (should_exit()) {
		set_rgb(false, false, false);
		ScheduleClear();
		exit_and_cleanup();
		return;
	}

	LedControlData led_control_data;

	if (_led_controller.update(led_control_data) == 1) {
		const bool on = led_control_data.leds[0].brightness > 0;
		bool r = false;
		bool g = false;
		bool b = false;

		if (on) {
			switch (led_control_data.leds[0].color) {
			case led_control_s::COLOR_RED:
				r = true;
				break;

			case led_control_s::COLOR_GREEN:
				g = true;
				break;

			case led_control_s::COLOR_BLUE:
				b = true;
				break;

			case led_control_s::COLOR_AMBER:
			case led_control_s::COLOR_YELLOW:
				r = true;
				g = true;
				break;

			case led_control_s::COLOR_PURPLE:
				r = true;
				b = true;
				break;

			case led_control_s::COLOR_CYAN:
				g = true;
				b = true;
				break;

			case led_control_s::COLOR_WHITE:
				r = true;
				g = true;
				b = true;
				break;

			default:
				break;
			}
		}

		set_rgb(r, g, b);
	}

	ScheduleDelayed(_led_controller.maximum_update_interval());
}

int RGBLEDGPIO::print_status()
{
	/* Active-low: pin low means the LED is lit. Readback does not reconfigure the pad. */
	PX4_INFO("red: %u green: %u blue: %u pins R:%u G:%u B:%u",
		 _r, _g, _b,
		 hpm_gpio_read(GPIO_LED_RED_OFF) ? 1 : 0,
		 hpm_gpio_read(GPIO_LED_GREEN_OFF) ? 1 : 0,
		 hpm_gpio_read(GPIO_LED_BLUE_OFF) ? 1 : 0);
	return 0;
}

int RGBLEDGPIO::task_spawn(int argc, char *argv[])
{
	RGBLEDGPIO *instance = new RGBLEDGPIO();

	if (instance) {
		_object.store(instance);
		_task_id = task_id_is_work_queue;

		if (instance->init()) {
			return PX4_OK;
		}

	} else {
		PX4_ERR("alloc failed");
	}

	delete instance;
	_object.store(nullptr);
	_task_id = -1;
	return PX4_ERROR;
}

int RGBLEDGPIO::print_usage(const char *reason)
{
	if (reason) {
		PX4_WARN("%s", reason);
	}

	PRINT_MODULE_DESCRIPTION(
		R"DESCR_STR(
### Description
Board RGB LED driver for the FMU GPIO LEDs.
)DESCR_STR");

	PRINT_MODULE_USAGE_NAME("rgbled_gpio", "driver");
	PRINT_MODULE_USAGE_COMMAND("start");
	PRINT_MODULE_USAGE_DEFAULT_COMMANDS();
	return 0;
}

extern "C" __EXPORT int rgbled_gpio_main(int argc, char *argv[])
{
	return ModuleBase<RGBLEDGPIO>::main(argc, argv);
}
