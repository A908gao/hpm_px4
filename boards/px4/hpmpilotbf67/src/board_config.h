/****************************************************************************
 *
 *   Copyright (c) 2018-2019 PX4 Development Team. All rights reserved.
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

#pragma once

#include <nuttx/config.h>

#include <px4_platform_common/px4_config.h>
#include <nuttx/compiler.h>
#include <stdint.h>

#include <hpm_gpio.h>
#include <hpm_soc.h>

#define HRT_TIMER 1
#define HRT_TIMER_CHANNEL 1

#define BOARD_DMA_ALLOC_POOL_SIZE 5120
#define BOARD_ENABLE_CONSOLE_BUFFER
#define PX4_I2C_BUS_MTD	0
#define BOARD_MTD_NUM_EEPROM 1

#define SYSTEM_ADC_BASE             HPM_ADC0_BASE
#define ADC_CHANNELS                ((1U << 0) | (1U << 2) | (1U << 3))
#define BOARD_ADC_POS_REF_V         3.3f
#define ADC_BATTERY_VOLTAGE_CHANNEL  0
#define ADC_BATTERY_CURRENT_CHANNEL  3
#define BOARD_NUMBER_BRICKS          1
#define BOARD_ADC_BRICK_VALID        1

#define RC_SERIAL_PORT                "/dev/ttyS5"

#define GPIO_I2C0_SCL_GPIO (GPIO_OUTPUT | GPIO_OPENDRAIN | GPIO_DS_12mA | GPIO_PORTZ | GPIO_PIN11 | GPIO_LOOPBACK)
#define GPIO_I2C0_SDA_GPIO (GPIO_OUTPUT | GPIO_OPENDRAIN | GPIO_DS_12mA | GPIO_PORTZ | GPIO_PIN10 | GPIO_LOOPBACK)
#define GPIO_I2C0_SCL      (GPIO_ALT | GPIO_AF4 | GPIO_OPENDRAIN | GPIO_DS_12mA | GPIO_PORTZ | GPIO_PIN11 | GPIO_LOOPBACK)
#define GPIO_I2C0_SDA      (GPIO_ALT | GPIO_AF4 | GPIO_OPENDRAIN | GPIO_DS_12mA | GPIO_PORTZ | GPIO_PIN10 | GPIO_LOOPBACK)

#define GPIO_SPI1_SCK  (GPIO_ALT | GPIO_AF5 | GPIO_DS_12mA | GPIO_PORTD | GPIO_PIN31 | GPIO_LOOPBACK)
#define GPIO_SPI1_MISO (GPIO_ALT | GPIO_AF5 | GPIO_DS_12mA | GPIO_PORTD | GPIO_PIN30)
#define GPIO_SPI1_MOSI (GPIO_ALT | GPIO_AF5 | GPIO_DS_12mA | GPIO_PORTE | GPIO_PIN4)

#define GPIO_SPI2_SCK  (GPIO_ALT | GPIO_AF5 | GPIO_DS_12mA | GPIO_PORTB | GPIO_PIN0 | GPIO_LOOPBACK)
#define GPIO_SPI2_MISO (GPIO_ALT | GPIO_AF5 | GPIO_DS_12mA | GPIO_PORTA | GPIO_PIN31)
#define GPIO_SPI2_MOSI (GPIO_ALT | GPIO_AF5 | GPIO_DS_12mA | GPIO_PORTA | GPIO_PIN27)

#define BOARD_NUM_IO_TIMERS         1
#define DIRECT_PWM_OUTPUT_CHANNELS  4
#define BOARD_HAS_NO_CAPTURE

__BEGIN_DECLS

#ifndef __ASSEMBLY__

extern int hpm_sdioinitialize(void);
extern void hpm_spiinitialize(void);
extern int hpm_usbinitialize(void);
extern void board_peripheral_reset(int ms);
extern int board_read_VBUS_state(void);
extern int hpm_init_can_pins(int port);

#include <px4_platform_common/board_common.h>

#endif /* __ASSEMBLY__ */

__END_DECLS
