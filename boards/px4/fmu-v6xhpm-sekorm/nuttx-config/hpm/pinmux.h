/*
 * Copyright (c) 2022-2025 HPMicro
 * SPDX-License-Identifier: BSD-3-Clause
 *
 */

#ifndef HPM_PINMUX_H
#define HPM_PINMUX_H

#include "hpm_common.h"
#include "hpm_soc.h"


#ifdef __cplusplus
extern "C" {
#endif

void init_uart0_pins(void);
void init_uart1_pins(void);
void init_uart2_pins(void);
void init_uart6_pins(void);
void init_puart_pins(void);
void init_uart3_pins(void);
void init_femc_pins(void);
void init_enet0_pins(void);
void init_adc_pins(void);
void init_sdxc0_cmd_pin_enable_opendrain(void);
void init_sdxc0_cmd_pin_disable_opendrain(void);
void init_sdxc0_clk_data_pins(void);
void init_sdxc0_clk_data_pins_width4(void);

#ifdef __cplusplus
}
#endif

#endif /* HPM_PINMUX_H */
