/*
 * Copyright (c) 2021-2024 HPMicro
 *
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

void init_uart_pins(UART_Type *ptr);
void init_femc_pins(void);
void init_enet_pins(ENET_Type *ptr);
void init_adc12_pins(void);
void init_adc16_pins(void);
void init_usb_pins(USB_Type *ptr);
void init_sdxc_cmd_pin(SDXC_Type *ptr, bool open_drain, bool is_1v8);
void init_sdxc_clk_data_pins(SDXC_Type *ptr, uint32_t width, bool is_1v8);

#ifdef __cplusplus
}
#endif

#endif /* HPM_PINMUX_H */
