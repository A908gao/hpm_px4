/*
 * Copyright (c) 2023-2025 HPMicro
 * SPDX-License-Identifier: BSD-3-Clause
 *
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
void init_femc_pins(void);
void init_usb0_pins(void);
void init_enet0_pins(void);
void init_adc16_pins(void);

#ifdef __cplusplus
}
#endif

#endif /* HPM_PINMUX_H */
