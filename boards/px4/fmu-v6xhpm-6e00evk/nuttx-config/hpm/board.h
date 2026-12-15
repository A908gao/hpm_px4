/*
 * Copyright (c) 2024-2025 HPMicro
 *
 * SPDX-License-Identifier: BSD-3-Clause
 *
 */

#ifndef _HPM_BOARD_H
#define _HPM_BOARD_H

#include "hpm_common.h"
#include "hpm_soc.h"
#include "hpm_clock_drv.h"
#include "hpm_debug_console.h"
#include "pinmux.h"
#ifdef CONFIG_HPM_ENET_PHY
#include "hpm_enet_phy.h"
#endif

#define BOARD_NAME          "px4_fmu_v6xhpm_hpm6e00evk"
#define BOARD_UF2_SIGNATURE (0x0A4D5048UL)
/* Core used by the SDK board code and NuttX peripheral drivers. */
#ifndef BOARD_RUNNING_CORE
#define BOARD_RUNNING_CORE HPM_CORE0
#endif
#if !defined(CONFIG_NDEBUG_CONSOLE) || !CONFIG_NDEBUG_CONSOLE
#ifndef BOARD_CONSOLE_TYPE
#define BOARD_CONSOLE_TYPE CONSOLE_TYPE_UART
#endif
#if BOARD_CONSOLE_TYPE == CONSOLE_TYPE_UART
#ifndef BOARD_CONSOLE_UART_BASE
#if BOARD_RUNNING_CORE == HPM_CORE0
#define BOARD_CONSOLE_UART_BASE       HPM_UART0
#define BOARD_CONSOLE_UART_CLK_NAME   clock_uart0
#else
#define BOARD_CONSOLE_UART_BASE       HPM_UART1
#define BOARD_CONSOLE_UART_CLK_NAME   clock_uart1
#endif
#endif
#define BOARD_CONSOLE_UART_BAUDRATE (115200UL)
#endif
#endif
#define BOARD_SDRAM_ADDRESS          (0x40000000UL)
#define BOARD_SDRAM_SIZE             (32 * SIZE_1MB)
#define BOARD_SDRAM_CS               FEMC_SDRAM_CS0
#define BOARD_SDRAM_PORT_SIZE        FEMC_SDRAM_PORT_SIZE_16_BITS
#define BOARD_SDRAM_COLUMN_ADDR_BITS FEMC_SDRAM_COLUMN_ADDR_9_BITS
#define BOARD_SDRAM_REFRESH_COUNT    (8192UL)
#define BOARD_SDRAM_REFRESH_IN_MS    (64UL)

#ifdef __cplusplus
extern "C" {
#endif

void board_init_console(void);
void board_ungate_mchtmr_at_lp_mode(void);
void board_init_sdram_pins(void);
uint32_t board_init_femc_clock(void);
void board_delay_ms(uint32_t ms);
uint32_t board_init_i2c_clock(I2C_Type *ptr);
uint32_t board_init_spi_clock(SPI_Type *ptr);
void board_init_pmp(void);
void board_init_clock(void);
uint32_t board_init_uart_clock(UART_Type *ptr);
void _init_ext_ram(void);
void board_init_usb(USB_Type *ptr);
void board_init_adc16_pins(void);
uint32_t board_init_adc_clock(void *ptr, bool clk_src_bus);
uint32_t board_init_can_clock(MCAN_Type *ptr);
uint8_t board_get_enet_dma_pbl(ENET_Type *ptr);
#ifdef CONFIG_HPM_ENET_PHY
#define BOARD_ENET_RGMII_RST_GPIO       HPM_GPIO0
#define BOARD_ENET_RGMII_RST_GPIO_INDEX GPIO_DO_GPIOA
#define BOARD_ENET_RGMII_RST_GPIO_PIN   (14U)
#define BOARD_ENET_RGMII_RST_HOLD_MS    (10U)
#define BOARD_ENET_RGMII_RST_SETTLE_MS  (30U)
#define BOARD_ENET_RGMII_TX_DLY         (0U)
#define BOARD_ENET_RGMII_RX_DLY         (0U)
hpm_stat_t board_enet_phy_get_bd_info(hpm_enet_phy_bd_info_t *bd_info);
#endif
hpm_stat_t board_enable_enet_irq(ENET_Type *ptr);
void init_uart_pins(UART_Type *ptr);
void init_usb_pins(USB_Type *ptr);

#ifdef __cplusplus
}
#endif

#endif /* _HPM_BOARD_H */
