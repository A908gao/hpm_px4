/**
 * @file hpm_lan8742.h
 * @brief LAN8742A Ethernet PHY driver (SMSC/Microchip, RMII)
 */
/*
 * Copyright (c) 2024-2026 HPMicro / HPM ArduPilot port
 * SPDX-License-Identifier: BSD-3-Clause
 */
#ifndef HPM_LAN8742_H
#define HPM_LAN8742_H

#include "hpm_enet_phy.h"
#include "hpm_common.h"
#include "hpm_enet_regs.h"
#include "hpm_lan8742_regs.h"

#ifndef LAN8742_ADDR
#define LAN8742_ADDR (0U)
#endif

/** PHY ID1 OUI MSB */
#define LAN8742_ID1  (0x0007U)
/** PHY ID2 OUI LSB (bits 15:10) — same SMSC family as LAN8720 */
#define LAN8742_ID2  (0x30U)
/** PHY ID2 model number (bits 9:4) for LAN8742A */
#define LAN8742_MODEL (0x13U)

typedef struct {
    bool loopback;
    uint8_t speed;
    bool auto_negotiation;
    uint8_t duplex;
} lan8742_config_t;

#if defined(__cplusplus)
extern "C" {
#endif

bool lan8742_reset(ENET_Type *ptr, uint32_t phy_addr);
void lan8742_basic_mode_default_config(ENET_Type *ptr, lan8742_config_t *config);
bool lan8742_basic_mode_init(ENET_Type *ptr, uint32_t phy_addr, lan8742_config_t *config);
void lan8742_get_phy_status(ENET_Type *ptr, uint32_t phy_addr, enet_phy_status_t *status);

#if defined(__cplusplus)
}
#endif
#endif /* HPM_LAN8742_H */
