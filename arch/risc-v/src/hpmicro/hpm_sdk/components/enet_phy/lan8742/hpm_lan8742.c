/*
 * Copyright (c) 2024-2026 HPMicro / HPM ArduPilot port
 * SPDX-License-Identifier: BSD-3-Clause
 */
#include "hpm_enet_drv.h"
#include "hpm_lan8742_regs.h"
#include "hpm_lan8742.h"

static bool lan8742_check_id(ENET_Type *ptr, uint32_t phy_addr)
{
    uint16_t id1 = enet_read_phy(ptr, phy_addr, LAN8742_PHYID1);
    uint16_t id2 = enet_read_phy(ptr, phy_addr, LAN8742_PHYID2);

    if (LAN8742_PHYID1_OUI_MSB_GET(id1) != LAN8742_ID1) {
        return false;
    }
    if (LAN8742_PHYID2_OUI_LSB_GET(id2) != LAN8742_ID2) {
        return false;
    }
    /* Accept LAN8742A model; also allow LAN8720 (0x0F) for bring-up flexibility */
    const uint16_t model = LAN8742_PHYID2_MODEL_NUMBER_GET(id2);
    return (model == LAN8742_MODEL) || (model == 0x0FU);
}

bool lan8742_reset(ENET_Type *ptr, uint32_t phy_addr)
{
    uint16_t data;
    uint32_t retry_cnt = ENET_PHY_SW_RESET_RETRY_CNT;

    enet_write_phy(ptr, phy_addr, LAN8742_BMCR, LAN8742_BMCR_RESET_SET(1));
    do {
        data = enet_read_phy(ptr, phy_addr, LAN8742_BMCR);
    } while (LAN8742_BMCR_RESET_GET(data) && --retry_cnt);

    return retry_cnt > 0;
}

void lan8742_basic_mode_default_config(ENET_Type *ptr, lan8742_config_t *config)
{
    (void)ptr;
    config->loopback = false;
#if defined(__DISABLE_AUTO_NEGO) && __DISABLE_AUTO_NEGO
    config->auto_negotiation = false;
    config->speed = enet_phy_port_speed_100mbps;
    config->duplex = enet_phy_duplex_full;
#else
    config->auto_negotiation = true;
#endif
}

bool lan8742_basic_mode_init(ENET_Type *ptr, uint32_t phy_addr, lan8742_config_t *config)
{
    uint16_t data = 0;

    data |= LAN8742_BMCR_RESET_SET(0)
         |  LAN8742_BMCR_LOOPBACK_SET(config->loopback)
         |  LAN8742_BMCR_ANE_SET(config->auto_negotiation)
         |  LAN8742_BMCR_PWD_SET(0)
         |  LAN8742_BMCR_ISOLATE_SET(0)
         |  LAN8742_BMCR_RESTART_AN_SET(0);

    if (config->auto_negotiation == 0) {
        data |= LAN8742_BMCR_SPEED_SET(config->speed);
        data |= LAN8742_BMCR_DUPLEX_SET(config->duplex);
    }

    if (!lan8742_check_id(ptr, phy_addr)) {
        return false;
    }

    enet_write_phy(ptr, phy_addr, LAN8742_BMCR, data);
    return true;
}

void lan8742_get_phy_status(ENET_Type *ptr, uint32_t phy_addr, enet_phy_status_t *status)
{
    uint16_t data = enet_read_phy(ptr, phy_addr, LAN8742_BMSR);
    status->enet_phy_link = LAN8742_BMSR_LINK_STATUS_GET(data);

    data = enet_read_phy(ptr, phy_addr, LAN8742_PSCSR);
    status->enet_phy_speed = LAN8742_PSCSR_SPEED_GET(data) == 1
                                 ? enet_phy_port_speed_10mbps
                                 : enet_phy_port_speed_100mbps;
    status->enet_phy_duplex = LAN8742_PSCSR_DUPLEX_GET(data);
}
