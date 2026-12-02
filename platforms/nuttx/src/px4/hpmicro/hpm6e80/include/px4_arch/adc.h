/*
 * Copyright (c) 2026 PX4 Development Team
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include <board_config.h>
#include <hpm_soc_ip.h>

#ifndef HW_REV_VER_ADC_BASE
#define HW_REV_VER_ADC_BASE HPM_ADC0_BASE
#endif

#ifndef SYSTEM_ADC_BASE
#define SYSTEM_ADC_BASE HPM_ADC0_BASE
#endif

#include <px4_platform/adc.h>
