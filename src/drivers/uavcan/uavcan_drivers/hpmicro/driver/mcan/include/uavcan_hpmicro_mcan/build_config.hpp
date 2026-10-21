/*
 * Copyright (C) 2026 HPMicro
 */

#pragma once

/**
 * OS detection
 */
#ifndef UAVCAN_HPMICRO_NUTTX
# error "Only NuttX is supported"
#endif

/**
 * Number of interfaces must be enabled explicitly
 */
/*
 * The number of uavcan CAN ifaces is just the count of CONFIG_HPM_CANx
 * options the user enabled in defconfig.  A board that wants only MCAN4
 * sets CONFIG_HPM_CAN4=y and gets one iface; one that wants MCAN0 + MCAN4
 * gets two, etc.  Must be in 1..8.
 */
#if !defined(UAVCAN_HPMICRO_NUM_IFACES)
#  define UAVCAN_HPMICRO_NUM_IFACES \
    ((defined(HPM_MCAN0) && CONFIG_HPM_CAN0) ? 1 : 0) + \
    ((defined(HPM_MCAN1) && CONFIG_HPM_CAN1) ? 1 : 0) + \
    ((defined(HPM_MCAN2) && CONFIG_HPM_CAN2) ? 1 : 0) + \
    ((defined(HPM_MCAN3) && CONFIG_HPM_CAN3) ? 1 : 0) + \
    ((defined(HPM_MCAN4) && CONFIG_HPM_CAN4) ? 1 : 0) + \
    ((defined(HPM_MCAN5) && CONFIG_HPM_CAN5) ? 1 : 0) + \
    ((defined(HPM_MCAN6) && CONFIG_HPM_CAN6) ? 1 : 0) + \
    ((defined(HPM_MCAN7) && CONFIG_HPM_CAN7) ? 1 : 0)
#endif
#if UAVCAN_HPMICRO_NUM_IFACES < 1 || UAVCAN_HPMICRO_NUM_IFACES > 8
# error "UAVCAN_HPMICRO_NUM_IFACES must be 1..8 (set CONFIG_HPM_CANx in defconfig)"
#endif

/**
 * Any General-Purpose timer (TIM2, TIM3, TIM4, TIM5)
 * e.g. -DUAVCAN_HPMICRO_TIMER_NUMBER=2
 */
#ifndef UAVCAN_HPMICRO_TIMER_NUMBER
// In this case the clock driver should be implemented by the application
# define UAVCAN_HPMICRO_TIMER_NUMBER 0
#endif
