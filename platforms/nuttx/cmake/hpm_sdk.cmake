# SPDX-License-Identifier: BSD-3-Clause

# HPM SDK includes shared by PX4 board targets. SoC selection comes from
# NuttX Kconfig, matching the NuttX Make.config source/include selection.
set(HPM_SDK_PATH ${PX4_SOURCE_DIR}/platforms/nuttx/NuttX/nuttx/arch/risc-v/src/hpmicro/hpm_sdk)
set(HPM_CHIP_SERIES ${CONFIG_HPM_CHIP_SERIES})
set(HPM_CHIP_SELECT ${CONFIG_HPM_CHIP_SELECT})
if(NOT HPM_CHIP_SERIES OR NOT HPM_CHIP_SELECT)
    if(CONFIG_ARCH_CHIP_HPM6750_SDK)
        set(HPM_CHIP_SERIES HPM6700)
        set(HPM_CHIP_SELECT HPM6750)
    elseif(CONFIG_ARCH_CHIP_HPM6360_SDK)
        set(HPM_CHIP_SERIES HPM6300)
        set(HPM_CHIP_SELECT HPM6360)
    elseif(CONFIG_ARCH_CHIP_HPM6280_SDK)
        set(HPM_CHIP_SERIES HPM6200)
        set(HPM_CHIP_SELECT HPM6280)
    elseif(CONFIG_ARCH_CHIP_HPM5361_SDK)
        set(HPM_CHIP_SERIES HPM5300)
        set(HPM_CHIP_SELECT HPM5361)
    endif()
endif()
if(NOT HPM_CHIP_SERIES OR NOT HPM_CHIP_SELECT)
    message(FATAL_ERROR "HPM SDK SoC selection is missing from NuttX configuration")
endif()
if(CONFIG_HPM_BOARD_EXTERNAL OR EXISTS "${PX4_BOARD_DIR}/nuttx-config/hpm/board.c")
    set(HPM_BOARD_DIR ${PX4_BOARD_DIR}/nuttx-config/hpm)
else()
    set(HPM_BOARD_DIR ${HPM_SDK_PATH}/boards/${HPM_BOARD_SELECT})
endif()
include_directories(
    ${HPM_SDK_PATH}/arch
    ${HPM_SDK_PATH}/arch/riscv/intc
    ${HPM_SDK_PATH}/arch/riscv/l1c
    ${HPM_SDK_PATH}/soc/${HPM_CHIP_SERIES}/${HPM_CHIP_SELECT}
    ${HPM_SDK_PATH}/soc/${HPM_CHIP_SERIES}/${HPM_CHIP_SELECT}/boot
    ${HPM_SDK_PATH}/soc/${HPM_CHIP_SERIES}/ip
    ${HPM_SDK_PATH}/drivers/inc
    ${HPM_BOARD_DIR}
    ${HPM_SDK_PATH}/components
    ${HPM_SDK_PATH}
)
foreach(component adc camera camera/mt9m114 camera/ov5640 camera/ov7725
        codec/sgtl5000 codec/wm8960 debug_console dma_mgr enet_phy i2c spi uart_lin)
    include_directories(${HPM_SDK_PATH}/components/${component})
endforeach()

# HPM architecture Make files affect the SDK library build. Track them here,
# rather than adding chip-specific dependencies to common NuttX CMake rules.
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
    ${HPM_SDK_PATH}/Make.defs
    ${HPM_SDK_PATH}/../Make.config
)

# NuttX chip drivers also consume the SDK-facing board headers. A header
# change must refresh the NuttX Make build as well as drivers_board.
file(GLOB hpm_board_headers CONFIGURE_DEPENDS "${HPM_BOARD_DIR}/*.h")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${hpm_board_headers})

# SDK public headers must use the same register layout as the selected driver.
if(CONFIG_HPM_DMAV2_DRV)
    add_compile_definitions(HPMSOC_HAS_HPMSDK_DMAV2)
endif()

function(px4_hpm_add_board_sources target)
    set(sources ${HPM_BOARD_DIR}/board.c ${HPM_BOARD_DIR}/pinmux.c)
    if(EXISTS "${HPM_BOARD_DIR}/clock.c")
        list(APPEND sources ${HPM_BOARD_DIR}/clock.c)
    endif()
    target_sources(${target} PRIVATE ${sources})
    # Keep the low-level C compile context used by the former SDK Make build.
    set_property(SOURCE ${sources} APPEND PROPERTY COMPILE_DEFINITIONS
        __NuttX__ __KERNEL__ HPM_SDK_L1C_NO_REENTRANT=1)
    if(CONFIG_HPM_BUILD_TYPE_FLASH_XIP OR CONFIG_HPM_BUILD_TYPE_FLASH_SDRAM_XIP)
        set_property(SOURCE ${sources} APPEND PROPERTY COMPILE_DEFINITIONS FLASH_XIP)
    endif()
    if(CONFIG_HPM_BUILD_TYPE_FLASH_SDRAM_XIP)
        set_property(SOURCE ${sources} APPEND PROPERTY COMPILE_DEFINITIONS INIT_EXT_RAM_FOR_DATA)
    endif()
endfunction()
