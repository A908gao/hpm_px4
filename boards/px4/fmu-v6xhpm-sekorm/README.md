# PX4 FMUv6XHPM-SEKORM 板级说明

本目录是 `px4_fmu_v6xhpm-sekorm` 目标板的 PX4 板级支持包（board support）。该板基于先楫半导体（HPMicro）的 HPM6364 SoC，运行 NuttX + PX4。下面分别说明 SoC、RAM 布局和主要传感器。

>
> 本文内容依据本目录及配套文件整理：
> `default.px4board`、`firmware.prototype`、`nuttx-config/nsh/defconfig`、
> `nuttx-config/include/board.h`、`nuttx-config/scripts/*.ld`、
> `src/spi.cpp`、`src/i2c.cpp`、`init/rc.board_sensors`，
> 以及 SDK 板级文件 `platforms/nuttx/NuttX/nuttx/arch/risc-v/src/hpmicro/hpm_sdk/boards/px4_fmu_v6xhpm-sekorm/board.{c,h}`。

---

## 1. SoC 基本信息与主频

| 项目 | 内容 |
| --- | --- |
| SoC 型号 | HPM6364（先楫半导体 HPMicro，HPM6300 系列 |
| CPU 内核 | 32 位 RISC-V |
| 主频 | **648 MHz**（`BOARD_CPU_FREQ = 648000000UL`） |
| FPU | 启用硬件单精度 FPU 与双精度 FPU（`CONFIG_HPM_ENABLE_FPU` / `CONFIG_HPM_ENABLE_DPFPU`） |
| PX4/NuttX 运行核心 | **core0**（`BOARD_RUNNING_CORE = HPM_CORE0`） |
| Flash | 片外 XIP NOR，XIP 起始 `0x80000000`，链接脚本划分 4 MB（`CONFIG_XIP_FLASH_SIZE=4M`）；|
| 片上 SRAM | 共 **768 KB**：128 KB ILM + 128 KB DLM + 496 KB AXI SRAM（另有 16 KB 非缓存 RAM、32 KB AHB SRAM） |
| 板 ID | `6364`（`firmware.prototype`） |

---

## 2. RAM 布局（ILM / DLM / AXI 及主要模块）

链接脚本 `nuttx-config/scripts/script.ld` 定义的内存区域：

| 区域 | 起始地址 | 大小 | 对应段 | 主要放置内容 |
| --- | --- | --- | --- | --- |
| **ILM** | `0x00000000` | 128 KB | `.vectors`、`.fast` | 中断向量表 + 极低延迟热代码 |
| **DLM** | `0x00080000` | 128 KB | `.fast_ram.init`、`.fast_ram.bss`、`.heap`、`.stack` | 热数据/常量 + 堆 + 栈 |
| **AXI_SRAM** | `0x01080000` | 496 KB | `.axi_ram_code`、`.data`、`.bss`、`.heap2` | 次热代码 + 全局数据 + 大堆 |
| NONCACHEABLE_RAM | `0x010FC000` | 16 KB | `.noncacheable*` | DMA 描述符/缓冲区（非缓存） |
| AHB_SRAM | `0xF0300000` | 32 KB | `.ahb_sram` | 专用 SRAM |
| FLASH (XIP) | `0x80000000` | 4 MB | `.flash_code`、`.text`、`.rodata` 等 | 冷生命周期/CLI 代码 + 主体代码与只读数据（原地执行） |

堆被拆成两块：DLM 中 `HEAP_SIZE = 84 KB`、AXI 中 `HEAP2_SIZE = 180 KB`，合计约 264 KB（`CONFIG_MM_REGIONS=2`）。ILM/DLM 中的代码和数据在启动时从 Flash 拷贝到对应 RAM（`c_startup`），因此 `memcpy` 特意保留在 Flash 中。

> ILM/DLM/AXI/Flash 的具体归属由三个 `*_code_includes.ld` 精确控制；RAM 布局以 6300EVK 为基线，主要差异为：传感器不同 + 由于 sekorm heap 不足对 ram 布局进行的微调。

---

## 3. 主要传感器型号与总线

启动脚本 `init/rc.board_sensors`，配合 `src/spi.cpp`、`src/i2c.cpp` 与 `default.px4board`。

| 传感器 | 型号 | 功能 | 总线 | 说明 |
| --- | --- | --- | --- | --- |
| IMU | **InvenSense ICM42688P** | 加速度计 + 陀螺仪 | **SPI0**（PX4 bus 1） | `icm42688p -R 6 -s -f 20000 start`；CS = PA28，DRDY = PB11，安装旋转 -R 6；SPI 时钟请求 20 MHz（80 MHz 源下实际 20 MHz） |
| 磁力计 | **MEMSIC MMC5983MA** | 三轴磁力计 | **内部 I2C1**（PX4 bus 2） | `mmc5983ma -I -b 2 start`；SCL = PA25，SDA = PA26 |
| 气压计 | **TE MS5611** | 气压/高度 | **内部 I2C0**（PX4 bus 1） | `ms5611 -I -b 1 -a 0x77 start`；I2C 地址 0x77；SCL = PA23，SDA = PA24 |
| OSD | **ATXXXX** | 图传 OSD | **SPI3**（PX4 bus 4） | CS = PC18，默认启用，20 Hz；`atxxxx -s -b 3 start` |

**总线映射说明**（HPM 硬件总线从 0 开始，PX4 从 1 开始，`PX4_BUS_OFFSET = 1`）：

- I2C 总线在 `src/i2c.cpp` 中注册：
  - `initI2CBusInternal(PX4_BUS_NUMBER_TO_PX4(0))` → PX4 bus 1 = 硬件 **I2C0**（PA23 SCL / PA24 SDA，板载 MS5611）
  - `initI2CBusInternal(PX4_BUS_NUMBER_TO_PX4(1))` → PX4 bus 2 = 硬件 **I2C1**（PA25 SCL / PA26 SDA，板载 MMC5983MA）
  - 外部 I2C、硬件 I2C3 在配置中保留但未启用（注释状态）
- SPI 总线在 `src/spi.cpp` 中注册：
  - **SPI0**：ICM42688P（CS = PA28，DRDY = PB11；SCK = PA30 / MISO = PA29 / MOSI = PA31）
  - **SPI1**：MIC6200AL 冗余 IMU 预留（CS = PA28，DRDY = PB11；默认未启用）
  - **SPI2**：板载 NOR Flash（CS = PC8）
  - **SPI3**：ATXXXX OSD（CS = PC18）
- RC 输入在 **UART1**（`/dev/ttyS1`）。

**其他板载存储**：

- FRAM：`src/xpi_fram.c`，经 XPI 接口，容量 32 KB（`FRAM_SIZE 0x8000`）
- NOR Flash：`src/xpi_nor_flash.c`，SPI2 上 CS = PC8；`CONFIG_XPI_MTD` 已启用
