# PX4 FMUv6XHPM-6300EVK 板级说明

本目录是 `px4_fmu_v6xhpm-6300evk` 目标板的 PX4 板级支持包（board support）。该板基于先楫半导体（HPMicro）的 HPM6360 SoC，运行 NuttX + PX4。下面分别说明 SoC、RAM 布局和主要传感器。

> 本文内容依据本目录及配套文件整理：
> `default.px4board`、`firmware.prototype`、`nuttx-config/nsh/defconfig`、
> `nuttx-config/include/board.h`、`nuttx-config/scripts/*.ld`、
> `src/spi.cpp`、`src/i2c.cpp`、`init/rc.board_sensors`，
> 以及 SDK 板级文件 `platforms/nuttx/NuttX/nuttx/arch/risc-v/src/hpmicro/hpm_sdk/boards/px4_fmu_v6xhpm-6300evk/board.{c,h}`。

---

## 1. SoC 基本信息与主频

| 项目 | 内容 |
| --- | --- |
| SoC 型号 | HPM6360（先楫半导体 HPMicro，HPM6300 系列） |
| CPU 内核 | 32 位 RISC-V |
| 主频 | **648 MHz**（`BOARD_CPU_FREQ = 648000000UL`） |
| FPU | 启用硬件单精度 FPU 与双精度 FPU（`CONFIG_HPM_ENABLE_FPU` / `CONFIG_HPM_ENABLE_DPFPU`） |
| PX4/NuttX 运行核心 | **core0**（`BOARD_RUNNING_CORE = HPM_CORE0`） |
| Flash | 片外 XIP NOR，XIP 起始 `0x80000000`，链接脚本划分 16 MB（`CONFIG_XIP_FLASH_SIZE=16M`）；|
| 片上 SRAM | 共 **768 KB**：128 KB ILM + 128 KB DLM + 496 KB AXI SRAM（另有 16 KB 非缓存 RAM、32 KB AHB SRAM；本板无 APB 备份 SRAM） |
| 板 ID | `6300`（`firmware.prototype`） |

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
| FLASH (XIP) | `0x80000000` | 16 MB | `.text`、`.rodata` 等 | 主体代码与只读数据（原地执行） |

堆分为两块：DLM 中 `HEAP_SIZE = 80K`、AXI 中 `HEAP2_SIZE = 176K`，合计 256 KiB（`CONFIG_MM_REGIONS=2`）。为给以太网、MAVLink Shell 和命令任务留出空间，各 MAVLink 消息流的 `send()` 实现及部分辅助估计代码在 Flash 中直接执行。启动时 `c_startup` 从 Flash 拷贝 RAM 代码和数据，因此 `memcpy` 也保留在 Flash 中。

> ILM/DLM/AXI 的具体归属由三个 `*_code_includes.ld` 精确控制；

---

## 3. 主要传感器型号与总线

启动脚本 `init/rc.board_sensors`，配合 `src/spi.cpp`、`src/i2c.cpp` 与 `default.px4board`。

| 传感器 | 型号 | 功能 | 总线 | 说明 |
| --- | --- | --- | --- | --- |
| IMU | **InvenSense ICM20602** | 加速度计 + 陀螺仪 | **SPI3**（PX4 bus 4） | `icm20602 -R 6 -s start`；CS = PC18，DRDY = PA6，安装旋转 -R 6；SPI 模式 |
| 磁力计 | **Bosch BMM350** | 三轴磁力计 | **内部 I2C3**（PX4 bus 4） | `bmm350 -I -b 4 start`；SCL = PC11，SDA = PC12 |
| 气压计 | **Bosch BMP388** | 气压/高度 | **内部 I2C3**（PX4 bus 4） | `bmp388 -I -b 4 -a 0x77 start`；I2C 地址 0x77，与 BMM350 共用 I2C3 |
| 磁力计 | **IST8310** | 外置罗盘 | **外部 I2C0**（PX4 bus 1） | `ist8310 -X -b 1 -R 10 start`；随 GPS1 接口引出，SCL = PC13，SDA = PC14 |

**总线映射说明**（HPM 硬件总线从 0 开始，PX4 从 1 开始，`PX4_BUS_OFFSET = 1`）：

- I2C 总线在 `src/i2c.cpp` 中注册：
  - `initI2CBusExternal(PX4_BUS_NUMBER_TO_PX4(0))` → PX4 bus 1 = 硬件 **I2C0**（外部/GPS 口，PC13 SCL / PC14 SDA）
  - `initI2CBusInternal(PX4_BUS_NUMBER_TO_PX4(3))` → PX4 bus 4 = 硬件 **I2C3**（内部，板载传感器，PC11 SCL / PC12 SDA）
  - 硬件 I2C1（PC15/PC16）、I2C2（PC9/PC10）在 `board_config.h` 中定义了引脚，但默认未注册到 PX4 总线
- SPI 总线在 `src/spi.cpp` 中注册：
  - **SPI3**：ICM20602（CS = PC18，DRDY = PA6；SCK = PC20 / MISO = PC19 / MOSI = PC21）
  - **SPI2**：板载 NOR Flash（CS = PC8；SCK = PC5 / MISO = PC6 / MOSI = PC7）
- 启用的外设还包括：`CONFIG_HPM_I2C0/I2C3`、`CONFIG_HPM_SPI2/SPI3`（均带 DMA）、`CONFIG_HPM_CAN0`（CAN，1 Mbps，1 路）、`CONFIG_HPM_SDXC0`（SD 卡）、UART2（GPS）、UART6（RC 输入 `/dev/ttyS6`，SBUS 反向）等。

**其他板载存储**：

- FRAM：`src/xpi_fram.c`，经 XPI 接口，容量 32 KB（`FRAM_SIZE 0x8000`）
- NOR Flash：`src/xpi_nor_flash.c`，SPI2 上 CS = PC8

## 4. 二次开发注意事项

以当前 soc 进行二次开发，改动注意事项如下：
-  确定传感器型号以及接口，如果是相同传感器，直接使用；如果不同，确认替换的传感器引脚是否一致；
-  确定传感器型号后，需要替换 ram 布局中，具体传感器相关的驱动函数，否则规则匹配不一致，会直接退化到 flash 运行，影响 cpu usage；
