# PX4 FMUv6XHPM-SIYI 板级说明

本目录是 `px4_fmu_v6xhpm-siyi` 目标板的 PX4 板级支持包（board support）。该板基于先楫半导体（HPMicro）的 HPM6754 SoC，运行 NuttX + PX4。下面分别说明 SoC、RAM 布局和主要传感器。

> 本文内容依据本目录及配套文件整理：
> `default.px4board`、`firmware.prototype`、`nuttx-config/nsh/defconfig`、
> `nuttx-config/include/board.h`、`nuttx-config/scripts/*.ld`、
> `src/spi.cpp`、`src/i2c.cpp`、`init/rc.board_sensors`，
> 以及 SDK 板级文件 `platforms/nuttx/NuttX/nuttx/arch/risc-v/src/hpmicro/hpm_sdk/boards/px4_fmu_v6xhpm_siyi/board.{c,h}`。

---

## 1. SoC 基本信息与主频

| 项目 | 内容 |
| --- | --- |
| SoC 型号 | HPM6754（先楫半导体 HPMicro，HPM6700 系列） |
| CPU 内核 | 32 位 RISC-V |
| 主频 | **816 MHz**（`BOARD_CPU_FREQ = 816000000UL`） |
| FPU | 启用硬件单精度 FPU 与双精度 FPU（`CONFIG_HPM_ENABLE_FPU` / `CONFIG_HPM_ENABLE_DPFPU`） |
| PX4/NuttX 运行核心 | **core0**（`BOARD_RUNNING_CORE = HPM_CORE0`） |
| Flash | 片外 XIP NOR，XIP 起始 `0x80000000`，链接脚本划分 4 MB（`CONFIG_XIP_FLASH_SIZE=4M`）；|
| 片上 SRAM | 共 **2 MB**：256 KB ILM + 256 KB DLM + 1.5 MB AXI SRAM（另有 32 KB 非缓存 RAM、32 KB AHB SRAM、8 KB APB 备份 SRAM） |
| 板 ID | `6700`（`firmware.prototype`） |

---

## 2. RAM 布局（ILM / DLM / AXI 及主要模块）

链接脚本 `nuttx-config/scripts/script.ld` 定义的内存区域：

| 区域 | 起始地址 | 大小 | 对应段 | 主要放置内容 |
| --- | --- | --- | --- | --- |
| **ILM** | `0x00000000` | 256 KB | `.vectors`、`.fast` | 中断向量表 + 极低延迟热代码 |
| **DLM** | `0x00080000` | 256 KB | `.fast_ram.init`、`.fast_ram.bss`、`.heap`、`.stack` | 少量初始化数据 + 堆 + 栈 |
| **AXI_SRAM** | `0x01080000` | 1504 KB | `.axi_ram_code`、`.data`、`.bss`、`.heap2` | 次热代码 + 全局数据 + 大堆 |
| NONCACHEABLE_RAM | `0x011F8000` | 32 KB | `.noncacheable*` | DMA 描述符/缓冲区（非缓存） |
| AHB_SRAM | `0xF0300000` | 32 KB | `.ahb_sram` | 专用 SRAM |
| APB_SRAM | `0xF40F0000` | 8 KB | `.backup_sram` | 备份 SRAM |
| FLASH (XIP) | `0x80000000` | 4 MB | `.text`、`.rodata` 等 | 主体代码与只读数据（原地执行） |

堆被拆成两块：DLM 中 `HEAP_SIZE = 160 KB`、AXI 中 `HEAP2_SIZE = 198 KB`，合计约 358 KB（`CONFIG_MM_REGIONS=2`）。ILM 中的代码在启动时从 Flash 拷贝到 RAM（`c_startup`），因此 `memcpy` 特意保留在 Flash 中。

---

## 3. 主要传感器型号与总线

启动脚本 `init/rc.board_sensors`，配合 `src/spi.cpp`、`src/i2c.cpp` 与 `default.px4board`。

| 传感器 | 型号 | 功能 | 总线 | 说明 |
| --- | --- | --- | --- | --- |
| IMU | **InvenSense ICM45686** | 加速度计 + 陀螺仪 | **SPI2**（PX4 bus 3） | `icm45686 -s -b 2 -C 32768 start`；CS = PC20，DRDY = PC22；`-C 32768` 设置内部采样率 |
| 气压计 | **InvenSense ICP201XX** | 气压/高度 | **外部 I2C2**（PX4 bus 3） | `icp201xx -X -b 3 -a 0x63 start`（启动脚本中写了两次）；I2C 地址 0x63；SCL = PB4，SDA = PB3 |
| 磁力计 | IST8310 | 外置罗盘 | — | 启动脚本中已注释掉（`# ist8310 -X -b 1 -R 10 start`），默认不启用 |

**总线映射说明**（HPM 硬件总线从 0 开始，PX4 从 1 开始，`PX4_BUS_OFFSET = 1`）：

- I2C 总线在 `src/i2c.cpp` 中注册：
  - `initI2CBusExternal(PX4_BUS_NUMBER_TO_PX4(2))` → PX4 bus 3 = 硬件 **I2C2**（PB4 SCL / PB3 SDA，接 ICP201XX）
  - `initI2CBusInternal(-1)` → 内部总线占位（未对应实际硬件 I2C）
  - 硬件 I2C0（PB11/PB10）、I2C1（PD5/PD8）、I2C3（PB14/PB13）在 `board_config.h` 中定义了引脚，但默认未注册到 PX4 总线
- SPI 总线在 `src/spi.cpp` 中注册：
  - **SPI2**：ICM45686（CS = PC20，DRDY = PC22；SCK = PB0 / MISO = PA31 / MOSI = PA27）
  - **SPI0**：板载 FRAM（CS = PZ2；SCK = PZ3 / MISO = PZ5 / MOSI = PZ4）
  - SPI1、SPI3 在配置中启用但未挂设备（预留）
- 启用的 UART ：UART1/2/3/5/6/8/9。

**板载 FRAM 分区**：

`src/mtd.cpp` 在同一片 32 KiB SPI FRAM 上按顺序注册三个分区，每块 32 字节，不需要外接 I2C EEPROM：

- `0x0000–0x5FFF`：`/fs/mtd_params`，24 KiB（768 块），普通参数。
- `0x6000–0x7EFF`：`/fs/mtd_caldata`，7,936 字节（248 块），出厂校准 BSON。
- `0x7F00–0x7FFF`：`/fs/mtd_net`，256 字节（8 块），`netman` 的二进制网络配置。

从旧的单分区固件升级前，备份参数并用 `bsondump docsize /fs/mtd_params` 确认有效数据不超过 24,576 字节。参数起始地址不变，原有校准值仍从普通参数中导入。`SYS_FAC_CAL_MODE` 控制后续校准是否写入出厂校准区，默认关闭。网络分区首次初始化时，`netman` 会写入默认配置并请求重启。
