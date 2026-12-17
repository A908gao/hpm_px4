# PX4 FMUv6XHPM-6E00EVK 板级说明

本目录是 `px4_fmu_v6xhpm-6e00evk` 目标板的 PX4 板级支持包（board support）。该板基于先楫半导体（HPMicro）的 HPM6E80 SoC，运行 NuttX + PX4。下面分别说明 SoC、RAM 布局和主要传感器。

## 信号接线表

下表使用 SoC 引脚名和硬件外设编号。UART 的 TX、RX 以飞控为准，飞控 TX 接对端 RX，飞控 RX 接对端 TX。外接模块需共地。

| 模块 | 外设 | 信号与引脚 |
| --- | --- | --- |
| ICM20602（IMU） | SPI7 | SCK PF26，MOSI PF29，MISO PF28，CS PF25，DRDY PF21 |
| BMM350（磁力计） | I2C1 | SCL PE13，SDA PE12 |
| BMP388（气压计，0x77） | I2C1 | SCL PE13，SDA PE12 |
| 24LC64T（IMU EEPROM，0x50） | I2C1 | SCL PE13，SDA PE12 |
| 24LC64T（底板 EEPROM，0x50） | I2C0 | SCL PY02，SDA PY03 |
| FM25V02A（FRAM） | SPI1 | SCK PY04，MOSI PY07，MISO PY06，CS PY05 |
| SD 卡 | SPI5 | SCK PB04，MOSI PB07，MISO PB06，CS PB05 |
| GPS1 | UART2 | TX PA08，RX PA09 |
| 遥控接收机（SBUS） | UART6 | RX PA25 |
| 调试终端（Console） | UART0 | TX PA00，RX PA01 |
| CAN 收发器（UAVCAN） | MCAN4 | PZ00（TX）接收发器 TXD，PZ01（RX）接收发器 RXD，PZ02（STBY，待机控制） |
| 电调输出 1 | PWM1 CH0 | PE08 |
| 电调输出 2 | PWM1 CH1 | PE09 |
| 电调输出 3 | PWM1 CH2 | PE10 |
| 电调输出 4 | PWM1 CH3 | PE11 |

- **CAN** [板级配置](default.px4board) 启用 1 路 UAVCAN。[NuttX 默认配置](nuttx-config/nsh/defconfig) 选用 [MCAN4](src/mcan.c)（`CONFIG_HPM_CAN4=y`），波特率为 1 Mbps。
- **SBUS** 本板的 `rc_input_invert()` 未启用取反逻辑。使用反相 SBUS 信号时，需先通过外部反相器或接收机的非反相输出接入 UART6 RX。

## 1. SoC 基本信息与主频

| 项目 | 内容 |
| --- | --- |
| SoC 型号 | HPM6E80（先楫半导体 HPMicro，HPM6E00 系列） |
| CPU 内核 | 32 位 RISC-V |
| 主频 | **600 MHz**（`BOARD_CPU_FREQ = 600000000UL`） |
| FPU | 启用硬件单精度 FPU 与双精度 FPU（`CONFIG_HPM_ENABLE_FPU` / `CONFIG_HPM_ENABLE_DPFPU`） |
| PX4/NuttX 运行核心 | **core0**（`BOARD_RUNNING_CORE = HPM_CORE0`） |
| Flash | 片外 XIP NOR，XIP 起始 `0x80000000`，[链接脚本](nuttx-config/scripts/script.ld) 划分 16 MB |
| 片上 SRAM | 共 **2 MB**：256 KB ILM + 256 KB DLM + 1.5 MB AXI SRAM（另有 32 KB 非缓存 RAM、32 KB AHB SRAM；本板无 APB 备份 SRAM） |
| 板 ID | `6e00`（`firmware.prototype`） |

---

## 2. RAM 布局（ILM / DLM / AXI 及主要模块）

链接脚本 `nuttx-config/scripts/script.ld` 定义的内存区域：

| 区域 | 起始地址 | 大小 | 对应段 | 主要放置内容 |
| --- | --- | --- | --- | --- |
| **ILM** | `0x00000000` | 256 KB | `.vectors`、`.fast` | 中断向量表 + 极低延迟热代码 |
| **DLM** | `0x00200000` | 256 KB | `.fast_ram.init`、`.fast_ram.bss`、`.heap`、`.stack` | 热数据/常量 + 堆 + 栈 |
| **AXI_SRAM** | `0x01200000` | 1504 KB | `.axi_ram_code`、`.data`、`.bss`、`.heap2` | 次热代码 + 全局数据 + 大堆 |
| NONCACHEABLE_RAM | `0x01370000` | 32 KB | `.noncacheable*` | DMA 描述符/缓冲区（非缓存） |
| AHB_SRAM | `0xF0200000` | 32 KB | `.ahb_sram` | 专用 SRAM |
| FLASH (XIP) | `0x80000000` | 16 MB | `.text`、`.rodata` 等 | 主体代码与只读数据（原地执行） |

堆被拆成两块：DLM 中 `HEAP_SIZE = 160 KB`、AXI 中 `HEAP2_SIZE = 198 KB`，合计约 358 KB（`CONFIG_MM_REGIONS=2`）。ILM/DLM 中的代码和数据在启动时从 Flash 拷贝到对应 RAM（`c_startup`），因此 `memcpy` 特意保留在 Flash 中。

> ILM/DLM/AXI 的具体归属由三个 `*_code_includes.ld` 精确控制；

---

## 3. 传感器启动与总线编号

硬件 SPI7 对应 PX4 SPI 总线 8。硬件 I2C0 对应 PX4 内部 I2C 总线 1，I2C1 对应 PX4 内部 I2C 总线 2。启动命令中的 `-b` 使用 PX4 总线号。

[传感器启动脚本](init/rc.board_sensors) 中的配置如下。

```sh
icm20602 -R 6 -s start
bmm350 -I -b 2 start
bmp388 -I -b 2 -a 0x77 start
```

核对接线时可查阅 [GPIO 定义](src/board_config.h)、[引脚复用](nuttx-config/hpm/pinmux.c)、[SPI 片选与中断](src/spi.cpp)、[I2C 总线](src/i2c.cpp)、[存储器配置](src/mtd.cpp)、[电调输出顺序](src/timer_config.cpp) 和 [SBUS 取反逻辑](src/init.c)。

## 4. 二次开发注意事项

以当前 soc 进行二次开发，改动注意事项如下：
-  确定传感器型号以及接口，如果是相同传感器，直接使用；如果不同，确认替换的传感器引脚是否一致；
-  确定传感器型号后，需要替换 ram 布局中，具体传感器相关的驱动函数，否则规则匹配不一致，会直接退化到 flash 运行，影响 cpu usage；
