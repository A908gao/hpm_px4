# PX4 FMUv6XHPM-6300EVK 板级说明

本目录是 `px4_fmu_v6xhpm-6300evk` 目标板的 PX4 板级支持包（board support）。该板基于先楫半导体（HPMicro）的 HPM6360 SoC，运行 NuttX + PX4。下面分别说明 SoC、RAM 布局和主要传感器。

## 信号接线表

下表使用 SoC 引脚名和硬件外设编号。UART 的 TX、RX 以飞控为准，飞控 TX 接对端 RX，飞控 RX 接对端 TX。外接模块需共地。

| 模块 | 外设 | 信号与引脚 |
| --- | --- | --- |
| ICM20602（IMU） | SPI3 | SCK PC20，MOSI PC21，MISO PC19，CS PC18，DRDY PA06 |
| BMM350（磁力计） | I2C3 | SCL PC11，SDA PC12 |
| BMP388（气压计，0x77） | I2C3 | SCL PC11，SDA PC12 |
| 24LC64T（IMU EEPROM，0x50） | I2C3 | SCL PC11，SDA PC12 |
| 24LC64T（底板 EEPROM，0x50） | I2C0 | SCL PC13，SDA PC14 |
| IST8310（外置罗盘） | I2C0 | SCL PC13，SDA PC14 |
| FM25V02A（FRAM） | SPI2 | SCK PC05，MOSI PC07，MISO PC06，CS PC08 |
| SD 卡 | SDXC0 | CLK PA11，CMD PA10，D0～D3 依次为 PA12、PA13、PA08、PA09 |
| GPS1 | UART2 | TX PC26，RX PC27 |
| 遥控接收机（SBUS） | UART6 | RX PZ07 |
| 调试终端（Console） | UART0 | TX PY06，RX PY07 |
| CAN 收发器（UAVCAN） | CAN1 | PZ04（TX）接收发器 TXD，PZ05（RX）接收发器 RXD |
| 电调输出 1 | PWM0 CH0 | PC00 |
| 电调输出 2 | PWM0 CH1 | PC01 |
| 电调输出 3 | PWM0 CH2 | PC02 |
| 电调输出 4 | PWM0 CH3 | PC03 |

- **CAN** [板级配置](default.px4board) 启用 1 路 UAVCAN。[NuttX 默认配置](nuttx-config/nsh/defconfig) 选用 [CAN1](src/can.c)（`CONFIG_HPM_CAN1=y`），波特率为 1 Mbps。
- **SBUS** 本板的 `rc_input_invert()` 未启用取反逻辑。使用反相 SBUS 信号时，需先通过外部反相器或接收机的非反相输出接入 UART6 RX。

## 1. SoC 基本信息与主频

| 项目 | 内容 |
| --- | --- |
| SoC 型号 | HPM6360（先楫半导体 HPMicro，HPM6300 系列） |
| CPU 内核 | 32 位 RISC-V |
| 主频 | **648 MHz**（`BOARD_CPU_FREQ = 648000000UL`） |
| FPU | 启用硬件单精度 FPU 与双精度 FPU（`CONFIG_HPM_ENABLE_FPU` / `CONFIG_HPM_ENABLE_DPFPU`） |
| PX4/NuttX 运行核心 | **core0**（`BOARD_RUNNING_CORE = HPM_CORE0`） |
| Flash | 片外 XIP NOR，XIP 起始 `0x80000000`，[链接脚本](nuttx-config/scripts/script.ld) 划分 16 MB |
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

## 3. 传感器启动与总线编号

硬件 SPI3 对应 PX4 SPI 总线 4。硬件 I2C0 对应 PX4 外部 I2C 总线 1，I2C3 对应 PX4 内部 I2C 总线 4。启动命令中的 `-b` 使用 PX4 总线号。

[传感器启动脚本](init/rc.board_sensors) 中的配置如下。

```sh
icm20602 -R 6 -s start
bmm350 -I -b 4 start
bmp388 -I -b 4 -a 0x77 start
ist8310 -X -b 1 -R 10 start
```

核对接线时可查阅 [GPIO 定义](src/board_config.h)、[引脚复用](nuttx-config/hpm/pinmux.c)、[SPI 片选与中断](src/spi.cpp)、[I2C 总线](src/i2c.cpp)、[存储器配置](src/mtd.cpp)、[电调输出顺序](src/timer_config.cpp) 和 [SBUS 取反逻辑](src/init.c)。

## 4. 二次开发注意事项

以当前 soc 进行二次开发，改动注意事项如下：
-  确定传感器型号以及接口，如果是相同传感器，直接使用；如果不同，确认替换的传感器引脚是否一致；
-  确定传感器型号后，需要替换 ram 布局中，具体传感器相关的驱动函数，否则规则匹配不一致，会直接退化到 flash 运行，影响 cpu usage；
