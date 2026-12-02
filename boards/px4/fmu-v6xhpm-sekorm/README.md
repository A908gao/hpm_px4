# SEKORM code and data placement

Build with `make px4_fmu-v6xhpm-sekorm_default`. Function placement is controlled
by the files in `nuttx-config/scripts/`; the module selection, startup defaults,
buffer sizes, task stacks and configured update rates retain their existing
settings.

## Layout

The linked memory capacities are 128 KiB ILM, 128 KiB DLM, 496 KiB cacheable
AXI SRAM, 16 KiB non-cacheable RAM and 32 KiB AHB SRAM. These RAM capacities
are also used by the current HPM6300EVK linker script.

| Region | Placement |
| --- | --- |
| ILM | Existing interrupt/scheduler/DShot/control hot paths, plus ICM42688P `RunImpl` and DRDY callback |
| DLM | Hot data, DShot buffers, IMU virtual dispatch table, 80 KiB heap and idle stack |
| AXI SRAM | Estimator prediction/fusion, remaining sensor FIFO processing, position control and recurring MAVLink transport/data streams; remaining space becomes the second heap |
| Flash | Reset entry, explicitly selected cold lifecycle/diagnostic/status functions, then all remaining XIP code and read-only data |

DLM is used for data here, not as an additional instruction memory.

`flash_code_includes.ld` is processed **before** the broad ILM/AXI selectors so
constructors, destructors, CLI/status functions and selected low-rate MAVLink
status streams are not pulled into RAM by a wildcard. The `.flash_cold`
section executes directly from Flash; its size is included in the vector load
address and firmware size calculations. RAM copy symbols used by startup are
preserved. Recurring MAVLink transport, stream scheduling, and attitude/IMU/ESC
serialization retain their RAM placement.

The ICM42688P paths are selected explicitly: inherited EVK rules for ICM20602
do not match this board's actual IMU. Initialization/configuration/status remain
in Flash; FIFO conversion is in AXI SRAM and the service/DRDY path, including
the `I2CSPIDriver<ICM42688P>::Run` wrapper, is in ILM.

The sensor-rule audit also replaces inherited BMP388/BMM350 rules with the
drivers actually started by `init/rc.board_sensors`:

| Sensor | Bus | AXI recurring paths | DLM data |
| --- | --- | --- | --- |
| MMC5983MA | I2C2 | Run wrapper, RunImpl, register IO, publish_data, I2C read/write and PX4Magnetometer::update | Driver and I2C-interface vtables |
| MS5611 | I2C1 | Run wrapper, RunImpl, measure/collect and I2C read/ioctl/measure | Driver and I2C-interface vtables |

Their constructors, initialization, probing, CLI/status, strings and unused SPI
interface paths retain Flash placement. Dead demangled matrix selectors were
removed; shared matrix leaves use the existing mangled-name ILM selections.

AXI `.heap2` extends to the end of cacheable AXI SRAM, below the separately
reserved non-cacheable region. A linker assertion requires at least 192 KiB of
AXI heap. Both heaps are registered by NuttX with `CONFIG_MM_REGIONS=2`.
Linker scripts, including their INCLUDE files, are tracked as link dependencies
so editing a placement rule rebuilds the firmware.

## Prior verified layout capacities

These measurements precede the MMC5983MA/MS5611 and IMU Run-wrapper rule audit.
That audit was checked against source and existing object section names only;
it has not been compiled or linked. Rebuild to obtain current section sizes.

| Item | Original layout | Revised layout |
| --- | ---: | ---: |
| ILM vectors + code | 128048 B | 129464 B |
| AXI code | 300240 B | 267224 B |
| DLM heap | 81920 B | 81920 B |
| AXI heap | 163840 B | 212736 B |
| Total reserved heap | 245760 B | 294656 B |

Heap capacity increases by 48896 B (about 47.8 KiB). The code and data movement
in that prior build is link-time verified; CPU load and runtime free memory
require hardware measurements. The newly selected existing object sections
contain 2562 B of AXI code, 56 B of ILM code and 336 B of DLM vtables before
linker relaxation/alignment and duplicate elimination. These are not updated
linked section sizes. NuttX `free` reports slightly less total heap because of allocator
metadata. The linker's AXI **100% used** includes the free heap reservation and
does not mean runtime exhaustion.

## RAM usage versus CPU usage

On NuttX, `load_mon` computes these separately:

```text
ram_usage = mallinfo().uordblks / mallinfo().arena
load      = 1 - idle_time / elapsed_time
```

The preflight RAM percentage is allocated heap divided by registered heap, not
all on-chip SRAM and not CPU use. Moving cold code out of AXI SRAM only improves
that percentage if the released space is registered as heap. Moving hot code
to ILM/AXI aims to reduce execution time; it consumes RAM and needs timing
measurements. The two percentages are not interchangeable.

Compare the two boards with the same workload, saved parameters, connected
peripherals, airframe, EKF instances, sensor/control rates and MAVLink streams.
The current EVK and SEKORM builds use different IMUs and optional modules;
identical cores and linker patterns do not establish identical execution load.

## Hardware checks

### SPI clock selection

The board startup explicitly requests 20 MHz for ICM42688P, the actual rate
tested with stable FIFO/DRDY counters on an 80 MHz source. This is the SPI bus
clock, not the IMU ODR or FIFO service rate. HPM's SDK timing helper accepts
only exact supported dividers; previously
the NuttX adapter passed arbitrary requested rates directly to that helper.
A rejected request left the previous clock in place, while the PX4 transfer
wrapper ignored the zero frequency return. Therefore a request for 24 MHz did
not by itself prove that SCLK was actually 24 MHz.

The NuttX adapter now selects the fastest hardware divider that does not exceed
the request. For example, an 80 MHz source gives 20 MHz for a 24 MHz request;
a 240 MHz source can generate exactly 24 MHz. `spi_probe` prints source,
requested and actual clocks and accepts requests up to 24 MHz. Stop the IMU
driver before probing its bus:

```sh
icm42688p -s -b 0 stop
spi_probe -b 0 -m 3 -f 24000000
icm42688p -s -b 0 -R 6 -f 20000 start
```

`spi_probe -f` uses Hz; `icm42688p -f` uses kHz. Compare repeated IMU status
and work-queue measurements after restart. On-board testing confirmed an 80 MHz
source, a 20 MHz actual clock for a 24 MHz request, approximately 794 Hz IMU
service and stable zero missed/overflow counters during the reported test.

### CPU optimizations without reducing rates

The reported baseline was 76.82% task time, 3.66% scheduler time and 19.52%
idle. I2C2 (11.377%), I2C1 (4.653%) and SPI3/OSD (2.861%) are concrete targets.
The EVK starts different magnetometer/barometer drivers and has no ATXXXX
startup in its board script. Its ICM20602 provides 4 kHz accel data, while this
ICM42688P configuration provides 8 kHz accel data; both have 8 kHz gyro ODR.
These are workload differences, not a measured attribution of the CPU gap.
Modules merely compiled into an image do not consume periodic CPU unless run.

The I2C timing-cache trial has been reverted at the user's request;
`hpm_i2c_master.c` is restored to the repository baseline. The last reported
hardware run still included that trial; rebuild before measuring its removal.
I2C code-placement selections remain, without changing the driver's logic.

The short-SPI polling trial has also been removed, including its Kconfig option,
board setting, transfer-path changes and dedicated placement selections. The
NuttX SPI driver's only remaining change is the clock-divider fix. Recurring
I2C adapter/SDK code placement in AXI SRAM remains; existing ILM rules retain
precedence, and the AXI heap assertion remains enabled.

The latest reported run had 72.63% task time, 2.83% scheduler time and 24.53%
idle. It ran for a different duration and had different downstream task rates,
so the change cannot be attributed wholly to these optimizations. SPI3/OSD
was 3.453%, versus 2.861% in the earlier snapshot: a CPU benefit from the
now-reverted short-SPI policy was not established. Rebuild to measure the
restored transfer policy.

### Device inventory versus EVK

| Device | 6300EVK board startup | SEKORM board startup |
| --- | --- | --- |
| IMU | ICM20602, SPI3 | ICM42688P, SPI0 |
| Main magnetometer | BMM350, logical I2C4 | MMC5983MA, logical I2C2 |
| Barometer | BMP388, logical I2C4 | MS5611, logical I2C1 |
| Additional compass | Attempts IST8310 on logical I2C1; depends on attached hardware | No corresponding board-script start |
| OSD | ATXXXX not enabled by the board configuration | ATXXXX on SPI3, default enabled, 20 Hz |

The SEKORM work-queue report confirms one IMU, one magnetometer, one barometer
and OSD, rather than an extra redundant sensor suite. Different drivers and
measurement protocols must not be confused with additional physical sensors.
GPS is configured on both boards. Optional FW/VTOL/rover modules compiled into
SEKORM are not shown as running in the supplied report and cannot be counted
as periodic CPU load merely because they are enabled in the image.

For an isolated bench check of the extra display workload, record `top` and
`work_queue status`, stop only `atxxxx -s -b 3 stop`, wait for the workload to
settle, and record them again. Restore with `atxxxx -s -b 3 start`. This changes
no saved parameters. A roughly 3.5% OSD thread cost alone cannot account for an
approximately 20-percentage-point total-load gap. Stopping a sensor instead
also changes estimator work and can add fault logging, confounding that test.

### Runtime load

Flash `build/px4_fmu-v6xhpm-sekorm_default/px4_fmu-v6xhpm-sekorm_default.px4`.
Use normal startup and the existing saved parameters, then collect:

```sh
free
ps
top
```

After exiting `top`, collect:

```sh
listener cpuload -n 5
work_queue status
perf
```

Record the same outputs on HPM6300EVK. Check both heap headroom and largest
free block, task CPU percentages, work-queue rates and per-cycle timings.
Dataman's previously observed 116-byte stack margin is a separate stack issue;
this placement-only change keeps the existing stack configuration.
