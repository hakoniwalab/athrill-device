# Pixhawk 6C Devicetree

`pixhawk6c.dts` is the MIT-licensed V6C00 board layer. The SoC layer includes
Zephyr's Apache-2.0 `stm32h743Xi.dtsi` at revision
`f3fc249035296b87c75fa808b3abf78829fe9378`; its attribution and SPDX notice
are retained in `stm32h743-athrill.dtsi`. Board wiring is recorded from the
PX4-Autopilot v1.17.0 BSD-3-Clause FMUv6C board files listed in the DTS.

The IMU board's 8 KiB 24LC64 EEPROM sits at address `0x50` on I2C4. PX4 uses
its `caldata`, `mft_rev` and `id` partitions. Set `DEVICE_CONFIG_EEPROM_imu`
to a file path to keep the contents across runs. By default the EEPROM starts
in memory with every byte set to `0xff`.

`pixhawk6c-hakoniwa.dts` enables the same explicit Hakoniwa sensor-source and
actuator edges used by Pixhawk 4. Host paths, channel names and trace settings
remain in `device_config.txt`.

`pixhawk6c-hakoniwa-dshot.dts` includes that and puts motors 1-4 on a DShot
ESC (`athrill,dshot-esc` on TIM1 CH1..CH4, feeding the Hakoniwa sink) in place
of the PWM actuator map. TIM1's update DMA request (DMAMUX1 request 15, in
`pixhawk6c.dts`) carries PX4's DShot burst. PX4 v1.17.0 drives the motors with
DShot600 when `PWM_AUX_TIM0` is -3. The ESC sits on USART2 (TELEM3) and
answers telemetry requests with KISS frames, which PX4 reads with
`DSHOT_TEL_CFG` 103. Its fault-model is `athrill,esc-fault-schedule` with no
stop: nothing changes until a run sets the host value
`DEVICE_CONFIG_ESC_MOTOR_STOP`, e.g. `2@40000` to stop PX4's motor 3 at 40 s.

`pixhawk6c-hakoniwa-dshot-sensors.dts` includes that and gives each sensor chip its own sensor instance of the
in-process sensor host (`docs/sensor-host.md`): `bmi055` (the BMI055's accelerometer and gyro), `icm42688p`,
`barometer`, `magnetometer` and `gps1`, children of the Hakoniwa sensor device. The motors stay on the sensor device.

`pixhawk6c-dshot.dts` puts the same DShot ESC on the base board instead: the ESC and the sensor chips take
their values from the bench sensor source of `pixhawk6c.dts` (the vehicle at rest), and no sensor-device plugin
is loaded. The board runs from the open-source parts only, for headless regression runs that check the frames
the ESC receives (`DEVICE_CONFIG_DSHOT_ESC_FILE`).

## Board voltages (STM32 ADC)

To simulate the 5 V supply and battery 1, include `pixhawk6c-adc.dtsi` after
any Pixhawk 6C Hakoniwa DTS in your own board file.

```dts
#include "pixhawk6c-hakoniwa-dshot.dts"
#include "pixhawk6c-adc.dtsi"
```

PX4 v1.17.0 reads the supply on ADC1 channel 18 and battery voltage and
current on channels 8 and 4. The battery uses the aircraft's motor state
with a 16 V fallback and 0.5 A for the electronics. Battery 2 (channels 5
and 14) reads zero. ADC3 still identifies the board.

The file also holds the overcurrent signals of the two 5 V power switches
(PE3 and PC11, active low) high, which means no fault.

These satisfy PX4's power check (4.7 V to 5.4 V, no overcurrent). Enable it by
setting `CBRK_SUPPLY_CHK` to 0 instead of the bypass value 894281. The same
parameter also makes PX4 require a battery reading. Set `BAT1_N_CELLS`
to the pack's cell count, four for the Hakoniwa x500.

```sh
param set CBRK_SUPPLY_CHK 0
param set BAT1_N_CELLS 4
param save
```

Use one monitor for battery 1. With the default `BAT1_SOURCE=0` (Power Module),
PX4 starts `battery_status` for the analog inputs. Both `battery_status` and
the INA228 driver publish battery 1 as a power module, so `BAT1_SOURCE` cannot
select between them. For the ADC, leave the INA228 driver stopped. To use the
INA228 with the 5 V reading, include both files and run `battery_status stop`
before starting `ina228` as shown below.

ArduPilot reads the ADC by DMA, which this model does not support.

## INA228 on power port 1

To add the monitor, put these includes in your own DTS. The first can be any
Pixhawk 6C Hakoniwa DTS.

```dts
#include "pixhawk6c-hakoniwa-dshot.dts"
#include "pixhawk6c-ina228.dtsi"
```

The physical 6C uses analog power inputs. For simulated power port 1 the
overlay uses STM32 I2C1, which PX4 v1.17.0 lists as external bus 1 in
`fmu-v6c/src/i2c.cpp`. On the 6C, start the driver manually in the PX4
shell for battery 1 at address `0x45` (69).

```sh
ina228 -X -b 1 -a 69 -t 1 -k start
```

The 500 µΩ shunt matches PX4's default `INA228_SHUNT`. The monitor sums
the rotor currents as the aircraft's battery model does and adds a fixed
0.5 A for the electronics. The fallback bus voltage is 16 V.

With a monitor PX4 judges the battery before arming. Its default for the number
of cells is 0, unknown, and counts as empty, so set `BAT1_N_CELLS` once. The x500
of Hakoniwa Drone has 14.8 V, four cells.

```sh
param set BAT1_N_CELLS 4
param save
```

## DTBs

The reviewed DTB hashes are filled in after compilation:

```text
b7d74b33a3351da5466a888562e65ae9ed1f27c273e1d57a9d8acc97a9f7e435  pixhawk6c.dtb
65bbe933c5fa9170ebf2680e6a38f925e92b46d71774b5356829c1a3ba1e8fa2  pixhawk6c-hakoniwa.dtb
861cab02e664725abf220108e3d99be9d577ccce80bda1daa3bf646f6ce0c235  pixhawk6c-hakoniwa-dshot.dtb
3db6a1d949a066bfdca52940f4809505c7daad739d67c05b37857a18fcbc610f  pixhawk6c-hakoniwa-dshot-sensors.dtb
f3caf33c74493c6e7e293d7e41a8ba0d4d4f5292674755dfd2352f12393600f0  pixhawk6c-dshot.dtb
```
