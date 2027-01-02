# NXP MR-Tropic

An i.MX RT1064 (`../nxp-imxrt`) with the console on LPUART6, 57600 baud. An unmodified PX4 v1.18.0 (`nxp_mr-tropic`)
starts to `nsh>`, keeps its settings over a restart, and knows from its ICM45686, BMI088, IST8310 and BMP388 how the board
is tilted, where it points and how high it is. On `mr-tropic-hakoniwa.dtb` it takes off, hovers and lands with the aircraft of a
Hakoniwa sensor device. It writes its flight log to an SD card.

## Run PX4

```sh
boards/mr-tropic/make-elf.sh nxp_mr-tropic_default.bin px4.elf
cat > config.txt <<'C'
DEVICE_CPU_FREQ 576
DEBUG_FUNC_ENABLE_SKIP_CLOCK 1
DEVICE_CONFIG_STM32_BOOT_ADDR 0x70022000
DISABLE_SYMBOL_UNDERSCORE 1
DEVICE_CONFIG_DEVICE_TICK_SKIP 1
DEVICE_CONFIG_DEVICE_TREE boards/mr-tropic/mr-tropic.dtb
DEVICE_CONFIG_STM32_JIT 1
DEVICE_CONFIG_STM32_SENSOR_BENCH 1
C
athrill3 -c1 -m boards/mr-tropic/memory.txt -d config.txt -t 57600000000 px4.elf
```

`athrill3` is that of [athrill-target-stm32](https://github.com/hakoniwalab/athrill-target-stm32), for its Cortex-M7.
Without a boot loader, the run starts from the vectors of PX4 at `0x70022000`.

`memory.txt` has the sizes that PX4 chooses: 384 KB at 0, 128 KB at `0x20000000` and 512 KB at `0x20200000`. The last
256 KB of the flash can be written, for the settings. The first start writes the network settings and restarts once. The
flash starts empty in each run.

## Tilt, turn and lift the board

The sensors read `bench_sensor`, a board at rest and level. `DEVICE_CONFIG_STM32_SENSOR_BENCH 1` gives them noise, as a
real sensor has. For another position, give `bench_sensor` what an accelerometer would show, forward, right and down.
This is 30 degrees to the right:

```dts
&bench_sensor { athrill,acceleration-mm-per-s2 = <0 (-4903) (-8493)>; };
```

The field of the earth, in the same axes, and the air work in the same way. This is a board that points to the east, and
100 m higher than 40 m above the sea:

```dts
&bench_sensor {
	athrill,magnetic-field-microgauss = <(-40000) (-307000) 355000>;
	athrill,pressure-pa = <99654>;
	athrill,temperature-millicelsius = <24350>;
	athrill,pressure-noise-millipascal = <1000>;
};
```

`listener sensor_accel`, `sensor_mag` and `sensor_baro` show it at once, `listener vehicle_air_data` the height, and
`listener vehicle_attitude` the attitude after about 30 seconds. Keep the noise of the pressure: PX4 does not use a
barometer whose value never changes.

The GPS of the bench stays where it is, 40 m above the sea. PX4 takes the declination of that place, so a board that points to
the north shows a heading within a degree of 0, and `vehicle_air_data` follows its height, not the air. Without a GPS
(`&gps1 { status = "disabled"; };`) PX4 counts the heading from where the compass points: the field of the bench has a
declination of -7.4 degrees, and the north shows 7.4. `param set EKF2_MAG_DECL -7.42` makes it 0.

`listener sensor_accel -i 1` and `sensor_gyro -i 1` show the BMI088. `bmi088 -A status` and `bmi088 -G status` count its data
ready interrupts, which come on GPIO1_25 and GPIO2_10.

Each chip is mounted as PX4's start script says: the ICM45686 and the BMI088 `yaw-90` (`-R 2`), the IST8310
`roll-180-yaw-90` (`-R 10`).

## Motors and aircraft

`mr-tropic.dtb` has eight ESCs on FlexIO1, where PX4 sends DShot: output 1 to 8 on the pins 6, 7, 8, 9, 2, 3, 4, 5. With
`DEVICE_CONFIG_DSHOT_ESC_FILE esc.log` each frame that an ESC takes is a line of that file. In PX4, set
`PWM_MAIN_FUNC1` to `101` and so on, `PWM_MAIN_TIM0` and `PWM_MAIN_TIM1` to `-3` for DShot600, and turn one motor with
`actuator_test set -m 1 -v 0.1 -t 2`.

The port GPS 1 is `/dev/ttyS1`, which is LPUART2, as NuttX counts the console first. It has a u-blox M8. LPI2C3 has the
INA228 of a power module, with 16 V.

The ESCs answer on LPUART7, which is `/dev/ttyS5`. PX4's start script reads them there, and `listener esc_status` shows the
speed, current and voltage of each motor that PX4 drives.

`mr-tropic-hakoniwa.dtb` is the same board with all sensors, the GPS, the battery and the ESCs on a
`hakoniwa,sensor-device`, loaded with `DEVICE_CONFIG_DEVICE_PLUGIN_0 hakoniwa%2Csensor-device=<library>`. A quadrotor needs its usual
parameters, `CAL_ACC0_ID` and `CAL_GYRO0_ID` `3407898`, `CAL_ACC1_ID` `6946850` and
`CAL_GYRO1_ID` `6684706` for the BMI088, and `CAL_MAG0_ID` `396809`. PX4 reads the 5 V of the board with ADC1, channel 13, behind a divider by two. Below 4.7 V it does not arm. This is a board with 4.5 V:

```dts
&adc1 { athrill,adc-channel-microvolts = <13 2250000>; };
```

## CAN

FlexCAN3 is the CAN port of the board, and DroneCAN works on it. Put it on a [bus between machines](../../docs/device-bus.md)
in a tree of your own, and give the same name in the file of `--bus-config`:

```dts
#include "mr-tropic.dts"
&flexcan3 { athrill,bus = "can1"; };
```

In PX4, set `UAVCAN_ENABLE` to `1` and `UAVCAN_NODE_ID` to a number that no other node has, save and restart.
`uavcan status` then lists the other nodes. PX4 uses classic frames at 1 Mbit/s here.
With the default `cycle_us` of 1000 the port sends about one frame in each cycle. With 47 or less it is as fast as the line.
Without `athrill,bus` the port is there, but nobody acknowledges. After 16 tries a frame waits until the program looks at the
errors, or for ever.

## SD card

`DEVICE_CONFIG_SDCARD_IMAGE sd.img` puts a card into the slot: a file with the contents of the whole card, which PX4 changes.
An empty file is enough, as PX4 formats the card at the first start. Make it 8 GB, which takes only the room that is used:
`mkfile -n 8g sd.img` on a Mac, `truncate -s 8G sd.img` on Linux. On a card of 1 GB, the FAT32 that PX4 asks NuttX for does not fit.
The flight log is then `/fs/microsd/log/<date>/<time>.ulg`, from arming to disarming.

## Stop a motor

`DEVICE_CONFIG_ESC_MOTOR_STOP 2@60000` stops the third motor 60 seconds after power-on: 0 is output 1, and `+` joins more
of them. Its ESC goes on answering, with the speed and current of the motor that runs down. PX4 v1.18.0 looks for a failed
motor only with `FD_ACT_EN 1`, and the limits have to fit the aircraft:

```
param set FD_ACT_EN 1
param set MOTFAIL_C2T 18.9
param set MOTFAIL_OFF 5
param set MOTFAIL_TIME 0.1
```

`MOTFAIL_C2T` is the current of a motor at full thrust, here that of the x500 of Hakoniwa. In a hover at 2.5 m PX4 says
`Motor failure: Motor 3 undercurrent detected` after 0.2 seconds, and the aircraft is on the ground after 0.8 seconds. With
only `FD_ACT_EN 1` PX4 did not name the motor: by default it waits for a second.

On a real board it is open whether the answers arrive. PX4 asks for its two lines to be swapped (`-x`), but NuttX's driver
for this chip has no such request, and the board gives the pin of the transmitter for both. Here the ESCs are connected to
the receiver of LPUART7.

## When all sensors stop

All sensors can stand still for a moment, as all of them use the eDMA. This is a mistake in the NuttX of PX4 v1.18.0. A UART sends from a ring,
and when the data ends exactly at the end of the ring, NuttX adds a descriptor of length 0. That is an error for the eDMA, and NuttX has told it to halt on an error.
On TEL1 with MAVLink it happens every few minutes, with a ground station or without one.

It goes on by itself. The errors come two at a time, and the halt ends with the second one, after some microseconds here. A real board with an i.MX RT1176 does
the same, and there 19 of 444 halts took longer, up to 269 ms ([apache/nuttx#20881](https://github.com/apache/nuttx/issues/20881)). It is not known for the RT1064 of this board.
See [the eDMA](../../docs/design/state/nxp-imx-edma.md#halt-after-an-error).

MAVLink can stay on. NuttX has [corrected it](https://github.com/apache/nuttx/pull/20893), and so has the main branch of PX4
([PX4-Autopilot#29901](https://github.com/PX4/PX4-Autopilot/pull/29901)), but not v1.18.0.

## What PX4 says at the start

| Message | Why |
|---|---|
| no BMM350 on I2C bus 4, and no other compass or barometer that the script looks for | no model, or not on this board. A chip that is not there gives no ACK |
| `mount failed`, once | the card is empty. `formatting /dev/mmcsd0` and `card formatted` follow |
| `mount failed`, `format failed`, `Missing FMU SD Card`, `dataman_client` timeout | no `DEVICE_CONFIG_SDCARD_IMAGE` |
