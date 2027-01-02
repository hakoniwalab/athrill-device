# NXP MR-Tropic

An i.MX RT1064 (`../nxp-imxrt`) with the console on LPUART6, 57600 baud. An unmodified PX4 v1.18.0 (`nxp_mr-tropic`)
starts to `nsh>`, keeps its settings over a restart, and knows from its ICM45686, IST8310 and BMP388 how the board is tilted,
where it points and how high it is. On `mr-tropic-hakoniwa.dtb` it takes off, hovers and lands with the aircraft of a
Hakoniwa sensor device. The ADC and the SD card are missing.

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

Each chip is mounted as PX4's start script says: the ICM45686 `yaw-90` (`-R 2`), the IST8310 `roll-180-yaw-90` (`-R 10`).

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
parameters, `CAL_ACC0_ID` and `CAL_GYRO0_ID` `3407898`, and `CAL_MAG0_ID` `396809`. Without an ADC, PX4 misses the 5 V of
the board and does not arm. `param set CBRK_SUPPLY_CHK 894281` switches this check off. Do that in a simulation only.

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

After 20 to 60 seconds PX4 can lose every sensor at once. MAVLink on TEL1 (and the GPS driver) send from a ring, and when
a transfer ends exactly at the end of the ring, NuttX adds a descriptor of length 0. This eDMA takes that for an error,
and NuttX has told it to halt on an error. Whether the real part does the same is open, see
[#424](https://github.com/hakoniwalab/athrill-device/issues/424). `mavlink stop -d /dev/ttyS2` avoids it, also in the air.

## What PX4 says at the start

| Message | Why |
|---|---|
| no BMI088 on SPI bus 4 | no model yet: LPSPI4 has no chip, and a line without a chip reads 1 |
| no BMM350 on I2C bus 4, and no other compass or barometer that the script looks for | no model, or not on this board. A chip that is not there gives no ACK |
| `mount failed`, `format failed`, `Missing FMU SD Card`, system power unavailable | no card, no ADC |
| `dataman_client` timeout | its file is on the SD card |
