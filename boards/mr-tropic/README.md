# NXP MR-Tropic

An i.MX RT1064 (`../nxp-imxrt`) with the console on LPUART6, 57600 baud. An unmodified PX4 v1.18.0 (`nxp_mr-tropic`)
starts to `nsh>`, keeps its settings over a restart, reads the ICM45686 on LPSPI3 and knows how the board is tilted.
**It does not fly yet**: I2C, the compass, the barometer, the GPS, the ADC and the SD card are missing.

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

## Tilt the board

The sensors read `bench_sensor`, a board at rest and level. `DEVICE_CONFIG_STM32_SENSOR_BENCH 1` gives them noise, as a
real sensor has. For another position, give `bench_sensor` what an accelerometer would show, forward, right and down.
This is 30 degrees to the right:

```dts
&bench_sensor { athrill,acceleration-mm-per-s2 = <0 (-4903) (-8493)>; };
```

`listener sensor_accel` shows it at once. `listener vehicle_attitude` needs about 30 seconds, and has no heading.
The ICM45686 is mounted with `yaw-90`, the `-R 2` of PX4's start script.

## What PX4 says at the start

| Message | Why |
|---|---|
| no BMI088 on SPI bus 4 | no model yet: LPSPI4 has no chip, and a line without a chip reads 1 |
| no compass or barometer, `mount failed`, `format failed`, system power unavailable | no I2C, no card, no ADC |
| `dataman_client` timeout | its file is on the SD card |
