# Pixhawk 4 / FMUv5 Devicetree

`pixhawk4.dts` is the MIT-licensed board layer.  It includes Zephyr's
Apache-2.0 `stm32f765Xi.dtsi` from pinned Zephyr revision
`f3fc249035296b87c75fa808b3abf78829fe9378`.  The comments identify the
BSD-3-Clause PX4 board files from which wiring facts were taken.  No
ArduPilot hwdef text is used.

The base board keeps `/sensor-device` disabled and leaves the chip models on
the target-provided sensor source.  This is the DTB for self-contained PX4
SIH and bench runs.  `pixhawk4-hakoniwa.dts` includes the base, enables the
Hakoniwa node, and adds the `value-source` edges used by Hakoniwa and PIL.
`pixhawk4-hakoniwa-dshot.dts` includes that and puts motors 1-4 on a DShot ESC
(`athrill,dshot-esc` on TIM1 CH4..CH1, feeding the Hakoniwa sink) in place of
the PWM actuator map. PX4 v1.17.0 drives them with DShot600 when
`PWM_AUX_TIM0` is -3. The ESC sits on UART4 (TELEM4) and answers telemetry
requests with KISS frames, which PX4 reads with `DSHOT_TEL_CFG` 104.
Its fault-model is `athrill,esc-fault-schedule` with no stop: nothing changes
until a run sets the host value `DEVICE_CONFIG_ESC_MOTOR_STOP`, e.g. `2@40000`
to stop PX4's motor 3 at 40 s.
`pixhawk4-hakoniwa-dshot-asset.dts` makes the Hakoniwa sensor device the ESC's
fault-model, for Athrill as the Hakoniwa asset with the aircraft in process
(the in-process motor plugin): rotor faults then come from a
`hako_msgs/Disturbance` PDU, e.g. hakoniwa-threejs-drone's Rotor Fault Injection, or, without a Hakoniwa
runtime, from a file named by the host value `HAKO_SENSOR_DEVICE_ROTOR_FAULT_FILE` (one scale per motor, `1 1 0 1`
stops motor 3; read every 20 ms of virtual time), e.g. Athrill Studio's fault buttons.

`pixhawk4-hakoniwa-dshot-sensors.dts` includes the DShot board and gives each sensor chip its own sensor instance of
the in-process sensor host (`docs/sensor-host.md`): `icm20689`, `bmi055` (shared by its accelerometer and gyro),
`barometer`, `magnetometer` and `gps1`. The motors stay on the sensor device.

## Board voltages (STM32 ADC)

The board simulates the 5 V supply, the 3.3 V sensor rail and battery 1.

PX4 v1.17.0 reads the rails on ADC1 channels 10 and 11 and battery voltage
and current on channels 0 and 1. The battery gives 16 V and 0.5 A for
the electronics. The Hakoniwa DTS files use the aircraft's motor state for it.
Battery 2 (2 and 3), RSSI (8) and the spare inputs (4 and 14) read zero.

The board also holds the overcurrent signals of the two 5 V power switches
(PE15 and PF13, active low) high, which means no fault.

These satisfy PX4's power check (4.7 V to 5.4 V, no overcurrent). Enable it by
setting `CBRK_SUPPLY_CHK` to 0 instead of the bypass value 894281. The same
parameter also makes PX4 require a battery reading. Set `BAT1_N_CELLS`
to the pack's cell count so PX4 can judge the battery before arming. The
Hakoniwa x500 has four cells.

```sh
param set CBRK_SUPPLY_CHK 0
param set BAT1_N_CELLS 4
param save
```

ArduPilot reads the ADC by DMA, which this model does not support.

## DTBs

The checked-in blobs have SHA-256:

```text
eeffa743c4bfee5ad42ead23036aa3553f1a7b23beea0b2281b4a833910477ea  pixhawk4.dtb
2ae66bea307a06767a451f180dd86d0abdb42e30e529568f9b6e1b1a9843c9ff  pixhawk4-hakoniwa.dtb
3dd183d797c9a83e0b1f26fd6f9410834cd9958922a4e5069740b930bab97dff  pixhawk4-hakoniwa-dshot.dtb
7484c9c34400f97c2a986cb9d5918646de837d3dda0527a5898a8a9dd51285b6  pixhawk4-hakoniwa-dshot-asset.dtb
59222ceb9f56b0a51e0c873e86f78e855e1246b9514aeb46c25459b187a8b5f2  pixhawk4-hakoniwa-dshot-sensors.dtb
```

It was made with GNU cpp and dtc 1.7.x from a Linux container (Ubuntu
24.04, packages `cpp` and `device-tree-compiler`), from the repository
containing the pinned Zephyr sparse checkout (`dts`,
`include/zephyr/dt-bindings` and the `include/zephyr/sys/util_*.h` headers
they include):

```bash
ROOT=$PWD
ZEPHYR=$ROOT/zephyr/zephyr
mkdir -p "$ROOT/build"
cpp -nostdinc -undef -x assembler-with-cpp \
  -I "$ZEPHYR/dts" -I "$ZEPHYR/dts/arm" -I "$ZEPHYR/dts/common" \
  -I "$ZEPHYR/include" \
  -I "$ROOT/boards/pixhawk4" \
  "$ROOT/boards/pixhawk4/pixhawk4.dts" "$ROOT/build/pixhawk4.pre.dts"
cpp -nostdinc -undef -x assembler-with-cpp \
  -I "$ZEPHYR/dts" -I "$ZEPHYR/dts/arm" -I "$ZEPHYR/dts/common" \
  -I "$ZEPHYR/include" \
  -I "$ROOT/boards/pixhawk4" \
  "$ROOT/boards/pixhawk4/pixhawk4-hakoniwa.dts" \
  "$ROOT/build/pixhawk4-hakoniwa.pre.dts"
dtc -I dts -O dtb -o "$ROOT/boards/pixhawk4/pixhawk4.dtb" \
  "$ROOT/build/pixhawk4.pre.dts"
dtc -I dts -O dtb -o "$ROOT/boards/pixhawk4/pixhawk4-hakoniwa.dtb" \
  "$ROOT/build/pixhawk4-hakoniwa.pre.dts"
cpp -nostdinc -undef -x assembler-with-cpp \
  -I "$ZEPHYR/dts" -I "$ZEPHYR/dts/arm" -I "$ZEPHYR/dts/common" \
  -I "$ZEPHYR/include" \
  -I "$ROOT/boards/pixhawk4" \
  "$ROOT/boards/pixhawk4/pixhawk4-hakoniwa-dshot.dts" \
  "$ROOT/build/pixhawk4-hakoniwa-dshot.pre.dts"
dtc -I dts -O dtb -o "$ROOT/boards/pixhawk4/pixhawk4-hakoniwa-dshot.dtb" \
  "$ROOT/build/pixhawk4-hakoniwa-dshot.pre.dts"
cpp -nostdinc -undef -x assembler-with-cpp \
  -I "$ZEPHYR/dts" -I "$ZEPHYR/dts/arm" -I "$ZEPHYR/dts/common" \
  -I "$ZEPHYR/include" \
  -I "$ROOT/boards/pixhawk4" \
  "$ROOT/boards/pixhawk4/pixhawk4-hakoniwa-dshot-asset.dts" \
  "$ROOT/build/pixhawk4-hakoniwa-dshot-asset.pre.dts"
dtc -I dts -O dtb -o "$ROOT/boards/pixhawk4/pixhawk4-hakoniwa-dshot-asset.dtb" \
  "$ROOT/build/pixhawk4-hakoniwa-dshot-asset.pre.dts"
cpp -nostdinc -undef -x assembler-with-cpp \
  -I "$ZEPHYR/dts" -I "$ZEPHYR/dts/arm" -I "$ZEPHYR/dts/common" \
  -I "$ZEPHYR/include" \
  -I "$ROOT/boards/pixhawk4" \
  "$ROOT/boards/pixhawk4/pixhawk4-hakoniwa-dshot-sensors.dts" \
  "$ROOT/build/pixhawk4-hakoniwa-dshot-sensors.pre.dts"
dtc -I dts -O dtb -o "$ROOT/boards/pixhawk4/pixhawk4-hakoniwa-dshot-sensors.dtb" \
  "$ROOT/build/pixhawk4-hakoniwa-dshot-sensors.pre.dts"
```

The Zephyr include remains an external build input; it is not copied into
this repository.  If it is ever vendored, retain its Apache-2.0 notices and
attribution.
