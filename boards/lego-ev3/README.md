# AM1808 board

This board is compatible with LEGO(R) MINDSTORMS(R) EV3; LEGO is a trademark of the LEGO Group, which does not sponsor this.

`ev3.dtb` was built from this directory with dtc 1.7.2 and
`dtc -I dts -O dtb -o ev3.dtb ev3.dts`:

```text
53eaa938bcb1ab2b5ea32e7b3b0c7f569717dabe241b607e3eee3c1eb86c70af  ev3.dtb
```

The board includes [am1808.dtsi](../ti-am1808/am1808.dtsi). The ARM926 target
owns the CPU, the three memory regions and the interrupt controller. It
resolves each interrupt specifier to an AINTC input and samples FIQ and IRQ
through [athrill_aintc.h](../../include/athrill_aintc.h).

The assumed boot loader enables SPI0, ARM RAM, the CPU, DDR, UART1 and shared RAM.
The board uses a 300 MHz CPU, 24 MHz for timers 0 and 1, and 150 MHz for SYSCLK2
and ASYNC3. UART1 carries console channel 0. The image starts at 0xc0008000
in the 64 MiB DDR region. The other memory regions are 128 KiB of shared RAM
and 8 KiB of local RAM for the high vectors.

EDMA0 has two event queues and EDMA1 has one. Both provide 128 PaRAM sets.
The ARM receives region 0 completion and channel-controller error pulses on
inputs 11 and 12 for EDMA0 and 93 and 94 for EDMA1. The transfer controller
windows report idle. SPI0 uses SYSCLK2 and SPI1 uses ASYNC3. The SPI1 receive
and transmit events use EDMA0 channels 18 and 19.

The 178 × 128 ST7586S panel is on SPI1. The assumed wiring uses GP2[11] for
data/command, GP2[12] for active-low chip select and GP5[0] for active-low reset.
The board test exercises those pins through the GPIO registers. The program
uses them to initialize the panel and draw the console at 10 MHz.
Set [DEVICE_CONFIG_LCD_FILE](../../docs/configuration.md#am1808-lcd) to save
the display as a PGM. The [VNC screen](../../docs/configuration.md#vnc-screen)
shows the same pixels at four times the size by default.

The buzzer uses EPWM0B and SOUNDEN on GP6[15] (GPIO 111).
Its tones go to a text record, a WAV file or the computer's speaker: see [Buzzer](../../docs/configuration.md#buzzer).

MMCSD0 uses SYSCLK2, interrupts 16 and 17 and EDMA0 channels 16 (receive)
and 17 (transmit). MMCSD1 is disabled. Set
[DEVICE_CONFIG_SDCARD_IMAGE](../../docs/configuration.md#sd-card) to a writable
whole-card image. The board models no card-detect line. Without an image
the card gives no response.

EV3RT prints this line once at start, with or without a card, and goes on:

```text
mmcsdlib.c:224: Assertion `s == 0' failed.
```

It is expected and does not mean a card error. The driver expects MMCST0 to be
zero before its first data command, but DXRDY is 1 after a reset of the data
logic and reading does not clear it (SPRUH82C 26.4.3).

The board selects the revision 2.2 SYSCFG behavior, with the kicker disabled
(SPRUH82C 10.2.2 and 10.5.4). USB uses a register block.
USB reports completion of a controller soft reset on the first read.

## Motors and robot

The optional `lego,ev3-body` plugin connects motors A through D to EPWM1B,
EPWM1A, eCAP0 and eCAP1. It reads a Hakoniwa Robot Runtime JSON manifest.
Build with `-DATHRILL_DEVICE_WITH_ROBOT_RUNTIME=ON` and set `CMAKE_PREFIX_PATH`
to the installation containing `hakoniwa_robot_runtime`.

### What the robot's manifest must have

| Port setting | Named Runtime I/O | Units and behaviour |
| --- | --- | --- |
| `large=name` or `medium=name` | Velocity actuator with `ActuatorCommandV1` and `ActuatorStateV1` | Target and speed in rad/s, angle in rad |
| `touch=name` | `TouchV1` | Pressed switch |
| `colour=name` | `RgbImagesV1` | First camera, RGB8 pixels |
| `ultrasonic=name` | `RangeV1` | Metres, no echo beyond 2.55 m or for a non-finite reading |
| `gyro=name` | `ImuV1` | Sensor −Z in deg/s, clockwise positive from above |
| `DEVICE_CONFIG_EV3_BODY` (optional) | `BodyStateV1` | World position in metres and roll, pitch, yaw in radians for the trace |

Use the manifest's exact names. Leave unused ports unset. The physics step
must span a whole number of CPU clocks. The library and registration function
are needed only for external sensor implementations. Use the paths and
function supplied by your installation.

```text
DEVICE_CONFIG_DEVICE_PLUGIN_0 lego%2Cev3-body=/path/to/athrill_ev3.so
DEVICE_CONFIG_EV3_MANIFEST /path/to/robot.json
DEVICE_CONFIG_EV3_SENSOR_LIBRARY /path/to/sensors.so
DEVICE_CONFIG_EV3_SENSOR_FUNCTION register_sensors
DEVICE_CONFIG_EV3_MOTOR_A large=left
DEVICE_CONFIG_EV3_MOTOR_C large=right
DEVICE_CONFIG_EV3_SENSOR_1 touch=front
DEVICE_CONFIG_EV3_SENSOR_2 touch=rear
DEVICE_CONFIG_EV3_SENSOR_3 colour=camera
DEVICE_CONFIG_EV3_SENSOR_4 ultrasonic=sonar
DEVICE_CONFIG_EV3_BATTERY_MV 9000
DEVICE_CONFIG_EV3_BODY chassis
DEVICE_CONFIG_EV3_TRACE_FILE trace.csv
```

The battery defaults to 8000 mV. The board reads the current state at reset
and after each physics step. Until the first sample, touch is released,
distance has no echo, light is zero and gyro rate is zero. The gyro starts
at zero angle on reset and integrates once per new IMU timestamp.

The colour sensor averages the pixels whose centres lie inside the largest
centred circle that fits the image. RGB means run from 0 to 1 and reflected
light is the red mean in percent. The colour value can be up to one image
period old. The camera gives no separate ambient light, so ambient is zero.

The optional CSV trace has a header and one row per step. It records time in
microseconds, each connected motor's duty, brake and coast shares, target,
angle and speed, the connected sensors' readings and the named body's pose.

Both robot plugins accept `DEVICE_CONFIG_ROBOT_RUNTIME_COMMANDS` with entries
such as `0:arm:position:0.5,20:load:effort:-1,40:wheel:velocity:3`. Times are
nondecreasing milliseconds. Each command takes effect before the first step
starting at or after its time, after the board's motor writes for that step.
After a restore, the commands until the saved time have to be the same, and later ones can differ.
`DEVICE_CONFIG_ROBOT_RUNTIME_SEND` publishes the robot's state after each step:

| Value | Meaning |
| --- | --- |
| `0` or not set | Send nothing. |
| `1` | Send the outputs of the robot's own manifest to its endpoint. |
| Path of a manifest | Send the outputs of that manifest to its endpoint. The robot still comes from its own manifest. |

Runs with the same endpoint mix in one viewer. For several runs at once, give
each its own manifest and endpoint configuration with a free port, and start
its viewer with the same manifest. Sending needs `hakoniwa_robot_runtime_link`
at build time.

Set `DEVICE_CONFIG_ROBOT_RUNTIME_PARALLEL` to a decimal number from 0 to 8.
The default is `0` (synchronous). Use `0` with `--physics` or when tests copy
the machine. With a positive value N, a worker runs up to N steps ahead.
The first N steps after reset coast. The motor command measured in step k
drives step k+N. The CPU publishes each sensor sample and schedules encoder
edges at the boundary where that step ends.

Each bridge input follows its GPIO output or, when released, the shared PWM
net. The body integrates the four bridge states over each physics step.
Forward minus reverse gives duty. The velocity target adds the driven speed
at the battery voltage to the coast share of the last measured speed. Brake
contributes zero target speed.
`athrill,forward-inputs` selects the input that drives forward when it alone
is high. The encoder changes INT every degree and DIR halfway between INT
edges. `athrill,dir-equals-tacho-on-forward` selects whether the two GPIO
levels agree just after a forward edge. Both properties list A through D.
The defaults use IN0 and unequal levels. Both motor polarity settings are
assumptions. The real program must confirm the forward input and encoder phase
for each motor.

With `--physics`, give the conductor the same plugin path. For feedback on
each physics step, use a cycle no longer than that step.
Longer cycles retain every command and deliver the resulting motion at the
cycle boundary. To check the bridge and encoder with the example’s motor
and body names, run
`test_ev3_drive` with the plugin path, manifest path and trace output path.
The test uses a 1 ms step and only motors A and C.

## Input ports

An ADS7957 on SPI0 reads the ports' pins, the motor detection and the battery.
Ports 1 and 2 use UART1 and UART0. The kernel's own PRU program drives McASP
serializers as the UARTs of ports 3 (AXR4, AXR2) and 4 (AXR3, AXR1).
Without a robot, set `DEVICE_CONFIG_EV3_SENSOR_1` through `_4` to the bare
kind `touch`, `colour`, `gyro` or `ultrasonic`. Use `large` or `medium` for
`DEVICE_CONFIG_EV3_MOTOR_A` through `_D`. Leave empty ports unset.

Replace the old port settings `touch_1` and `touch_2` with `touch` on both
ports, or with `touch=name` for each named switch in a manifest. In
`DEVICE_CONFIG_EV3_INPUT_EVENTS`, the fields `touch_1` and `touch_2` refer
to the first and second touch switches in ascending port order. The script
uses comma-separated `<ms>:<name>:<value>` entries. The other fields are
`reflected`, `ambient`, `red`, `green`, `blue`, `distance_mm`, `angle` and `rate`.

## Buttons

The display's `athrill,screen-input` points to `gpio-keys`. Each button drives
its GPIO input high when pressed and low when released. Use the labels below
in `DEVICE_CONFIG_BUTTON_EVENTS`.

| Viewer key | Label | GPIO | Line | Linux code |
| --- | --- | --- | ---: | ---: |
| Left arrow | left | GP6[6] | 102 | 105 |
| Right arrow | right | GP7[12] | 124 | 106 |
| Up arrow | up | GP7[15] | 127 | 103 |
| Down arrow | down | GP7[14] | 126 | 108 |
| Enter | centre | GP1[13] | 29 | 28 |
| Esc | back | GP6[10] | 106 | 1 |

Hold Back to open the kernel console. Hold Back, Left and Right together
to switch the brick off.
