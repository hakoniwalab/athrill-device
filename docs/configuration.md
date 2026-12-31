# Hakoniwa sensor model configuration

The Hakoniwa sensor is an explicit Devicetree model plugin for compatible
`hakoniwa,sensor-device`. The STM32 target configuration selects the DTB and
maps the compatible to the library; the DT memory map needs only ROM and RAM:

```text
DEVICE_CONFIG_DEVICE_TREE /opt/athrill/pixhawk4-hakoniwa.dtb
DEVICE_CONFIG_DEVICE_PLUGIN_0 hakoniwa%2Csensor-device=/opt/athrill/libhako_sensor_device.dylib
```

`%2C` is decoded to the compatible's comma by the target because Athrill's
unchanged configuration tokenizer treats a literal comma as a separator.
There is no `DEV` entry, model MMIO address, or dynamic-MPU scan.

For compatibility with boards that have not yet migrated, the production
libraries also retain `athrill_ex_device` and can still be loaded from a
legacy `DEV` memory line. This dual ABI is temporary through the documented
EXDEV deprecation gate; a library built from this tree must not silently lose
sensor values merely because a C-board configuration still uses EXDEV.

The Hakoniwa variant enables the node and makes the sensor chips reference it
with `value-source`; the ordered PWM model returns actuator values through the
same typed edge. Their `athrill,tick-before-value-source` markers preserve the
legacy cycle boundary: sensor consumers first observe the previously latched
aircraft sample, PWM then updates the sink, and only then does the aircraft
advance at that virtual clock. The base `pixhawk4.dtb` keeps the node disabled and has no
such edges, so SIH and bench runs need no plugin. Host-only link, channel,
airframe, and trace settings remain in `device_config.txt`.

## AM1808 UART

The `ti,da830-uart` node with `athrill,console` uses console channel 0.
The transmitter delivers each byte immediately. Input comes from debugger
injection or the target's `console_read` hook when the receiver is enabled.
For a serial peer, place the peripheral under the UART node and omit
`athrill,console`. The UART delivers each byte after its configured frame time.

## AM1808 LCD

Set `DEVICE_CONFIG_LCD_FILE` to a filename ending in `.pgm` to replace that
file on each update. For a sequence, give a prefix such as `lcd` to produce
`lcd-000000.pgm`, `lcd-000001.pgm` and so on. The binary PGM contains one
byte per pixel, with white at 255 and black at 0.

The display writes changed pictures after the programmed window wraps.
Updates within 20 ms of virtual time are combined. The last picture is
saved at shutdown, including a partially written window. Leave the option
unset to keep the image in memory only.

## Buzzer

The `pwm-beeper` node uses the PWM output while its optional enable line is
active. All three outputs are off by default.

| Key | Meaning |
| --- | --- |
| `DEVICE_CONFIG_BUZZER_FILE` | Text file with the header `time_ns,frequency_hz,duty,on`, the state at reset and one line per change. Frequency has three decimal places and duty is a fraction with six. Silence is `<time>,0,0,0`. |
| `DEVICE_CONFIG_BUZZER_WAV` | Mono, 16-bit PCM at 48 kHz, timed by the simulated clock from reset. |
| `DEVICE_CONFIG_BUZZER_SPEAKER` | Set to `1` for live sound on macOS or `0` for silence. |

The speaker plays the current tone at its programmed pitch. A slow simulation
holds each tone longer. A fast one shortens tones and may skip brief ones.
The speaker never queues tones for later playback.

The model covers tones from 1 Hz to 24 kHz. The record also shows frequencies
outside this range. The audio outputs are silent there. Playing samples through
the PWM and the acoustics of the real small speaker are outside the model.

## PL011 input

The last PL011 (`arm,pl011`) to listen on channel 0 takes debugger input and
reads terminal or TCP input on targets with `console_read`.
It drops keys stamped before the first receiver enable after reset.
Keys wait for space in the FIFO and for the file to finish typing.
They can arrive between prompts and after the file ends.
A PL011 on `athrill,bus` uses the bus alone.

| Key | Meaning |
| --- | --- |
| `DEVICE_CONFIG_PL011_RX_FILE` | A file whose characters arrive at 115200 baud while the receiver is on. |
| `DEVICE_CONFIG_PL011_RX_PROMPT` | Optional. Each line of the file starts only when this text (1 to 64 characters) is the last the UART has transmitted: the prompt of a shell. Write a space as `%20`, and `%`, `#`, `,` and `:` as `%25`, `%23`, `%2C` and `%3A`. |

The file follows the virtual clock, so each run gets the same input at the same time.

## CAN

The MCP2515 gets its oscillator from the first fixed clock in `clocks`, and drives `int-gpios` low when an
enabled interrupt is pending. The chip's `athrill,bus` names a CAN line in the [bus configuration](device-bus.md).
Without this name or a bus module it runs alone. Normal transmissions then miss ACK, and unless one-shot is
enabled they repeat. At TEC 128 the transmitter is error passive. Missing ACK alone leaves TEC at 128.

The bit rate comes from the oscillator, prescaler and segments programmed in CNF1–3. The time includes the
CRC-15, stuff bits and intermission. The model handles classic CAN frames, including extended IDs and remote
requests. Its timing helper also handles ISO CAN FD with an error-active sender and optional bit rate switching.
An FD frame at an MCP2515 raises a receive error. The bus decides ACK from the port state at the start.
The bus passes complete frames and models neither electrical faults nor mismatched bit rates.

## VNC screen

A board can have one screen. Set `DEVICE_CONFIG_SCREEN_VNC_PORT` to a decimal
port from 1 through 65535. One viewer at a time can connect to `127.0.0.1`.
Any local user who can connect can see the screen. The server uses RFB 3.8,
security type None and Raw encoding. The default is 32 bits per pixel. The
viewer can request 8, 16 or 32 bits with true colour and either byte order.

Set `DEVICE_CONFIG_SCREEN_VNC_WAIT` to 1 with a port to pause startup until
a viewer finishes the handshake and requests its first picture. The default
is 0 (start immediately), and later disconnects leave the machine running.

The CPU copies the picture only for a pending request, at most 20 times per
host second. Incremental updates send changed rows. The CPU applies input
during ticks and releases the viewer's held keys and buttons on disconnect.

**Raspberry Pi.** The [mailbox](adding-a-board.md#raspberry-pi-mailbox) needs
framebuffer memory. The desktop has the board's fixed size, with the picture
at the top left and black elsewhere. It is black before allocation, after
release and while blanked. For a US keyboard and absolute pointer, wire
`athrill,screen-input` to [USB input](adding-a-board.md#raspberry-pi-usb).
The viewer sends Shift separately.

**EV3.** The [LCD](#am1808-lcd) defaults to 712 × 512. Set
`DEVICE_CONFIG_SCREEN_SCALE` to an integer from 1 through 8 to repeat each
pixel that many times in both directions. PGM files stay at 178 × 128 and
work without a viewer. The arrows, Enter and Esc operate the
[buttons](../boards/lego-ev3/README.md#buttons).

For repeatable presses, set `DEVICE_CONFIG_BUTTON_EVENTS` to a comma-separated
list of `milliseconds:label:down` or `milliseconds:label:up` entries. Use
nondecreasing whole milliseconds since reset. Equal times follow list order.
The list works without VNC. A button stays pressed while either source holds it.

After a restore from a [snapshot](design/snapshot.md) the list can go on differently: change, add or remove any
entries later than the saved time. Those until then have to stay as they were, or the restore is refused.

On ARM926, use environment substitution to pass the strings through the
configuration reader, which splits commas and colons and reads bare numbers
as integers. For example, set these shell variables before starting Athrill.

```sh
export PORT=5900 WAIT=1 SCALE=4 BUTTONS=3500:centre:down,3650:centre:up
```

```text
DEVICE_CONFIG_SCREEN_VNC_PORT {PORT}
DEVICE_CONFIG_SCREEN_VNC_WAIT {WAIT}
DEVICE_CONFIG_SCREEN_SCALE {SCALE}
DEVICE_CONFIG_BUTTON_EVENTS {BUTTONS}
```

## Network card

`virtio,mmio` is a network card that Linux and others have a driver for: VIRTIO 1.2's
device 1, without offloads. `wiznet,w5500` is a chip on SPI, for systems that have no
driver for the former, such as Raspberry Pi OS (there with `dtoverlay=w5500`). `cdns,macb`
is the Ethernet MAC Cadence GEM with a gigabit PHY, a part of many processor chips. The
cable of each is a TCP connection:

| Key | Meaning |
| --- | --- |
| `DEVICE_CONFIG_ETHERNET_TCP_PORT` (`virtio,mmio`, `cdns,macb`), `DEVICE_CONFIG_W5500_TCP_PORT` (`wiznet,w5500`) | Decimal port from 1 through 65535. Athrill listens on `127.0.0.1` and accepts one client at a time; the link is up while one is connected. Without the key the link is always down. |

Each Ethernet frame has its size in front, 4 bytes with the highest first, as with
QEMU's `-netdev socket`. `tools/ethernet_user.py` is a small network of its own at the other
end, on Linux, macOS and Windows, without special rights: a router (192.168.77.1) with DHCP
and DNS. The machine gets 192.168.77.2 and reaches what the host reaches by TCP and UDP, and
the host's programs reach the machine by forwarded ports, here ssh by 2222:

```text
python3 tools/ethernet_user.py 127.0.0.1:7700 --forward 2222:22
```

With two cables the machines are in one network and also talk to each other directly. They get
192.168.77.2 and 192.168.77.3 in the order of the command line, and `--forward` leads to the
first. Give each its own MAC address. Set `DEBUG_FUNC_REAL_TIME 1` in both, as the network runs in the
time of the host. `DEVICE_CONFIG_WIFI_TCP_PORT` of a Wi-Fi chip is such a cable too:

```text
python3 tools/ethernet_user.py 127.0.0.1:7700 127.0.0.1:7701
```

With `--closed` the machine reaches nothing outside. `tools/ethernet_tap.py` connects a Linux machine, such as a
container, to it: it makes a network interface there, and the two are in one network,
with multicast. In Docker Desktop, with a program in the container:

```text
docker run --rm --cap-add NET_ADMIN --device /dev/net/tun -v "$PWD/tools:/t:ro" <image> \
  python3 /t/ethernet_tap.py host.docker.internal:7700 192.168.77.1/24 <command>
```

Set `DEBUG_FUNC_REAL_TIME 1` when the other end works in real time: without it, Athrill's
clock runs ahead of the other end's and timeouts come too early. When a frame arrives
depends on the host, so runs with a client are not the same as each other.

## SD card

`zephyr,sdmmc-disk` below the SD controller's node is the card:

| Key | Meaning |
| --- | --- |
| `DEVICE_CONFIG_SDCARD_IMAGE` | The image of the whole card, of 512 KB or more; what is beyond the last whole 512 KB is not used. What the system writes goes into the file, so give it a copy of an image that you want to keep. Without the key the slot is empty. |

`DEVICE_CONFIG_STM32_SDCARD_IMAGE` is the older name of the key and means the same on
every board.

On the EV3, the controller reads the image through MMCSD0. Without an image,
commands expecting a response time out according to MMCTOR.

The card has no erase, unlike a real one, and says so in its CSD: a system does not try it.
`fstrim -a` leaves the card out, `fstrim /` tells that it is not supported.

## Virtual disk

For a disk named `root` in the Devicetree, set the image path in `device_config.txt`.

```text
DEVICE_CONFIG_DISK_root /opt/athrill/root.img
```

The image must already exist and contain a positive whole number of 512-byte
sectors. Writes go directly to the file and survive a reset. A writable disk
needs exclusive access to the image. Several read-only disks can share it.

Each queue notification completes all pending requests at the current virtual
time. Host I/O can take time on the host. Athrill adds no virtual disk delay
and schedules no disk events.

## I2C EEPROM

For a `microchip,24lc64` node, set `reg` to a 7-bit I2C address from
`0x50` through `0x57`. To keep the contents across runs, set
`athrill,eeprom = "settings"` on the node and add this line to `device_config.txt`.

```text
DEVICE_CONFIG_EEPROM_settings settings.bin
```

Use 1 to 16 letters, digits or underscores for the name. Without the property
or its matching `DEVICE_CONFIG_EEPROM_<name>` key, the chip starts in memory
with every byte set to `0xFF`. A missing or empty file gets the same initial
contents. An existing image must be readable, writable and exactly 8192 bytes.

Writes wrap within a 32-byte page. STOP commits the page to memory and the
configured file. The chip then declines read and write requests for 5 ms of
target time. A reset keeps the contents, clears the write cycle and returns
the address pointer to zero.

## SPI flash

For an `espressif,esp32c3-flash` or `espressif,esp32s3-flash` node, set `athrill,flash = "main"` and add
this line to `device_config.txt` to load an image at startup.

```text
DEVICE_CONFIG_FLASH_main flash.bin
```

Use 1 to 16 letters, digits or underscores for the name. The file must be
readable and at most `size` bytes long. The chip fills the rest with `0xFF`.
Without a name or matching key, every byte starts at `0xFF`. Programming and
erasing affect only the simulated chip. Reset keeps its contents and clears
the mappings. A snapshot includes the entire chip.

## ESP32-C3 and ESP32-S3 CPU clock

The system node supplies the crystal and RC_FAST rates in Hz in
`athrill,clock-frequencies = <40000000 17500000>`. Both cells are required
and positive. Reset selects the crystal divided by two. Firmware selects the
source and divider in SYSCLK_CONF and the PLL period in CPU_PER_CONF.

With the optional ABI 1.39 `set_cpu_clock` hook, the target receives the rate
at build, reset, restore and each change. A change ends the instruction batch
and applies from the next instruction. Older targets can still read and write
the registers. See the [system model](design/state/esp32c3-system.md).

## ESP32-C3 and ESP32-S3 resets

The boards use `espressif,esp32c3-rtc-cntl` and `espressif,esp32s3-rtc-cntl`
with slow clocks `<136000 0 68359>` and interrupt source 27 or 39. Both timer groups point to it
with `athrill,reset-controller = <&rtc_cntl>`. Set `athrill,reset-causes`
to `<0x0b 0x07>` for group 0 and `<0x11 0x08>` for group 1. Without
both properties a group requests a system reset with reason zero.

The target supplies the reset hooks. ABI 1.38 adds `request_cpu_reset` for
a CPU restart. For other causes the target calls `athrill_device_reset()`
when it processes `request_system_reset`.

## Power monitor (INA228)

Add a `ti,ina228` child to an enabled I2C controller. Each numeric property
uses one 32-bit cell.

| Property | Value |
| --- | --- |
| `reg` | Required 7-bit I2C address from `0x40` through `0x4f`. |
| `shunt-resistor-micro-ohms` | Required shunt resistance from 1 to 1,000,000 µΩ. PX4's default `INA228_SHUNT` is 500 µΩ. |
| `athrill,bus-microvolt` | Required fixed bus voltage from 0 to 85,000,000 µV. |
| `athrill,current-microamp` | Signed fixed current in µA, default 0. |
| `athrill,temperature-millicelsius` | Signed die temperature from −40,000 to 125,000 millidegrees Celsius, default 25,000. |

For fixed readings, omit `value-source`. To follow the aircraft, set it to
a phandle such as `<&hakoniwa_sensor>` that provides `motor_status` (ABI 1.21).
The monitor reads up to 16 motors in order. It uses the first positive motor
voltage, falling back to the fixed voltage if none is available. As in the
aircraft's battery model, it sums the rotor currents reported with
`has_current` and adds the fixed current for the electronics. If the source
gives sensor values but no `motor_status` (a build without the aircraft), the
model logs a message and uses the fixed values. Any other node is an error.

For example, save this as your own DTS and compile it as in
[Adding a board](adding-a-board.md). The overlay adds the monitor at `0x45`
on I2C1 with a 16 V fallback and 0.5 A for the electronics.

```dts
#include "pixhawk6x-hakoniwa-dshot.dts"
#include "pixhawk6x-ina228.dtsi"
```

For Pixhawk 6C, include `pixhawk6c-hakoniwa-dshot.dts` followed by
`pixhawk6c-ina228.dtsi`. Start the driver as shown in the
[Pixhawk 6C README](../boards/pixhawk6c/README.md#ina228-on-power-port-1).

## Board voltages (STM32 ADC)

Use `athrill,stm32f7-adc` or `athrill,stm32h7-adc` as the first compatible
on the ADC block. It needs one 0x400-byte `reg` window starting at ADC1.
The model completes a single software-started conversion immediately.
Only ADC1 has configured inputs. Other ADCs in the block and unlisted
channels read 0 V. The model ignores the register block's read rules.

Use each channel at most once across the three channel properties. Channel
numbers run from 0 through 18 on F7 and 0 through 19 on H7.

| Property | Value |
| --- | --- |
| `athrill,adc-channel-microvolts` | One or more `<channel µV>` pairs. Give the pin voltage after any divider, from 0 to 0xffffffff µV. A 5 V rail divided by two gives 2,500,000 µV. |
| `athrill,adc-battery-voltage-channel` | One `<channel scale>` pair, 1 to 1,000,000 µV per volt of battery voltage. |
| `athrill,adc-battery-current-channel` | One `<channel scale>` pair, 1 to 1,000,000,000 µV per ampere. Negative current reads zero. |
| `athrill,bus-microvolt` | Fixed battery voltage from 0 to 85,000,000 µV. Required for a battery voltage channel. |
| `athrill,current-microamp` | Signed fixed current in µA, default 0. |
| `athrill,adc-reference-microvolt` | Reference from 1,000,000 to 5,000,000 µV, default 3,300,000. Inputs at or above it give the maximum code. |

Omit `value-source` for fixed readings. With `value-source = <&hakoniwa_sensor>;`
the model samples motor state at each battery conversion using the same
rules as the [INA228](#power-monitor-ina228). It uses the first positive
motor voltage, falling back to the fixed voltage, and adds the reported
motor currents to the fixed current. If the sensor source lacks motor
state, the model logs one message and uses the fixed values. It rounds
the scaled pin voltage down to whole microvolts.

Pixhawk 4, 6C and 6X use it for the 5 V supply, and Pixhawk 4 and 6X also for
the 3.3 V sensor rails. Pixhawk 4 and 6C also have battery 1, with a 16 V
fallback and a 0.5 A fixed load. The battery scales of 55,249 µV/V and
27,497 µV/A match PX4 v1.17.0's defaults for these two boards. The 6X uses the
INA228 for battery 1. See the notes for
[Pixhawk 4](../boards/pixhawk4/README.md#board-voltages-stm32-adc),
[6C](../boards/pixhawk6c/README.md#board-voltages-stm32-adc) and
[6X](../boards/pixhawk6x/README.md#board-voltages-stm32-adc).

To change a value, override it in your own DTS and compile it as in
[Adding a board](adding-a-board.md). This gives a weak 5 V supply of 4.5 V.

```dts
#include "pixhawk6c-hakoniwa-dshot.dts"

&adc12_common { athrill,adc-channel-microvolts = <18 2250000>; };
```

## Input lines held high

Use `athrill,gpio-high` for GPIO inputs that the board keeps high, such as
active-low fault signals without a fault. An STM32 input that nothing drives
reads low. List 1 to 16 lines in `gpios`. The pin level is high whatever the
active flag says. The Pixhawk boards use it for the overcurrent signals of the
5 V power switches.

```dts
/ {
    power-switches-ok {
        compatible = "athrill,gpio-high";
        gpios = <&gpioe 15 GPIO_ACTIVE_HIGH>, <&gpiof 13 GPIO_ACTIVE_HIGH>;
    };
};
```

## STM32 UART host links

Configure a UART link in `device_config.txt`. Use the STM32 UART or USART
number (1 through 8) for `<n>`.

| Key | Meaning |
| --- | --- |
| `DEVICE_CONFIG_STM32_UART<n>_TCP_PORT` | Decimal port from 0 through 65535. `0` disables the link. For a nonzero port, Athrill listens on `127.0.0.1` and accepts one client at a time. |
| `DEVICE_CONFIG_STM32_UART<n>_UDP_PEER_<k>` | One destination per key in `IPv4@port` form. Use consecutive keys starting at `1`, up to `8`. Use dotted decimal IPv4 without leading zeros in octets and a decimal port from 1 through 65535. |
| `DEVICE_CONFIG_STM32_UART<n>_UDP_LISTEN_PORT` | Optional decimal listen port from 1 through 65535. Requires at least one UDP peer. |

Athrill splits each configuration line at spaces, commas, and colons. Keep
these characters out of values so each line has exactly one key and one value.
TCP and UDP keys are mutually exclusive for the same UART, even when the TCP
port is `0`. Invalid configurations stop startup.

For example, to enable the TCP listener on USART2, use this line.

```text
DEVICE_CONFIG_STM32_UART2_TCP_PORT 5760
```

UDP uses one socket for both sending and receiving. Athrill binds it to
`127.0.0.1` when every peer is in `127.x.x.x`, or to `0.0.0.0` when any peer
is outside that range. Windows Firewall asks for permission when Athrill binds
to `0.0.0.0`. Athrill collects what the guest transmits and sends it when the
line has been quiet for 1 ms of guest time or 16 character times, whichever is
longer, or when 4096 bytes are waiting, so a MAVLink packet usually leaves as
one datagram. Every peer gets the same datagrams. Replies to the bound port reach the UART.
`_UDP_LISTEN_PORT` fixes that port. If the key is omitted,
the OS picks a port and Athrill logs it. The link keeps working if a peer is
down or starts later.

The following is a UDP configuration for USART2.

```text
DEVICE_CONFIG_STM32_UART2_UDP_PEER_1 127.0.0.1@19410
DEVICE_CONFIG_STM32_UART2_UDP_PEER_2 127.0.0.1@14550
DEVICE_CONFIG_STM32_UART2_UDP_LISTEN_PORT 14560
```

## DShot ESC host values

The DShot ESC and its schedule fault model read these flight-specific values
from `device_config.txt`:

| Key | Meaning |
| --- | --- |
| `DEVICE_CONFIG_ESC_MOTOR_POLES` | Positive even motor pole count from 2 through 64 for every motor of every DShot ESC instance. It overrides each instance's `athrill,motor-poles`; without either value, the default is 14. An invalid host value is a construction error. |
| `DEVICE_CONFIG_DSHOT_ESC_FILE` | Optional path for a one-line trace of every DShot frame. |
| `DEVICE_CONFIG_ESC_MOTOR_STOP` | Schedule fault-model stops in `motor@time-ms[+...]` form. It overrides the model's `athrill,motor-stop` pairs. |

## Scenario files and the CRSF receiver

A scenario feeds time-tagged values to a model on the target clock, so inputs
such as a pilot's sticks are replayed in lockstep with the physics (inputs sent
from the host over MAVLink follow the host's clock instead). The format and the
hold rule are ADV-SCENARIO-001/002:

```text
# comments start with '#'
time_ms,roll,pitch,throttle,yaw,arm,mode
0,1500,1500,1500,1500,1102,1102
40000,1520,1490,1510,1500,1102,1500
```

`time_ms` is the target clock in milliseconds; a channel has no value before
the first row, holds each row's value until the next row, and keeps the last
row's value afterwards.

The first reader is `athrill,crsf-receiver`, a child of a UART node
(ADV-CHIP-CRSF-001..003). Its `athrill,channel-names` maps CRSF channels 1..16
to scenario channels whose values are RC pulse widths in microseconds. Put
`athrill,peer-line = <420000 8 0 1 0>` on the UART so the receiver's bytes
decode only at the CRSF line settings (ADV-UART-007); PX4's `rc_input` then
locks onto CRSF and not onto another protocol while it scans.

| Key | Meaning |
| --- | --- |
| `DEVICE_CONFIG_RC_SCENARIO_FILE` | Scenario file of every CRSF receiver; replaces `athrill,scenario-file`. Give an absolute path: the simulator's working directory is not the run directory. |
| `DEVICE_CONFIG_RC_SCENARIO_OFFSET_MS` | Milliseconds added to every row time (a number, fractions allowed); replaces `athrill,scenario-offset-ms`. |

`athrill,mavlink-scenario` (ADV-CHIP-MAVLINK-001..003) is a MAVLink ground
station on a UART: put it as the child of the UART the flight controller uses
for MAVLink (TELEM1, UART7 on fmu-v6x) instead of the TCP link. From the
scenario's first row it sends a HEARTBEAT every second and a
SET_POSITION_TARGET_LOCAL_NED every 50 ms with the channels `x`, `y`, `z`
(metres, local NED) and `yaw` (radians), and a COMMAND_LONG when the optional
channel `arm` (MAV_CMD_COMPONENT_ARM_DISARM) or `mode` / `submode` (PX4 main and
sub mode, MAV_CMD_DO_SET_MODE) changes. PX4 accepts the switch to Offboard only
while setpoints stream, so start the setpoint rows before the row that sets
`mode` to 6.

```text
time_ms,x,y,z,yaw,arm,mode
20000,0,0,0,0,0,0
25000,0,0,0,0,1,0
26000,0,0,-1.5,0,1,6
```

| Key | Meaning |
| --- | --- |
| `DEVICE_CONFIG_MAVLINK_SCENARIO_FILE` | Scenario file of every MAVLink scenario model; replaces `athrill,scenario-file`. Give an absolute path. |
| `DEVICE_CONFIG_MAVLINK_SCENARIO_OFFSET_MS` | Milliseconds added to every row time; replaces `athrill,scenario-offset-ms`. |

A board overlay for the Pixhawk 6X revision 6 (compile it as in
docs/adding-a-board.md; it is not in `boards/`, because the model needs its
scenario file to be constructed and the generated board tests have none):

```dts
#include "pixhawk6x-rev6-hakoniwa-dshot-sensors.dts"

&uart7 {
	gcs {
		compatible = "athrill,mavlink-scenario";
		athrill,scenario-file = "scenario/offboard.csv";
	};
};
```

`tools/ulog_offboard_scenario.py` writes a scenario from a PX4 ULog flown in
Offboard: its `trajectory_setpoint` from the arming on, relative to the start
position and turned so that the replay starts heading north, Offboard and arming
before it and AUTO_LAND after it. PX4's own clock starts about 92 ms after the
target clock (the boot before its timer), which shows when the ULog is compared
with the scenario. Set `simulation.randomSeed` in the airframe for repeatable
runs.

## Shared-memory Hakoniwa link

These keys apply to `libhako_sensor_device`:

| Key | Meaning |
| --- | --- |
| `HAKO_SENSOR_DEVICE_ASSET` | Hakoniwa polling asset name. If absent, the plugin remains passive. |
| `HAKO_SENSOR_DEVICE_ROBOT` | Robot owning the sensor, GPS, and actuator PDUs. Required with the asset. |
| `HAKO_SENSOR_DEVICE_SENSOR_CHANNEL` | Decimal `HakoHilSensor` channel. |
| `HAKO_SENSOR_DEVICE_GPS_CHANNEL` | Decimal `HakoHilGps` channel. |
| `HAKO_SENSOR_DEVICE_ACTUATOR_CHANNEL` | Decimal `HakoHilActuatorControls` channel. |
| `HAKO_SENSOR_DEVICE_TRACE_PATH` | Optional line-buffered exact-bit sensor/GPS/actuator trace. |

The model waits for each newer sensor sample, schedules the firmware at that
sample's virtual time, exposes the latest sensor/GPS values to the chip
models, and publishes the most recently returned PWM actuator values at the
same time.

## In-process aircraft

These keys apply to `libhako_sensor_device_inproc`. The asset, robot, and
channel keys are not used by this build.

| Key | Meaning |
| --- | --- |
| `HAKO_AIRCRAFT_CONFIG_PATH` | Hakoniwa Drone airframe directory or `drone_config_0.json`; required to start the in-process link. |
| `HAKO_AIRCRAFT_WORKER` | `1` (default) steps the aircraft concurrently; `0` uses serial stepping for comparisons. |
| `HAKO_AIRCRAFT_WORKER_SPIN_USEC` | With the worker: how long [us] each side of the handoff spins before it sleeps. `0` (default) sleeps at once; `1000` makes a PX4 X500 run about 8% faster in wall time, with the same results, but keeps one host core busy. |
| `HAKO_AIRCRAFT_WIND` | [Wind over time](in-process-aircraft.md#wind-over-time): `ms north east down,...` in m/s. |
| `HAKO_SENSOR_DEVICE_TRACE_PATH` | Optional exact-bit sensor/GPS/actuator trace. |

## Dependency-free board checks

The top-level build also produces `athrill_hakoniwa_sensor`, a passive plugin
with no Hakoniwa dependency. With `DEVICE_CONFIG_STM32_SENSOR_BENCH 1` it
provides the same deterministic stationary bench sample and GPS fix as the
legacy STM32 board path. It is intended for board boot and regression gates,
not a replacement for either Hakoniwa link library.
