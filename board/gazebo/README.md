# Gazebo link: stock PX4 on Athrill, flying a Gazebo x500

The stock PX4 firmware for the Pixhawk 4 (`px4_fmu-v5_default.elf`, PX4 v1.17.0) runs on Athrill's emulated
STM32F765. Its own drivers read the emulated sensor chips and drive the emulated PWM outputs. The vehicle is PX4's
Gazebo x500, simulated by gz-sim inside the Athrill process.

This is not PX4 SITL. In SITL, PX4 is built for the host and talks to a separate `gz sim` process over gz-transport.
Here the firmware is the unchanged ELF for the real board, and Gazebo is a library inside `athrill3`: one process,
one thread, one virtual clock. Each sensor sample is one Gazebo physics step, so the flight does not depend on how
fast the host is.

```text
athrill3 process (one thread)
  PX4 v1.17.0 px4_fmu-v5 (unchanged ELF)
    | SPI / I2C / UART / PWM registers
  Pixhawk 4 board models (BMI055, MS5611, IST8310, GNSS, timers)        athrill-device
    | chip values                       ^ motor commands 0..1
  sensor host (per-chip mount, noise, random stream)                     board/common
    ^ true motion after each step       | rotor speeds
  Gazebo link: gz::sim::Server, RunOnce(false) per 500 us step           board/gazebo
    (x500 Actuators component in, base_link state from the ECM out; no gz-transport)
```

Status (2026-11-29): flown on macOS arm64 (Apple M2 Pro): take-off to 2.5 m and a 40 s hover, the last 10 s at
2.47-2.51 m, about 1.7 to 2.2 times real time. Reproduced on 2026-12-15 by following this page from an empty
directory (main at 967c7cd, same Mac): `PASS`, the last 10 s at 2.50-2.53 m, `RTF 2.25`. As a Hakoniwa asset in the Business Pack Recipe it is flown from
QGroundControl and seen in the browser at real time (the Recipe's pacer holds it there; without the pacer it runs
1.7 to 1.8 times real time, so Hakoniwa costs about a tenth). The procedure with QGroundControl and the browser is
the Business Pack's [guide (Japanese)](https://github.com/hakoniwalab/hakoniwa-business-pack/blob/main/docs/athrill-px4-gazebo-guide-ja.md), checked from an empty directory on macOS arm64 and on WSL2 Ubuntu 24.04
(2026-12-15); athrill-target-stm32's
[docs/gazebo.md](https://github.com/hakoniwalab/athrill-target-stm32/blob/main/docs/gazebo.md) has it in English,
with the speed measurements. Gazebo's own sensor models are a build option, flown on 2026-12-15 on macOS arm64 and
WSL2 Ubuntu 24.04: [Gazebo's own sensor models](#gazebos-own-sensor-models). Not yet checked: the procedure of this page
on Linux (see Limits), run-to-run repeatability of a flight.

## How it works

- **The physics.** `src/gazebo_physics.cpp` puts Gazebo behind the [physics interface](../../docs/physics-interface.md);
  what follows the physics is the same as for Hakoniwa Drone. Each sample the device asks for is one physics step: the
  motor commands of the last sample go to the x500's
  `Actuators` component (PX4's `MulticopterMotorModel` takes it in preference to its gz-transport topic), calls
  `Server::RunOnce(false)`, and reads the base link's pose, velocity, angular velocity and accelerations from the
  ECM in the same thread. The world is Physics only: no Gazebo sensor systems, rendering or scene broadcaster.
- **Axes and gravity.** Gazebo's world axes are read as NWU (x north, y west, z up), the body as FLU; the x500 starts
  facing north. Gravity is 9.80665 m/s², the sensor host's g0, so a vehicle at rest reads 1 g.
- **Motors.** A PWM pulse of 1000-2000 us is a command u of 0..1 (athrill-device's PWM map). The physics turns it into
  150 + 850 u rad/s, and 0 rad/s for u = 0, as PX4's own Gazebo bridge does for `gz_x500` (`SIM_GZ_EC_MIN/MAX`).
- **Sensors.** The board is the light Pixhawk 4: the ICM-20689 is disabled (PX4 probes it and finds nothing), so the
  BMI055 at 2 kHz is the only IMU and a 500 us physics step serves every chip. Each chip has a sensor instance of the
  sensor host (`examples/px4-x500/sensors/`), with data-sheet noise.
- **PX4 parameters.** `examples/px4-x500/x500-gz-params.sh`: airframe x500 v2 (4019) with its own gains, the rotor
  geometry, hover thrust and thrust model of PX4's `4001_gz_x500`, the motors on AUX1-4, and the light board's chips
  counted as calibrated. The first run writes them to the emulated F-RAM (`fram.bin`).

## Run it (macOS arm64)

This page runs the flight headless, without Hakoniwa, and checks it with `fly.py`. To fly it from QGroundControl and
watch the x500 in a browser, use the Business Pack's [guide](https://github.com/hakoniwalab/hakoniwa-business-pack/blob/main/docs/athrill-px4-gazebo-guide-ja.md) instead: its Recipe fetches and builds everything
in one workspace.

Needed: Xcode command line tools, CMake 3.22 or later, git, Python 3, [pixi](https://pixi.sh), and
the Hakoniwa core installed at `/usr/local/hakoniwa` (the sensor device's CMake project needs it for its default
library; see the repository README, "Build the device"). No Gazebo installation: pixi puts gz-sim into
`board/gazebo/.pixi` (about 2 GB).

pixi installs into `~/.pixi/bin`. If `pixi --version` is not found, put it on the `PATH` of the terminal you use:

```bash
curl -fsSL https://pixi.sh/install.sh | sh    # only if pixi is not installed yet
export PATH="$HOME/.pixi/bin:$PATH"
pixi --version
```

The commands below use `$HOME/athrill-gazebo` as the working directory. Any empty directory works, as long as
the repositories stay side by side in it: `run.sh` finds athrill-target-stm32 and PX4-gazebo-models next to
athrill-device.

### 1. Sources

Everything goes side by side in one directory. The versions come from `board/gazebo/versions.txt`.

```bash
mkdir -p "$HOME/athrill-gazebo" && cd "$HOME/athrill-gazebo"
git clone https://github.com/hakoniwalab/athrill-device.git
V() { awk -v k="$1" '$1 == k { print $2 }' athrill-device/board/gazebo/versions.txt; }
git clone https://github.com/toppers/athrill.git && git -C athrill checkout -q "$(V athrill)"
git clone https://github.com/hakoniwalab/hakoniwa-pdu-registry.git && git -C hakoniwa-pdu-registry checkout -q "$(V hakoniwa-pdu-registry)"
git clone https://github.com/hakoniwalab/hakoniwa-sensor-adapter.git && git -C hakoniwa-sensor-adapter checkout -q "$(V hakoniwa-sensor-adapter)"
git clone https://github.com/hakoniwalab/hakoniwa-sensor-adapter-airsim.git && git -C hakoniwa-sensor-adapter-airsim checkout -q "$(V hakoniwa-sensor-adapter-airsim)"
git clone https://github.com/PX4/PX4-gazebo-models.git && git -C PX4-gazebo-models checkout -q "$(V PX4-gazebo-models)"
git clone -b "$(V athrill-target-stm32)" https://github.com/hakoniwalab/athrill-target-stm32.git
```

`athrill-target-stm32` gives the SD card and MAVLink helper scripts of its examples; `PX4-gazebo-models` gives
the x500 model (the commit PX4 v1.17.0 uses for `Tools/simulation/gz`).

### 2. Gazebo libraries

gz-sim 10.5.0 and gz-sensors 10.2.0 from conda-forge, with `dtc` and `pymavlink`, into
`athrill-device/board/gazebo/.pixi`:

```bash
cd "$HOME/athrill-gazebo/athrill-device/board/gazebo"
pixi install
```

### 3. The sensor device with the Gazebo link

```bash
cd "$HOME/athrill-gazebo/athrill-device/board/gazebo"
pixi run cmake -S ../common -B ../../build-gz -DCMAKE_BUILD_TYPE=Release \
  -DATHRILL_ADDRESS_WIDTH=32 -DHAKO_SENSOR_DEVICE_BUILD_GAZEBO=ON \
  -DCMAKE_PREFIX_PATH="$PWD/.pixi/envs/default;/usr/local/hakoniwa"
pixi run cmake --build ../../build-gz --target hako_sensor_device_gz --parallel
```

The result is `athrill-device/build-gz/libhako_sensor_device_gz.dylib`.

### 4. athrill3 and the PX4 firmware

From the athrill-target-stm32 release; the ELF is checked against `versions.txt`:

```bash
cd "$HOME/athrill-gazebo"
V() { awk -v k="$1" '$1 == k { print $2 }' athrill-device/board/gazebo/versions.txt; }
R=https://github.com/hakoniwalab/athrill-target-stm32/releases/download/$(V athrill-target-stm32)
curl -LO "$R/athrill3-$(V athrill-target-stm32)-macos-arm64.tar.gz"
curl -LO "$R/px4_fmu-v5_default.elf"
curl -LO "$R/SHA256SUMS"
shasum -a 256 -c --ignore-missing SHA256SUMS
echo "$(V px4-fmu-v5-elf-sha256)  px4_fmu-v5_default.elf" | shasum -a 256 -c
tar xzf "athrill3-$(V athrill-target-stm32)-macos-arm64.tar.gz"
```

### 5. Fly

Two terminals. In the first, PX4 on Athrill with Gazebo:

```bash
cd "$HOME/athrill-gazebo/athrill-device/board/gazebo"
V() { awk -v k="$1" '$1 == k { print $2 }' versions.txt; }
env -u DYLD_LIBRARY_PATH pixi run examples/px4-x500/run.sh "$HOME/athrill-gazebo/px4_fmu-v5_default.elf" \
  "$HOME/athrill-gazebo/athrill3-$(V athrill-target-stm32)-macos-arm64/athrill3" \
  "$HOME/athrill-gazebo/athrill-device/build-gz/libhako_sensor_device_gz.dylib"
```

The first run makes the emulated SD card with the parameters and boots PX4 once to store them in `fram.bin`
(a minute or two), then starts the flight run. Wait for `PX4 on Athrill with Gazebo in process`. To start again
from scratch, delete `fram.bin` and `sd.img` in `examples/px4-x500`.

In the second, arm, take off to 2.5 m and check the hover (athrill-target-stm32's `fly.py`, with the pixi
environment's Python, which has `pymavlink`):

```bash
cd "$HOME/athrill-gazebo/athrill-device/board/gazebo"
pixi run python3 "$HOME/athrill-gazebo/athrill-target-stm32/examples/px4-hakoniwa/fly.py"
```

The first start after `pixi install` loads Gazebo's libraries for the first time, which takes macOS up to about half
a minute (about 3 s afterwards). `fly.py` gives up after a few seconds: if it ends with `Connection refused`, leave
the first terminal running and start `fly.py` again.

It ends with `PASS` when the vehicle holds 2.5 m (±0.3 m) over the last 10 s of a 40 s hover. Before that it prints
the speed of the run, `RTF <x> over the hold`: the simulation time over the wall time of the hover (1.7 to
2.2 on an Apple M2 Pro). To fly from QGroundControl instead, skip `fly.py` and add a TCP link to `127.0.0.1:5760`
(one client at a time); nothing holds this headless run to real time, so it flies about twice as fast as the wall
clock. `fly.py` ends after the check, but the flight keeps running: stop the first terminal with Ctrl+C.

The release `athrill3` has the JIT and tick skip built in; `examples/px4-x500/device_config.txt` turns both on
(`DEVICE_CONFIG_STM32_JIT 1`, `DEVICE_CONFIG_DEVICE_TICK_SKIP 1`), and the speeds above are with both. PX4's log of the flight, without mounting the SD card image:

```bash
cd "$HOME/athrill-gazebo/athrill-device/board/gazebo/examples/px4-x500"
python3 "$HOME/athrill-gazebo/athrill-target-stm32/examples/px4-hakoniwa/get-sd-file.py" sd.img --newest '*.ulg' flight.ulg
```

## Gazebo's own sensor models

By default the physics is Gazebo's and the sensor models are the sensor host's `airsim` adapters. The sensors can also
be Gazebo's (gz-sensors, through hakoniwa-sensor-adapter-gazebo): IMU, magnetometer, barometer and GPS. They measure
the true motion read from Gazebo and go through the same chips and buses to PX4's drivers. Gazebo's sensor
*systems* are still not loaded: only the models are used, so the speed stays (below).

Get the adapters, then build the device with them and fly as in steps 3 and 5:

```bash
cd "$HOME/athrill-gazebo"
V() { awk -v k="$1" '$1 == k { print $2 }' athrill-device/board/gazebo/versions.txt; }
git clone https://github.com/hakoniwalab/hakoniwa-sensor-adapter-gazebo.git && git -C hakoniwa-sensor-adapter-gazebo checkout -q "$(V hakoniwa-sensor-adapter-gazebo)"
cd athrill-device/board/gazebo
pixi run cmake -S ../common -B ../../build-gz -DHAKONIWA_SENSOR_ADAPTER_GAZEBO_DIR="$HOME/athrill-gazebo/hakoniwa-sensor-adapter-gazebo"
pixi run cmake --build ../../build-gz --target hako_sensor_device_gz --parallel
env -u DYLD_LIBRARY_PATH SENSOR_MODELS=gazebo pixi run examples/px4-x500/run.sh "$HOME/athrill-gazebo/px4_fmu-v5_default.elf" \
  "$HOME/athrill-gazebo/athrill3-$(V athrill-target-stm32)-macos-arm64/athrill3" \
  "$HOME/athrill-gazebo/athrill-device/build-gz/libhako_sensor_device_gz.dylib"
```

The same build still flies with the default models when `SENSOR_MODELS` is not set.

**Noise and rates** (`examples/px4-x500/sensors-gazebo/`) are those of the default models (`examples/px4-x500/sensors/`),
which the speed comparison with Hakoniwa Drone uses too, so the two can be compared. They are not the values of
PX4's Gazebo `x500_base`. Error of each model at rest, measured over 200 simulated seconds at a 500 us step:

| Sensor | Rate | Standard deviation, `airsim` | Standard deviation, `gazebo` |
| --- | --- | --- | --- |
| Gyroscope | 2000 Hz | 0.002099 rad/s | 0.002097 rad/s |
| Accelerometer | 2000 Hz | 0.02171 m/s² | 0.02170 m/s² |
| Magnetometer | 100 Hz | 3.00 mgauss | 3.00 mgauss |
| Barometer | 40 Hz | 2.49 Pa | 2.51 Pa |
| GPS | 10 Hz | no noise | no noise |

The IMU values are 1/√2 of what the data-sheet noise density gives at 2 kHz: the `airsim` model takes sample times
below its `min-sample-time` (default 1 ms) as 1 ms. The `gazebo` values follow what that model puts out.

**Speed** (2026-12-15, 4 hovers each, alternating, all `PASS`; medians):

| | Apple M2 Pro, macOS | Core Ultra 7 155H, WSL2 Ubuntu 24.04 |
| --- | --- | --- |
| Real-time factor, `gazebo` models | 2.36 (2.32 to 2.40) | 0.87 (0.84 to 0.92) |
| Real-time factor, `airsim` models | 2.39 (2.32 to 2.46) | 0.90 (0.81 to 0.94) |
| Sensor host per simulated second, `gazebo` | 6.3 ms | 26.6 ms |
| Sensor host per simulated second, `airsim` | 1.6 ms | 6.0 ms |

**Repeatability**: gz-sensors has one random number generator per process. Two boots of 25 simulated seconds without
MAVLink input left identical SD card and FRAM images; a flight has not been compared.

## Settings of run.sh

| Environment | Meaning |
| --- | --- |
| `MAVLINK_TCP_PORT` | PX4's TELEM1 MAVLink on this TCP port (default 5760), for QGroundControl or `fly.py` (one client at a time) |
| `MAVLINK_UDP_PEERS` | send TELEM1 over UDP to these `IPv4@port` peers (separated by spaces) instead of serving TCP, for example `"127.0.0.1@19410 127.0.0.1@14550"` for [Hawkeye](https://github.com/PX4/Hawkeye) and QGroundControl at the same time. Needs an `athrill3` with the UART's UDP link (athrill-target-stm32 v1.1.0 or later) |
| `MAVLINK_TCP_PORT2` | also TELEM2 (normal MAVLink, 57600) on this TCP port. Not yet working: a client gets PX4's heartbeat but no home position |
| `HAKO_GZ_STATE_LOG` | a text line of the x500's state every 0.1 s of simulation time (time, position, velocity, attitude, rotor speeds), to this file or `-` for standard output; each line starts with `GZ`, so `tail -f` follows the flight |
| `HAKO_GZ_LOG_RECORD_PATH` | Gazebo's own log of the world (gz-sim LogRecord, `state.tlog` and the model files) in this directory, for playback in Gazebo |
| `SENSOR_MODELS` | `airsim` (default) or `gazebo`: the sensor models ([Gazebo's own sensor models](#gazebos-own-sensor-models)) |
| `ATHRILL_WORK_DIR` | where `fram.bin`, `sd.img` and the run's files are kept (default: `examples/px4-x500`) |
| `ATHRILL_PREPARE_ONLY` | `1`: make `sd.img` and `fram.bin`, then stop |
| `ATHRILL_OPTIONS` | options for `athrill3` before the ELF, e.g. `--hakoniwa athrill --pdudef ...` with an `athrill3` built with Hakoniwa |
| `ATHRILL_TARGET_ROOT` | athrill-target-stm32, for its SD-card scripts (default: next to athrill-device) |
| `PX4_GZ_MODELS` | PX4's Gazebo models (default: `PX4-gazebo-models/models` next to athrill-device) |

A fourth argument of `run.sh` is a file of lines added to the flight's device configuration, e.g.
`HAKO_SENSOR_DEVICE_PUBLISH_ASSET athrill`: with an `athrill3` that is the Hakoniwa asset `athrill`, the sensor device
then writes the x500's pose to Hakoniwa's visual-state PDU for a Hakoniwa viewer (the Hakoniwa Business Pack Recipe
`athrill-pixhawk-px4-gazebo-x500-viewer` does this with QGroundControl and a browser).

## A LiDAR

The world can have boxes and LiDARs, 2D and 3D, that see them.

**A LiDAR needs hakoniwa-sensor-adapter-gazebo**: it has the code that casts the rays into Gazebo's world, which this
device hands over to it. Build the device with it as in [Gazebo's own sensor models](#gazebos-own-sensor-models)
(`HAKONIWA_SENSOR_ADAPTER_GAZEBO_DIR`), or give its library `hakoniwa_gazebo_sensors`, built with gz-sim, as `gazebo` in the
`implementations` of `sensors.json`. Without it, a world with a LiDAR does not start, and the message tells why.

The boxes are part of the world's configuration (`gz-x500.json.in`):

```json
"obstacles": [{"center": [6.1, 0, 2], "size": [0.2, 10, 4], "yawDeg": 0}],
"rayStartM": 0.1
```

A LiDAR is a sensor: it is in `sensors.json`, next to the chips ([A LiDAR of the world](../../docs/sensor-host.md#a-lidar-of-the-world)):

```json
{"name": "lidar", "type": "lidar", "implementation": "reference", "config": "lidar.json",
 "body": "vehicle", "mount": {"positionM": [0.1, 0, -0.3]}}
```

and `lidar.json` is what the implementation reads. For `reference`, which is built in:

```json
{"type": "lidar", "update_rate": 10, "scan_mode": "instant",
 "scan": {"horizontal": {"samples": 1081, "min_angle": -2.35619449, "max_angle": 2.35619449}},
 "range": {"min": 0.1, "max": 30.0}}
```

`body` is the vehicle's link (`vehicle`, the default) or another link of the model by its name. `mount` is in that link's
axes, x forward, y right, z down, as for the chips. With PX4's model `model://x500_lidar_2d`, `"body": "link"` and
`"positionM": [0, 0, -0.055]` are its own LiDAR.

- **Distances are true ones.** `reference` adds no noise and casts all rays of a scan at one moment. Errors of a real
  LiDAR come from another implementation of hakoniwa-sensor-adapter that has them.
- **Gazebo's own LiDAR** is `"implementation": "gazebo"`: gz-sensors' LiDAR without rendering, with its Gaussian noise.
  Its configuration is a `<sensor type="lidar">` of SDFormat or the JSON form of it
  ([hakoniwa-sensor-adapter-gazebo](https://github.com/hakoniwalab/hakoniwa-sensor-adapter-gazebo#lidar)). Its rays start
  at its shortest range, so `"rayStartM": 0` is enough for it.
- **The rays start `rayStartM` from the sensor** (default 0.1). Gazebo cannot leave the vehicle out of its rays, so set it
  to the shortest range of the LiDAR, or to what clears the vehicle.
- Gazebo's rendering is not used: the physics engine casts the rays against the collision shapes. DART does that only
  with Bullet's collision detector, so a world with a LiDAR uses it, and a flight there is not the same as one without.
- **A world with a LiDAR and obstacles does not always repeat.** The same configuration gives one of two records, which
  differ from the first moments on the ground. It comes from Gazebo with Bullet's collision detector: gz-sim 10.5.0 alone,
  without Athrill, does the same (macOS arm64, the x500 at rest for 1 s, 24 runs each: 16 and 8 with seven boxes, 20 and 4
  with one). All 24 runs were the same without a box, and with seven boxes and Gazebo's default detector. The cause inside
  Gazebo is not known. Do not compare such flights bit by bit; judge them by several runs.
- Bullet's ray casting is iterative: 595 of 599 distances of a 2D LiDAR are right to 0.1 mm in the test below, the others to
  6.4 mm; a 3D one is right to 12 mm on the ground's large boxes.
- A cast is an update of Gazebo in which the time stands still. The physics is not changed by it. Gazebo tells a motion of
  less than about 1 um a step not at every step, and a cast makes it tell it: the values of a vehicle at rest may differ
  that much from a world without a LiDAR.
- **From an older version**: the world's configuration had the LiDAR itself, as `lidar`, with a noise `noiseM`. That is
  refused now, with a message that names this section.

The scans do not go to PX4. The model of a LiDAR reads them, in this machine or in another one of the same process.

## With other machines in the process

An Athrill that runs several machines in one process (`--machine`) can give the Gazebo vehicle to one of them, for
example a Pixhawk next to a machine of another kind. The process has one Gazebo world with one vehicle, so a second
machine that asks for one is refused with an error, and so is `HAKO_SENSOR_DEVICE_PUBLISH_ASSET`: Hakoniwa's output
needs a process that is one Hakoniwa asset. Ctrl+C ends all machines in order.

### Let athrill3 take the world on

Usually the Gazebo device takes the world on when its machine needs the next sample, on that machine's thread. With
`--physics` athrill3 does it for all machines, while they wait at the end of a cycle
([athrill_physics.h](../../include/athrill_physics.h)):

```bash
athrill3 --max-delay-usec 500 --physics "$PWD/../../build-gz/libhako_sensor_device_gz.dylib" --machine ... --machine ...
```

Give the same path as in `DEVICE_CONFIG_DEVICE_PLUGIN_0`: it is one library in the process, with one world. The cycle
is that of `--max-delay-usec`, or a multiple of it with `--physics-cycle-usec`. Samples come at their time in any case.
A cycle of one physics step (500 us) gives the same flight to the bit as without `--physics`; with a longer one the
motors' commands take effect up to a cycle late.

## Test the device

`hako_sensor_gz_machine_test` loads the built device as Athrill does and checks the rules above. It needs the world's
configuration that `run.sh` writes (`gz-x500-run.json` in `ATHRILL_WORK_DIR`; `ATHRILL_PREPARE_ONLY=1` is enough):

```bash
cd "$HOME/athrill-gazebo/athrill-device/board/gazebo"
pixi run cmake --build ../../build-gz --target hako_sensor_gz_machine_test
pixi run ../../build-gz/hako_sensor_gz_machine_test "$PWD/../../build-gz/libhako_sensor_device_gz.dylib" \
  "$PWD/examples/px4-x500/gz-x500-run.json" "$PWD/examples/px4-x500/sensors/sensors.json"
```

It ends with `0 failure(s)`. `hako_sensor_gz_lidar_test` compares the LiDAR's distances with those worked out from the
places of the boxes. It writes its own configurations into the last directory:

```bash
pixi run cmake --build ../../build-gz --target hako_sensor_gz_lidar_test
pixi run ../../build-gz/hako_sensor_gz_lidar_test "$PWD/../../build-gz/libhako_sensor_device_gz.dylib" \
  "$HOME/athrill-gazebo/PX4-gazebo-models/models" /tmp
```

For a device built without hakoniwa-sensor-adapter-gazebo, the path of its library `hakoniwa_gazebo_sensors` goes after
the directory.

## Files

| File | What it is |
| --- | --- |
| `src/gazebo_physics.cpp` | Gazebo behind the physics interface (gz-sim server, bridge system); it hands the world to the rays of hakoniwa-sensor-adapter-gazebo |
| `test/` | the checks of the built device ([above](#test-the-device)) |
| `probe/` | the same x500 stepped without Athrill: a check of RunOnce, the Actuators component and the ECM reads |
| `examples/px4-x500/run.sh` | makes the light board, the SD card and `fram.bin`, then runs the flight |
| `examples/px4-x500/pixhawk4-hakoniwa-sensors-lite.overlay` | the light board as an overlay on the committed `pixhawk4-hakoniwa.dtb` (the same as `boards/pixhawk4/pixhawk4-hakoniwa-sensors-lite.dts`, which needs the Zephyr tree) |
| `examples/px4-x500/gz-x500.json.in` | the world's configuration: model, spawn, seed, motor range, geodetic origin and magnetic field |
| `examples/px4-x500/sensors/` | the sensor instances and their noise (`airsim` models) |
| `examples/px4-x500/sensors-gazebo/` | the same instances with Gazebo's own sensor models |
| `pixi.toml`, `versions.txt` | the Gazebo libraries and the pinned sources |

## Limits

- **Sensor noise.** By default the chips' noise comes from the sensor host's `airsim` adapters with data-sheet values;
  Gazebo's own models are a build option ([above](#gazebos-own-sensor-models)).
- **Rotor vibration.** Gazebo has no rotor vibration model, so the IMU sees none.
- **Viewer.** Headless here; the Hakoniwa viewer needs an `athrill3` built with Hakoniwa (the release one has no
  Hakoniwa link) and the Business Pack Recipe.
- **Platforms.** Flown on macOS arm64 and on WSL2 Ubuntu 24.04 (x86_64). The WSL2 flights used the `athrill3` and state
  of a workspace prepared by the Business Pack's Recipes, and this library built there with that workspace's CMake
  settings. They did not follow the commands of this page, which are for macOS. On that PC
  the flight is slower than real time (table above).
