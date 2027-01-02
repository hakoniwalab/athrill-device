# athrill-device

Virtual devices that connect firmware running on [Athrill](https://github.com/toppers/athrill) to the
[Hakoniwa](https://github.com/toppers/hakoniwa-drone-core) simulation.

The first device is the **Hakoniwa sensor device**. With it, unmodified PX4 firmware on Athrill flies the
Hakoniwa Drone x500 in MuJoCo: Processor-in-the-Loop (PIL).

Every sensor-model parameter, including the Hakoniwa link, trace, and in-process aircraft,
is listed in the [configuration reference](docs/configuration.md).

The repository also provides the target-independent Devicetree device-graph
framework in `include/`, `src/`, and `third_party/libfdt/`.  A target opts in
with `DEVICE_CONFIG_DEVICE_TREE`; without that key its existing device path is
unchanged.  The framework validates a DTB, resolves compatible models and
explicit plugins, constructs them in stable dependency order, rolls back a
failed build, and logs the exact DTB SHA-256 plus host-only values.

Build and test the framework on its own:

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
ctest --test-dir build --output-on-failure
```

On native Windows (Visual Studio or [Zig](cmake/zig-windows.cmake)), the standalone build also needs the Athrill core's
`unistd.h` and related headers via
`-DATHRILL_WINDOWS_COMPAT_INCLUDE_DIR=<athrill>/src/osdep/windows/include`,
which target builds pass automatically.

`libfdt` is the read-only subset pinned to dtc v1.7.2 and used under its
BSD-2-Clause option; its retained notice is in
`LICENSES/BSD-2-Clause-libfdt.txt`.

The checked-in boards, each with its source and blob documented:

| Board | SoC | Firmware checked |
| --- | --- | --- |
| [`pixhawk4`](boards/pixhawk4/README.md) | STM32F765 | PX4, ArduPilot |
| [`pixhawk6c`](boards/pixhawk6c/README.md) | STM32H743 | PX4 |
| [`nucleo-f767zi`](boards/nucleo-f767zi/README.md) | STM32F767 | Zephyr samples, built for Zephyr's `nucleo_f767zi` |
| [`nucleo-h743zi`](boards/nucleo-h743zi/README.md) | STM32H743 | Zephyr samples, built for Zephyr's `nucleo_h743zi` |
| [`mr-tropic`](boards/mr-tropic/README.md) | i.MX RT1064 | PX4. Takes off, hovers and lands with a Hakoniwa aircraft |
| [`lego-ev3`](boards/lego-ev3/README.md) | AM1808 (ARM926EJ-S) | Kernel start-up devices, EDMA3, MMC/SD, SPI and LCD |
| [`erbium`](boards/erbium/README.md) | Erbium (RV64) | PX4, and Zephyr samples built for Zephyr's `erbium` |

The nucleo boards include Zephyr's own board files unchanged. To add
another board, follow [Adding a board from a Devicetree](docs/adding-a-board.md).

```
  Hakoniwa Drone (aircraft service)        Athrill
  ┌─────────────────────────┐   shared    ┌──────────────────────────────┐
  │ physics (MuJoCo)         │   memory   │ Hakoniwa sensor device        │
  │ sensor model              │ ─────────▶ │ Devicetree model plugin       │
  │                          │ hil_sensor │   ↓ typed sources / chips      │
  │                          │ hil_gps    │ PX4 firmware (unmodified)      │
  │                          │ ◀───────── │   ↑ motor outputs (PWM)        │
  │                          │hil_actuator│                                │
  └─────────────────────────┘             └──────────────────────────────┘
```

Both sides move in lockstep on the data:
1. The sensor device waits for each `hil_sensor` sample.
2. It runs the CPU up to the sample's time and latches the sample, raising the data-ready interrupt.
3. It writes the motor outputs at that time to `hil_actuator`.
4. Hakoniwa Drone steps its physics on each `hil_actuator`.

Nothing depends on wall-clock time.

A second build of the device can run the Hakoniwa Drone aircraft inside the Athrill process instead, with the
same flight and no second process: see the design, [docs/in-process-aircraft.md](docs/in-process-aircraft.md).

Devices of different machines in one process talk over a communication bus with virtual time. The UARTs of
the STM32 and of Arm use it: [docs/device-bus.md](docs/device-bus.md).

A running simulation of the EV3 can be saved and continued later. The form of the files may still change:
[docs/design/snapshot.md](docs/design/snapshot.md).

## Layout

| Path | What |
| --- | --- |
| `board/common/` | The `hakoniwa,sensor-device` model plugin, common to all boards, with shared-memory and in-process link backends |
| `board/raspimouse/` | The Raspberry Pi Mouse's motors and its world in the Hakoniwa Robot Runtime, a plugin: [docs/raspimouse.md](docs/raspimouse.md) |
| `board/stm32f7xx/` | [Pixhawk 4 (STM32F765)](board/stm32f7xx/README.md) on Athrill STM32. The firmware reads the emulated chips with its own drivers, so **PX4 and ArduPilot** both work unchanged |
| `board/stm32h7xx/` | [Pixhawk 6C (STM32H743)](board/stm32h7xx/README.md) on Athrill STM32, using the same common device through the v6C sensor, GPS and FMU-output wiring |
| `board/gazebo/` | [Gazebo link](board/gazebo/README.md): gz-sim 10 in the Athrill process as the vehicle's physics (PX4's Gazebo x500), with the same common device and sensor host; stock PX4 on the light Pixhawk 4 flies it |
| `board/erbium/` | [AIFoundry Erbium (RISC-V)](board/erbium/README.md) on Athrill RISC-V. No chips: a PX4 driver reads the registers (**PX4 only**) |

## Build the device

Put the repositories side by side, as the defaults expect:

```text
work/
├── hakoniwa-pdu-registry/    # PDU C types (hako_mavlink_msgs)
├── athrill/                  # core headers for the retained EXDEV ABI
└── athrill-device/           # this repository
```

Build against the same Hakoniwa Foundation as Hakoniwa Drone. With the Business Pack, its install prefix is
`hakoniwa-business-pack/work/foundation/install`; set `HAKONIWA_FOUNDATION_PREFIX` to that path.

```bash
cd athrill-device
cmake -S board/common -B build-stm32 -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_PREFIX_PATH="$HAKONIWA_FOUNDATION_PREFIX" \
  -DATHRILL_SOURCE_DIR=/path/to/athrill -DATHRILL_ADDRESS_WIDTH=32
cmake --build build-stm32 -j
```

The result is `build-stm32/libhako_sensor_device.dylib` (`.so` on Linux).
Other locations of the PDU types can be given with `-DHAKO_PDU_REGISTRY_DIR=...`.
During the EXDEV migration window the same library exports both the model
plugin ABI and the legacy `athrill_ex_device` ABI. You must set
`ATHRILL_ADDRESS_WIDTH` to the bus width of the loading Athrill target (32
for STM32, 64 for the current RISC-V target); there is no cross-target
default. The EXDEV entry also rejects a width mismatch at load time, before
starting Hakoniwa or supplying sensor samples.

### In-process device on macOS and Linux

The in-process build is an opt-in second target for macOS, Linux, and Windows. Use a `hakoniwa-drone-core` checkout
at v5.2.0 or later and unpack the matching release archive into it. Use `mac.zip` on macOS or `lnx.zip` on Linux,
so that `mac/` or `lnx/` is beside `include/`. The archive must be from the same release as the checkout: the build takes
the MuJoCo version from the checkout's `MUJOCO_VERSION.txt`. On Linux, add the Hakoniwa Core install's `lib` directory to
`LD_LIBRARY_PATH` for the Drone libraries at run time.

```bash
cmake -S board/common -B build-stm32-inproc -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_PREFIX_PATH="$HAKONIWA_FOUNDATION_PREFIX" \
  -DHAKO_SENSOR_DEVICE_BUILD_INPROC=ON \
  -DATHRILL_SOURCE_DIR=/path/to/athrill -DATHRILL_ADDRESS_WIDTH=32 \
  -DHAKO_DRONE_ROOT=/path/to/hakoniwa-drone-core
cmake --build build-stm32-inproc -j
```

This produces `libhako_sensor_device_inproc.dylib` beside the default library and copies its two runtime release
dependencies beside it. Add `-DHAKO_SENSOR_DEVICE_BUILD_INPROC_MOTOR=ON` for
`libhako_sensor_device_inproc_motor.dylib`, which also gives the aircraft's rotor state to the DShot ESCs.
With `-DHAKO_SENSOR_DEVICE_SENSOR_HOST=ON` as well, `libhako_sensor_device_drone.dylib` is built too: Hakoniwa Drone's
physics behind the common interface of [docs/physics-interface.md](docs/physics-interface.md).

On all platforms, CMake searches for `nlohmann/json.hpp` in the Drone source tree and in standard include paths,
including the Hakoniwa Core install on `CMAKE_PREFIX_PATH`. Set the `HAKO_NLOHMANN_JSON_INCLUDE_DIR` cache variable
to the directory containing `nlohmann/json.hpp` to provide your own copy. The optional `HAKO_DRONE_SOURCE_DIR`
defaults to `HAKO_DRONE_ROOT`.

### In-process device on Windows (Zig)

Hakoniwa Drone's `win.zip` is built with [Zig](https://ziglang.org) from v5.5.0, so build this device with Zig too
(0.17.1 is the version tried), with CMake and Ninja; Visual Studio is not needed. The C++ libraries of Zig and of
Visual Studio do not mix: a device built with Visual Studio does not link with this `win.zip`.

- Unpack `win.zip` into the `hakoniwa-drone-core` checkout of the same release, so that `win/` contains
  `hako_service_c.dll`, its import library `hako_service_c.lib` and `mujoco.dll`. Get its `thirdparty/glm` submodule.
- `CMAKE_PREFIX_PATH` is a Hakoniwa Core install built with Zig. The Business Pack's Foundation on Windows is one, or
  build [hakoniwa-core-pro](https://github.com/hakoniwalab/hakoniwa-core-pro) with `toolchain: zig` as in its README.
- The Windows Core install omits nlohmann/json: point `HAKO_NLOHMANN_JSON_INCLUDE_DIR` to an include directory that
  contains `nlohmann/json.hpp`, such as `_deps/json-src/single_include` of the Core's build directory.

In PowerShell, from the `athrill-device` checkout, with `zig` and `ninja` on `PATH`:

```powershell
$droneRoot = 'C:/path/to/hakoniwa-drone-core'
cmake -S board/common -B build-stm32-inproc -G Ninja -DCMAKE_BUILD_TYPE=Release `
  "-DCMAKE_TOOLCHAIN_FILE=$($PWD.Path.Replace('\','/'))/cmake/zig-windows.cmake" `
  "-DCMAKE_PREFIX_PATH=C:/path/to/hakoniwa-core-install" `
  "-DATHRILL_SOURCE_DIR=C:/path/to/athrill" -DATHRILL_ADDRESS_WIDTH=32 `
  "-DHAKO_PDU_REGISTRY_DIR=C:/path/to/hakoniwa-core-pro/hakoniwa-pdu-registry" `
  -DHAKO_SENSOR_DEVICE_BUILD_INPROC=ON "-DHAKO_DRONE_ROOT=$droneRoot" `
  "-DHAKO_NLOHMANN_JSON_INCLUDE_DIR=C:/path/to/json/single_include"
cmake --build build-stm32-inproc --target hako_sensor_device_inproc
```

The build puts `libhako_sensor_device_inproc.dll` and copies of the two Drone DLLs in `build-stm32-inproc/`. When you
start Athrill yourself, put the Drone's `win/` directory first on `PATH` in that window, so that Windows finds
`hako_service_c.dll` and `mujoco.dll` when Athrill loads the device. The launchers of `athrill-target-stm32`
(`examples/px4-hakoniwa/run.py`, `examples/ardupilot-hakoniwa/run.sh`) do this.

```powershell
$env:Path = "$droneRoot/win;$env:Path"
```

`mujoco.dll` needs the Microsoft Visual C++ Redistributable (x64).

Checked on Windows 11 (2026-12-28) with Hakoniwa Drone v5.5.0 and an `athrill3.exe` built with Zig: PX4 v1.17.0 (2.51 to
2.52 m) and ArduCopter V4.7.2 (2.49 to 2.51 m) each took off, held 2.5 m and landed in 3 of 3 flights.

### In-process aircraft extensions

An aircraft extension can change the aircraft's environment while it flies (for example, wind) and read its
true state. Set `HAKO_SENSOR_DEVICE_AIRCRAFT_EXTENSION` to the name used in
`HAKO_SENSOR_DEVICE_AIRCRAFT_EXTENSION_ENTRY(name)` and set
`HAKO_SENSOR_DEVICE_AIRCRAFT_EXTENSION_LIBRARIES` to the libraries that provide it.
The interface is in [hako_sensor_device_aircraft_extension.hpp](board/common/include/hako_sensor_device_aircraft_extension.hpp).
The device calls the extension at each sensor sample, just before giving the aircraft its motor command.
Build the library with the same compiler and Hakoniwa Drone version as the device, with position-independent
code. The aircraft and its library are already in the process, so leave the Hakoniwa Drone library out of
the extension library.

## Use it

**Hakoniwa Drone (v5.0.0 or later):**
- airframe `config/drone/x500-athrill-px4`;
- PDU definition `config/pdudef/drone-pdudef-athrill-px4.json` (channels 19 `hil_sensor`, 20 `hil_gps`,
  21 `hil_actuator`).

Hakoniwa Drone's aircraft service is the conductor, the only one. Start it first, then Athrill, then
`hako-cmd start`.

**Athrill:** select `boards/pixhawk4/pixhawk4-hakoniwa.dtb` and explicitly map
`hakoniwa%2Csensor-device` to the plugin library in `device_config.txt`.
The memory definition needs no `DEV` line. Sensor chips and ordered PWM
actuators are connected to the model by phandles in the board DTB.

**Take-off over MAVLink:** the altitude of `MAV_CMD_NAV_TAKEOFF` is above mean sea level. Give the home altitude
plus the height to climb. QGroundControl does this for you.

For a prepared disposable copy of Athrill STM32's `examples/px4-hakoniwa`, the two launchers under `tools/` build
the mode-specific memory and device configuration, start the required processes, and wait. Run either script without arguments for its path list;
set `ATHRILL_TICKS` for a finite run and `HAKO_SENSOR_DEVICE_TRACE_PATH` to enable the exact trace. The Hakoniwa
launcher also honors `HAKO_CONFIG_PATH`. The in-process launcher defaults to `HAKO_AIRCRAFT_WORKER=1`; set it to
`0` to retain the serial stepping path for exact-result and performance comparisons.

## Checked

macOS (Apple M-series), Hakoniwa Drone v5.0.0 (sensor model v2), PX4 `px4_fmu-v5_default` on Athrill STM32 with
this model: the x500 arms and takes off to 2.51 m (target 2.5 m).

## Licence

MIT (see `LICENSE`). `board/erbium/px4/erbium-hakoniwa.patch` changes files of
[PX4-Autopilot](https://github.com/PX4/PX4-Autopilot), which are BSD-3-Clause; the patched files keep their licence.
