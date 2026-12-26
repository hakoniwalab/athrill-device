# Physics interface: one way to connect a physics to the boards

A physics (a simulator of the vehicle's motion) connects to the sensor device through `IPhysics`
([board/common/src/hako_physics.hpp](../board/common/src/hako_physics.hpp)). It only moves the vehicle and tells how
it moved. Everything after that, up to the values of the sensor chips, is the same for every physics.

```text
motor commands → IPhysics: one step → true motion → sensor instances (sensor host) → sensor chips → firmware
```

| Part | File |
| --- | --- |
| The interface | `board/common/src/hako_physics.hpp` |
| What is the same for every physics: the order, the time, errors | `board/common/src/hako_sensor_device_link_physics.cpp` |
| The sensors, from the true motion ([sensor host](sensor-host.md)) | `board/common/src/hako_sensor_host_runtime.cpp` |
| Hakoniwa Drone's physics | `board/hakoniwa-drone/src/hakoniwa_drone_physics.cpp` |

The Gazebo and Robot Runtime links, and the in-process link with several aircraft or with an aircraft extension, do not
use the interface yet.

## One step

1. The physics gets the last command of every motor, 0 to 1.
2. It goes one step on.
3. The true motion of the body `vehicle` is read. The rotor vibration is separate from it, if the physics has one.
4. Every sensor instance measures that motion. The vibration goes to the inertial sensors only.
5. The sample gets the time of the step's end. The device reads it when the CPU has come to that time.

The device makes one step for each sample, in one thread. With `athrill3 --physics`, the conductor starts the steps.

## Rules

- A physics knows no sensor. Sensor models of its own must be off; Hakoniwa Drone's airframe needs
  `"sensorModels": false` under `simulation`, or start-up stops.
- The world is NWU, a body FLU, in SI units, as in hakoniwa-sensor-adapter. A physics with other axes converts them itself.
- A value that the physics does not have is reported as missing, never as zero.
- A failed step is final. The reason is reported, and no more steps are made.
- Start-up stops with the reason when `HAKO_SENSOR_DEVICE_SENSORS` is not set, the physics cannot be created, it has no
  body `vehicle`, or its step is not whole microseconds.

## Use with Hakoniwa Drone

Build `hako_sensor_device_drone` as the [README](../README.md) tells, and give it for both plugins:

```text
DEVICE_CONFIG_DEVICE_PLUGIN_0 hakoniwa%2Csensor-device=/path/to/libhako_sensor_device_drone.dylib
DEVICE_CONFIG_DEVICE_PLUGIN_1 hakoniwa%2Csensor-instance=/path/to/libhako_sensor_device_drone.dylib
HAKO_AIRCRAFT_CONFIG_PATH /path/to/airframe
HAKO_SENSOR_DEVICE_SENSORS /path/to/sensors.json
```

It takes one vehicle for the process, which may belong to any one of several machines. There is no LiDAR yet, and
`HAKO_SENSOR_DEVICE_TRUTH_LOG` is not available.

## Requirements

| Id | Guarantee |
| --- | --- |
| ADV-PHYSICS-001 | One step for each sample: commands, step, true motion, sensors; the vibration goes to the inertial sensors once |
| ADV-PHYSICS-002 | A failed step is final and gives its reason; a missing value is reported as missing |
| ADV-PHYSICS-003 | A physics that does not fit stops the start-up with the reason |

The full statements and their tests are in [docs/spec](spec/items-physics.md).
