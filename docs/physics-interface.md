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
| The LiDARs, with the rays of the physics | `board/common/src/hako_lidar_host.cpp` |
| Gazebo's physics ([board/gazebo](../board/gazebo/README.md)) | `board/gazebo/src/gazebo_physics.cpp` |
| Hakoniwa Drone's physics | `board/hakoniwa-drone/src/hakoniwa_drone_physics.cpp` |

The Robot Runtime link, and the in-process link with several aircraft or with an aircraft extension, do not use the
interface yet.

## One step

1. The physics gets the last command of every motor, 0 to 1.
2. It goes one step on.
3. The true motion of the body `vehicle` is read. The rotor vibration is separate from it, if the physics has one.
4. Every sensor instance measures that motion. The vibration goes to the inertial sensors only.
5. A LiDAR whose scan is due casts its rays into the world as the step left it.
6. The sample gets the time of the step's end. The device reads it when the CPU has come to that time.

The device makes one step for each sample, in one thread. With `athrill3 --physics`, the conductor starts the steps.

## A LiDAR

A LiDAR needs the shape of the world, not only the vehicle's motion, so a physics may offer rays
(`IPhysics::create_ray_caster`). They give true distances and move nothing. What a real LiDAR adds is the matter of the
sensor implementation, as for the chips.

The code that casts the rays is not in this repository. A physics hands its world to the rays of an implementation of
sensors ([ray caster provider](https://github.com/hakoniwalab/hakoniwa-sensor-adapter/blob/main/docs/spec/ray-caster-provider.md)),
and those cast into it. They are the rays of the implementation that the physics names (`IPhysics::rays_implementation`),
else those that the LiDAR's own implementation brings.

- It is in the file of `HAKO_SENSOR_DEVICE_SENSORS` with the type `lidar`, a `body` (default `vehicle`) and a `mount`
  ([A LiDAR of the world](sensor-host.md#a-lidar-of-the-world)). The implementation `reference` of
  hakoniwa-sensor-adapter is built in.
- It measures on the multiples of its period, and a scan has the time of the step that ended then. The first scan that
  machines get is the first one that ends after the start.
- Gazebo's physics takes the rays of the implementation `gazebo` (hakoniwa-sensor-adapter-gazebo), for a LiDAR of any
  implementation. Without it, a LiDAR stops the start-up, with the reason.
- Hakoniwa Drone's physics hands MuJoCo's model and data to the rays that the LiDAR's own implementation brings, so the LiDAR
  must be of an implementation with rays for MuJoCo. `reference` has none: with it, the start-up stops, with the reason.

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

It takes one vehicle for the process, which may belong to any one of several machines. `HAKO_SENSOR_DEVICE_TRUTH_LOG` is
not available.

A LiDAR sees the MuJoCo model of the airframe (`modelPath` in its configuration). It was tried on macOS. On
Linux it is switched on, but was neither built nor tried yet. Windows does not have it yet:

- Its implementation is a library that brings rays for MuJoCo, listed in `implementations`. All LiDARs are of the same one.
- Obstacles are geoms of the model's `<worldbody>`, for example
  `<geom name="wall" type="box" pos="15 0 2" size="0.1 15 2" />`: `pos` is the middle, x north, y west, z up, in metres, and
  a box has half of its size on each axis.
- The world is handed over as MuJoCo leaves it after its step. With the integrators `Euler`, `implicit` and `implicitfast`,
  the vehicle's place in it is one step old: at 8 m/s and a step of 0.5 ms, 4 mm. With `RK4` it is a few micrometres off.

## Requirements

| Id | Guarantee |
| --- | --- |
| ADV-PHYSICS-001 | One step for each sample: commands, step, true motion, sensors; the vibration goes to the inertial sensors once |
| ADV-PHYSICS-002 | A failed step is final and gives its reason; a missing value is reported as missing |
| ADV-PHYSICS-003 | A physics that does not fit stops the start-up with the reason |
| ADV-PHYSICS-004 | A LiDAR measures the world as its step left it; its scans are numbered, timed and kept the same way for every physics |

The full statements and their tests are in [docs/spec](spec/items-physics.md).
