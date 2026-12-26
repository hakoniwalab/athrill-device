# The Raspberry Pi Mouse in a world

`athrill,raspimouse-body` is the body of RT Corporation's Raspberry Pi Mouse:
the drivers of its two stepper motors, and a physics simulation in which they
turn the wheels and its distance sensors see the walls. It is a model plugin (docs/adding-a-board.md, "Supply a model
plugin"):

| File | What |
|---|---|
| `board/raspimouse/src/raspimouse_body.c` | the model: pulses, direction and power to the wheels' speeds, distances to voltages, and the time |
| `board/raspimouse/src/raspimouse_world.c` | the mouse's wheels and sensors by their names in the world, and the trace |
| `board/robot-runtime/src/hako_sensor_device_link_robot_runtime.c` | the world in the [Hakoniwa Robot Runtime](https://github.com/hakoniwalab/hakoniwa-robot-runtime) (MuJoCo), by its embedded C API |

The last one knows nothing of the mouse. It is behind the same interface, `board/common/src/hako_sensor_device_link.h`,
as Gazebo and the Hakoniwa Drone.

The physics runs in Athrill's process and thread, by function calls. The world
makes a step whenever its time is over in the simulated time (1 ms with the usual
models), with the angle that the motors have turned in that time. So a run gives
the same result every time. A reset of the machine leaves the mouse where it is.

## With other machines in the process

An Athrill that runs several machines in one process (`--machine`) can have a mouse in each, in a world of its own.
With `--physics` athrill3 lets the worlds make their steps, while all machines wait at the end of a cycle:

```bash
athrill3 --physics build/athrill_raspimouse.so --machine ... --machine ...
```

Give the same path as in `DEVICE_CONFIG_DEVICE_PLUGIN_<n>`. With a cycle that is no longer than a step of the world
(1 ms) the mouse moves the same to the bit as without `--physics`. With a longer one the wheels still turn as the
pulses say, but the distances are those of the cycle's start.

## Build

The Robot Runtime's `docs/design-embedded-runtime.md` says how to build and
install it. Then:

```bash
cmake -S . -B build -DATHRILL_DEVICE_WITH_ROBOT_RUNTIME=ON -DCMAKE_PREFIX_PATH=<Robot Runtime's prefix>
cmake --build build --target athrill_raspimouse
```

## Devicetree

```dts
body: body {
	compatible = "athrill,raspimouse-body";
	step-gpios = <&gpio 12 0>, <&gpio 13 0>;	/* left, right */
	dir-gpios = <&gpio 16 0>, <&gpio 6 0>;
	enable-gpios = <&gpio 5 0>;
	athrill,forward-levels = <0 1>;
	athrill,steps-per-turn = <400>;
	/* optional: the distance sensors' voltages */
	athrill,reflection-distance-micrometer = <10000 600000>;
	athrill,reflection-microvolt = <3300000 0>;
};

light-sensors {
	compatible = "athrill,raspimouse-light-sensors";
	led-gpios = <&gpio 4 0>, <&gpio 17 0>, <&gpio 27 0>, <&gpio 22 0>;	/* left, left front, right front, right */
	athrill,ambient-microvolt = <0 0 0 0>;
	value-source = <&body>;
};
```

## Configuration

| Key in `device_config.txt` | Value |
|---|---|
| `DEVICE_CONFIG_DEVICE_PLUGIN_<n>` | `athrill%2Craspimouse-body=<path of athrill_raspimouse.so>` |
| `DEVICE_CONFIG_RASPIMOUSE_MANIFEST` | the Robot Runtime's manifest of the mouse and its surroundings |
| `DEVICE_CONFIG_RASPIMOUSE_SENSOR_LIBRARY` | optional: a library with the sensor implementations that the manifest names |
| `DEVICE_CONFIG_RASPIMOUSE_SENSOR_FUNCTION` | its function `int32_t f(void)` that registers them |
| `DEVICE_CONFIG_RASPIMOUSE_TRACE_FILE` | optional: a CSV file with a line for each step of the world |

The manifest needs two velocity actuators, `left_wheel` and `right_wheel`, whose
positive speed is forward. With a table of reflections it also needs four range
sensors: `ls`, `lf`, `rf` and `rs` (left, left front, right front, right).
The trace has the distances that they see, in m, `inf` for nothing, and the place of the body
`body_state/base_footprint` if the manifest has it, and 0 if not.

## The motors

Each rising edge is a step of 1/400 turn. A step takes as long as the last two
edges lay apart, at most 10 ms, and what is left of it when the next edge comes
is made with that one. So the angle is exactly that of the edges, and an even
rate gives an even speed. Without power the wheels stand still; those of a real
mouse could be turned by hand.

The world gets speeds, not angles: how closely its wheels follow is up to the
model's actuators.

## The distance sensors

The mouse has no sensor that gives a distance: an LED lights, and the voltage of a
phototransistor goes up with the light that an obstacle sends back. The world
gives the distance, and the table of the `body` node the voltage that this light
adds: `athrill,reflection-distance-micrometer`, going up, and as many
`athrill,reflection-microvolt`, at most 64. Between two distances it is on a
straight line, and before the first and behind the last one it stays the same.
At each conversion the world is first brought up to the present time; how
often a distance changes is up to the world's sensors.

The table above is not measured. It is a straight line over the whole range of the
A/D converter. A real sensor's voltage falls much faster at first than later, and
depends on the wall's colour and angle. For values as on a real mouse put a
measured table there. Without a table `athrill,raspimouse-light-sensors` needs
fixed voltages of its own, `athrill,reflection-microvolt`.
