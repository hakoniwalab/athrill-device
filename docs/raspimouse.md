# The Raspberry Pi Mouse in a world

`athrill,raspimouse-body` is the body of RT Corporation's Raspberry Pi Mouse:
the drivers of its two stepper motors, and a physics simulation in which they
turn the wheels. It is a model plugin (docs/adding-a-board.md, "Supply a model
plugin") in `board/raspimouse/src`:

| File | What |
|---|---|
| `raspimouse_body.c` | the model: pulses, direction and power to the wheels' speeds, and the time |
| `raspimouse_world.h` | what it needs of a world |
| `raspimouse_world_robot_runtime.c` | the world in the [Hakoniwa Robot Runtime](https://github.com/hakoniwalab/hakoniwa-robot-runtime) (MuJoCo), by its embedded C API |

The physics runs in Athrill's process and thread, by function calls. The world
makes a step whenever its time is over in the simulated time (1 ms with the usual
models), with the angle that the motors have turned in that time. So a run gives
the same result every time.

## Build

The Robot Runtime's `docs/design-embedded-runtime.md` says how to build and
install it. Then:

```bash
cmake -S . -B build -DATHRILL_DEVICE_WITH_ROBOT_RUNTIME=ON -DCMAKE_PREFIX_PATH=<Robot Runtime's prefix>
cmake --build build --target athrill_raspimouse
```

## Devicetree

```dts
body {
	compatible = "athrill,raspimouse-body";
	step-gpios = <&gpio 12 0>, <&gpio 13 0>;	/* left, right */
	dir-gpios = <&gpio 16 0>, <&gpio 6 0>;
	enable-gpios = <&gpio 5 0>;
	athrill,forward-levels = <0 1>;
	athrill,steps-per-turn = <400>;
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
positive speed is forward. The trace has the place of the body
`body_state/base_footprint` if the manifest has it, and 0 if not.

## The motors

Each rising edge is a step of 1/400 turn. A step takes as long as the last two
edges lay apart, at most 10 ms, and what is left of it when the next edge comes
is made with that one. So the angle is exactly that of the edges, and an even
rate gives an even speed. Without power the wheels stand still; those of a real
mouse could be turned by hand.

The world gets speeds, not angles: how closely its wheels follow is up to the
model's actuators.

The distance sensors do not see this world yet: their voltages are those of the
Devicetree (`athrill,raspimouse-light-sensors`).
