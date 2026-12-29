# EV3 robot side: motors, sensors and the robot's world

Code: `board/ev3/src/ev3_body.c`, `ev3_motors.c`, `ev3_runtime.c`, with `board/robot-runtime/src/` for the link to the world.
They are one model (`lego,ev3-body`) with one saved state.
Sources: `boards/lego-ev3/README.md` (Motors and robot), the EV3 Hardware Developer Kit, chapter 16, `docs/physics-interface.md`,
and the interface `include/athrill_device_if.h` (PWM, GPIO, EV3 input).

The world (the Robot Runtime with its physics and sensors) is another owner and saves itself. This part turns the pins of the
motor drivers into a speed for each wheel, has the world make one step at a time, and turns what the wheels and sensors did into pulses
and readings, at the clock when that step is over.

## 1. Parameters P

| Name | From | Meaning |
|---|---|---|
| `D` | the world's step and the CPU's frequency | clocks of one step, whole and at least 1 |
| `ahead` | `DEVICE_CONFIG_ROBOT_RUNTIME_PARALLEL` | 0 to 8 steps that a worker is ahead. 0 with a conductor |
| `cycle` | `--physics` | µs between two boundaries of the conductor, 0 without one |
| `kind[m]` | `DEVICE_CONFIG_EV3_MOTOR_A` to `_D` | none, large, medium |
| `fwd[m]`, `eq[m]` | device tree | the input that drives forward, and whether INT = DIR after a forward edge |
| `V` | `DEVICE_CONFIG_EV3_BATTERY_MV` | battery voltage |
| `port[s]` | `DEVICE_CONFIG_EV3_SENSOR_1` to `_4` | none, first or second touch, colour, gyro, ultrasonic |
| `K` | `D`, `cycle` | samples kept: `(1 s + cycle) / step + 2` |
| `script` | `DEVICE_CONFIG_ROBOT_RUNTIME_COMMANDS` | commands for the world with their times, sorted |
| `net(m, c)` | PWM part, restored too | level of the motor's PWM pin during clock `c` |
| `W` | the world, restored too | takes speeds, makes a step, tells its time, wheels and sensors |

Events: a driver input or the detection line changes, a tick, a boundary of the conductor, a reset, and a reader asks for a sample.

## 2. Hidden state X

For the whole robot:

| Name | Type | Range | Meaning |
|---|---|---|---|
| `origin` | clock | | the last reset |
| `n` | u64 | at least 1 | samples so far. Sample `i` is that of the clock `origin + i*D` |
| `past` | `min(n, K)` samples | | the last ones: touch[2], light, colour, distance, angle, rate |
| `queue` | commands of 0 or more steps | empty without a conductor | steps that are over but wait for the conductor |
| `early` | `ahead` results | | steps the world has made, but whose clock has not come: sample and wheel angles |

For each motor that is there:

| Name | Type | Range | Meaning |
|---|---|---|---|
| `in[0..1]` | released, low, high | | what the GPIO controller drives at the two inputs of the bridge |
| `det` | bit | 0, 1 | the detection line is driven high |
| `share[0..3]` | 4 clocks | sum at most D | clocks of this step in which the bridge was open, IN0, IN1, both |
| `zero` | rad | finite | the wheel's angle at the last reset |
| `at` | s64 | | half degrees shown on the lines |
| `to` | s64 | | half degrees at the end of the last step |
| `start` | clock | | begin of the step in which the pulses come |
| `done` | u64 | at most D | pulses already shown of that step |
| `speed` | rad/s | | speed after the newest step the world made |

For each sensor that keeps something:

| Name | Type | Meaning |
|---|---|---|
| gyro `angle`, `time` | degrees, µs | the sum so far, and the time of the last reading in it |
| colour `rgb`, `time`, `seen` | 3 means, µs, bit | the last image. `seen` is 0 until the first image after a reset |

Of the link to the world:

| Name | Type | Meaning |
|---|---|---|
| `next` | index | the first command of `script` not given yet |
| `until` | µs | the world's time after its newest step |
| `over` | 64-bit hash | the text of the commands of `script` with a time up to `until`. It is only compared |

### Conditions

| | |
|---|---|
| C01 | `past` holds the samples `n - min(n,K)` to `n-1`. Older ones and slots never written have no meaning |
| C02 | without a conductor `queue` is empty. With one it has only steps up to the clock of the save |
| C03 | `early` has exactly `ahead` results, the oldest first |
| C04 | the sum of `share` is at most D. D itself occurs at the end of a step only, before its tick |
| C05 | `done + abs(to - at) <= D`. With `at = to` neither `start` nor `done` matters |
| C06 | `next` counts the commands up to the begin of the world's newest step. All of them are in `over` |
| C07 | `det`, `in` equal what the restored GPIO controller drives, and INT and DIR what M07 gives. Each side saves its own. Nothing is sent on a restore |
| C08 | the PWM part can still tell `net` from `since` on |
| C09 | nothing has failed: neither a step the world has made, nor a motor. A save is refused after a failure, even if the board has not been told of it yet |

### Worked out, never needed

```text
end      = origin + (n + |queue|) * D             the clock at which the present step is over
since[m] = end - D + sum of share[m]              counted up to here. A reset and a step begin with an empty share
total[m] = done + abs(to - at)                    pulses of the step
wheel angle, target                               read or made again before they are used
time                                              the world's own time, read from it after a restore
end of queued step i of k = end - (k - i) * D     i from 0, before the last measurement
failed, broken                                    0 and none (C09)
```

The code may save these. Then they have to agree.

## 3. F

`none, IN0, IN1, both` are the bridge states 0 to 3. `forward` is the state in which `fwd` alone is high, `backward` the other one.

### Motors

```text
M01  input i tells (output, high) at T : count(T);  in[i] := output ? high : released
M02  count(t)  : for each clock c in [since, t) : share[bridge(c)] += 1
M03  bridge(c) = b0 + 2*b1,  b_i = in[i] = released ? net(c) : in[i]
M04  net not known : failed := 1
M05  measure(e) : count(e);  -> duty = (share[forward] - share[backward]) / D
M06               -> brake = share[both] / D,  coast = share[none] / D;  share := 0
M07  lines : p = at mod 4;  -> DIR = (p >= 2) xor eq;  -> INT = det or p in {1, 2}
M08  detection tells (output, high) : det := output and high;  lines
M09  turn(s, angle) : to := floor((angle - zero) * 360/pi);  start := s;  done := 0
M10                   not finite, or more than D pulses : fail
M11  next pulse of total is due at start + floor(D * (2*done + 1) / (2*total))
M12  a due pulse : at := at + sign(to - at);  done := done + 1;  lines
```

A motor that is not there has no X and drives no line. INT changes at every degree and DIR halfway between, as the kit's
tacho has one count per degree. `floor` of the absolute angle makes a way back over the same edge give the same edge.

### One step of the world

```text
R01  w0 = 175 or 260 rpm;  I0 = 60 or 80 mA;  Is = 1.8 or 0.8 A        large, medium
R02  ke = (9 - I0 * 9/Is) / w0                                         9 V
R03  for each motor A to D : -> W speed(duty * V / ke + coast * speed)
R04  each command of script from next on with its time <= time : -> W command;  next := next + 1
R05  -> W step;  time := W time;  -> outputs of the robot are sent
R06  any of these refused : broken := its text;  the step fails
R07  read : for each motor : wheel angle, speed := W
R08  touch    = W pressed                            released before the first reading
R09  distance = W range, or no echo if not finite, above 2.55 m, or before the first reading
R10  image new (not seen, or another time) : rgb := mean of the pixels in the circle;  seen := 1
R11      reflected = 100 * red;  ambient = 0         all 0 before the first image
R12  rate = -(W rate about z) in deg/s               0 before the first reading
R13      reading later than time(gyro) : angle += rate * (its time - time(gyro));  time(gyro) := its time
R14  -> one row of the trace
```

The circle is the largest centred one, and a pixel counts if its centre is inside or on it. Only the first camera is used.

### The robot in the board's time

```text
B01  reset at T : origin := T;  n := 1;  queue := empty;  failed := 0
B02      gyro : angle := 0, time := time of the world;  colour : seen := 0;  past[0] := read (R07-R13)
B03      each motor : share := 0;  zero := wheel angle;  at, to, done := 0;  lines.  in and det stay
B04      ahead > 0 : the world makes `ahead` steps with every motor at coast = 1 -> early
B05  tick at T : all pulses due up to T, each motor in turn (M11, M12)
B06      end <= T : finish the step, then B05 again
B07      -> next tick at the first of : end, the next pulse of each motor
B08  finish : cmd := measure(end) of each motor
B09      no conductor, ahead = 0 : make the step with cmd;  past := read;  n := n+1;  turn(end, angle)
B10      ahead > 0 : take the oldest of early;  it failed : failed := 1, stop
B11                  past := its sample;  n := n+1;  turn(end, its angles);  the world makes a step with cmd -> early
B12      conductor : queue := queue + cmd
B13  boundary at T : steps with end <= T that no tick has finished yet : B08, B12
B14      each step of queue, oldest first : make it;  past := read;  n := n+1
B15      if there was one : turn(end of the last, angle);  queue := empty
B16  a step fails : failed := 1.  Every later tick fails
B17  sample at clock c : i = min(n-1, max(0, floor((c - origin) / D)));  not in past : refused;  -> past[i]
B18  next change after c : origin if c is before it, else the first origin + k*D above c
```

In B09 and B11 `end` is the clock of the step that was just measured. The pulses of a step come in the step after it, spread evenly.
With several steps, B14 gives the way of the whole cycle to the first step after the boundary, as the board's guide says.
A command measured in step `k` drives step `k + ahead`.

## 4. Test specifications

### 1. As F says

| | Given | Then |
|---|---|---|
| F01 | IN1 low, IN0 released, PWM high for 37 of 100 clocks, large, 9 V, D = 3000 | duty 0.37, coast 0.63. Target `0.37 * 9 / ke + 0.63 * speed` |
| F02 | both high for a step, then both low | brake 1, target 0; then coast 1, target = last speed |
| F03 | IN0 low, IN1 released | duty negative |
| F04 | six changes of the inputs within one step, one of them at its first clock | the four shares sum to 1 |
| F05 | angle 2.1 degrees after step 1, D = 3000 | 4 pulses at 3375, 4125, 4875, 5625. INT changes at the 1st and 3rd |
| F06 | angle 0.51, 0.49, 0.51 degrees | INT changes back and forth, and the count ends right |
| F07 | detection high while INT is low | INT high at once. Released: INT follows the phase again |
| F08 | way of more than D half degrees in a step | the tick fails |
| F09 | an image with the same time twice, its pixels changed | the first means stay |
| F10 | gyro readings at 2, 2, 4 ms with 180 deg/s | angle 0.36, 0.36, 0.72 |
| F11 | range 2.55, 2.56, NaN, infinite | 2.55, then no echo |
| F12 | conductor with a cycle of 3 steps | no new sample before the boundary, three after it, pulses of the whole way in the next step |
| F13 | `ahead` = 3 | the first three steps coast. The command of step 1 drives step 4. Samples come at the same clocks as with 0 |
| F14 | sample asked at `end - 1`, `end`, before `origin`, older than `past` | the one before, the new one, the first one, refused |
| F15 | reset between two steps while a wheel turns | samples go on from the world as it is, gyro 0, lines at phase 0, first step ends `D` later |
| F16 | world fails in step 2 | tick at its end fails and so does every later one. With `ahead`, not before that clock |
| F17 | commands at 0, 1, 1 and 4 ms | each before the first step that begins at or after its time, after the motors |

### 2. Goes on the same

| | Moment | Why |
|---|---|---|
| S01 | in the middle of a step, after a change of an input | `share`, `in` |
| S02 | between the 2nd and 3rd of 5 pulses, forwards and backwards | `at, to, start, done` |
| S03 | after a reset with the wheel not at 0 | `zero` |
| S04 | coasting | `speed` |
| S05 | the camera has a slower period than the step; gyro too | `rgb`, `time`, `angle` |
| S06 | conductor, inside a cycle, with 2 steps in `queue` | `queue` |
| S07 | `ahead` = 3 with all results there, and just after the reset | `early`. The world is 3 steps ahead of the board |
| S08 | more than K samples | ring of `past` |
| S09 | a reader is behind by almost 1 s | old samples of `past` |
| S10 | detection line high | `det` |
| S12 | before the last command of the script | `next` |

### 3. Nothing too much

| Left out | Moment | What differs |
|---|---|---|
| `origin`, `n` | any | clock of the next step, sample number |
| `past` | S08, S09 | readings of the past |
| `queue`, `early` | S06, S07 | the next steps' commands, samples and pulses |
| `in`, `share` | S01 | next command |
| `det` | S10 | INT at the next pulse |
| `zero` | S03 | position of all pulses |
| `at`, `to`, `done`, `start` | S02 | the next pulses |
| `speed` | S04 | next target |
| gyro, colour | S05 | next readings |
| `next` | S12 | commands given again |

### 4. Survives broken values

Refused: `queue` longer than a cycle has steps, and more pulses than fit into a step or a `to` beyond 2^62.
Without the first, loading would not end, and without the other the loop over the pulses. After a
`next` behind the last command no more commands come. Any `origin`, `n` and `share` do no harm: an end before the present clock makes at most
the steps of the whole run again.

## 5. What a restore has to do

- **Nobody is called.** `create`, `connect` and `reset` of a normal start open the trace, send, read the world and, with `ahead`,
  make steps of it (B04). While restoring they do not. The trace begins anew after the restore.
- **The worker first ends its steps** (`hako_step_worker_settle`), on a save. How far it is depends on the host, the results of its `ahead` steps
  do not. The world is saved after that, so it is `ahead` steps in front of the board. On a restore the results are put back, the oldest first, and
  none is made again.
- **The world and this part are of one moment.** One save has both.
- **The settings are compared**, as every other value would then mean something else: `D`, `ahead`, `cycle`, `kind`, `V`, `port`, `fwd`,
  `eq`. The file of the trace may change.
- **Commands to come can change.** Of `script` only the commands up to `until` have to be the same (`input_list_state`). The world's time
  counts, not the clock of the board: with `ahead` the world has already used commands in front of it. Without the comparison a
  command put in before `until` would be made too late.

## 6. Comparison with the code

| Member | Class | Note |
|---|---|---|
| `Body.next, target_ops, target, node, samples, pending, capacity, worker, steps` | not saved | made at the start. What they point to is below |
| `Body.rate, duration, sample_capacity, parallel` | P | `D`, `K`, `ahead` |
| `Body.origin, sample_count` | X | |
| `Body.failed` | worked out | 0 (C09) |
| `Body.deadline` | worked out | `end` |
| `Body.samples[]` | X | `past`: only the last `min(n, K)` |
| `Body.pending[], count` | X | `queue`. `pending[].end` is worked out |
| `Body.steps[].sample, wheels[].angle` | X | `early`. The oldest is at `(sample_count - 1) % parallel` |
| `Body.steps[].body, commands, result, error`, other wheel values | not saved | commands were used when the step was made. No step has failed (C09) |
| `Body.worker_failed` | worked out | 0 (C09) |
| `Ev3Motor.target_ops ... direction`, `inputs[].motor` | not saved | made by `connect` |
| `Ev3Motor.forward_input, equal_on_forward, present` | P | |
| `Ev3Motor.inputs[].output, high`, `detect` | X | `high` without `output` has no meaning |
| `Ev3Motor.failed` | worked out | 0 (C09) |
| `Ev3Motor.since`, `transitions`, `duration` | worked out | `duration` is always D |
| `Ev3Motor.clocks, origin, phase, destination, start, emitted` | X | `share, zero, at, to, start, done` |
| `Ev3Runtime.link, trace, config` | not saved, P | |
| `Ev3Wheel.speed` | X | the world has it too, but with `ahead` that is the newest one, as here |
| `Ev3Wheel.angle, target` | worked out | read or made before use |
| `Ev3Wheel.index, Ev3Sensor.index` | P | |
| `Ev3Sensor.angle, time_usec` | X | gyro |
| `Ev3Sensor.rgb, time_usec, sampled` | X | colour |
| `RobotLink.time_usec` | worked out | the world's own time |
| `RobotLink.next_command` | X | `next` |
| `RobotLink.command_list` | P | the text of `script`, for `over` |
| `RobotLink.failed, reason` | worked out | `broken`: none (C09) |
| all other members of `RobotLink` | P | names, ports, script |

`hako_sensor_physics_cycle_usec` is `cycle`. The robots with the other board use the same `RobotLink`.

### Checked by running

`tests/state/ev3_body.c`: F01 to F17 with their expected values and four other scripts, 5 restores with other commands to come and 7 with other commands of the past, which are refused, and 6 random runs of 18 events. A world that follows the
commands stands for the Robot Runtime, and is saved and loaded by its own function as the real one is.

| Test | Result |
|---|---|
| 1. next X, lines, samples, results | equal in all, with the code's way in N1 |
| 2. saved and put into a new model, with the world | equal in all. S01 to S10 and S12 were all met |
| 3. one member left out | each of the 29 values makes runs differ, those of `queue` in the fewest: 1 of 27. `until` and `over` are only compared |
| conditions on what is saved | C01 to C09 always hold |
| 4. broken values | 200, 159 of them accepted: no harm. The limit of `queue` and the refusal of too many pulses are needed. That of another `script` prevents only commands that would be made too late |

Five deliberate mistakes in the state functions were each found by the first test that met them: `done` forgotten, `since` not worked out, the
results of the worker in the wrong slots, the ends in `queue` one step off, the samples from the wrong place in the ring.

### Existing bugs

| | Code | F and source | Seen by the program |
|---|---|---|---|
| N1 | Without `ahead`, a step or a pulse that fails returns an error but does not set `failed` (`ev3_body.c`, `body_tick`). With `ahead` a failed step sets it, a failed pulse does not | B16 | Nothing on a board that stops at the first failed tick. Another tick would go on after a lost step |

### Open

| | Code | Question |
|---|---|---|
| O1 | `sample_at`, B17 | With a conductor whose cycle is longer than a step, the samples come at the boundary. A reader that asks for clock `c` at once gets the newest one before the boundary, and one that asks for `c` later gets the right one. A sensor that catches up late may then read another value than one that is never late |
| O2 | `ev3_motors.c`, M03, M07 | Which input drives forward and the phase of the encoder are assumptions, as the board's guide says. The real program has to confirm them |

### Simplifications

| | What | Source |
|---|---|---|
| N2 | The battery's voltage does not sag, and a motor has no current of its own. The world's actuator holds the speed | the guide gives only the target speed |
| N3 | Ambient light is 0, and only the first camera is used | the guide |
| N4 | The pulses of a step come one step later, evenly spread | the guide, "at the boundary where that step ends" |

## 7. Decisions

| | Considered | Decided, and why |
|---|---|---|
| Moment | save the board and let the world go on, or both together | both together. With `ahead` the world is in front, and its results are saved with the board |
| Failures | save them, or refuse | refuse. The Runtime refuses after a failed step too, and such a run has no future |
| Samples | the newest only, or `past` | `past`. Readers may ask for up to 1 s back |
| N1 | `failed` at every failure, or as the code | at every failure |
| O1, O2 | see each | as the code does |

### What a correction adds to X

None of these points adds a value.

A line changes only together with F. The open points are in hakoniwalab/athrill-device#290.
