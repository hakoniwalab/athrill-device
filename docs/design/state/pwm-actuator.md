# Motor outputs from PWM

Code: `src/models/pwm_actuator.c`. Rules: `docs/spec/items-pwm.md`, ADV-PWM-001 to 003, and
`docs/spec/model-chips-sensor-source.md`, ADV-SRC-B003 and B004.
Tests: `tests/state/pwm_actuator.c` and `tests/test_pwm_actuator_state.c` (with a real timer).
Numbers below have the prefix `ADV-PWM-MAP-`. There is no chip behind this part, so no manual either: a line without a source is
our own choice.

This part asks the timers for the length of their pulses, turns them into commands from 0 to 1, and gives the simulator
the whole set when one of them has changed.

## 1. Parameters P

| Name | From | Meaning |
|---|---|---|
| `out[i]` | `pwms` | the outputs in their order, 1 to 16 of them: a timer and its channel (ADV-PWM-001). What follows the 16th is left out (O3) |
| `hz` | `time_frequency_hz` at create | machine clocks for each second, at least 1000000 |
| `sink` | `value-source` | who takes the commands, or nobody |
| `trace` | `DEVICE_CONFIG_STM32_ACTUATOR_FILE` | a file for the pulses, or none |
| events | machine | tick, reset. Between them the timers go on: the board ticks this part whenever one of its timers has something new |

A restored run begins a new trace: the file is opened only when the state has been loaded, and has the lines from there on.
The settings are those of the saved run, the host sees to that.

## 2. Hidden state X

| Name | Type | Range | Meaning |
|---|---|---|---|
| `pulse[i]` | u64 | any | the last pulse in microseconds. 2^64 - 1: none has been asked for |
| `cmd[i]` | float32 | 0..1 | the last command |

### Conditions

| | |
|---|---|
| C01 | `cmd[i]` = f(`pulse[i]`), or 0 for the pulse 2^64 - 1 |

So `cmd` could be worked out. Both are saved as they are, see Decisions.

### Worked out, never saved

```text
us(h) = floor(h / hz) * 1000000 + floor((h mod hz) * 1000000 / hz)
f(p)  = (p - 1000) / 1000 in float32, not below 0 and not above 1
```

## 3. F

```text
Z01  reset : pulse := 2^64 - 1;  cmd := 0;  return 0

D01  tick : interval none, contract DEADLINE, can_skip true
D02      for each output in its order : -> sample(out[i]).  It fails : return -1 at once        O1
D03          p := us(high) if enabled and the period is not 0, else 0                           ADV-SRC-B004, O2
D04          c := f(p)
D05          p <> pulse[i] : pulse[i] := p;  trace : -> a line with i + 1, channel, p, c
D06          c <> cmd[i] : cmd[i] := c;  changed := true
D07      changed and sink : -> actuator_output(all of cmd), and return its result               ADV-PWM-001, O1
D08      else return 0
```

A line is `output=<i + 1> channel=<channel> pulse_us=<p> command=<c with six digits>`.

## 4. Test specifications

Two outputs, channels 3 and 1, 1 MHz, a trace and a sink unless stated. The numbers are high clocks.

### 1. As F says

| Test | Lines | Stimulus | Expected |
|---|---|---|---|
| F01 | Z01, D01–D05, D08 | 0 and 1000, twice. A reset, once more | two lines with the command 0, no set. Then nothing. Then two lines again |
| F02 | D06, D07 | 1500 and 2000. The second 2100, twice. 999 and 1250 | set 0.5, 1. A line only, then nothing. Set 0, 0.25 |
| F03 | D03, D07, D08 | after 1500 and 2000 the first not enabled, the second with no period. 1500 and 2000 without a sink | set 0, 0. Lines only, return 0 |
| F04 | D02 | 1250, and the second timer refuses. Then not any more, then 1500 | −1 and one line. No set, although 0.25 has not been told (O1). Set 0.25, 0.5 |
| F05 | D07 | 2.5 MHz, no trace. 3750, and the sink refuses. Again. The second 5000 | −1. Nothing: the set is lost (O1). −1 with 0.5, 1 |
| F06 | D03 | 2.5 MHz. 3752, 3753 | 1500 and 1501 µs: whole microseconds |
| F07 | D02, D07 | 16 outputs, 1750 at each in turn. A 17th | one set and one line for each. The 17th is never asked |

### 2. Goes on the same

Restore at every step and at these moments. A restore asks no timer and gives no set.

| Test | Moment | What follows |
|---|---|---|
| S01 | F02, a pulse above 2000 | the same again gives no line |
| S02 | F04 after the failure | the first output is done, the second is not |
| S03 | F05 after the sink has refused | no second try |

### 3. Nothing too much

Each of the 32 values is left out alone, and each shows.

### 4. Survives broken values

Nothing is refused. The values are only compared and passed on, and the number of outputs comes from the board. A command that is no number goes
to the sink at most once, because the next tick works it out anew.

## 5. Comparison with the code

| Member of `PwmActuator` | Class | How to get it |
|---|---|---|
| `target_ops`, `target` | not state | set at create, never used |
| `node`, `sink`, `outputs`, `output_count`, `rate` | P | the board |
| `trace`, `trace_path` | P | the file. The path is kept only until the state is loaded |
| `pulses`, `commands` | X | `pulse`, `cmd` |

### Existing bugs

None in this part. What it gets from the STM32's timers is one period early: N9 in [the timers](stm32-tim.md), #319.

### Open

All in #319.

| | Lines | Question and choice |
|---|---|---|
| O1 | D02, D07 | A timer or a sink that fails: is the set to be given again? The code goes on as if it had been taken. X yes, if it is |
| O2 | D03 | A pulse of a stopped output is 0, and so is its command. An airframe may want the last one |
| O3 | connect | More than 16 outputs, or one in the middle that cannot be found: the rest is left out without a word |

### Simplifications

| | What | Source |
|---|---|---|
| L1 | Whole microseconds, and 1000 to 2000 for every motor | `motor_command`. ADV-SRC-B004 leaves the scale to the airframe |

## 6. Decisions

| | Considered | Decided, and why |
|---|---|---|
| X | `pulse` alone, `cmd` alone when there is no trace, or both | both: the form of a snapshot should not depend on a setting, and it is a plain list. C01 finds a mistake |
