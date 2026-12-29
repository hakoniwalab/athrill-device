# Bench source of sensor values

Code: `src/models/bench_sensor.c`. Rules: `docs/spec/model-chips-sensor-source.md`, ADV-SRC-B001 to B005.
Tests: `tests/state/bench_sensor.c` and `tests/test_bench_sensor_state.c`.
Numbers below have the prefix `ADV-BENCH-`. There is no chip behind this part, so no manual either: what is said here is our own choice.

It gives the sensors of a vehicle that stands still, when no simulator does. With noise the order of the calls counts, also at one clock.

## 1. Parameters P

| Name | From | Meaning |
|---|---|---|
| `on` | `DEVICE_CONFIG_STM32_SENSOR_BENCH` | a number that is not 0: with noise and a GPS. Text behind the number does not count |
| `hz` | `time_frequency_hz` | machine clocks for each second, at least 1000000 |
| events | the sensors, GPS and motor outputs | a sample of the sensors or of the GPS, with a place for it or none. A set of commands. Reset. T is the clock of the call |

Both parameters are read again at each reset.

## 2. Hidden state X

| Name | Type | Range | Meaning |
|---|---|---|---|
| `seed` | u64 | not 0 | the next noise |

### Conditions

| | |
|---|---|
| C01 | `seed` is not 0: from 0 nothing else would follow |
| C02 | without `on` it stands where the reset put it |

### Worked out, never saved

```text
us(T) = floor(T / hz) * 1000000 + floor((T mod hz) * 1000000 / hz)
```

## 3. F

A in m/s^2, G in rad/s, M in gauss, each for the axes 0, 1, 2. P in hPa, C in degrees. All in float32.

```text
Z01  reset : seed := 2545F4914F6CDD1D (hexadecimal);  return 0

S01  sensors, no place : return -1
S02      A := (0, 0, -9.80665);  G := 0;  C := 20;  all else 0
S03      not on : M := (0.21, 0, 0.43);  P := 1013.25;  return 0
S04      on : M := (0.307, -0.040, 0.355);  P := 1012.77;  for each axis in its order :
S05          A += 0.02 * draw()
S06          G := 0.003 * draw()
S07          M += 0.003 * draw().  After the last axis return 0

R01  draw : sum := 0
R02      12 times : seed ^= seed << 13;  seed ^= seed >> 7;  seed ^= seed << 17;  sum += seed >> 48
R03      -> (sum - 6 * 65536) / 65536

G01  GPS, no place or not on : return -1.  The place stays as it is
G02      time := us(T) + 1 microseconds
G03      35.6812360 N, 139.7671250 E, 40 m
G04      accuracy 1 m, and 1.5 m in height.  Fix 3 with 12 satellites.  All speeds 0;  return 0

A01  commands : dropped.  Return 0, or -1 with no place
```

There is no tick and no time of its own.

## 4. Test specifications

2 MHz and `on` unless stated.

### 1. As F says

| Test | Lines | Stimulus | Expected |
|---|---|---|---|
| F01 | S01–S03, G01, A01 | no setting, `0` and `yes`. Two samples, a GPS | twice the values of S02 and S03. −1 |
| F02 | S01, G01, A01 | the three calls with no place, then a set of no commands and a sample | −1 each, 0. The noise begins as in F03: none of them has drawn |
| F03 | Z01, S04–S07, R01–R03 | a sample, a set, a sample, a reset, a sample | A[0] = −0.0339676, −0.00615509, −0.0339676 |
| F04 | G02–G04 | GPS at 0 and at 5, then a sample | 1 and 3 µs. The noise begins as in F03 |
| F05 | G02 | setting `0x1`, 500 kHz: GPS at 5 | 6 µs: `hz` is 1000000 at least |

### 2. Goes on the same

Restore at every step and at these moments.

| Test | Moment | What follows |
|---|---|---|
| S01 | after a sample | the next noise, not the first |
| S02 | after a GPS | the same: it draws none |

### 3. Nothing too much

`seed` is left out, and it shows with the next sample.

### 4. Survives broken values

Nothing is refused. The loops have fixed counts. From 0 the noise stays at −6 for ever, which does no harm.

## 5. Comparison with the code

| Member of `BenchSensor` | Class | How to get it |
|---|---|---|
| `target_ops`, `target`, `rate`, `bench` | P | the board, and the reset |
| `noise_state` | X | `seed`. It is saved also without `on` |

### Existing bugs

None.

### Open

Both in #284.

| | Lines | Question and choice |
|---|---|---|
| O1 | S04–S07 | Two chips that ask at the same clock get different noise, and different values. Is that wanted? ADV-SRC-B001 gives both the same, for a source that keeps its samples. X yes, if a sample is kept |
| O2 | G02 | The time of a fix is the clock of the call, and 1 µs is added so that it is never 0. X no |

### Simplifications

| | What | Source |
|---|---|---|
| L1 | One scene, no history, no movement: the motor commands are dropped | the opening comment of the code |

## 6. Decisions

| | Considered | Decided, and why |
|---|---|---|
| X | the number of draws, or the seed | the seed: nothing has to be done again to go on |
