# Filter of the IMUs

Code: `src/models/imu_filter.c`, used by `icm20689.c`, `icm42688p.c` and `bmi055.c`. Rules: `docs/spec/model-chips-imu.md`
(IMU-FILTER, FIFO) and `docs/spec/items-chips.md`. Tests: `tests/state/imu_filter.c` and `tests/test_imu_filters.c`.
Numbers below have the prefix `ADV-IMU-FILTER-STATE-`.

A chip filters its samples at its own data rate, whether they are read or not. The model filters only when somebody reads, and
asks the source for each sample since the last read. A chip has one filter for each sensor, and its specification takes section 3 from here.

## 1. Parameters P

| Name | From | Meaning |
|---|---|---|
| `step` | the chip's rate | clocks of a sample, 0 for no rate |
| `hz` | the chip's rate | samples per second, float32 |
| `order`, `cutoff` | the chip's registers | of each stage. Order 0, 1, 2 or 3. One or two stages |
| `source(t)` | `value-source` | the values at a clock t: it knows them for a time, or not at all. `latest` is always there |
| events | the chip | a read at t, which can lie before T, and a new design |

The source belongs to others. What it keeps is saved with the board.

## 2. Hidden state X

| Name | Type | Range | Meaning |
|---|---|---|---|
| `begin` | u64 | a clock | the last design |
| `primed` | bit | 0, 1 | the filter has a value |
| `reached` | u64 | a clock | the sample that `y` belongs to, 0 without `primed` |
| `x1`, `x2` | 3 float32 for each section | | the last two inputs of each axis |
| `y1`, `y2` | 3 float32 for each section | | the last two outputs of each axis |

### Conditions

| | |
|---|---|
| C01 | with `primed` `reached` is not after T. Without it, it and all numbers are 0 |
| C02 | `x1`, `x2` of a section are `y1`, `y2` of the section before |

C02 allows leaving out half of them. They are saved all the same (section 6).

### Worked out, never saved

```text
k       = tan(pi * f / hz), with f = the cutoff, or 0.499 * hz if it is half the rate or more
first   = one section with n := 1 / (1 + k) : b0, b1 = k * n;  b2 = 0;  a1 = (k - 1) * n;  a2 = 0
second  = one section with n := 1 / (1 + k / q + k * k) : b0, b2 = k * k * n;  b1 = 2 * b0;
          a1 = 2 * (k * k - 1) * n;  a2 = (1 - k / q + k * k) * n
```

All in float32, in the order that is written. That gives a Butterworth filter with a gain of 1 for what does not change.

## 3. F

```text
D01  new design at T : begin := T;  no sections;  D03
D02      each stage with an order, a cutoff and a rate above 0 adds : 1 first;  2 second with q = 0.70710678;  3 first, then second with q = 1
D03  forget : primed, reached := 0;  all numbers := 0

H01  value of the source at t : -> source(t)                                               FIFO-001
H02      it does not know t, or knows only the latest : -> latest                          FIFO-003

R01  read at t : sections, step and source(t) there, and (not primed or t < reached) :     IMU-FILTER-002
R02      P01
R03  reached + step <= t, and source(reached + step) is not known any more : P01           IMU-FILTER-002
R04  no sections, no step, no source(t), or P01 failed : the answer is H01, unfiltered     IMU-FILTER-002
R05  while reached + step <= t, and the source knows it : Q01 with source(reached + step);  reached := reached + step
R06  the answer is y1 of the last section

P01  begin again : D03.  source(t) is not known : it fails                                 IMU-FILTER-002
P02      oldest := begin
P03      source(begin) is not known : oldest := the first known clock after it, by halves up to t   IMU-FILTER-002
P04      x1, x2, y1, y2 of all sections := source(oldest);  reached := oldest;  primed := 1

Q01  a sample x, for each axis and section in turn : y := b0*x + b1*x1 + b2*x2 - a1*y1 - a2*y2
Q02      x2 := x1;  x1 := x;  y2 := y1;  y1 := y;  the next section takes y as its x
```

R03 and R05 each ask the source for the next step, so that it is asked twice. Then R05 stops at what the source does not know.

**For today's code**

```text
N1  P03 : oldest := the first of begin, begin + step, ... that is not before it, if that is not after t and known
```

## 4. Test specifications

1000 Hz, a step has 4 clocks. The source has x = 9.80665 and y = −4.903325 from a clock on, before it 0, and knows everything, unless stated.

### 1. As F says

| Test | Lines | Stimulus | Expected |
|---|---|---|---|
| F01 | D01–D03, R01, R02, R05, R06, P01, P02, P04, Q01, Q02 | order 1 at 250 Hz. The step comes at 4. Read at 0, 4, 7, 8, 8, then for 4 | 0, half, half, all, all, half. The last one begins again at 0 |
| F02 | R03, P03 | the step at 5. Read at 0 and 8, the source knows 3 clocks | begins again at 5 with all. N1: at 8 |
| F03 | R04, H01, H02 | the source knows nothing any more. Later it does again | the latest. Then from `begin` on |
| F04 | D02, Q01 | order 2 at 250 Hz | see below |
| F05, F06 | R04 | no sections. A source with only the latest | the source's value |
| F07 | D01, D03 | a new design at 6 | begins at 6 |
| F08 | D02 | order 3 at 100 Hz, then order 2 at 40 Hz | F = code, step by step |
| F09 | P02 | a new design at 6, read for 4 | begins at 6 all the same |

F and the code have the same formulas for the sections. So these numbers are checked against others, within 0.0002: the first answers of order 2 at
a quarter of the rate, 0.292893, 0.878680, 1.121320, 1.020815, worked out by hand, and for orders 1 to 3 at a tenth of the rate the
gain for nine frequencies, 1 / sqrt(1 + (tan(pi f / hz) / k)^(2 order)).

### 2. Goes on the same

Restore at every step and at these moments. A restore asks the source for nothing.

| Test | Moment | What follows |
|---|---|---|
| S01 | after a step | the same clock again, without the source, and the next step |
| S02 | after a new design at a clock above 0 | the first read |
| S03 | after a read in the past | a read that begins again |
| S04 | the source knew nothing | it knows again, from `begin` on |
| S05 | two stages, after three steps | the next one |

### 3. Nothing too much

Each value of X is left out alone, and each shows.

### 4. Survives broken values

Nothing is refused. A `reached` or `begin` after T begins again or asks for values that the source gives as its latest. The way from a very early `reached` to T
takes as many steps as the source knows. What is not a number stays one, and the chip that makes a word of it takes its lowest.

## 5. Comparison with the code

| Member of `ImuFilterStream` | Class | How to get it |
|---|---|---|
| `anchor`, `initialized`, `reached` | X | `begin`, `primed`, `reached` |
| `stages[].sections[].x1`, `x2`, `y1`, `y2` | X | the same. Only of sections that are there |
| `stages[].sections[].b0` to `a2`, `stage_count`, `stages[].count`, `period` | worked out | the chip designs the filter from its registers |
| `output` | worked out | `y1` of the last section |

### Existing bugs

| | Code | F and source | What a program sees | X may change |
|---|---|---|---|---|
| N1, #329 | `restart_stream` rounds the oldest clock up | P03. IMU-FILTER-002: the oldest retained sample | F02. After a long pause the first values are those of a slightly later begin | no |

### Open

| | Lines | Question and choice |
|---|---|---|
| O1 | P02 | After a new design the filter begins with the value of that moment. A chip may keep the old delays. No source says which |
| O2 | R04 | A source without a past gives unfiltered values. FILTER-002 says so |

## 6. Decisions

| | Considered | Decided, and why |
|---|---|---|
| the numbers of a section | leave out `x1`, `x2` after the first section | saved. C02 holds only as long as a filter is a chain, and they are 48 bytes |
| the numbers at all | work them out again from the source | saved. The source may not know the past any more |

### What a correction adds to X

Nothing.
