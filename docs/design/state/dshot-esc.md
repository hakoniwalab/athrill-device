# DShot ESC

Code: `src/models/dshot_esc.c`. Rules: `docs/spec/items-esc.md` (ESC) and `docs/spec/items-pwm.md` (PWM).
Tests: `tests/state/dshot_esc.c` and `tests/test_dshot_esc_state.c`. Numbers below have the prefix `ADV-ESC-STATE-`.

One node has the ESCs of all motors. It gets the periods of the PWM one by one, reads frames of 16 bits from them, and drives the motors.
On request it answers with the values of a motor, on the UART that it is a child of. A line without a source in section 3 says what the
code does.

## 1. Parameters P

| Name | From | Meaning |
|---|---|---|
| `hz` | the board | machine clocks per second |
| `N` | `pwms` | motors, 1 to 8. What follows the 8th is left out (O1) |
| `loss` | `athrill,signal-timeout-us` | the time without a frame until a motor stops, in clocks, rounded up. 0: never |
| `E`, `I`, `U`, `C` | `athrill,telemetry-...` | full speed, full current in A, voltage in V, temperature |
| `poles` | `DEVICE_CONFIG_ESC_MOTOR_POLES`, `athrill,motor-poles` | of all motors, 14 if not given |
| `child` | the board | the node is a child of a UART |
| `hooks` | `fault-model` | rewrites or drops a frame and an answer, or nothing |
| `state(i)` | `value-source` | what the source says of a motor: speed, voltage, maybe current. Or nothing |
| `sink` | `value-source` | takes the commands, or nothing |
| `trace` | `DEVICE_CONFIG_DSHOT_ESC_FILE` | a file with a line for each frame, answer and lost signal. A restored machine begins a new file |
| events | timer and machine | a run of `m` equal periods from the clock t, tick, a byte from the UART, reset, in the order given at T |

## 2. Hidden state X

For each motor:

| Name | Type | Range | Meaning |
|---|---|---|---|
| `k` | u32 | 0..15 | bits of the frame that is arriving |
| `w` | u16 | below 2^k | these bits, the first one on top |
| `bad` | bit | 0, 1 | the frame is not valid any more |
| `first` | u64 | a length that `rate` takes | clocks of its first period |
| `gap` | bit | 0, 1 | a frame has ended, and an idle period has to follow |
| `q` | float32 | 0..1 | the command |
| `last` | u64 | a clock | the end of the last frame that counted. `a` is worked out up to here |
| `a` | float32 | 0 and more | the charge used so far, in mAh |

### Conditions

| | |
|---|---|
| C01 | `k` is at most 15, `w` is below 2^k, and with `gap` `k` is 0 |
| C02 | with `k` > 0 and not `bad`, `rate(first)` holds |
| C03 | `q` is one of the 2000 steps of 1/1999 |
| C04 | `a` is not negative |

With `k` = 0 the next period sets `w`, `bad` and `first`, and with `bad` nothing depends on `first`.
Not a condition: `last` can lie after T, because a run is told at its beginning.

### Worked out, never saved

```text
rate(p)  = p is within 15 % of a bit of DShot150, 300, 600 or 1200.  A thousand bits have hz / 150, 300, 600, 1200 clocks
bit(h,p) = 0 with h from 20 % to 45 % of p,  1 from 55 % to 90 %,  else none
crc(w)   = (w ^ w >> 4 ^ w >> 8 ^ w >> 12) & 15 is 0
drive(v) = 0 below 48,  else (min(v, 2047) - 48) / 1999
```

## 3. F

All of it is for the motor that the run belongs to. Its number is i. Numbers of motors, currents and so on are worked out as float32.

```text
Z01  reset : X := 0.  The sink is not told.  Return 0

P01  a run of m periods with p clocks, h of them high : for each j below m, with t := start + j * p :    PWM-003, N2
P02      off, or h = 0, or p = 0 : k > 0 : G01 for t, w << (16 - k), not valid                           ESC-002
P03          k, gap := 0.  The rest of the run says the same
P04      else, k = 0 : w := 0;  bad := gap;  gap := 0;  first := p                                       ESC-002
P05      no bit(h,p), or not rate(p), or p is more than 2 % off first : bad := 1                         ESC-002
P06      w := w << 1 | bit, 0 if there is none;  k := k + 1
P07      k = 16 : G01 for t + p, w, valid if not bad and crc(w)                                          ESC-002
P08          k := 0;  gap := 1

G01  a frame at t : value := w >> 5;  request := bit 4 of w                                              ESC-001
G02      hooks : -> command(i, t, w, valid, value, request).  It may rewrite them.  Its failure is a drop   ESC-003
G03      a drop, or not valid : end                                                                      ESC-002, ESC-003
G04      I01 up to t;  last := t;  V01 with drive(value)                                                 ESC-001
G05      request : U01                                                                                   ESC-005

V01  command x : q := x.  It is another one : -> sink(q of all N motors)                                 ESC-001

M01  the motor now : C, U, I * q * q, a, E * q                                                           ESC-005
M02      -> state(i) knows it : speed := its speed * poles / 2;  voltage := its voltage                  ESC-007, N3
M03          and a current : current := that, at least 0                                                 ESC-007

I01  charge up to t : t > last : M01 to M03;  s := (t - last) / hz                                       ESC-005
I02      a := a + current * s / 3.6

U01  answer : not child : nothing.  Else M01 to M03 again                                                ESC-005, N4
U02      hooks : -> telemetry(i, t, the five values).  It may rewrite them.  A drop or a failure : end   ESC-005
U03      -> 10 bytes : C;  high byte first voltage * 100, current * 100, charge, speed / 100;  CRC-8     ESC-005
U04      a byte that the UART refuses : the rest is left out

D01  tick : contract DEADLINE, can_skip true, return 0.  Interval none with loss = 0
D02      for each motor with q > 0 : T < last + loss : the interval is at most what is missing           ESC-004
D03          else I01 up to last + loss;  last := last + loss;  V01 with 0                               ESC-004, ESC-005, N1
D04      all others : nothing

B01  a byte from the UART : nothing.  Return 0
```

Values are rounded to the next number and end at 0 and 255 or 65535. The CRC-8 has the polynomial 07 and begins with 0.
The trace has a line after G02, U02, and in D03 with T as its time.

**For today's code**

```text
N1  D03 : only V01.  The charge and last stay
N2  P01 : at most 18 periods of a run count
N3  M02 : a voltage of 0 or less is not taken, U stays
N4  U01 : with a UART function that refuses, U01 to U04 are done all the same, up to the first byte
```

## 4. Test specifications

60 MHz, periods of 100 clocks (DShot600) with 33 or 67 high, 12 poles, `loss` 360 ms, the other values the defaults, a child of a UART,
hooks and a source that say nothing, unless stated. An idle period follows each frame. The expected calls come from a small program
apart from F. Frames are hexadecimal, `v` is the value in them.

### 1. As F says

| Test | Lines | Stimulus | Expected |
|---|---|---|---|
| F01 | Z01, P01–P08, G01, G02, G04, V01, I01, I02 | two motors: 830B, FFEE. The same again | 1000/1999 and 0, then 1000/1999 and 1. No sink the second time |
| F02 | P02–P04, G03 | 830A. Ten ones. 3E85 and BB88 without an idle. Three ones and *off*. A one and a period of 0 | not valid. FFC0, not valid. v = 500, then not valid. E000, 8000, not valid |
| F03 | P05, P06 | a zero with 45, 46, 20, 19 high, a one with 55, 54, 90, 91 | the first and third of each four are valid |
| F04 | P05 | a second period of 102, 103, 98, 97 | valid, not, valid, not |
| F05 | P05 | periods of 85, 84, 115, 116, and the limits of the other three rates | valid, not, valid, not |
| F06 | G02–G05, U02 | FFEE. A drop, a rewrite to 48, also of a frame that is not valid. An answer dropped. Failing hooks. An answer rewritten | the command stays, 0, 0. No bytes. The same as a drop. 0 A and speed 0 in the bytes |
| F07 | M01–M03, U01–U03 | FFFF with four sources: none, 5000 rpm 4.2 A 15.1 V, 5000 rpm without current and 0 V, negative values | 1E 06 40 0B B8 00 00 02 BC 81. Then 300, 420, 1510. 0 V (N3: 16 V). Current 0 |
| F08 | D01–D04, I01, I02 | FFEE. Ticks 1 clock before the end of `loss` and at it. 0011 | 1. Stop, then none. 3 mAh (N1: 0) |
| F09 | P01, P07 | 19 zeros in a run, 13 ones, idle | 0000 valid, 1FFF not (N2: 15 bits, then not valid at the idle) |
| F10 | U04, B01 | a byte. FFFF, and the 4th byte is refused. FFFF | nothing. 4 bytes. 10 bytes |
| F11 | U01, D01 | no UART, `loss` 0, no sink: FFFF, ticks | no answer hook and no bytes (N4: the hook, the byte 1E). Interval none |
| F12 | I01, I02 | 0000, and 360 ms later 0000 while the source says nothing. Then it says 30 A. 0011 360 ms later | 3 mAh, also without a command |
| F13 | Z01, M01, G04, D02, D03 | 216 000 001 Hz, eight motors, no hooks, 7 µs: v = 1500 on the last, 47, 48, 49 on the first | 0, 0 and 1/1999. `loss` is 1513 clocks. Both stop |
| F14 | Z01 | 830B, a reset, a tick, 0011 | no sink at the reset. No charge |
| F15 | D03, P01 | FFEE, two ones, the end of `loss`, the other 14 bits | the frame goes on through the stop, and is not valid by its CRC |

### 2. Goes on the same

Restore at every step and at these moments. F takes the ways of N1 to N4 when it is compared with the code.
A restore tells the sink nothing, asks neither the source nor the hooks, and sends nothing.

| Test | Moment | What follows |
|---|---|---|
| S01 | five bits have arrived | the other eleven, and the command |
| S02 | the second bit had a wrong length | fourteen right ones. Not valid |
| S03 | a frame has ended | another one without an idle. Not valid |
| S04 | one clock before the end of `loss` | the stop at the next clock |
| S05 | after the stop | a request, and the charge |
| S06 | stopped, and the source says 30 A | the charge since the last frame |
| S07 | a stop in the middle of a frame | the rest of it |

### 3. Nothing too much

Each value of X is left out alone, and each shows.

### 4. Survives broken values

Refused is `k` above 15: the end of a frame cut short is shifted by 16 - `k`. All others are accepted. The answer bounds each value,
also one that is not a number, and no loop counts up to a saved value.

## 5. Comparison with the code

| Member of `DshotEsc` | Class | How to get it |
|---|---|---|
| `target_ops`, `target` | not state | set at create, never used |
| `node`, `sink`, `fault`, `fault_instance`, `motor_state`, `motor_state_instance`, `resources`, `resource_context` | P | the board |
| `motor_count`, `rate`, `timeout_clocks`, `full_erpm`, `full_current_a`, `voltage_v`, `temperature_c`, `pole_pairs` | P | the board |
| `trace`, `trace_path` | P | the file. The path is kept only until the state is loaded |
| `commands` | worked out | `q` of each motor |
| `Motor`: `esc`, `index`, `channel` | P | `esc_connect` |
| `bits`, `count`, `broken`, `need_idle`, `bit_period` | X | `w`, `k`, `bad`, `gap`, `first` |
| `command`, `last_valid`, `consumption_mah` | X | `q`, `last`, `a` |
| `running` | worked out | `q` > 0 |
| `consumption_time` | worked out | `last`: the two are different only within `frame_done` |
| `frames_valid`, `frames_invalid`, `frames_dropped` | not state | counted, never read |

### Existing bugs

| | Code | F and source | What a program sees | X may change |
|---|---|---|---|---|
| N1, #282 | `esc_tick` does not integrate | D03. ESC-005: the integral of the current | F08. The charge up to a lost signal is missing | no |
| N2, #282 | `on_period` stops after 18 periods | P01. PWM-003: each period. ESC-003: each frame | F09. The bits of the next frame move | no |
| N3, #329 | `motor_now` takes a voltage only above 0 | M02. ESC-007 | F07. 16 V with an empty battery | no |
| N4, #328 | `telemetry` looks only for the function | U01. ESC-005: no answer if it is not a child | F11. The hook and the trace see an answer that nobody gets | no |

### Open

| | Lines | Question and choice |
|---|---|---|
| O1, #282 | P | More than 8 motors are left out without a word |
| O2, #329 | D02, D03, G04 | A frame that ends after `last` + `loss`, but is told before the tick: the motor never stops, and the charge goes on. If the tick is first, it stops and starts again. The interval makes the tick come in time, unless the timer tells its periods late |
| O3, #329 | G04 | A frame moves the end of `loss` without asking for a tick. The old one is always earlier, so nothing is late once a motor runs. The first frame does not announce it before the next tick |
| O4, #329 | M02 | After a stop by the schedule ESC-006 wants 0 A and speed 0. The source may still say more (ESC-007) |

### Simplifications

| | What | Source |
|---|---|---|
| L1 | The current is the same between two frames | `integrate` |
| L2 | Commands 1 to 47 are a stop | ESC-001 |
| L3 | The clocks of a thousand bits are rounded down, less than 1/1000 clock for a bit | `rate_ok` |
| L4 | A frame counts at its 16th bit, not at the idle behind it | ESC-002.T4 |

## 6. Decisions

| | Considered | Decided, and why |
|---|---|---|
| clocks | `last_valid` and `consumption_time`, or one | one: they are the same after each event |
| N1 to N4 | as the code, or as the rules | F has the rules, and a switch for each |

### What a correction adds to X

Nothing. With N1 the charge is worked out up to the end of `loss`, and `last` moves there.
