# u-blox M8 GNSS receiver

Code: `src/models/ublox_m8.c`. Rules: `docs/spec/model-chips-gnss.md` (GNSS) and `docs/spec/model-chips-sensor-source.md` (SRC).
Tests: `tests/state/ublox_m8.c`. Numbers below have the prefix `ADV-M8-`.

**The protocol manual of the chip is not at hand.** A line without a source in section 3, and all layouts of the messages, say what the
code does, and are not compared with a manual.

## 1. Parameters P

| Name | From | Meaning |
|---|---|---|
| `hz` | the board | machine clocks per second |
| `start_baud`, `start_ms` | `initial-baudrate`, `fix-rate` | the rate of the port and the time between two fixes after a reset. The code has 230400 and 1000 (N1) |
| `source` | `value-source` | what gives position, velocity and time, or nothing |
| events | UART and machine | a byte that arrives at `baud`, tick, reset, in the order given at T |

## 2. Hidden state X

| Name | Type | Range | Meaning |
|---|---|---|---|
| `in` | bytes | 0..511 of them | the message that is arriving |
| `p`, `d` | u32 | 0..255 | a PVT, a DOP with every p-th, d-th fix. 0: none |
| `ms` | u32 | 1..65535 | time between two fixes |
| `n` | u64 | all | fixes so far |
| `due` | u64 | 0 or a clock | the next fix. 0: not set |

With N1 corrected F also has `baud`, the rate of the port.

### Conditions

| | |
|---|---|
| C01 | `in` begins with B5, then 62 |
| C02 | with 6 bytes or more, `in` is shorter than its length L + 8 |
| C03 | `ms`, `p` and `d` are in their ranges |

Not conditions: `due` outlives a change of `ms`, and both of `p` and `d` going to 0 until the next tick. `n` outlives both.

### Worked out, never saved

```text
step    = ms * hz / 1000                       rounded down
message = B5 62 class id L(2 bytes) body A B   the low byte first, here and in all bodies
A, B    = from 0, for each byte from class to the end of body : A += byte;  B += A          both of 8 bits
```

## 3. F

Classes, ids and bytes are hexadecimal, lengths and offsets decimal.

```text
Z01  reset : in empty;  p, d, n, due := 0;  baud := start_baud;  ms := start_ms                          N1

B01  byte : in is empty and the byte is not B5 : return 0
B02      in has one byte and this is not 62 : in := empty, or B5 if the byte is B5.  Return 0          N6
B03      in += byte.  L is known with 6 bytes
B04      L > 504 : in := empty
B05      in is complete with L + 8 bytes : A and B are right : H01 to H09.  Then ask for a tick, whatever it was
B06          in := empty.  Always return 0

H01  0A 04, L = 0 : W with the version.  Another 0A : nothing                                         GNSS-B004
H02  a class that is not 06 or 0A : nothing
H03  06 00, L = 0 : W with the port
H04      L = 20 : ACK;  baud := the 4 bytes at 8                                                      GNSS-B001, N1
H05  06 01, L = 2 : W with the rate of the message that the body names
H06      L = 3 or 8 : p for 01 07, d for 01 04 := byte 2, or byte 3 if L = 8.  ACK                   GNSS-B002
H07  06 08, L = 6 : ms := the 2 bytes at 0, 1000 for 0.  ACK                                          GNSS-B002
H08  06 and another id : ACK for 16 and 24, which are taken and do nothing.  Else NAK                GNSS-B002, N4, O2
H09  00, 01 or 08 of another L : nothing                                                             GNSS-B002, N4, O2

D01  tick : contract DEADLINE, can_skip true, return 0
D02      p = 0 and d = 0 : due := 0;  interval none
D03      due = 0 : due := T + step
D04      while T >= due : M01 to M04 for the moment due;  due := due + step                            GNSS-B003, N2
D05      interval := due - T

M01  fix : -> source gives a sample.  It is good if it reports success and a fix type of 2 or more
M02      n is a multiple of p : W with a PVT.  The time is that of the source                           GNSS-B003, N3, N5
M03      n is a multiple of d : W with a DOP of the same time                                           GNSS-B003
M04      n := n + 1

W01  W : -> each byte of the message to the UART, in order.  What the UART answers does not matter
W02      -> A, then B                                                                                   GNSS-B002
```

An ACK is 05 01, a NAK 05 00, with the class and the id of the question. M01 asks the source once, also if no message goes out.

### The bodies

What is not named is 0. `at:width`.

```text
version  70 bytes : "ROM CORE 3.01 (107888)" at 0, "00080000" at 30, "PROTVER=18.00" at 40
port     20 bytes : 0:1 = 1, 4:4 = 8D0h, 8:4 = baud, 12:2 = 1, 14:2 = 1
rate      8 bytes : 0:2 as asked, 3:1 = p or d, or 0 for another message

u    = milliseconds of the source, from 2026-11-04 00:00, a Wednesday.  Without a good sample those of the machine
v    = u mod 86400000;  days = u / 86400000
week = ((3 + days) mod 7 * 86400000 + v + 18000) mod 604800000

PVT      92 bytes : 0:4 = week, 4:2 6:1 7:1 = the date, 8:1 9:1 10:1 = h m s, 11:1 = 7, 12:4 = 50, 16:4 = v mod 1000 * 1000000
  good       20:1 = fix type, 21:1 = 1, 23:1 = satellites, 24:4 28:4 = longitude, latitude, 32:4 36:4 = altitude
             40:4 44:4 = accuracy in cm * 10, horizontal and vertical, 48:4 52:4 56:4 = north, east, down in cm/s * 10
             60:4 = speed * 10, 64:4 = course * 1000, 68:4 = 300, 72:4 = 500000, 76:2 = 120
  not good   40:4 44:4 = 999999, 76:2 = 9999
DOP      18 bytes : 0:4 = week, seven words from 4 : 150 120 100 100 90 70 70
```

**For today's code**

```text
N1  start_baud = 230400, start_ms = 1000.  H04 is only the ACK, and every byte is taken, whatever its rate
N2  D04 : one fix, for the moment T.  due := due + step * (1 + (T - due) / step)
N3  u is always the machine's
N4  H06 takes each L above 2 (byte 3 from L = 8 on), H07 from 2 on.  All others of class 06 get an ACK, but 8A a NAK
N5  the date is 2026, 11, 4 + days
N6  B02 : in := empty also for B5
```

## 4. Test specifications

`hz` = 1000, 230400 baud and 1000 ms unless stated. The messages and answers of the table, with their sums, come from a small program
apart from F.

### 1. As F says

| Test | Lines | Stimulus | Expected |
|---|---|---|---|
| F01 | Z01, B01, B03, B05, B06, H01, W01, W02 | 00, B5 00, then 0A 04 | the version, 78 bytes that end with 0C 33. A tick is asked for |
| F02 | B02, B05, H02 | B5 and 0A 04; with a wrong B; 01 07 without a body | the version (N6: nothing); nothing; only the tick |
| F03 | B04 | L = 505, then 01 00 with 504 bytes | empty after 6 bytes; taken after 512 |
| F04 | H05, H06 | 06 01 with 01 07 02, asked for. With 01 04 and 8 bytes for 3. 01 09 asked for | ACK, 2. ACK, 3, and 2 as before. 0 |
| F05 | H03, H04 | 06 00 asked for, set to 57600, asked for | 230400, ACK, 57600 (N1: 230400) |
| F06 | H08, H09 | 8A, FF, 24. 06 08 of one byte, 06 01 of four | NAK, NAK (N4: ACK), ACK, nothing (N4: ACK) |
| F07 | D01–D05, H07 | tick. p = 1 and 100 ms, tick at 10. 20 ms, ticks at 50 and 110 | none, 100, 60, 20. The fix comes at 110 |
| F08 | M01–M04 | p = 1, d = 2, 100 ms, a source that fails at 100, not at 200, and has fix type 1 at 300 | PVT without a fix and DOP. PVT with it. PVT without and DOP |
| F09 | D04 | d = 2, 100 ms, ticks at 0, 350, 400 | DOPs for 100 and 300, 50 to go (N2: one, for 350). At 400 a fix without a message |
| F10 | D02, H07, M04 | d = 1, two fixes, d = 0, tick, 0 ms, d = 3 | none. Then 1000 to the next, and the first two fixes are silent: `n` goes on |
| F11 | Z01, H04 | 216 MHz, 57600 baud, 200 ms in the Devicetree. p = 1, tick | 43200000 clocks (N1: 216000000) |
| F12 | M02 | the fix of the 27th day, no sample | 1 December (N5: 31 November) |
| F13 | M02 | a source whose time is 01:02:03.004 | that time (N3: 00:00:00.100) |
| F14 | Z01 | d = 1, a fix, a reset | no messages, no fix due |
| F15 | M01 | no source, and a board that takes no requests | the same as a source that fails. No request |

### 2. Goes on the same

Restore at every step and at these moments. F takes the ways of N1 to N6 when it is compared with the code.
A restore asks the source for nothing, sends nothing and asks for no tick.

| Test | Moment | What follows |
|---|---|---|
| S01 | in the middle of a 06 01 | the rest, the ACK, the new rate |
| S02 | after a tick, with `due` from an older `ms` | the fix at the old `due`, the next after the new time |
| S03 | after the first of the fixes with d = 2 | a PVT alone, then both |
| S04 | both off after two fixes | on again, the count goes on |
| S05 | after B5 | 62, and the message counts |

### 3. Nothing too much

Each value of X is left out alone, and each shows.

### 4. Survives broken values

Refused are more than 511 bytes in `in`, because the next one would be written behind the array, and an `ms` that gives a step of 0,
because D04 divides by it. All others are accepted: L is compared again with each byte, and nothing counts up to a saved value.

## 5. Comparison with the code

| Member of `UbloxM8` | Class | How to get it |
|---|---|---|
| `target_ops`, `target`, `node` | not state | set at create |
| `node_description`, `source`, `rate`, `resources`, `resource_context` | P | the board and `connect_model`. A reset keeps them |
| `frame`, `frame_len` | X | `in`. Behind `frame_len` is what is left of older messages: not saved |
| `pvt_rate`, `dop_rate`, `measurement_period_ms` | X | `p`, `d`, `ms` |
| `measurements`, `next_clock` | X | `n`, `due` |

### Existing bugs

N1 to N4 are in #329, N5 and N6 in #282.

| | Code | F and source | What a program sees | X may change |
|---|---|---|---|---|
| N1 | `reset`, `cfg_prt`, `handle` have a fixed rate and a fixed time | Z01, H04. GNSS-B001, and the terms baud_rate and measure_rate | F05, F11. It hears the receiver at each rate, and gets the first fixes at the wrong time | yes: `baud` |
| N2 | `tick` leaves out what is late | D04. GNSS-B003 | F09. Missing messages, and another phase of `p` and `d` | no. But the source has to give the older samples |
| N3 | `time_of` has the clock only | M02. GNSS: *Position, velocity and time come from the common sensor source* | F13 | no |
| N4 | `handle` says ACK to nearly everything | H08, H09. GNSS-B002 | F06. A driver believes that a setting is taken | no |
| N5 | `time_of` adds the days to the date | M02. No such date | F12. 31 November, and later days above 31 | no |
| N6 | `receive_byte` forgets the second B5 | B02. The message is well-formed (GNSS-B002) | F02. One message is lost after a stray B5 | no |

### Open

| | Lines | Question and choice |
|---|---|---|
| O1, #329 | H04 | When does the new rate begin: after the last bit of the ACK? F changes it at once. In F and in the test all bytes arrive at the right rate, because the model is not told theirs. X yes, with N1 |
| O2, #329 | H08, H09 | Which ids and lengths there are. F takes 16 and 24 as known, because drivers send them, and the lengths that the code uses |
| O3, #282 | W01 | A UART whose queue is full drops a byte, and the message is broken. Nobody is told |
| O4, #329 | M02 | From when does the source count its time? F takes the start of the model's calendar |
| O5, #329 | H06, H07 | A setting shorter than 8 or 6 bytes: F knows L = 3 for the rate of a message, on the port that asks |

### Simplifications

| | What | Source |
|---|---|---|
| L1 | Only PVT and DOP. The DOPs and some accuracies are fixed | `measure` |
| L2 | No NMEA | GNSS, *Out of scope* |
| L3 | A message goes to the UART at once. The UART has the times of the bytes | GNSS, *Timing* |

## 6. Decisions

| | Considered | Decided, and why |
|---|---|---|
| `in` | the bytes, or what they mean so far | the bytes: the sums need them |
| N1 to N6 | as the code, or as the rules | F has the rules, and a switch for each |

### What a correction adds to X

N1: the rate of the port, and with O1 a rate that waits for the end of the ACK. The others add nothing. The state version changes with N1.
