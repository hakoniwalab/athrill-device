# Pulse counter of the Raspberry Pi Mouse

Code: `src/models/raspimouse_pulse_counter.c`. **There is no manual: the source is the comment at the top of the code**, which says how the mouse's
driver uses the chip. Tests: `tests/state/raspimouse_pulse_counter.c`, `tests/test_raspimouse_sensors.c`.

A chip on I2C that counts the pulses to one motor. No time appears.

## 1. Parameters P

| Name | From | Meaning |
|---|---|---|
| `pulse` | `pulse-gpios` | the line that is counted |
| events | I2C, GPIO, runtime | start, byte written, byte read, stop, a level of the line, tick, reset |

## 2. Hidden state X

| Name | Type | Meaning |
|---|---|---|
| `count` | u16 | the pulses, from 65535 to 0 |
| `reg` | u8 | the register's number, last sent. It outlives a stop |
| `told` | bit | since the last start a number has come, so the next byte is a value |

Every combination is possible. The level of the line belongs to the GPIO. Nothing is worked out, and F needs nothing in addition.

## 3. F

```text
Z01  reset : count, reg, told := 0
S01  start, for reading or writing : told := 0, acknowledged
W01  a byte, not told : reg := byte, told := 1
W02  a byte, told : reg 10 sets the high byte of count, 11 the low one, any other nothing
R01  read : reg 10 gives the high byte of count, 11 the low one, any other 0
E01  stop : nothing
P01  the line changes to high : count := count + 1 (mod 65536). To low : nothing
U01  tick : nothing, no next one
```

## 4. Test specifications

1. **As F says.** F01 three pulses, read as the driver does. F02 both halves written, and from 65535 to 0. F03 other registers. F04 a reset.
2. **Goes on the same.** S01 the number is sent, its value or the repeated start not yet. S02 a pulse between the two halves that are read.
3. **Leave one out.** Each of the three.
4. **Broken values.** Any value is harmless.

## 5. Comparison with the code

| | |
|---|---|
| P | `node` |
| X | `count`, `selected`, `number_received` |

### Existing bugs

None found. A count that changes between the reads of its two halves gives a number that never was. The driver has the same with the real chip,
as far as is known.

## 6. Decisions

| | Considered | Decided, and why | Issue |
|---|---|---|---|
| D1 | the number is kept over a stop, or not | kept, as in the code: a read without a number before it gives the same register again | none |
