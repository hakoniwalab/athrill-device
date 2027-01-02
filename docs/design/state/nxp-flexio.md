# NXP FlexIO

The FlexIO of the i.MX RT1064 (`nxp,imx-flexio`), as eight transmitters. Each puts the words of a buffer on a pin, as PX4 does for DShot.
Code in `src/models/nxp_flexio.c`, tests in `tests/test_nxp_flexio.c`.

Sources are the NXP RT1064 register description (`MIMXRT1064.xml`, BSD-3-Clause), NuttX's `imxrt_flexio.h` (Apache-2.0) and PX4's DShot driver (`imxrt/dshot/dshot.c`, BSD-3-Clause).
The reference manual was not used. What these leave open is in chapter 4. What is left out is in chapter 5.

## 1. Connections P

| Name | From | Meaning |
|---|---|---|
| P01 `base` | `reg` 0 | starts on a word boundary, at least 0x7a0 bytes. The window is 0x4000 bytes from there |
| P02 `irq` | `interrupts` | one line. Required |
| P03 clock | `clock-frequency` | the clock of the part in Hz. Required, not 0 |
| P04 pins | `pwms` of others | pin n is the PWM channel n, 0 to 15. Each has one listener. It hears every pulse, see L01. There is no sample of a steady period |

Unit n, 0 to 7, is shifter n with timer n.

## 2. Hidden state X

| Name | Type | Meaning |
|---|---|---|
| `ctrl` `shiftstat` `timstat` `shiftsien` `shifteien` `timien` | u32 | what the registers keep |
| `regs` | 6 x u32 for each unit | SHIFTCTL, SHIFTCFG, SHIFTBUF, TIMCTL, TIMCFG, TIMCMP |
| `shifting` | bool for each unit | a word is on its way out |
| `word`, `begun` | u32, u64, only if `shifting` | the word, and when it began, in clocks of the target |
| `level` | 0 to 2, only if `shifting` | of the pulse that the word before left open: 0 none, 1 the pin is high, 2 it is low again |
| `rise` | u64, only with `level` 1 and 2 | when that pulse began |
| `fall` | u64, only with `level` 2 | when it went low. `rise` <= `fall` <= `begun` |

| Condition | |
|---|---|
| C01 | SMOD 0 means that the shifter is off, TIMOD 0 that the timer is. Shifter n that is on has SMOD 2, PINPOL 0, PINSEL at most 15, PINCFG 3, TIMPOL 0, TIMSEL n, and SHIFTCFG 0x20. Timer n that is on has TIMOD 1, PINCFG 0, TRGSRC 1, TRGPOL 1, TRGSEL 4n + 1, TIMCFG 0x2200, a high half of TIMCMP that is odd and at most 63, and its shifter on |
| C02 | refused in an image: a bit that the table of chapter 3 does not keep, a unit that breaks C01, `shifting` while the timer is off, FLEXEN is 0 or SWRST is 1, and pulses that are not in the order of chapter 2 |
| C03 | the interrupt line is high exactly while SHIFTSTAT and SHIFTSIEN, or TIMSTAT and TIMIEN, have a bit in common |

## 3. Behaviour F

| Register | At | Keeps |
|---|---|---|
| VERID, PARAM | 0x00, 0x04 | read as 0x01010001 and 0x02100808. A write has no effect |
| CTRL | 0x08 | FLEXEN 0, SWRST 1, FASTACC 2, DBGE 30, DOZEN 31 |
| SHIFTSTAT, TIMSTAT | 0x10, 0x18 | 0 to 7, one for each unit |
| SHIFTERR | 0x14 | nothing, reads as 0. A write has no effect |
| SHIFTSIEN, SHIFTEIEN, TIMIEN | 0x20, 0x24, 0x28 | 0 to 7 |
| SHIFTSDEN, SHIFTSTATE | 0x30, 0x40 | nothing. Another value than 0 returns -1 |
| SHIFTCTL | 0x80 + 4n | SMOD 0 to 2, PINPOL 7, PINSEL 8 to 12, PINCFG 16 and 17, TIMPOL 23, TIMSEL 24 to 26 |
| SHIFTCFG | 0x100 + 4n | SSTART 0 and 1, SSTOP 4 and 5, INSRC 8, PWIDTH 16 to 20 |
| SHIFTBUF | 0x200 + 4n | all bits |
| TIMCTL | 0x400 + 4n | TIMOD 0 and 1, PINPOL 7, PINSEL 8 to 12, PINCFG 16 and 17, TRGSRC 22, TRGPOL 23, TRGSEL 24 to 29 |
| TIMCFG | 0x480 + 4n | TSTART 1, TSTOP 4 and 5, TIMENA 8 to 10, TIMDIS 12 to 14, TIMRST 16 to 18, TIMDEC 20 and 21, TIMOUT 24 and 25 |
| TIMCMP | 0x500 + 4n | 0 to 15 |

The numbers after a name are its bits. In a write, other bits of CTRL and of the registers with a bit for each unit are ignored, those of a register of a unit are refused by W05. Every register without a value is 0 after a reset.

```text
Z01  reset from outside : N02 for all units without H01, every register := 0, I02
A01  aligned accesses of 4 bytes at the addresses of the table.  Others return -1 and change nothing
A02  before each access that A01 takes, also one that is refused later : H01 up to now, I02.  After each write that is accepted : N01 for all units, I02
W01  write CTRL : with FLEXEN 0 or SWRST 1 N02 for all units.  Keep the bits.  With SWRST 1 every other register := 0
W02  while SWRST is 1, writes to all registers except CTRL have no effect and do not return -1, whatever the value
W03  write SHIFTSTAT, TIMSTAT : a 1 clears the bit
W04  write SHIFTSIEN, SHIFTEIEN, TIMIEN : keep the bits
W05  write a register of a unit : if it has a bit that the table does not name, or C01 would not hold, it returns -1 and changes nothing
     SHIFTBUF : its bit of SHIFTSTAT := 0.  SHIFTCTL that switches the shifter on or off : its bit of SHIFTSTAT := 1 when it is on, 0 when it is off
W06  with a word on its way out, another value for a register of that unit other than SHIFTBUF returns -1 and changes nothing, unless the timer is off after it : then N02
N01  a unit without a word on its way out, with FLEXEN 1, SWRST 0, its timer on and its bit of SHIFTSTAT 0 : `word` := SHIFTBUF, `begun` := now, its bit of SHIFTSTAT := 1
N02  a word that is cut : L01 for the bits that began before now, the last pulse is over now, and the pin is idle.  TIMSTAT stays
T01  a word has ((TIMCMP >> 8) + 1) / 2 bits, and goes out from the lowest on
T02  bit k begins k * 2 * ((TIMCMP & 0xff) + 1) clocks of P03 after `begun`, in whole clocks of the target, rounded up.  The word is over where the bit after the last would begin
H01  the units whose word is over, in the order of time and then of n : L01, its bit of TIMSTAT := 1, N01 at that time.  If nothing follows, the last pulse is over and the pin is idle
L01  a pulse goes from one rise of the pin to the next, or to where the pin goes idle.  Two bits of 1 without a 0 between are one pulse, also over the end of a word.
     When it is over, the listener of the pin hears it: when it began, its length, and how long the pin was high.  Pulses are told when the word is over or cut, not before. Two units on one pin are told one by one.
     When the pin goes idle after a pulse, it hears one sample that is not enabled, with the time
I01  a tick : H01, I02.  While the interrupt line is high, it is raised again when no handler is active, also in the tick where I02 has told it, and the next tick is 1 clock later.
     Else the next tick is where the first word is over, or there is none.  The contract is a deadline
I02  when C03 changed, the line is told
B01  restore : X.  Nobody is told, and no word begins before the next write.  The level that was told is C03
```

## 4. What the sources leave open

| | Open point | Choice |
|---|---|---|
| U1 | The time from the write of SHIFTBUF to the first bit | None |
| U2 | The pin between words | Low. So is PX4's stop bit, and its words end with a 0 |
| U3 | What clears SHIFTSTAT of a transmitter that was not written | A 1 written to it, as for the others. Then the buffer goes out again |
| U4 | SWRST, FLEXEN 0 and a timer that is switched off in the middle of a word | The pin is idle at once. TIMSTAT is not set |
| U5 | SHIFTERR | A transmitter with a slow program only waits, so there is no error |
| U6 | The pins of TIMCTL with PINCFG 0 | Kept, no effect |

## 5. Left out

Receivers, and with them DShot in both directions. Match, state and logic modes, other timer modes, timers for more than one shifter, start bits, parallel pins, DMA, the register views with swapped bits, and the PIN register.
A program that asks for one of them gets a bus fault at that access.
