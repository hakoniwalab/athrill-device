# Power management and watchdog of the BCM2835

Code: `src/models/bcm2835_pm.c`. Manual: none that is public. The registers are known from their use, so F is the comment at the top of the code,
and what an operating system does with them. Tests: `tests/state/bcm2835_pm.c`, `tests/test_bcm2835_pm.c`.

A count of 65536 a second that restarts the board or switches it off, and a block of registers that only keep what is written.

## 1. Parameters P

| Name | From | Meaning |
|---|---|---|
| `base` | `reg` | a window of 0x114 bytes |
| `rate` | the target, at creation | clocks in a second |
| `can` | the target's ABI | it can be asked for a restart: ABI 1.23 and a function for it |
| events | CPU, runtime | read, write, reset, tick |

## 2. Hidden state X

| Name | Type | Meaning |
|---|---|---|
| `reg[i]` | u24, i = 0..68 | the registers without the password. 7 is RSTC, 8 RSTS, 9 WDOG |
| `runs` | bit | the count goes down |
| `due` | u64 | the clock at which it is 0. Used only while it runs |

### Conditions

| | |
|---|---|
| C01 | `runs` only if bits 5:4 of RSTC are 2 |
| C02 | each register is below 2^24 |

### What F needs in addition

Nothing.

## 3. F

For address `A`, size `z` and value `w` at the clock `T`: `D = A - base`.

```text
Z01  reset : reg := 0, RSTC := 0x102, runs := 0
A01  z is not 4, D outside 0..0x113 or not a multiple of 4 : return -1
Q01  read another register than WDOG : reg[D / 4]
Q02  read WDOG, runs = 0 : its bits 19:0
Q03  read WDOG, runs = 1 : what is left of the count, max(0, due - T) * 65536 / rate, rounded up (N1)
W01  write without 0x5A in bits 31:24 : nothing
W02  write : reg[D / 4] := bits 23:0
W03  bits 5:4 of RSTC are not 2 then : runs := 0
W04  they are, and it was WDOG, or RSTC with runs = 0 : runs := 1, due := T + floor(bits 19:0 of WDOG * rate / 65536)
W05  it was WDOG or RSTC : -> end of the batch
D01  tick : the next one at due if it runs, else none
D02  tick, runs and T >= due : runs := 0, then D03 or D04
D03  can = 0 : a note
D04  can = 1 : -> a restart of the board. Switched off if bits 0,2,4,6,8,10 of RSTS are all 1
```

W04: a write of RSTC while it runs does not start it anew.

## 4. Test specifications

### As F says

| | What | Expected |
|---|---|---|
| F01 | reset, and a register nobody knows | RSTC 0x102, the rest 0. It keeps what is written |
| F02 | a wrong password | nothing changes |
| F03 | other sizes, places outside | -1. The last register at 0x110 works |
| F04 | start, write RSTC again, WDOG again, stop | only WDOG starts it anew |
| F05 | the count ends | a restart once, at 1000 and not at 999, and it can be started again |
| F06 | RSTS 0x555, 0x554 | switched off, restart |
| F07 | a target that cannot restart | it ends with a note |
| F08 | 300 MHz, 100 kHz | what is left is right over the whole range |

### Goes on the same

Each script and the random runs, restored after each step and at these moments:

| | |
|---|---|
| S01 | while it runs |
| S02 | at the clock at which it is due, before the tick |
| S03 | after the end, with RSTC still saying that it runs |
| S04 | registers that only keep a value |

### Nothing too much, and broken values

Without any one of the values of X, some run goes on differently. 2000 states with broken values do no harm: only `due` and values that can be
written are in use, and the length of the registers is not saved.

## 5. Comparison with the code

`Bcm2835Pm`: X `registers`, `runs`, `deadline`. P `node`, `target_ops`, `target`, `base`, `rate`.

### Existing bugs

| | Code | F | What a program sees | X may change |
|---|---|---|---|---|
| N1 | `remaining` divides by the clocks of one count, rounded down | Q03 | WDOG reads too large: by 0.005 % at 300 MHz, 100000 for 65536 at 100 kHz | no |

### Open

| | Lines | Question and choice |
|---|---|---|
| O1 | Q03 | Whether the chip rounds what is left up or down. F: up, so that it reads 0 only at the end |

### Simplifications

The power domains and the clocks behind the other registers are not there: they are as written at once.

## 6. Decisions

`deadline` is saved also while it does not run. It is overwritten before it is used, and leaving it out would need a condition in the state function.
