# Interrupt controller of the ESP32-C3

Code: `src/esp32c3_intmtx.c`. Like the [AM1808's](aintc.md) it is not a device of the board description's runtime: the RISC-V target owns one, gives it the
levels of the sources and the register accesses, and takes `chosen` after each.

Manual: "ESP32-C3 Technical Reference Manual" 1.4 (TRM), chapters 8 and 1.5; offsets and reset values: Espressif's `esp32c3.svd`.
Tests: `tests/state/esp32c3_intmtx.c`, `tests/test_esp32c3_intmtx.c`.

A table leads each of 62 sources to one of 31 interrupts of the CPU. Of those that wait, the one with the highest priority is offered to the CPU.
There is no time in this part: T is not used.

## 1. Parameters P

| From | Event |
|---|---|
| processor | read or write of a register |
| the board's parts | the level of source s, 0..61 |
| machine | reset |

Two windows: `M`, the interrupt matrix, 0x800 bytes; `S`, 16 bytes, the four registers CPU_INTR_FROM_CPU_0 to 3, which the chip has among its SYSTEM registers.
A program raises the sources 50 to 53 with them.

## 2. Hidden state X

| Name | Type | Meaning |
|---|---|---|
| `src` | 62 bits | the last level of each source. Bits 50 to 53 are the registers of `S` |
| `map` | 62 u5 | where source s leads. 0: nowhere |
| `ena` | 32 bits | CPU_INT_ENABLE |
| `edge` | 32 bits | CPU_INT_TYPE. 1: a rise is kept in `seen` |
| `clear` | 32 bits | CPU_INT_CLEAR |
| `seen` | 32 bits | the rises that wait |
| `pri` | 32 u4 | the priorities |
| `thresh` | u4 | CPU_INT_THRESH |
| `gate` | bit | CLOCK_GATE bit 0 |
| `date` | u28 | INTERRUPT_REG_DATE |

### Conditions

| | |
|---|---|
| C01 | no bit of `seen` is 1 where `clear` is 1 |

### Worked out, never saved

```text
level(i) = src[s] for any s with map[s] = i,  for i = 1..31. level(0) = 0
wait(i)  = ena[i] and (edge[i] ? seen[i] : level(i))
eip(i)   = wait(i) and pri[i] > 0 and pri[i] >= thresh
chosen   = the i with eip(i) that has the highest pri, of these the lowest i;  else 0
```

`chosen` is what the CPU takes, as cause and as entry of its vector table, when it takes interrupts.

## 3. F

`D` is the offset, `v` the value.

```text
Z01  reset : X := 0, but gate := 1, date := 0x2007210
A01  an access of a size other than 4, or not aligned, or outside of the windows : return -1
L01  source s, not 50..53, gets a level : src[s] := it. E01
E01  for each i that was level(i) = 0 before the event and is 1 now, with ena[i], edge[i] and not clear[i] : seen[i] := 1
Q01  read M 0 + 4 * s, s < 62 : map[s].  0xF8 : src 31:0.  0xFC : src 61:32
Q02  read M 0x100 : gate.  0x104 : ena.  0x108 : edge.  0x10C : clear.  0x110 : eip.  0x114 + 4 * i : pri[i].  0x194 : thresh.  0x7FC : date
Q03  read S 4 * n : src[50 + n]
Q04  read any other place : 0
W01  write M 0 + 4 * s, s < 62 : map[s] := v 4:0. E01
W02  write M 0x100 : gate.  0x104 : ena, but not bit 0.  0x108 : edge.  0x114 + 4 * i : pri[i] := v 3:0.  0x194 : thresh := v 3:0.  0x7FC : date
W03  write M 0x10C : clear := v, seen := seen without the bits of v
W04  write S 4 * n : src[50 + n] := v bit 0. E01
W05  write any other place : nothing
```

A line that is high when its interrupt is switched on, made of edge type or no longer cleared is not a rise.

## 4. Test specifications

### As F says

| | What | Expected |
|---|---|---|
| F01 | reset, all offsets, sizes, places outside | X as in Z01, -1 |
| F02 | all bits into each register | the bits of X |
| F03 | each of the 62 sources to an interrupt | the status bit, EIP, `chosen` |
| F04 | two sources to one interrupt, one falls | it stays until both are low |
| F05 | priorities: higher first, equal: the lower number; 0; below, at and above the threshold | `chosen` |
| F06 | level type: the source falls; written into CLEAR | gone; no effect |
| F07 | edge type: rise and fall, cleared, a second rise while high, while CLEAR is 1, while switched off | kept until cleared; once for each rise; not seen; not seen |
| F08 | the map changes while the source is high | the old one falls, the new one rises |
| F09 | the four registers for the program | sources 50 to 53 |
| F10 | a source led to 0 | nothing |

### Goes on the same, nothing too much, and broken values

As in [the README](README.md): each script and random runs, restored after each step; without any one value of X some run goes on differently;
2000 states with broken values do no harm.

## 5. Comparison with the code

X as in 2, without anything worked out.

### Open

| | Lines | Question and choice |
|---|---|---|
| O1 | `eip` | The TRM says of a priority equal to the threshold once that it is masked (1.5.2, property 3) and once that it is served (1.5.2, list of the behaviour). F: it is served, as ESP-IDF counts on |
| O2 | E01 | What the chip does with a level that is already high when an edge interrupt is switched on. F: no rise |
| O3 | Z01 | THRESH and the priorities after a reset. F: 0, as the SVD says nothing |

### Simplifications

- The 4 cycles until the controller has settled are not there.
- CLOCK_GATE is only kept.
