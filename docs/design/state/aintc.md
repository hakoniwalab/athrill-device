# Interrupt controller of the AM1808

Code: `src/aintc.c`. It is not a device of the board description's runtime: the ARM926 target owns one, gives it the lines and the register
accesses, and takes `fiq` and `irq` after each.

Manual: AM1808 Technical Reference Manual, SPRUH82C, 11.2 to 11.4. Numbers below have the prefix `ADV-AINTC-`.

There is no time in this part: T is not used.

## 1. Parameters P

| From | Event |
|---|---|
| processor | read or write of a register, 1, 2 or 4 bytes, aligned |
| the board's parts | the level of line n, 0..100 |
| machine | reset |

No setting: every AM1808 has the same controller.

## 2. Hidden state X

| Name | Type | Range | Meaning |
|---|---|---|---|
| `raw` | 101 bits | any | pending, whether enabled or not (SRSR) |
| `enabled` | 101 bits | any | ESR |
| `levels` | 101 bits | any | the last level of each line. Only a rise makes a line pending |
| `channel` | 101 numbers | 0..31 | CMR |
| `hold` | bit | | CR.PRHOLDMODE |
| `mode` | number | 0..3 | CR.NESTMODE: 1 for each host interrupt, 2 for all |
| `on` | bit | | GER |
| `host_on` | 2 bits | | HIER: FIQ, IRQ |
| `base`, `null` | u32 | any | VBR, VNR |
| `size` | u8 | any | VSR |
| `level` | 3 numbers | 0..511 | nesting level of FIQ, IRQ and all |
| `fixed` | 3 bits | | the level was written with OVERRIDE |
| `held` | 2 of none, or (index, vector) | index 0..100 or NONE | what HIPIR and HIPVR show until they are released |

### Conditions

| | |
|---|---|
| C01 | no bit of `raw`, `enabled` or `levels` above 100; `channel` below 32 |
| C02 | something is `held` only with `hold` |

### Worked out, never saved

```text
host(n)     = channel[n] < 2 ? FIQ : IRQ
best(h)     = the n with raw, enabled and host(n) = h that has the lowest channel, of these the lowest n;  else NONE
best(all)   = best(FIQ), if that is NONE best(IRQ)
address(n)  = n = NONE ? null : base + ((4 * n) << (size & 31))
out(h)      = on and host_on[h] and best(h) != NONE and channel[best(h)] < level[h] and channel[best(h)] < level[all]
slot(h)     = mode = 2 ? all : h
shown(h)    = held[h], else best(h)
```

The outputs `-> fiq(level)` and `-> irq(level)` are given when `out` has changed, at the end of each event.

## 3. F

### Reset and lines

```text
A01  reset : raw, enabled, levels, channel, hold, mode, on, host_on, base, null, size, fixed := 0;  level := 256, all;  held := none
A02  line n rises : raw[n] := 1.  A line that stays high does nothing more
A03  line n falls : only levels[n]
```

### Reads

```text
R01  REVID 000 : 4E82A900h
R02  CR 004, GER 010, HIER 1500 : hold << 4 | mode << 2;  on;  host_on
R03  GNLR 01C, HINLR 1100 and 1104 : level.  OVERRIDE reads as 0
R04  VBR 050, VSR 054, VNR 058 : as written
R05  GPIR 080, GPVR 084 : best(all) and its address.  NONE is 80000000h.  Never held
R06  SRSR 200.. : raw;  SECR 280.. : raw and enabled;  ESR 300.. and ECR 380.. : enabled
R07  CMR 400..464 : channel, one in each byte
R08  HIPIR 900, 904 and HIPVR 1600, 1604, held : what is held
R09                                        else : best(h), or its address
R10      hold : both are held from now on
R11      mode 1 or 2, best(h) != NONE, slot not fixed : level[slot(h)] := the lower of itself and channel[best(h)]
R12  any other address : 0
R13  1 or 2 bytes : those of the word.  R10 and R11 apply too
```

### Writes

```text
W01  CR : the mode changes : level := 256 where not fixed
W02       hold, mode := value;  not hold : held := none
W03  GER, VBR, VSR, VNR : take the value
W04  GNLR, HINLR with OVERRIDE : level := value;  fixed := 1
W05      without : fixed := 0
W06          the slot is the one that the mode uses : level := channel[shown];  256 if shown = NONE.  For all : best(all)
W07          else : level := value
W08  HIEISR 034, HIEICR 038, h = bit 0 : host_on[h] := 1 or 0;  held[h] := none
W09  HIER : host_on := value;  held := none for each h with a one
W10  HIPIR, HIPVR : held[h] := none
W11  SRSR : raw or value;  SECR : first E, then raw and not value
W12  ESR : enabled or value;  ECR : enabled and not value
W13  SISR 020, SICR 024, EISR 028, EICR 02C : as W11 and W12 for the line in bits 6:0.  Above 100 : nothing
W14  CMR : channel := bits 4:0 of each byte
W15  any other address : nothing
W16  1 or 2 bytes of CR, GER, VBR, VSR, VNR, HIER : the others stay.  Of any other register but CMR : the others are 0

E: ending automatic nesting, for the lines that are cleared
E01  mode 1 or 2, for h = FIQ, then IRQ : shown(h) is one of them, and level[slot(h)] = its channel : level[slot(h)] := 256
```

`fixed` does not stop E01. A handler that writes levels itself also restores them itself (11.3.7).

## 4. Test specifications

### 1. As F says

| Test | Lines | Stimulus | Expected |
|---|---|---|---|
| F01 | A01, R01-R06 | reset, read all registers | 4E82A900h, levels 100h, GPIR 80000000h, the others 0 |
| F02 | A02, A03, R06, W12 | pulse on 53, not enabled. Then EISR 53 | SRSR2 has bit 21, no IRQ. Then IRQ |
| F03 | A02, W13 | line 53 stays high, SICR 53 | IRQ goes and does not come back until the line fell and rose |
| F04 | R05, W14 | lines 4 to 7 pending, channels 5, 3, 3, 5 | 5, after SICR 6, after ECR 4, then 7 |
| F05 | R05 | line 3 on channel 1, line 0 on channel 2 | FIQ and IRQ. GPIR shows 3 |
| F06 | R04, R05, R08, R09 | base 1000h, size 2, null 1234h | 1234h, for line 4 1040h |
| F07 | R08, R10, W08-W10, W02 | hold, read HIPIR, a more urgent line comes | HIPIR and HIPVR stay. Each of the five writes and leaving hold release them. A read of HIPVR first holds as well |
| F08 | R11, E01, W11 | mode 1, line on channel 7 read | HINLR2 is 7, IRQ falls. One on channel 3 raises it. After both are cleared 100h |
| F09 | W04-W07 | OVERRIDE 7, then 0 without OVERRIDE | R11 does not change it. Then the channel of the line shown |
| F10 | W01, W06, R11 | mode 2 | GNLR changes, for FIQ and IRQ |
| F11 | R07, R13, W14, W16 | bytes and halves | the others stay. CMR25 has one channel |
| F12 | W13, W15, R12 | indexes 101 and 127, unknown addresses | nothing |
| F13 | W07 | mode 0, level 5 | channels from 5 on make no interrupt |

### 2. Goes on the same

| Test | Moment | What has to follow |
|---|---|---|
| S01 | a line is high and was cleared | no interrupt until it rises again |
| S02 | pending and not enabled | the interrupt when it is enabled |
| S03 | something is held, and another line is more urgent now | the held one until the release |
| S04 | VBR changed while a vector is held | the old address |
| S05 | mode 1, an interrupt is in service, and an equal one waits | it comes when the first is cleared |
| S06 | a level with OVERRIDE | a read of HIPIR leaves it |
| S07 | NONE is held | NONE, also after a line has come |

### 3. Nothing too much

Left out one by one, also each word and each channel: every one has to make a difference at one of the moments above.

### 4. Survives broken values

The index of a held line is used for `channel`: only this one has to be refused, if it is neither NONE nor below 101. Loops do not depend on X.

## 5. Comparison with the code

Members of `AthrillAintc` (`include/athrill_aintc.h`).

| Member | Class | |
|---|---|---|
| `raw`, `enabled`, `levels`, `channel` | X | |
| `control` | X | `hold` and `mode` in their places |
| `global_enable`, `host_enable`, `vector_base`, `vector_size`, `vector_null` | X | |
| `nesting` | X | `level`, and `fixed` in bit 31 |
| `held` | X | something is held |
| `held_index`, `held_vector` | X | only if `held`. The vector is that of the moment it was held (S04) |
| `pending` | worked out | `best(FIQ)` and `best(IRQ)` |

`fiq` and `irq` in the processor belong to the processor's state.

### Checked by running

`tests/state/aintc.c`: F01 to F13 with their expected values, and 6 random runs of 160 events.

| Test | Result |
|---|---|
| 1. next X, outputs, values read | equal in all |
| 2. saved and put into a new controller | equal in all. S01 to S07 were all met |
| 3. one value left out | each of the 128 makes runs differ, some channels in one script only |
| conditions on what is saved | C01 and C02 always hold |
| 4. broken values | 2000, 1978 of them accepted: no harm. The refusal of an index is needed |

Five deliberate mistakes in the state function were each found: `levels` forgotten, `best` not worked out, the held vector made anew, the bit
`fixed` lost, the last channel forgotten.

### Open

F has what the code does.

| | Code | Question |
|---|---|---|
| O1 | `priority` | 11.3.7 sets the level "when an interrupt is taken". The code takes the read of HIPIR or HIPVR for it |
| O2 | `acknowledge` | "When the interrupt is completely serviced" the level returns. The code does this only if the cleared line is still the one shown. Without `hold`: 5 is in service, a more urgent 3 comes, 5 is cleared, 3 is disabled. The level of 5 stays, and its next interrupt never comes |
| O3 | `output` | the levels count in modes 0 and 3 as well, and that of "all" in mode 1. The manual names no mode for a written level |
| O4 | `write_word`, CR | a change of the mode sets the levels to 100h. The manual says nothing |
| O5 | `vector` | sizes from 32 on wrap. The table ends with "5h-FFh ..." |
| O6 | `athrill_aintc_write` | bytes that are not written count as 0 in the index and level registers. A byte written to 021h sets line 0. The manual has no accesses of less than a word |
| O7 | `athrill_aintc_reset` | a line that is high during a reset is not pending afterwards, and has to fall first or be told again |

### Simplifications

| | What | Source |
|---|---|---|
| N1 | HIEISR "triggers the output again if already enabled" (11.4.9). The outputs are levels, and the processor looks at the level | written nowhere until now |

## 6. Decisions

| | Considered | Decided, and why |
|---|---|---|
| `best` | save it, or work it out | worked out: it never differs from the other values |
| the function that saves | in the target, or beside the model | beside the model, so that this specification, the model and its test are in one repository. The target calls it |
| O1 to O7 | see each | as the code does. None adds a value |

A line changes only together with F. The open points are in hakoniwalab/athrill-device#292.
