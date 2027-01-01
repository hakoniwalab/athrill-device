# AM1808 GPIO

Code: `src/models/am1808_gpio.c`, its register, event and state headers, `athrill_gpio_common_impl.h` and `src/athrill_device.c`. Numbers below have the prefix `ADV-GPIO1808-`.
Manual: SPRUH82C 20.2.5 to 20.2.12 and 20.3, tables 20-1 to 20-14.
Board: SPRS653E tables 6-6, 6-10, 6-12 and 6-134, `am1808.dtsi` (gpio), `docs/adding-a-board.md` (AM1808).
Lines: `docs/device-tree-design.md` (GPIO properties), `docs/design/snapshot.md` (What the runtime saves).

## 1. Parameters P

| Name | From | Meaning |
|---|---|---|
| `up` | `athrill,pull-up` | set of pins 0..143, empty if absent |
| `free_level[p]` | board | low in the model, see O3 |
| `ext[p]` | pin driver | 0, 1 or free. A driver can change while the pin is an output |
| `route[p]` | pin choice | GPIO may drive this pin. Input reaches GPIO in any case (10.5.10) |
| `run` | PSC1 module 3 | GPIO clock on, outside reset |
| `irq` | `interrupts` | banks 0..8 in order, AINTC inputs 42..50 |
| events | bus, pins, clock, PSC | word read or write, drive or release, pin choice, GPIO sample, stop, start, reset |

Use electrical levels here. A link with an active-low flag flips the logical level at its end.
Use one driver per input and ordinary outputs. The board numbers pins from 0. Table 20-1 starts at 1. The line and each listener's last level belong to the connection.
The code takes a level on a callback. There is no separate release call from a driver.

## 2. Hidden state X

| Name | Type | Range | Meaning |
|---|---|---|---|
| `dir` | 144 bits | 0 output, 1 input | DIR |
| `out` | 144 bits | 0, 1 per pin | last output data, even on a pin now used as input |
| `rise, fall` | 144 bits each | 0, 1 per pin | edge choices |
| `pend` | 144 bits | 0, 1 per pin | INTSTAT, held until cleared |
| `en` | u9 | 0..0x1FF | BINTEN |
| `in` | 144 bits | 0, 1 per pin | last level told to GPIO, even under an output |

### Conditions

| | |
|---|---|
| C01 | Pair 4 has only bits 15:0. There is no bank 9 |
| C02 | `pend` can outlast both edge choices and the bank enable |
| C03 | On input `in` agrees with the last level delivered. On output it can differ from both `out` and the line |
| C04 | The code uses the level just before a change for the edge test. There is no second sample in X |

### Worked out, never saved

```text
p = 16*bank + j, j = 0..15       pair q = floor(p/32), bit = p mod 32
base(q) = 0x10 + 0x28*q          mask(q) = q = 4 ? 0xFFFF : 0xFFFFFFFF
word(x,q) = (x >> (32*q)) & mask(q)
bank(x,b) = (x >> (16*b)) & 0xFFFF
drive[p] = not dir[p] and route[p] ? out[p] : free
pin[p] = drive[p] != free ? drive[p] : ext[p] != free ? ext[p] : p in up ? 1 : free_level[p]
data[p] = drive[p] = free ? seen[p] : out[p]
line[b] = en[b] and bank(pend,b) != 0
code_data = (in & dir) | (out & ~dir)
```

`seen` in F is the sample for the clocked part. It has no separate member today. Use K below for
the code. A pin change tells the code `in` directly. With a real clock, `seen` can lag the pin,
and `in` can instead come from the live driver if it is always available.

Offsets are in hex. At `base(q)` the ten words in order are DIR, OUT_DATA, SET_DATA, CLR_DATA,
IN_DATA, SET_RIS_TRIG, CLR_RIS_TRIG, SET_FAL_TRIG, CLR_FAL_TRIG, INTSTAT (table 20-2).

## 3. F

### Connect and reset

```text
J01  connect : get nine IRQs. Resolve, subscribe and read each pin in order; in := levels read
J02           for each p in up in list order : -> drive input high; bad pin or failed link : refuse
Z01  power-up, hardware or PSC reset : dir := all ones; out, rise, fall, pend, en := 0
Z02  keep in; seen := 0; -> release former outputs; I
Z03  emulator software reset alone : keep X
```

The code runs Z01-Z02 on model reset. There is no separate emulator or PSC reset hook.
The first sample after reset is open. A pull-up is a high drive on connect only in the code.

### Access

```text
A01  outside 1000h bytes, size other than 1,2,4, crossing a word or null read result : return -1
A02  use the word at offset & ~3. Read only addressed bytes, low byte first. Holes read 0, ignore writes
R01  00 REVID : -> 0x44830105; 08 BINTEN : -> en
R02  DIR, IN_DATA, INTSTAT : -> word(dir,q), word(data,q), word(pend,q) respectively
R03  OUT_DATA, SET_DATA, CLR_DATA : -> word(out,q)
R04  SET_RIS_TRIG or CLR_RIS_TRIG : -> word(rise,q)
R05  SET_FAL_TRIG or CLR_FAL_TRIG : -> word(fall,q)
```

### Write v

Use the slice in pair q. Let `m` select the addressed bytes within the valid mask.
Place v in those lanes and clear all other bits of v. For BINTEN use mask 1FF.
Keep the prior drive, data and direction for this event.

```text
W01  BINTEN : en := (en & ~m) | v; I for all banks
W02  DIR : dir := (dir & ~m) | v
W03  OUT_DATA : out := (out & ~(m & ~dir)) | (v & ~dir)
W04  SET_DATA : out := out | (v & ~dir)
W05  CLR_DATA : out := out & ~(v & ~dir)
W06  SET_RIS_TRIG : rise := rise | v; CLR_RIS_TRIG : rise := rise & ~v
W07  SET_FAL_TRIG : fall := fall | v; CLR_FAL_TRIG : fall := fall & ~v
W08  INTSTAT : pend := pend & ~v
W09  REVID or IN_DATA : ignore
W10  W02-W08 : I for this pair; -> each changed drive(p, level or free)
```

### Pins and clock

```text
D01  driver or route change : take new ext or route; -> changed drive(p, level or free)
D02  watch a pin : refuse out of range, null or second watcher; else -> drive[p] at once
G01  sample with not run : stop
G02  now := pin; hit := (rise & now & ~seen) | (fall & seen & ~now)
G03  seen := now; pend := pend | hit
G04  I
P01  PSC clock stop or start : take new run; hold X and drives. No new hit while stopped
P02  PSC reset followed by start : Z01-Z02
I01  for each affected bank b in order : -> irq(b, line[b])
```

Use the line gate and retain pending requests during stop (O1). Match `g` to a GPIO clock edge.
SPRS653E table 6-134 gives two SYSCLK4 periods for a guaranteed input pulse. It gives no rule
for a shorter one. The sample tests below choose a phase. For outputs, IN_DATA shows the driven
value at once. For edge tests use the pin, as in 20.2.10.3. Use ordinary pins, with a single driver.

### Code steps for tests 2 and 3

```text
K01  on delivered input : in[p] := level; if code_data changes, K03 for the pair
K02  W03-W05 : use all addressed bits even for inputs; W02-W08 : K03 then K04
K03  hit := (rise & code_data & ~old_data) | (fall & old_data & ~code_data)
     pend := pend | hit; I for this pair, even with no hit on a write
K04  changed := (old_dir xor dir) | ((old_data xor code_data) & ~dir)
     in pin order report (not dir, not dir and out) to direct watchers of changed pins
     then publish code_data on those pins in order, including input levels on release
```

Use `code_data` in R02. Ignore route and PSC calls. No clock samples or DMA. Reset keeps `in`,
sets `en = 0` and resets each pair in order, sends both bank levels for that pair where present,
then K04 for pins released. Tick returns NONE. The target sees repeated IRQ calls. A write to BINTEN sends all nine levels in order, even if the value is unchanged. A write to a writable pair word sends the levels for that pair, even when its byte lane has no live bits. An ignored write sends none. A callback under an output updates the hidden input only. AINTC latches
a rise, so clearing INTSTAT alone need not clear its raw bit (`aintc.c:41-54`).

## 4. Test specifications

Start at reset with the clock on, GPIO chosen and a first sample of driven low pins unless stated.
`g` means one sample. For code tests take each change at once, as in K01-K04. Use hex words. Each row gives the order of events.

### 1. As F says

| Test | Lines | Stimulus | Expected |
|---|---|---|---|
| F01 | Z01-Z02, R01-R02, W09 | read 00, 08, 10, B0. Write all ones to 00 and C0 | 44830105, 0, FFFFFFFF, 0000FFFF. ID unchanged, C0 reads 0 |
| F02 | W02-W05, R02-R03, W10 | write 3 to each data word on inputs. DIR01 := FFFFFFFE. OUT_DATA01 := 3. Read all data words. Clear 1 | first writes leave out 0. Drive 0 low then high. All four read 1. Clear drives low |
| F03 | D01, W02, W04, R02-R03, G02-G04, J01-J02 | pull up free 143, g. Drive it low, g. Make it output, set 8000. Drive high, g. Make input, g | C0 reads 8000, 0, 8000, 8000. Drive low, high, free. B4 stays 8000 |
| F04 | W01, W06-W07, R04-R05, G02-G04, I01 | enable banks 0,1. Set both edges on 00010001. Raise pins 0,16, g. Clear rise mask 1, fall mask 10000 | 34 reads 00010001. Both lines high. Both rise words read 10000, both fall words 1 |
| F05 | W08, I01, R02 | after F04 enable rise mask 2, raise pin 1, g. Clear 1, then 10000, then 2 | 34 reads 10002, 2, 0. Bank 1 falls before bank 0 |
| F06 | W02, W04-W05, G02-G04, I01 | bank 8 on, both edges on 8000. B0 := FFFF7FFF. B8 := FFFF8000, g. Clear D4 with 8000, BC := 8000, g | B0 reads 7FFF. D4 reads 8000 twice. IRQ 8 goes high, low, high |
| F07 | W01, W06, G03, I01 | rise on pin 32, bank off. Raise, g. Write 4, 0, 4 to BINTEN | 5C reads 1 throughout. Line 2 rises, falls, rises (O1) |
| F08 | D01, G02-G04, W08 | bank 0 on, both edges on pin 0. High then low before g. Read 34, clear 1. Repeat with g after each and clear 1 between | first 0, then 1 on each edge. K01 gives 1 also on the first pulse |
| F09 | P01-P02, G01-G04, Z01-Z03 | after F06 stop, g, start, g, emulator reset, PSC reset | drive stays low until released. D4 stays 8000 until PSC reset. IRQ 8 stays high through stop and start, then falls on PSC reset (O1) |
| F10 | D01-D02, W02, W04, R02-R03, G02-G04 | pin 64 output high, external input low. PINMUX10 high nibble 8 to 0, g. Restore 8 | drive 64 goes free, then high. 70 reads 0 while free and 1 on return. 64 reads 1 throughout. Code stays high |
| F11 | A01-A02, W01-W02, W04, R01-R03 | read byte 1, hole 4, byte B2. Write byte 9 := FF, byte 10 := FE, byte 18 := 1. Try size 2 at 13, size 3 at 10, read 1000 | 01, 0, 0. Read 08 = 100, 10 = FFFFFFFE, 20 = 1. Bad requests return -1 |
| F12 | J01-J02, D02, K01-K04 | connect pull-up 143, attach watcher, repeat, try 144. Set DIR8 to 7FFF, then B8 := 8000, then release | C0 = 8000 first. Watch (0,0), then (1,0), (1,1), (0,0). Bad watches fail. Published levels 0,1,1 |
| F13 | W03-W05, R03 | on reset write 1 at 14, read 14. Reset, write 1 at 18, read 1C. Make pin 0 output, set 1, release, write 1 at 1C, read 14 | 0,0,1. Code gives 1,1,0 |
| F14 | P01-P02, G01-G04, W06, R02 | enable GPIO by PSC1 A0C := 3, GO 1. Set rise 1, stop with NEXT 2 and GO 1. Raise 0, read 34. Start, sample, then reset by NEXT 0 and GO 1, start again | 0 while stopped, 1 after sample, 0 after reset. Code gives 1,1,1 |
| F15 | K01-K04, I01 | low input 0. Make output low, set 1. Drive low then high while output, make input. Set both edge masks, write BINTEN 1, drive low | release publishes 1, no hit until final fall. IRQ 0 high, 34 = 1. A drive under output updates only `in` |
| F16 | K03-K04, W02, W04 | both edges enabled on 0 and 16, banks on. Make both outputs low, set 10001 at 18, clear both at 34 | IRQ calls 0 then 1 high before watcher reports, then both low. Published pins 0 then 16 |
| F17 | J01-J02, D01-D02 | fail a link, try pull-up 144, null watcher, then use valid links and a low input. Watch pin 1, set it to low output then reset | bad setup or watch refused. Valid watch (0,0), (1,0), (0,0); publish low twice |
| F18 | W03-W05, R02-R03, W10, K02 | DIR := FFFFFFFE. Set 1 then write byte 15 := FF. Read 14 and 20, clear 1 by byte 1C | 14 = 1, 20 = 1, then both 0. Code gives FF01, 1 then FF00, 0 |

### 2. Goes on the same

Use the code steps. Keep the runtime's levels and AINTC state. Compare all calls including repeats.

| Test | Moment | What has to follow |
|---|---|---|
| S01 | F03 after B8 := 8000 with the input still low | make input before the next drive. C0 reads 0, then 8000 after a high drive. B4 stays 8000 |
| S02 | F04 after both rises, before any clear | clear one bank, the other stays high |
| S03 | F07 with bank off and 5C set | enable gives the held request |
| S04 | F08 after a high drive, clear 1, before low | low gives 1 at 34, no tick needed |
| S05 | F06 after B8 := FFFF8000 | C0 and D4 read 8000. Clear D4, drive low by BC, get a fall |
| S06 | F13 after the first SET on an input | with K02 the next DIR write drives high |
| S07 | pin 0 input high, make output low, keep input high. Save before release | DIR := all ones publishes high, 20 reads 1. A fresh input default would give 0 |
| S08 | F16 after the joint change | clearing one bit lowers only its bank, with no new drive |

### 3. Nothing too much

| Left out | At | What differs |
|---|---|---|
| `dir, out` | S05 | B0, B4 respectively, and the drive |
| `rise` | F06 just before B8 | no rising event |
| `fall` | S04 | no falling event |
| `pend` | S02 | 34 and both requests |
| `en` | S02 | 08 and bank levels on the next update |
| `in` | S04, S07 | no fall on input, or wrong level after release |
| each pair and bank | repeat S02, S04, S05 and S07 on its first and last pin | use the corresponding bit and bank. In pair 4 use 128 and 143 |

### 4. Survives broken values

Try all ones, top bits in pair 4 and bit 9 in `en`. The field limits are FFFF for pair 4 and
1FF for `en`. These guard readback. Even without them the loops in `athrill_gpio_send_group`, `athrill_gpio_pack` and reset stop
at bank 8 and pin 143. No saved number selects an index, shift or divisor. An invalid watch of
144 would index past `pins`, refused by `am1808_gpio_watch`. This is a call argument. Try the last pair
with all pins released and then changed. At most 16 entries go into the 32-slot list.

## 5. Comparison with the code

The GPIO instance is in the event header. The shared header defines the word and pin records. The connection holds the node, target, resources and base address.

| Member | Class | Rule |
|---|---|---|
| `Gpio.device.node, target_ops, target, resources, context, base` | P | create and connect, `am1808_gpio_create` and `am1808_gpio_connect` |
| `Gpio.group` | P | links to instance storage and the geometry set at creation |
| `Gpio.irq[].value, lines[].value, pins[]` | P | handles and links, `am1808_gpio_connect` |
| `AthrillGpioDrivePin.gpio, number, changed, listener` | P | owner, index and one watch, `am1808_gpio_watch` and connect |
| `Gpio.pairs[].direction, output, rising, falling, status` | X | `dir, out, rise, fall, pend`. Even input bits of `out` can change by N1 |
| `AthrillGpioWord.input` | X | `in`. The last callback survives drive and reset. S07 needs it even with the connection restored |
| `Gpio.bank_enable` | X | `en` |
| sampled pin and clock path | missing | no `seen` apart from the live value, no PSC or pin route input |
| level and IRQ | worked out | `code_data` and `line`, `athrill_gpio_word_levels` and `athrill_gpio_send_group` |

### Checked by running

`tests/state/am1808_gpio.c`: the scripts of test 1 with their expected values, 20 random runs of 100 events and 24 scenes.
All 35 lines of F were used.

| Test | Result |
|---|---|
| 1. next X, outputs, values read | equal in all, with the code's way in N1 to N3 and with immediate changes as in K01 to K04. Each alone makes runs differ |
| 2. saved and put into a new model | equal in all. All 8 moments were met |
| 3. one member left out | each of the 31 saved values makes runs differ, the fewest: `pairs.output[1]`, `pairs.falling[1]` and `[2]`: 1 of 44 |
| conditions on what is saved | always hold |
| 4. broken values | 800, 758 of them accepted: no harm. No limit is needed against harm: the loops stop at pin 143 and bank 8 |

### Existing bugs

| | Code | F and source | Seen by the program |
|---|---|---|---|
| N1 | `am1808_gpio_event_write` and `am1808_gpio_event_read` handle all bits | W03-W05, 20.2.6.2.1-2 and 20.3.4-6 | F13 gives 1,1,0 for 0,0,1. After SET on an input, DIR := FFFFFFFE drives high for low |
| N2 | `am1808_control.c:40-54,72-86,285-310` changes only PSC words. `athrill_gpio_group_input`, reset and tick have no PSC path | P01-P02, 20.2.8.1 and 20.2.12, SPRS653E table 6-10 | F14 reads 1 during stop for 0. After reset and start, 34 is still 1 for 0 and 24 still 1 for 0 |
| N3 | `athrill_gpio_word_levels`, `athrill_gpio_report_drive`, `athrill_gpio_pack` and `am1808_gpio_event_write` use DIR alone. `am1808_control.c:301-307` tells PWM only | D01, 10.5.10 and table 10-32, PINMUX10 bits 31:28 | F10 with GP4[0] and a low external pin reads 1 at 70 for 0 after the switch to high impedance. The drive stays high for free |

### Open

| | Code and question |
|---|---|
| O1 | `update_irqs`, `detect_edges` and BINTEN captures with the bank off and gates the level. 20.2.10 and table 20-4 do not settle late enable or the fate of an old level during stop. Use held status and line |
| O2 | `athrill_gpio_group_input` and `am1808_gpio_event_write` take changes at once. 20.2.7.2 and 20.2.10.3 require clock sync. The delay, short pulses, first sample and ties with a clear are unclear. Use the call order for the model |
| O3 | `am1808_gpio_connect` applies pull-ups once. `athrill_device.c:1564-1571,1584-1602` starts low and has no free state. What happens with a release, open drain, two drivers or a change of pulls? Use the last delivered value |
| O4 | `detect_edges` and `publish` sends IRQs before direct watches and then the batch. Call order within a joint change is a model choice. Use passive watchers for F16 |
| O5 | `valid`, `write_word` and reset masks the top half of DIR8 to zero. Figure 20-8 marks it reserved with reset ones. Use zero until the reserved read is known. Holes and narrow accesses use A01-A02 |

### Simplifications

| | Source |
|---|---|
| No time for input sync or edge checks. Each delivered change can count, even a short pulse | stated only here. F08's short pulse alone is no proof of a chip fault |
| The board has nine IRQs only. No EDMA events from GPIO, though SPRS653E table 6-12 assigns 6,7,22,23,28,29 on EDMA0 and 16,17,18 on EDMA1 | `am1808.dtsi:147-153`, `am1808_gpio_connect`. Omission stated only here |
| No electrical pull or open-drain model. No SYSCFG pull or receiver path | stated only here. `athrill,pull-up` is the board list in `docs/adding-a-board.md:240-241` |

### Saved

`am1808_gpio_state_fields` visits 31 unsigned 32-bit words, version 1, no ask or loaded. For each pair in order it visits `pairs[i].direction`, `output`, `input`, `rising`, `falling`, `status` with the same pair prefix. The last word is `bank_enable`. `docs/spec/state-not-saved.txt`
lists the links. `athrill_device.c:4067-4090` saves each line and each ordinary watch level.
The direct watch gets its flag and value from K04. The listener must keep any copy
it uses. Loading does no replay. AINTC owns its line and pending bits. GPIO has no clock to restore.

| Set | Result |
|---|---|
| In both | all six pair words and `en`, including hidden input and data under input |
| Only in X | None |
| Only saved | None. All writes and reset keep pair 4 within FFFF and `en` within 1FF |

In S07 the line table holds low from the output, while `in` is high. Restoring just the line
would give the wrong answer. The connection sends input callbacks only on a changed drive
and output watches only on a changed publication (`athrill_device.c:1584-1602,1882-1907`).
The two paths share one line level. Keep both copies even if an equal drive was filtered.

On a fresh restore connect can drive pull-ups and report initial watches. Reset sends nine low IRQ
calls and can publish releases if there were outputs (`am1808_gpio_watch` and reset). A fresh instance starts
with inputs, so it has no releases. The runtime clears watch levels before reset (`athrill_device.c:3938-3948`).
Load the other ends too. Test that no start-up call survives as a new edge after load.

## 6. Decisions

The differences and open points are in hakoniwalab/athrill-device#304.

| | Considered | Decided, and why |
|---|---|---|
| N1 | prepare a future output or ignore input writes | ignore them by 20.2.6.2. Keep the old latch |
| N2 | stop just the status or also the GPIO | stop new hits and reset the GPIO on PSC reset, by 20.2.8 and 20.2.12 |
| N3 | DIR alone or also PINMUX | both for the drive. The input path stays connected |
| O1-O5 | gate, sampling, levels, order and reserved bits | use the rules above. Keep clock phase explicit for chip tests |

### What a correction adds to X

| | Added |
|---|---|
| N1 | None. The same output latch holds fewer possible values |
| N2 | None for stop and reset with PSC state supplied. If sampling resumes later, keep the last sample for a change during stop |
| N3 | None for the route itself. SYSCFG gives the choice. Use the input when a drive is cut |
| O2 | A clocked model needs `seen` and any samples in flight if the delay spans clocks |

A change to saved values needs a new version.
