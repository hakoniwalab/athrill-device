# Register block

Code: `src/models/register_block.c`. Numbers below have the prefix `ADV-REGBLOCK-`.
Rules: `src/models/register_block.c`, lines 1 to 31 and 250 to 253.
Board: `docs/adding-a-board.md` (register blocks and AM1808), `am1808.dtsi` (USB and DMA transfers).
ADC: `docs/spec/items-dt.md`, ADV-DT-006 and its two tests. For H7 names and offsets see
`docs/spec/model-adc.md`, ADV-ADC-B005 and B006.

## 1. Parameters P

| Name | From | Meaning |
|---|---|---|
| `win` | `reg` | address windows, each with its own bytes |
| `init` | `athrill,reset-values` | pairs of word offset and value |
| `copy` | `athrill,read-copy` | dst, src, first source bit, width, first target bit |
| `follow` | `athrill,read-follow` | dst, src, mask, signed shift |
| `clear`, `set`, `invert` | `athrill,read-clear`, `athrill,read-set`, `athrill,read-invert` | offset and mask pairs |
| `random` | `athrill,read-random` | offsets that draw a number |
| `seed` | `athrill,random-seed` | u32, default 0x7436C001 |
| `adc` | STM32H7 ADC, `athrill,adc-channel-values` | channel, high code, low code. Codes are u16 |
| `sel` | `athrill,adc-select-gpios` | current ladder drive, high or low |
| events | bus, machine | reads, writes and reset |

Lists may be absent. Offsets count bytes from the first window's base, even in a later window.
Use complete aligned words for rules. Both fields of a copy fit within their words.
Use disjoint windows, aligned bases, little endian, and addresses with no u64 wrap.
The node connects its interrupts and keeps them low.

## 2. Hidden state X

| Name | Type | Range | Meaning |
|---|---|---|---|
| `store[o]` | bits per word | only bits in `live[o]` | written data that can still reach a read |
| `x` | u32 | 0..0xFFFFFFFF | place in the number sequence, only with random reads |

### Conditions

| | |
|---|---|
| C01 | Each byte belongs to one window. Unused bits can stand at their reset values. A hidden word can feed another read |
| C02 | Reads leave storage alone. A draw changes only `x`. The GPIO is read at DR access |
| C03 | Use the same node, rules, order, seed and windows. There is no wait, conversion in flight or clock of this part |
| C04 | `x` is the seed taken through one step per matching random entry, even when a later rule hides the draw |

### Worked out, never saved

```text
b = first base;  w = first window containing the entire access
a = address - w.base;  j = a & ~3;  o = low32(w.base + j - b)
lane = address & 3;  part = 2^(8*size) - 1
word(w,j) = sum of byte[w,j+i] << (8*i) for i = 0..3
stored(t) = word at b + (t & ~3), or 0 if no window contains all four bytes
field(n) = 2^min(n,32) - 1
shift(v,s) = s >= 0 ? low32(v << s) : v >> (-s)
step(x) = (1664525*x + 1013904223) mod 2^32
c = (stored(30h) >> 6) & 31
bits = [16,14,12,10,16,16,16,8][(stored(0Ch) >> 2) & 7]
left = stored(10h) >> 28
```

Use u32 words. To find `live`, start each result bit with its stored bit name. R02 replaces names,
R03 joins them by OR, R04 and R05 replace them by constants, R06 flips the result. R07 drops all
names. Use storage names even when the source itself reads as a constant. With R08 keep the fallback
names too, where that path can run. Include the test of ADSTART, the channel, resolution and shift
that can change the result. For instance, with the H7 rules below, DR has no live bits. With no ladder
and no other rule using them, SQR1, CFGR and CFGR2 need only their ordinary read bits.

For an exact mask on any fixed board keep a bit if two stores differing only there can give different
R09 values for some allowed read, line level and stream position. This removes even a source of an OR
forced to 1 and a selector for identical codes. Use the same test on `x` over future draws. If every
draw is hidden for all inputs, omit it. With a readable random word even two different starting
positions give different next words, since the multiplier is odd. For ordinary boards with a random
rule keep `x`. The mask test works because any change of several bits is a chain of single changes,
writes replace bytes, and the rules never write back into storage.

## 3. F

### Set up and reset

```text
J01  take 1..4 windows of positive size, a multiple of 4 up to FFFFFFF0h
J02  take at most 64 read rules in all, 64 reset pairs and 20 ADC triples; refuse bad counts,
     channel above 19 or code above FFFFh; use seed cell 0 or the default
J03  with triples require GPIO 0 of the selector list and a read hook
J04  resolve every declared interrupt; keep it idle
Z01  clear all windows; in order store each init word at b + offset if it fits in one window
Z02  x := seed
```

Use cell groups of 5, 4, 2, 2, 2 and 1 for the six read lists. Require a batch end hook.
The code also accepts some bad fields. For defined shifts use positions 0..31 and shifts -31..31.
A reset entry can span two words. The last write to a byte wins.

### Bus access

```text
A01  no w, size outside {1,2,4}, or read with no result buffer : return -1, stop
W01  write : for i = 0..size-1 : byte[w,a+i] := (v >> (8*i)) & 255
W02          -> end CPU batch; return success
```

### Read

Use each matching entry in list order. Match the exact destination offset o.
A read that crosses a word in the same window still uses just the first word (O4).

```text
R01  y := word(w,j)
R02  for each copy (o,t,l,n,h) : f := field(n); y := (y & ~(f << h)) | (((stored(t) >> l) & f) << h)
R03  for each follow (o,t,m,s) : y := y | shift(stored(t) & m,s)
R04  for each clear mask m : y := y & ~m
R05  for each set mask m : y := y | m
R06  for each invert mask m : y := y xor m
R07  for each random entry for o : x := step(x); y := x
R08  o = 40h, triples present, stored(08h) bit 2 set, GPIO read succeeds, c listed :
     use first matching triple; y := (adc[c,sel] >> (16-bits)) << left
R09  -> (y >> (8*lane)) & part
```

If R08 does not apply keep y. The block checks for the properties regardless of chip name.
For ADV-DT-006 use `stm32h7-athrill.dtsi:104-117`. Its clear rule makes DR zero before R08,
also with neither property. Its follow rules OR CR bit 0 into ISR bit 0 and CR bit 2 into ISR
bits 2 and 3. With ISR stored as 0 and CR = 5 this gives D. A read of DR leaves EOC set.
The separate ADC model's rules for a conversion and its flags do not apply here.

## 4. Test specifications

Use hex offsets, values and masks. Use word accesses unless a size is given.
Use windows at 1000 and 1100, each 20 hex bytes, unless stated. Check W02 on each write.

### 1. As F says

| Test | Lines | Stimulus | Expected |
|---|---|---|---|
| F01 | Z01, W01-W02, R01, R09 | init (100,12345678). Read 0 and 100. Write ABCD at 101 for two bytes and EF at 103 for one. Read 100, reset, read again | 0, 12345678, EFABCD78, 12345678 |
| F02 | R01-R02, R09 | store 0 = A5, 4 = FF. Copy (4,0,1,3,4). Read 4 then write 0 at 0 and read 4 again | AF then 8F |
| F03 | R02-R03, R09 | store 0 = 3, 4 = 10, 8 = 0. Copy (4,0,0,2,0), follow (8,4,1F,2) and (8,0,2,-1). Read 4 and 8 | 13 and 41. The shift uses stored 10 |
| F04 | R01-R06, R09 | store 0 = 3, 4 = 0. Copy (4,0,0,2,2), follow (4,0,1,4), clear (4,18), set (4,10), invert (4,14). Read 4 | C, 1C, 4, 14, 0 in order. Read 0 |
| F05 | W01, R02, R04, R09 | clear all bits at 0. Copy (100,0,8,8,16). Write 5A at 1 for one byte. Read 0, 100 and byte 102 | 0, 005A0000, 5A |
| F06 | R04-R05, R09 | use the USB and first DMA transfer nodes of `am1808.dtsi`. Write FFFFFFFF at USB 4 and DMA 0, 4, 100, 120. Read each | FFFFFFFE, 40003B00, 212, 0, 0 |
| F07 | Z02, R07, R09 | random at 0 and 4. Default seed. Read 0, 4, 0, then reset and read 0 | B3D0196C, C3AD45DB, 0873C17E, B3D0196C (O2) |
| F08 | Z02, R07, R09 | seed 0, random at 0. Read byte 1, then word 0 | F3 then 47502932 (O2) |
| F09 | R03-R04, R08-R09 | H7 board rules, 08 := 5, codes (14,1234,5678), (15,ABCD,EF01), channels in decimal. Write 380 then 3C0 at 30 for 14 then 15. At each, read 0 and DR high then low. Repeat without both properties | 0 reads D. DR gives 1234, 5678, ABCD, EF01, then 0 without the pair. Read 0 again, still D |
| F10 | R03, R09 | store 4 = 10, 0 = 0. Follow (4,0,1,4). Read 4 | 10. Write 0 to 4, then 1 to 0, read 4 again, 10 |
| F11 | A01, W01-W02, R01, R09 | write 11223344 at 0 and 55667788 at 4. Write ABCD at 3, size 2. Read both words and size 2 at 3. Try size 3, gap 20 and size 2 at 1F | CD223344, 556677AB, 00CD. Bad accesses return -1, no batch end |
| F12 | Z01, R01-R03, R09 | init 0 twice, last 5. Copy (4,0,0,32,0), then (4,0,1,2,0). Follow (8,80,FF,1). Read 4,8 | 6,0. The last copy replaces low bits 01 with 10. The gap supplies zero |
| F13 | R04, R07-R09 | seed 0, random twice at 40, clear all there. Ladder as F09, channel 15 high, then CR := 1 and read again | ABCD with two draws spent. Next read gives AAF95334 after two more draws |
| F14 | R03-R04, R08-R09 | F09 channel 15 low, 0C := 8, 10 := 30000000. Read DR and byte 41. Clear ADSTART, then restart with channel 16, then select 15 and fail GPIO read | 7780, 77, then 0 in each fallback. With 12 bits and no shift, codes of 36800 and 49760 decimal for channel 15 give 2300 and 3110 decimal |
| F15 | J01-J04 | four windows of 4 bytes, 64 rules, 64 init pairs, 20 triples, valid selector and two IRQs. Add one to each limit in turn. Try a 3-byte window, bad group, channel 20 decimal, code 10000 hex and missing selector | first setup succeeds, both IRQs idle. Each bad setup fails |
| F16 | J04 | 33 valid IRQs with a resolver that accepts all | 33 links, no raise. See N1 |
| F17 | R08-R09 | F09 channel 14 high. Write each RES code 0..7 into bits 4:2, left = 0 | 1234, 48D, 123, 48, 1234, 1234, 1234, 12 |
| F18 | Z01, R01, R09 | init 0 := 11223344, then offset 3 := 12345678, then 1F := 0. Read 0 and 4 | 78223344 and 00123456. The last entry is outside the window |

### 2. Goes on the same

| Test | Moment | What has to follow |
|---|---|---|
| S01 | F01 between short writes | EFABCD78 then the reset word |
| S02 | F05 after the write, source hidden | 0 at 0 and 5A at 102 |
| S03 | F07 after the first draw then the second | C3AD45DB then 0873C17E from the same stream |
| S04 | F09 after selecting 15, high | change the line to low before read, get EF01 |
| S05 | F14 before the first read | 7780 and 77, then zero with ADSTART clear |
| S06 | F13 after the hidden pair of draws | after CR := 1 the next read gives AAF95334 |
| S07 | F11 after the crossing write | same two words and the short read |

### 3. Nothing too much

| Left out | At | What differs |
|---|---|---|
| `store[o]` | S01, S02, S07 | changed bytes, the copy, or one side of the crossing |
| `store[30h]` | S04 | channel 0 gives 0 instead of EF01 |
| `store[08h]` | S05 | no start, DR 0 instead of 7780 |
| `store[0Ch]`, `store[10h]` | S05, one at a time | 77808 or EF0 instead of 7780 |
| each other live bit | use a pair from the mask test, set the bit opposite to reset | the read in that test. Use full word reads for plain storage |
| `x` | S03, S06 | first draw again in S03. In S06 the second draw 47502932 replaces the fourth |

### 4. Survives broken values

Set all bytes and `random` to all ones. Read DR, all rules and the last byte of every window.
No value selects an unchecked array slot. Channel 31 misses the bounded search, RES 7 gives 8 bits
and left is at most 15 (`:238-247,268-283`). The stream wraps as u32. No saved size, shift count,
pointer or divisor. The reader needs no smaller range. Try missing or extra bytes as a file fault.

A bad **board** can still give undefined shifts. For copy positions 32 and follow shifts 32, -32 or
-2147483648 there is no check in `:124-165,210-217`. The last value also overflows on negation.
Check these at setup, not as damaged X. A wrapped address plus size could pass `:176` and index
outside the window at `:296,315`. Use valid windows and bus requests with no wrap.

## 5. Comparison with the code

`register_block.c:59-101`. Line numbers below are in that file unless named.

| Member | Class | Rule |
|---|---|---|
| `RegisterBlock.target_ops, target, resources, resource_context, adc_select.value` | P | batch and GPIO links |
| `windows, Window.base, size, window_count` | P | `reg` in order |
| `Window.data` | X | live bytes and bits of `store`. The pointer is a link. Unused bits can take their reset values, the four spare bytes are outside the spec |
| `rules, rule_count, Rule.kind, dst, src, mask, shift, src_lsb, width, dst_lsb` | P | the six lists, `:124-165,356-362` |
| `resets, reset_count, seed` | P | `init` and seed, `:365-377` |
| `random` | X | `x` when a draw can be seen. Else worked out as seed with no rules, or unused with only hidden draws |
| `adc_values, adc_value_count, AdcChannelValue.channel, high, low, adc_select_connected` | P | triples and selector present on success, `:378-396,445-455` |

### Checked by running

`tests/state/register_block.c`: the scripts of test 1 with their expected values, 20 random runs of 10 events and 23 scenes.
All 18 lines of F were used.

| Test | Result |
|---|---|
| 1. next X, outputs, values read | equal in all, with the code's way in N1. Alone it makes runs differ |
| 2. saved and put into a new model | equal in all. All 8 moments were met |
| 3. one member left out | each of the 101 saved values makes runs differ, the fewest: single bytes of `windows.data`: 1 of 43 |
| conditions on what is saved | always hold |
| 4. broken values | 800, 800 of them accepted: no harm. No check is needed |

### Was missing in F

| Line | Correction |
|---|---|
| R08, F09 | ADV-DT-006 uses a board rule for EOC and zero DR. `:250-283` uses ADSTART and the format. Neither is a built-in rule of the block |
| A01, W01, R09 | `:169-180,286-318` uses a whole window for bounds. F01 crosses a lane boundary within a word. F11 crosses a word |
| C01-C04, Z01 | setup limits, GPIO requirement and reset order, `:321-396,418-460` |
| R03, R07 | `:196-235` gives OR, one stream and one step per match. The next number can depend on a hidden draw |

### Existing bugs

| | Code | F and source | Seen |
|---|---|---|---|
| N1 | `register_block.c:456-461` stops at 32. `athrill_device.c:3077-3079,3720-3726` gives the separate pass only to adapters | J04, ADV-DT-004 and T1 | F16 lists 32 resolved lines instead of 33. The guest sees no IRQ in either case. This is a board check |

### Open

| | Code and question |
|---|---|
| O1 | `:210-227` uses OR for follow and list order for overlap. The comment says the word also reads the shifted bits. Is replacement intended when the target bit already holds 1? F10 uses OR |
| O2 | `:228-230,298-301` steps first, once per entry, even on a byte or if R08 wins. The comment gives the series without these details |
| O3 | `:238-283,445-455` uses the first selector and first match, raw line level, and 16 bits for RES 4..6. Missing channel, no start or failed read leaves the prior result. The board tests cover only the named channels with a start |
| O4 | `:169-193,286-318,423-433` gives first-word reads, byte writes and last reset entry wins. No rule for crossing reads, nonaligned bases, offsets beyond u32 or host byte order. Use the little-endian case here |
| O5 | `:103-165,338-396,456-461` ignores partial trailing cells in the byte count, lacks shift checks and treats an IRQ lookup failure as end of list. What should bad nodes report? |

### Simplifications

| | Source |
|---|---|
| Storage with read rules, no IRQ pulse, no device timing or side effects beyond the draw and batch end | `:1-31` and `docs/adding-a-board.md:288-295` |
| H7 has no conversion latch or clear on DR read. The board gives EOC by follow. USB reset and DMA idle are fixed reads | `stm32h7-athrill.dtsi:104-117`, `am1808.dtsi:172-179,249-254`. Live ladder sampling in `:25-28,250-253` |

### Saved

`block_fields` at `:464-479`, version 1, no ask or loaded. `docs/spec/state-not-saved.txt:226-250`
lists the links and settings. The runtime saves the selector line (`athrill_device.c:4067-4075`).
Reset clears local bytes and seeds the stream. Connect resolves the line and IRQs, with no drive.
Loading has no read, batch end, clock or output.

| Set | Result |
|---|---|
| In both | live bits of each window, and `x` with visible draws |
| Only in X | None |
| Only saved | All other bytes and bits, including the forced DMA words in F06 and the DR store in F09. Also `random` with no visible draw. All u8 and u32 values fit. The spare bytes are outside the saved windows |

## 6. Decisions

The difference and the open points are in hakoniwalab/athrill-device#307.

| | Considered | Decided, and why |
|---|---|---|
| N1 | cap IRQs or resolve all | all by ADV-DT-004. No guest IRQ status to add |
| O1-O2 | replace fields or OR, one stream or several | use the code's order and stream. F05 needs the source even when it reads zero |
| O3 | sample at start or on read | on read by the comment. Use the board's status rules for ADV-DT-006 |
| O4-O5 | reject crossings or use the first word | use the first word on reads. The separate ADC's width rules belong to that model |

### What a correction adds to X

N1 adds no state. A change to the saved fields would need a new version.
