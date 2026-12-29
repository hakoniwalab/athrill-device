# STM32H743 DMAMUX1

Code `src/models/stm32_dmamux.c`. RM0433 Rev 9, chapter 17. See [DMA](stm32-dma.md),
`docs/spec/model-dma-controller.md`, `items-dma.md`, `bindings-st-stm32-dmamux__h7_gen.md`
and `spec/semantics/st-stm32-dmamux.yaml`. Numbers below have the prefix `ADV-DMA-`.

One selector per stream. The mux remembers even a request that no channel selects.
It sends a change of level within the call. The port access is the answer to the part.

## 1. Parameters P

| Name | From | Meaning |
|---|---|---|
| `base`, `node`, `irq` | reg, node ID, interrupts[0] | 0x400 bytes, sender ID, overrun line |
| `N`, `off[c]`, `lsb[c]`, `bits[c]` | dma-channels, bindings | 16, 4*c, 0, 7 for DMAMUX1 |
| `masters` | dma-masters | in order, each with its provider and dma-requests count. Here DMA1 then DMA2, eight each |
| `src[i]`, `link` | board, dmas, dma-names | source of ID i, tuples in order. See ADV-DMA-005 and RM0433 17.3.2, tables 124–125 |
| events | CPU, DMA, machine | read, write, reset, clock T and call order |
| events | parts | request level with tuple, including calls back at T |

The provider takes at least two cells. Cell 1 is the ID. Cell 0 and any more cells
are ignored. A name can drive several tuples in order (`athrill_device.c`,
`resource_dma_request`). The mux takes no tick.

## 2. Hidden state X

| Name | Type | Meaning |
|---|---|---|
| `sel[0..15]` | u32 each | CxCR. Valid bits 0x07FF037F |
| `gen[0..7]` | u32 each | RGxCR. Valid bits 0x00FF0107 |
| `extra[a]` | u32 per other word | O31. All other offsets in the window except 0x80 and 0x84. Omit zero words |
| `high[i]` | bit per input | last level told for ID i. Keep even when no channel selects it |
| `csr` | u32 | N31 only. The code lets software put bits in CSR |

For the code keep all bits of sel and gen. In F use the masks for valid writes.
O31 gives the result of writing outside them. Save high for IDs 1..127 that can
be driven, including ID 0 only for N32. With arbitrary provider calls keep all
128 bits in the code. No source of a real request uses ID 0.

### Conditions

| | |
|---|---|
| C31 | ID 0 selects nothing. IDs 1..8 have no generator here. 37 is SPI1_RX, 38 SPI1_TX |
| C32 | A nonzero ID can occur twice only if at most one of its streams is active (17.4.4). This is a rule for use |
| C33 | Save after all calls return. The last level passed equals out(c), even if a master missed the call |
| C34 | Each DMA keeps its own input. Reset, a missing master or a second sender can split the two copies |

### Worked out, never saved

```text
id(c)   = (sel[c] >> lsb[c]) & (2^bits[c]-1)
out(c)  = id(c) != 0 and high[id(c)]
first(j)= sum of counts of masters before j
master  = first j with c < first(j) + count[j], or none
stream  = c - first(master)
```

Thus c = 8*(unit−1)+stream on this board. A saved output level is never sent
again on restore. Set the mux's last levels to out(c) and restore the DMA inputs
from their own X. In N32 omit the zero test in out(c).

## 3. F

### Registers

RM0433 17.6, 17.6.1, 17.6.3, 17.6.5, 17.6.7, 17.6.9, 17.6.11, table 133.
Use aligned sizes k = 1, 2 or 4. For address A use `a = (A-base) & ~3`,
`b = 8*((A-base) & 3)`, `mask = (2^(8*k)-1)<<b` cut to 32 bits.
Use `v = (old & ~mask) | ((data<<b) & mask)` and `w = (data<<b) & mask`.
A read at the model port returns word >> b. The caller takes the low k bytes.
The code also accepts unaligned addresses by the same rule, within one word.

```text
Z11  reset : sel, gen, extra, high, last := 0.  No output
V10  outside [base,base+0x400), bad size or null read result : return -1
V11  read CcCR at 4*c : word := sel[c]
V12  write CcCR : sel[c] := v & 0x07FF037F
V13  read RGgCR at 0x100 + 4*g : word := gen[g]
V14  write RGgCR : gen[g] := v & 0x00FF0107
V15  read CSR at 0x80 or CFR at 0x84 : word := 0
V16  write CSR : ignore.  Write CFR : clear CSR bits in w, return 0 without U13
V17  other word : read extra[a] or write extra[a] := v (O31)
V18  after each write except CFR : U13.  Return 0
```

For O31 retain written reserved bits in V12 and V14 too. For N31 use
`csr := v` on CSR writes, `csr := csr & ~w` on CFR writes and return csr
on CSR reads. Reset it in Z11. There is no source of real overrun flags here.

### Requests and answers

RM0433 15.3.4, 17.1, 17.3.2, 17.4.3–4. ADV-DMA-005, B002.
Set the DMA with EN clear, then the mux, then EN. At entry to an outer
call `last[c] = out(c)`. Keep last through nested calls, even while it
differs from out. A write or request can change more than one output.

```text
U11  null line, fewer than two cells or ID >= 256 : return -1
U12  otherwise high[ID] := level.  IDs 128..255 have no effect.  Run U13, return 0
U13  for c = 0..N-1 in order : work out out(c) now.  If equal to last[c] : next c
U14      last[c] := out(c).  If no master covers c : next c
U15      -> master.request(node, index c, cells [stream,0], last[c]) at T
U16      ignore the result.  A call back runs its own U11–U16 or V10–V18 at once
U17  stream enable : DMA uses its own held input.  No call to the mux
U18  port access : the addressed part can lower or raise its line.  No separate ack call
```

The mux sends only changes. A high to high change of ID sends nothing.
An off stream can get a high and a low before it starts. A high that lasts
until enable can move data then. A repeated high at the mux cannot kick a
stalled DMA. See DMA G01–G07. The mux does not check PAR or EN.

## 4. Test specifications

Use separate SPI1_RX and SPI1_TX inputs. Log the full tuple, level, clock
and order. Use a master stub for the level tests and real DMA for F36–F38.
Unless stated, start from reset, with both masters present.

### 1. As F says

| Test | Lines | Stimulus | Expected |
|---|---|---|---|
| F31 | Z11, V11–V16, V18 | set C15 and RG7 to their valid masks. Write 0xFFFF to CSR, 5 to CFR. Reset | 0x07FF037F, 0x00FF0107, CSR and CFR zero. With N31 CSR is 0xFFFA, then 0xFEFA after byte 1 at 0x85. Reset clears all, no calls |
| F32 | V11–V12, V18 | write 0x05000000 at 0x20, half 0x0300 there, byte 0xA5 there | O31 gives 0x050003A5, ID 37. Byte at 0x21 is 3, raw return 0x050003. With valid byte 0x25 the word is 0x05000325 |
| F33 | V13–V14, V17–V18 | byte 0xA5 at 0x102, 7 at 0x100. Write 0x12, 0x34, 0x56 at 0x140, 0x144, 0x3FC | 0x00A50007 and the three values back. No output |
| F34 | U11–U16 | select 37 on C7 and 38 on C8. Send [99,38,5] high twice, low, then [0,37] high | DMA2 stream 0 high then low, DMA1 stream 7 high. Indices 8,8,7, second cell zero. No repeat |
| F35 | U12–U15, V12 | raise 37 before selection. Set C0 to 37, 127, 37. Lower 37 | no call, then DMA1 stream 0 high, low, high, low |
| F36 | U12–U18 | C15 selects 37, DMA2 stream 7 off. Pulse, enable. Repeat from reset with high held. Port read lowers 37 | first no access. Second one read at enable, falling call inside it. No new high on enable |
| F37 | U13–U18 | C0 selects 38, C9 selects 37. DMA1 stream 0 writes a part that drops 38 and raises 37. DMA2 stream 1 reads and drops 37 | C0 high, C0 low, C9 high, C9 low, all at T. DMA2 acts before the first write returns. No second C9 high |
| F38 | U13–U17 | C0 and C8 select 37, only DMA2 stream 0 on. Read drops 37 | C0 high, C8 high, C0 low, C8 low. One item, no change of DMA1 count |
| F39 | V10, U11–U12 | bad size 3, base−1, base+0x400, null read. Null line, one cell, ID 256, then 255 | -1 for each bad call, 0 for 255, no change of X or outputs |
| F40 | V12, U12–U15 | raise 37 and 38, switch C3 from 37 to 38, then lower 37 and 38 | only high at first selection and low at last release, both to stream 3 |
| F41 | U12–U16 | raise ID 0 with reset selectors. Separately select 37 with master absent or returning -1. Raise 37, repeat high after connection | no call for 0. N32 sends 16 highs in order. For 37, no retry in either case. Release sends low if connected |
| F42 | Z11, U12–U15 | high 37 on C0, reset only the mux, then select 37 again | no low at reset, no high on new selection. DMA still has its old input |
| F43 | U12–U15 | two senders use ID 37 on C4. Both raise it, first drops it | one high and one low, even with the second sender still high |

### 2. Goes on the same

Use the same board, memory and parts. Save only after all calls return.
Use the code's choices for N31 and N32. Compare every call and read.

| Test | Moment | What follows |
|---|---|---|
| S31 | F32 after byte write | same word and route for 37 |
| S32 | F33 after writes | same words on all sizes of read |
| S33 | F35 before selection and F36 while off with input high | first selection passes high. Enable alone uses DMA's copy |
| S34 | F37 after return | no extra call. Next high uses the same route |
| S35 | F31 before CFR under N31 | CSR changes from 0xFFFF to 0xFFFA |
| S36 | F41 after missing a master, F42 after mux reset | no replay. Next call uses the two distinct levels |
| S37 | F41 with ID 0 high under N32 | release gives 16 lows, no calls during restore |

### 3. Nothing too much

| Left out | At | What differs |
|---|---|---|
| `sel[c]` | S31, repeat for each c | readback or next route |
| `gen[g]` | S32, repeat for each g | readback |
| `extra[a]` | S32, repeat with a nonzero word at each other offset | readback |
| `high[i]` | S33 before selection, S37 for zero | missing high on selection or missing low at release |
| `csr` | S35 | CSR reads zero after clear |

## 5. Comparison with the code

Members of `Stm32Dmamux` in `stm32_dmamux.c`. The same code can take another
layout. Use the actual bindings and board on restore. No call to route is needed.

| Member | Class | Meaning |
|---|---|---|
| `base, channels, id, irq.value, resources, context` | P | `dmamux_create`, `dmamux_connect`. The IRQ is never driven |
| `id_offset[c], id_shift, id_mask` | P | `dmamux_create`. Offsets per channel, shift and mask from the last channel. All 16 agree here |
| `regs[256]` | X | `sel, gen, extra, csr` at byte offset / 4. Slot 0x21 is always zero, worked out |
| `requested[256]` | X | `high[0..127]`. Entries 128..255 are never read on this board. Set them to zero |
| `passed[32]` | worked out | `c < N ? out(c) : 0` with N32. See `route`, `dmamux_reset` |
| `masters[].ops, instance, count, master_count, masters_complete` | worked out | from P. Start empty with count 0 and complete false. `masters_of` looks up at most four in order until first failure. Complete means sum of counts >= N |
| `dmamux_provider, dmamux_mmio` | P | fixed calls |

For other layouts take `id(c) = (regs[off[c]/4] >> id_shift) & id_mask`.
Only IDs up to id_mask can matter. `pass_on` uses the first master whose
end exceeds c. A missing provider or a refused call does not undo passed.
After a nested call the outer scan reads fresh values. Every change runs
the whole scan, so C33 holds when it returns. The stored master list only
saves lookups on a fixed board.

### Was missing in F

| Lines | Change |
|---|---|
| V11–V14 | Both masks in the draft missed live bits. SE, SPOL and NBREQ occupy 16..23. GE and GPOL occupy 16..18. RM0433 17.6.1, 17.6.7 |
| V10–V18 | The port shifts without cutting the read to k bytes. A byte clear acts in its own lane. See `dmamux_read`, `dmamux_write` and `test_stm32_dmamux.c` |
| U11–U18 | A level is kept even before selection. A change of selection can raise or lower an output at once. The tuple and order come from `pass_on` and `route`. See `test_dma_request.c` and `test_stm32_dma_spec.c`, `test_dmamux_routing` |
| Z11, C33–C34 | Reset forgets levels without calls. The part's level alone cannot give the state after reset or two senders |

### Existing bugs

| | Code | F and source | Seen by the program | X may change |
|---|---|---|---|---|
| N31 | `dmamux_write` stores CSR, then CFR can clear it | V15–V16. RM0433 17.6.3 marks SOF read-only and gives the event that sets it. 17.6.5 gives the clear port | F31 invents overrun flags by a write. `test_stm32_dmamux.c` expects this and needs a change | drop csr |
| N32 | `dmamux_request` accepts ID 0 and `route` tests requested[0] | U13, RM0433 17.4.4. Zero selects no request | A tuple with ID 0 can start every enabled stream with a reset selector. F41 needs such a tuple | drop high[0] |

### Open

| | Code and question | X may change |
|---|---|---|
| O31 | `dmamux_write` stores every other word, even RGCFR and RGSR. The project lists reset or stored for the generator and status ports. RM0433 17.6.9–11 give flags and a clear port but the generator is left out. Reserved fields must be kept at reset by software. What should a bad write read back? | drop extra or reserved bits if fixed |
| O32 | `route` changes a live selection at once, with no edge between two highs. 17.4.3 gives only the setup order. Two active users of one ID break 17.4.4. What happens during an answer? | perhaps a held route |
| O33 | `pass_on` can miss a change during start-up or on refusal. No retry on connection. `dmamux_reset` forgets the input. What should a lone reset or late master do? | perhaps a mark for delivery |
| O34 | `dmamux_request` uses the last level for an ID. No rule for two senders on one ID. The board should give one source per ID. F43 shows the loss | one bit per sender if shared |
| O35 | `dmamux_read` returns zero on CFR. What does a chip return on a read of this write port? 17.6.5 gives only writes | none for fixed zero |

### Simplifications

| | What | Source |
|---|---|---|
| L31 | No sync, event, generator, overrun or IRQ. The fields have readback only | file comment, `spec/semantics/st-stm32-dmamux.yaml`, model scope |
| L32 | No second mux or BDMA in this spec. No timing for a wire. An access takes the place of ack | file comment, ABI 1.14 in `athrill_device_if.h` and `stm32_dma.c` header |
| L33 | `dmamux_create` takes the last shift and mask. All C0..15 fields are 6:0. No difference here. A mixed layout would select the wrong ID | common field in the H7 bindings. Mixed layouts written nowhere until now |
| L34 | No check of access alignment or of the tuple's channel and config. Invalid IDs above 127 have no output | tuple rule in file comment. Access and ID limits written nowhere until now |

## 6. Decisions

A line changes only together with F. The points of hakoniwalab/athrill-device#281 about the DMAMUX:

| Point of #281 | Decided | X may change |
|---|---|---|
| a value written to CSR stays | bug N31 | yes, one word fewer |
| a request before the DMA is connected | open, O33 | perhaps |
| two requesters with one number | open, O34: a rule for use | only if shared |
| `id_shift` and `id_mask` of the last channel | no bug, L33: all 16 channels have the same field | no |

N32 was not in that list: hakoniwalab/athrill-device#311. O31 to O35 keep what the code does, until a rule of the board or a chip shows more.
Save today's values. Version 2 when a correction changes them.

### Checked by running

Not yet. The part has no state function. The expected values are worked out by hand.
