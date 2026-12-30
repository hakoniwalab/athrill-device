# DesignWare AXI DMA controller

Code: `src/models/dw_axi_dmac.c`. Tests: `tests/state/dw_axi_dmac.c`, `tests/test_dw_axi_dmac.c`.
Sources: Zephyr `dma_dw_axi.c`, Kendryte `dmac.h` and `dmac.c` (Apache-2.0), and *RP1 Peripherals* 1.02a, chapter 9.

A channel moves a block from its registers or follows a chain of items in memory. A request is a level. A peripheral can change it during a read or write.

## 1. Parameters P

| Name | From | Meaning |
|---|---|---|
| `N` | `dma-channels` | 1 to 8 channels, numbered from 0 |
| `base, size` | `reg` | at least 0x100 times (1 + N) bytes |
| `irq` | `interrupts` | one level interrupt |
| `line` | `#dma-cells = <1>` | a request number from 0 to 63 |
| events | CPU and other devices | reads, writes, reset, request levels and the results of memory accesses |

There is no time. The target supplies the memory and the peripherals.

## 2. Hidden state X

| Name | Type | Meaning |
|---|---|---|
| `common_cfg` | u32 | DMA_EN and INT_EN |
| `common_status_enable, common_signal_enable` | u32 each | common interrupt masks |
| `requested` | u64 | the requests that are high |
| `irq_level` | bit | the last level given to the target |
| `warnings` | u32 | notes already given, in order of bits 0 to 4 for MULTBLK 1, MULTBLK 2, TT_FC 3 to 7, software handshaking and excessive width |

For each channel:

| Name | Type | Meaning |
|---|---|---|
| `sar, dar` | u64 each | current addresses |
| `ctl, cfg` | u64 each | control and configuration |
| `llp` | u64 | address of the next item |
| `block_ts` | u32 | source items less one, 22 bits |
| `status` | u32 | whole source items moved, low 22 bits |
| `status_enable, intstatus, signal_enable` | u32 each | which events to latch, the events latched and which to signal |
| `enabled, suspended` | bit each | EN and SUSP in CHEN |
| `loaded` | bit | the current block is ready to move |
| `bytes_done` | u32 | bytes moved in that block, including any part of a source item |

### Conditions

| | |
|---|---|
| C01 | the interrupt level agrees with I01 |
| C02 | the low six bits of LLP are zero |
| C03 | only bits 0, 1, 5, 6 and 9 can be latched |
| C04 | a loaded block has EN set and a supported configuration and widths |
| C05 | without a loaded block, bytes_done is zero |
| C06 | in a loaded block, bytes_done is less than the length, a multiple of the move size, and agrees with STATUS |
| C07 | the common masks only use bits 0 to 3 and 8 |
| C08 | a loaded list item has LLI_VALID set |

### Worked out

CHEN and the common INTSTATUS come from the channels. `working` is true only during a call. The memory and the current state of a peripheral belong to the machine.

## 3. F

`D = A - base`. A channel starts at `0x100 * (n + 1)`. Within a channel the offsets below are relative to that start. All offsets are hexadecimal.

`S = 2^CTL[10:8]`, `T = 2^CTL[13:11]`, `length = (BLOCK_TS + 1) * S`. The flow is CFG[34:32]. The source and destination modes are CFG[1:0] and CFG[3:2]. Either mode 3 selects a list.

```text
Z01  reset or write 1 to RESET bit 0 at 58. Clear the registers and running transfers. Requests and warnings stay. I01
A01  size other than 4 or 8, address unaligned for that size or access outside reg. Return -1
A02  a word at offset 4 within a register selects the upper half. A word at offset 0 selects the lower half
Q01  channel reads at 00, 08, 10, 18, 20, 28, 30, 80, 88, 90 give SAR, DAR, BLOCK_TS, CTL, CFG, LLP, STATUS,
     INTSTATUS_ENABLE, INTSTATUS, INTSIGNAL_ENABLE. Else zero
Q02  common reads at 08, 10, 18, 30, 40, 48 give 0x3130322A, CFG, CHEN, INTSTATUS and the two masks
Q03  other reads give zero, including ID, RESET, INTCLEAR and common status at 50
W01  common writes. CFG keeps bits 0 and 1, then I01 and D01. The masks keep 0x10F. CHEN uses W02. RESET uses Z01
W02  CHEN bit n changes EN with bit 8+n. A new EN clears STATUS and starts a block. Bit 16+n changes SUSP
     with bit 24+n. Bit 32+n with bit 40+n stops the channel, as does clearing EN. Then D01
W03  while EN is set, ignore writes to the six registers from SAR to LLP
W04  otherwise keep those registers, masking BLOCK_TS to 22 bits and clearing the low six bits of LLP
W05  the channel masks keep 32 bits. INTCLEAR at 98 clears the corresponding latched bits. Then I01
I01  INTSTATUS bit n is set when channel n has any latched bit in its signal mask. IRQ is high if INT_EN
     and INTSTATUS is nonzero. Tell the target only of changes
R01  a request rises. Set its bit and do D01 unless already working
R02  a request falls. Clear its bit. A request outside 0 to 63 gives -1
D01  while a move succeeds, take each channel in order as far as it can go with DMA_EN and EN set and SUSP clear
D02  a new list block reads 64 bytes at LLP. The first five words of 64 bits give SAR, DAR, BLOCK_TS, LLP and CTL
D03  a supported block starts with STATUS and bytes_done zero and loaded set
D04  flow 1 waits for request CFG[16:11], flow 2 for CFG[9:4]. Flow 0 needs none. Check again for each move
D05  read then write the smaller of the remaining bytes and the move size. The size is T for flow 1, S otherwise
D06  advance SAR unless CTL bit 4, DAR unless bit 6. Add the size to bytes_done. STATUS counts whole source items
D07  at length, latch bit 0 if CTL bit 58. Clear loaded and bytes_done. For a list with CTL bit 62 clear,
     continue at LLP. Otherwise latch bit 1 and stop. Apply I01 before the next item
E01  a failed item read or CTL bit 63 clear gives a warning, bit 9 and a stop
E02  mode 1 or 2, flow above 2, software handshaking on the peripheral side or width above 16 bytes gives
     a warning on first use, bit 5 and a stop. The source and destination handshake bits are CFG bits 35 and 36
E03  a failed move gives a warning with both addresses, bit 5 for a read or bit 6 for a write, and a stop
```

Latching always uses the channel's status mask at the time of the event. Stopping clears EN, loaded and bytes_done. An interrupt callback can suspend the channel before D02. A request made during D05 changes the level immediately and the outer D01 serves it.

## 4. Test specifications

| | What | Expected |
|---|---|---|
| F01 | reset, half writes, invalid accesses and requests | only the selected bits change |
| F02 | one byte per request, four bytes per source item | partial items survive suspension and gating. Disable and abort stop without an event |
| F03 | three list items, suspend on the first interrupt | the second item is read on resuming |
| F04 | change an item in memory while it waits | the loaded block goes on. An invalid next item stops it |
| F05 | failed moves and unsupported modes | separate error bits and one note per unsupported feature |
| F06 | a request across reset, two bytes per source item and four per move | moves of four and two bytes |
| F07 | two channels signal the same line | the line follows the combined masks |
| F08 | every channel in turn | independent registers, progress and events |

The unit tests also use a one-byte FIFO. Its read and write requests change on every move. The reader is visited first, so the writer must wake a channel whose turn has passed.

### Goes on the same

| | |
|---|---|
| S01 | in the middle of a block, including part of a source item |
| S02 | between two items |
| S03 | suspended |
| S04 | with the interrupt high |
| S05 | after a warning |
| S06 | with a request already high and DMA_EN clear |

Each saved value of each channel is left out separately. Checking and loading use only the saved values. Neither calls the target, accesses memory or starts work.

## 5. Comparison with the code

`DwAxiDmac` holds the common X and the channels. `Channel` holds the per-channel X. The node, target, window, channel count and interrupt line come from P.

## 6. Decisions

- ID is zero and COMPVER is 0x3130322A (`102*`). All channel registers reset to zero.
- While enabled, the six transfer registers ignore writes. A list item is read once and never written back.
- Disable and abort set no event. The count of completed items stays visible until the next start.
- A failed source read gives bit 5, a failed destination write bit 6. Only a successful move advances the addresses and the count.
- A block completion sets bit 0 only with IOC_BLKTFR. The final block can set both completion bits at once.
- Requests belong to the peripherals and warnings last for the instance. MSIZE and priority have no effect. A list with no end and no wait can keep the controller working indefinitely.
