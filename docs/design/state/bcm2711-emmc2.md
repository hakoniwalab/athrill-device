# SD hosts of the BCM2711 (Raspberry Pi 4) and BCM2712 (Raspberry Pi 5)

Code: `src/models/bcm2711_emmc2.c`, and `src/protocol_sd.c` between it and the [card](sd-card.md). Tests: `tests/state/bcm2711_emmc2.c`,
`tests/test_bcm2711_emmc2.c`.

**This is the behaviour of today's model. It was not compared with the SD specification.** The sources are our requirements ADV-SDMMC-B001 to
B006, and the systems that run with the controller. Numbers below have the prefix `ADV-EMMC2-`.

**No clock appears in F.** Commands and transfers are complete when the register write returns. A snapshot can still
meet a transfer that waits: for the processor to read or write the data port, or for the next SDMA address.

## 1. Parameters P

| Name | From | Meaning |
|---|---|---|
| variant | compatible | `brcm,bcm2711-emmc2` or `brcm,bcm2712-sdhci`, each with its own saved type and version 1 |
| host | `reg` 0 | 0x100 bytes on the BCM2711, 0x260 on the BCM2712 |
| configuration | `reg` 1 on the BCM2712 | 0x200 bytes, word accesses only |
| DMA address | variant | BCM2711: two windows onto the first GiB, at 0 and 0xC0000000. BCM2712: the physical address below 4 GiB |
| `card` | a child node | the slot has a card |
| events | processor | register reads and writes of 1, 2 or 4 bytes |
| answers | card | `card.command`, `card.read`, `card.write`, `card.done`, at once |
| `memory` | machine | what DMA reads |
| SDIO | `card` uses `sdio_card_ops` | `athrill,sdio-card` gives the level of DAT1 and answers CMD53 for the whole transfer |

## 2. Hidden state X

Registers, each u32:

| Name | Offset | Kept |
|---|---|---|
| `sdma` | 0x00 | SDMA address, or the argument of auto CMD23 |
| `block` | 0x04 | block size, SDMA boundary, block count |
| `argument`, `command` | 0x08, 0x0C | the last command, with the transfer mode in bits 15:0 |
| `response[4]` | 0x10 | |
| `control` | 0x28 | power, bus width, DMA kind |
| `clock` | 0x2C | without bit 1 and byte 3 |
| `status` | 0x30 | without bit 15 |
| `enable`, `signal` | 0x34, 0x38 | |
| `auto_error` | 0x3C | errors of automatic commands, host control 2 |
| `adma_error`, `adma` | 0x54, 0x58 | |

On the BCM2712 only, `config[128]` holds the 128 configuration words, each u32. They follow the host registers and
any waiting transfer in the saved state.

With SDIO only, `dat1` (bool) follows the registers. It keeps the card's level even with ENABLE clear.
Both host types use version 1. The memory card keeps its original sequence of fields and bytes.

The transfer that waits, `t`:

| Name | Type | Range | Meaning |
|---|---|---|---|
| `t.active` | bool | | there is one. If not, all the others have no meaning and are saved as 0 |
| `t.mode` | u8 | bits 5:0 | the transfer mode it began with |
| `t.index` | u8 | 0..63 | its command |
| `t.argument` | u32 | | address of the block it is at |
| `t.size` | u32 | 1..2048 | bytes of a block |
| `t.remaining` | u32 | 1..65535 | blocks to go, with this one |
| `t.paused` | bool | | SDMA waits for a new address |
| `t.position` | u32 | 0..`t.size` - 1 | bytes of this block that have passed the port or the DMA |
| `t.buffer` | bytes | `t.size` | read: the bytes from `position` on. Write: those before it. The others are saved as 0 |
| `t.length` | u32 | 1..261632 | SDIO only. The original block count times the block size |
| `t.sdio_buffer` | bytes | up to `t.length` | SDIO only, in place of `t.buffer`. Read: the unread tail. Write: the prefix received so far |

`t.argument` holds the original CMD53 argument for SDIO. The offset into the transfer is
`t.length - t.remaining * t.size + t.position`. Only the card keeps its own state.

`t` does not repeat the registers: the program may write `command`, `argument` and `block` while a transfer waits.

### Conditions

| | |
|---|---|
| C01 | `t.active` only with a `card` |
| C02 | `t.open`: `t.remaining = 1` |
| C03 | `t.paused` only if `t.active` and DMA |
| C04 | `status` has bits only where a source exists (0x037F003B), `clock` only in 0x00FFFFFD |
| C05 | `t.active`: `t.position` is less than `t.size` |
| C06 | SDIO adds bit 8 to C04. It is set exactly when `dat1` and ENABLE bit 8 are both set |
| C07 | SDIO: CMD53, matching direction, a finite count and a whole number of blocks in `t.length`, at least `t.remaining`. A waiting DMA transfer is paused |

### Worked out, never saved

```text
t.read     = t.mode bit 4;   DMA = t.mode bit 0;   COUNT = bit 1;   MULTI = bit 5;   AUTO = bits 3:2
t.open     = MULTI and not COUNT                                 no end but CMD12
error      = status & 0x037F0000 != 0                            it is bit 15 of the register
irq        = ((status | error << 15) & signal) != 0
stable     = clock bit 0                                         it is bit 1 of the register
present    = 0x01F80000 | (card : 0x00070000)
           | (t.active : 0x006 | (t.read : 0x200, else 0x100) | (not DMA : (t.read : 0x800, else 0x400)))
```

What `protocol_sd.c` has for this controller with a memory card:

```text
pending    = t.active and (not DMA or t.position != 0) ? the direction of t : none
data_moved = pending and t.read
```

For SDIO, `pending` is write during a waiting write and none otherwise. `data_moved` is false.
Loading restores these values and the line level without a card call or an interrupt edge.

`-> irq(level)` is given when `irq` changes.

## 3. F

`raise(b)` is `status := status | (b & enable)`. So an event that is not enabled is lost.

For SDIO, D01 to D04 take the place of T03 and B01 to B05. T04 still checks size and direction.
The same port and DMA rules apply. Dropping or finishing a transfer frees the buffer.

```text
SDIO interrupt
I01  the card tells its level : dat1 := level
I02  on I01 and whenever status or enable changes : status bit 8 := dat1 and enable bit 8
     W03 to W05 leave dat1 alone. SIGNAL bit 8 gates the line. W06 cannot clear a live level.

Write of the upper byte of COMMAND: index, type, DATA, CHECK, ABORT from command
K01  index = 12 and ABORT  : t.active := 0
K02  t.active              : raise(COMMAND INDEX ERROR), stop
K03  not card              : raise(COMMAND TIMEOUT), stop
K12  control bit 8 = 0 or clock bit 2 = 0, no power or no SD clock : the card gets nothing, stop
                             (what the program sees then is open)
K04  DATA and command bits 3:2 = 2, auto CMD23 : auto(23, sdma);  failed : stop
K05  r := card.command(index, argument);  it fails, or no answer though type != none : raise(COMMAND TIMEOUT), stop
K06  type != none and r has another length, or CHECK and r has no index : raise(COMMAND INDEX ERROR), stop
K07  type != none          : response[0] := r;  a long one: response[0..3] := r without its last 8 bits
K08  raise(COMMAND COMPLETE)
K09  DATA : begin;  else type = R1b : raise(TRANSFER COMPLETE)

auto(i, a)
K10  r := card.command(i, a);  not a short one : auto_error bit 1 := 1, raise(AUTO COMMAND ERROR), failed
K11  i = 12                : response[3] := r

begin
T01  t := (mode, index, argument from the registers, size = block bits 11:0, position 0, not paused, active)
T02  t.remaining := COUNT ? block bits 31:16 : 1;  adma_error := 0
T03  t.remaining = 0       : t.active := 0, raise(TRANSFER COMPLETE), stop
T04  t.size = 0 or > 2048, or the card's direction is another : fail(DATA TIMEOUT), stop
T05  not DMA : port;  control bits 4:3 = 2 : adma;  else sdma

fail(b)
T06  t.active := 0;  raise(b)

CMD53 on SDIO
D01  MULTI without COUNT, zero blocks or more than 511 * 512 bytes : fail(DATA TIMEOUT), stop
D02  t.length := t.remaining * t.size;  allocate t.sdio_buffer;  no memory : fail(DATA TIMEOUT), stop
D03  read : take t.length bytes with one card.read, then card.done before moving the first block
D04  write : after the last block, one card.write of t.length bytes, then card.done before B06
     a wrong length or a card error in D03 or D04 : fail(DATA TIMEOUT), stop
     B06 counts each block. The port and DMA use the next bytes of t.sdio_buffer.

open_block, at position 0
B01  for all blocks but the first : the card is asked for block t.argument with t.index
B02  t.read                : t.buffer := card.read(t.size)
B03  the card gives an error, or another direction : fail(DATA TIMEOUT), stop

close_block, at position t.size
B04  write                 : card.write(t.buffer)
B05  card.done;  an error in B04 or here : fail(DATA TIMEOUT), stop, nothing is counted
     t.position := 0;  t.argument := t.argument + 1
B06  not t.open            : t.remaining := t.remaining - 1;  COUNT : block bits 31:16 := t.remaining

finish, when not t.open and t.remaining = 0
B07  t.active := 0;  AUTO = 12 : auto(12, 0), failed : stop
B08  raise(TRANSFER COMPLETE)

port
P01  the end               : finish
P02  else open_block;  raise(t.read ? BUFFER READ READY : BUFFER WRITE READY)
P03  read of DATA, n bytes : active, read, not DMA : the next n bytes of t.buffer, zeros after the block;  else 0
                             the offset in DATA does not matter
P04  write of DATA         : active, write, not DMA : they go into t.buffer, those after the block are lost;  else nothing
P05  the block is full or empty : close_block, port

move(address, length)
M01  BCM2711: not all of it is in one window onto the first GiB : adma_error := 3, fail(ADMA ERROR)
M04  BCM2712: address is physical. If address + length > 4 GiB : adma_error := 3, fail(ADMA ERROR)
M02  block by block: open_block at position 0, -> memory or <- memory, position, close_block at its end
M03  the memory refuses    : adma_error := 3, fail(ADMA ERROR)

sdma
S01  t.paused := 0;  length := up to the next boundary, 4 KiB << block bits 14:12, at most what is left
S02  move(sdma, length);  failed : stop;  sdma := sdma + length
S03  the end               : finish;  else t.paused := 1, raise(DMA)
S04  a write to SDMA, t.paused : sdma, with the new address

adma, for at most 65536 descriptors
A01  8 bytes <- memory at adma, using the same address rules;  not there or not valid : adma_error := 1, fail(ADMA ERROR)
A02  adma := adma + 8;  a link : adma := its address
A03  a transfer            : length 0 is 65536;  not t.open and more than is left : adma_error := 7, fail(ADMA ERROR);  else move
A04  INT                   : raise(DMA)
A05  END                   : t.open : stop, waits for CMD12;  the end : finish;  else adma_error := 4, fail(ADMA ERROR)
A06  too many descriptors  : adma_error := 1, fail(ADMA ERROR)

Other registers. A write changes only the bytes it addresses. An access that is not aligned is refused
W01  sdma, block, argument, control, adma, command, enable, signal : as written
W02  clock                 : as written, in 0x00FFFFFD
W03  byte 3 of CLOCK bit 0 : all host registers := 0, t.active := 0, and bits 1 and 2 do not count
W04                  bit 1 : status without COMMAND COMPLETE
W05                  bit 2 : t.active := 0;  status without TRANSFER COMPLETE, DMA and both BUFFER READY
W06  status                : the bits written as 1 go off, but not bit 15
W07  auto_error            : bits 31:16 as written
W08  FORCE                 : auto_error bits 15:0 are added, any of them also AUTO COMMAND ERROR;  raise(bits 31:16 & 0x037F)
R01  reads                 : the register;  PRESENT, bit 15 of STATUS and bit 1 of CLOCK as worked out
R02  CAPABILITIES: BCM2711 0x45EE6432, 0x0000A525;  BCM2712 0x05EAC832, 0x80002570
     0xFC: 0x10020000 | irq;  anything else 0
R03  BCM2712 host 0x100 to 0x25F: read 0, ignore writes. The same sizes and alignment apply
R04  BCM2712 configuration: read config[offset / 4] as an aligned word
W09  BCM2712 configuration: write the aligned word to config[offset / 4]. W03 leaves it alone
Z01  machine reset         : W03, and the slot is looked at again. The card has its own reset
Z02  machine reset on the BCM2712: all configuration words := 0
```

The host accepts aligned reads and writes of 1, 2 or 4 bytes. The configuration accepts aligned words only.
Accesses outside the windows or with another size or alignment fail.

## 4. Difference only

For a memory card this part holds at most one block of 2048 bytes. The contents are the card's: `written` in
[sd-card.md](sd-card.md). One case touches both: a block that is written half has reached `t.buffer` but not the
card. It is in X here, and not in `written`.

## 5. Test specifications

The state tests use stand-ins that note their calls. The register tests also use a real memory card and a real SDIO card.

### 1. As F says

| Test | Lines | Stimulus | Expected |
|---|---|---|---|
| F01 | K03, K05-K08 | commands with none, short and long response; wrong type; no card | COMPLETE and the four words; INDEX; TIMEOUT |
| F12 | K12 | a command without power, then without the clock | the card has noted no call |
| F02 | K01, K02, K09 | 13 and then 12 with ABORT while a read waits; 7 with R1b | INDEX and the transfer still waits; it ends; COMPLETE twice |
| F03 | T01-T03, P01-P05, B01-B08 | by the port: 1 block, 2 with COUNT, open until 12, count 0 | the bytes in order, READY for each block, the count goes down with COUNT only, one TRANSFER COMPLETE |
| F04 | P03, P04 | accesses of 1, 2 and 4 bytes, one across the end of a block | no byte is lost or taken from the next block |
| F05 | T04, T06, B03, B05 | size 0 and 2049; the wrong direction; a card that fails at the second block | DATA TIMEOUT, no longer active |
| F06 | S01-S04 | SDMA of 3 blocks from 255 bytes before a boundary; write a new address | pause with 255 bytes, DMA; goes on at the new address |
| F07 | A01-A06, M01-M03 | tables with NOP, link, INT, END, length 0; each error | the data; `adma_error` 1, 3, 4, 7 |
| F08 | K04, K10, K11 | auto CMD23 and CMD12, good and failing | the order of commands, `response[3]`, `auto_error` |
| F09 | W01-W08, R01, R02 | all sizes and offsets; the three resets; FORCE | the kept bits, and the interrupt line |
| F10 | `irq`, raise | an event with ENABLE off; another with ENABLE on and SIGNAL off, then SIGNAL on | the first is lost; the line goes on with SIGNAL |
| F11 | Z01 | reset while a read waits | as after power-on |
| F13 | R02-R04, W03, W09, Z02 | BCM2712 capabilities, extra host offsets, configuration writes and both resets | zeros in the extra host space, configuration retained over W03 and cleared by Z02 |
| F14 | M04, A01, S01-S04 | BCM2712 ADMA2 table and data above 1 GiB, a transfer crossing 4 GiB, SDMA paused with configuration set | physical addresses, ADMA error 3 at the limit, the rest of the block at the new address |
| F15 | D01-D03, S01-S04 | SDIO read without a count, then three blocks with SDMA paused after the first | DATA TIMEOUT, then one CMD53 and one read before DMA, with no further card calls |

The real SDIO card tests cover CMD52, the interrupt and the three resets, and CMD53 in byte mode and with
three blocks in both directions. SDMA pauses after three bytes. The first ADMA2 descriptor also ends there.
They check a length error, a transfer without a count and a reset partway through a transfer.

The register test also checks all 128 words and a BCM2712 transfer to 0xC0000000. Memory sees that address directly.

### 2. Goes on the same: the moments

| Test | Moment | What has to follow, once |
|---|---|---|
| S01 | port read, 2 blocks: 100 bytes of the first are read | the other 412, then the second block, one TRANSFER COMPLETE |
| S02 | port write, 2 blocks: 100 bytes of the second are written | the card gets the block once and whole. Until then it has the old one |
| S03 | SDMA paused in the middle of a block, reading and writing | the rest of that block goes to, or comes from, the new address |
| S04 | SDMA paused between two blocks | the card is asked for the next block, not for the first |
| S05 | COMPLETE is set, the interrupt is not yet acknowledged | the line stays on; no second edge |
| S06 | an event is in `status`, SIGNAL off | the line goes on with SIGNAL |
| S07 | between CMD55 and ACMD41, and between ACMD41 and CMD2 | the card's start goes on. It is in the test of the [card](sd-card.md) |
| S08 | a transfer waits, and the program has written new values to `block`, `argument`, `command` | the transfer goes on with its old ones (writing `command` gives K02); the registers read the new ones, `block` with the count of B06 after the next block |
| S09 | port write with auto CMD12, before the last four bytes | block, CMD12, `response[3]`, one TRANSFER COMPLETE |
| S10 | open read by the port, after three blocks | goes on until 12, whose R1 tells DATA |
| S11 | SDIO read partway through a block | the remaining bytes in order, no further card call |
| S12 | SDIO write partway through the second block | one write with the bytes from all three blocks, then done |
| S13 | DAT1 high with the line on | no new edge on load, W06 leaves the line high, W03 clears it until ENABLE is set again |
| S14 | SDIO at the end of a block, by port or SDMA | the next block begins at its first byte, with two blocks to go |

The list of `snapshot.md` also names a card whose clock is stopped. That is a state of the AM1808's controller. This one has none.

### 3. Nothing too much: leave one out

| Left out | At | What differs |
|---|---|---|
| each register | F09, each not 0 | the register, or the line |
| `config[128]` | F13, after writing configuration | the words read back as 0 |
| `sdma` | S03 | address 0 is read back |
| `block` | S03, boundary 8 KiB, goes on at 4 KiB | where it pauses next |
| `t.active` | S01 | zeros are read |
| `t.mode` | S09 | no CMD12 |
| `t.index` | S04 | the card gets another command |
| `t.argument` | S04 | the wrong block |
| `t.size` | S01 | the length of the block |
| `t.remaining` | S01 | the end comes too early or never |
| `t.paused` | S03 | the write to SDMA moves no data |
| `t.position` | S01 | the port begins at byte 0 of the buffer, which is saved as 0 |
| `t.buffer` | S01, S02, bytes that are not 0 | the bytes |
| `dat1` | S13 | a high level with ENABLE set fails the status check. After W03, enabling the interrupt again leaves bit 8 clear |
| `t.length` | S11, S12 | the transfer cannot be restored with length zero |
| `t.sdio_buffer` | S11, S12 | wrong port data or a different sum of the bytes given to the card |

T1 and T2 compare F, the controller and the restored controller. T3 leaves out one value at a time.
T4 tries broken states, including a zero SDIO length and a level that disagrees with STATUS.
The host checks the span before allocating it.

## 6. Comparison with the code

`Variant`, `Configuration`, `Transfer` and `Host` (`bcm2711_emmc2.c:84-124`), `AthrillSdProtocol` (`protocol_sd.c:7-12`).

| Member | Class | |
|---|---|---|
| `config[128]` | X | BCM2712 only, after the common fields (`:855-864`) |
| `reg[]` | X | 16 of the 64 words. The others are always 0 |
| `reg[STATUS]` bit 15, `reg[CLOCK]` bit 1 | worked out | `:128-133`, `:610` |
| `level` | worked out | `irq` (`:134-138`) |
| `data.direction` | X | `t.active`. The direction itself is in `t.mode` (`:496`) |
| `data.mode`, `index`, `argument`, `size`, `position`, `remaining`, `sdma_paused`, `buffer` | X | while `t.active` |
| `data.open` | worked out | `:495` |
| `pending`, `data_moved` | worked out | for this controller. In others, such as the AM1808's, it has to be shown again |
| `ops`, `target`, `resources`, `context`, `base`, `irq`, `card` | P | |
| `variant`, `config_base`, `configuration` | P | compatible, second window and link to the words |
| `sdio` | P | set by reset from the card operations |
| `dat1` | X | SDIO only |
| `data.length`, `data.sdio_buffer` | X | SDIO only, while `t.active` |

`pending` and `data_moved` can hold something else than worked out here after a transfer was given up, and after an ADMA2
table that ends without data in an open transfer. Nobody can see it: the next command that reaches the card sets both
(`protocol_sd.c:56-57`) before a transfer uses them.

`t.buffer` of a read cannot be read from the card again. The card has given the block away and has moved on.

### Checked by running

Two copies of the BCM2711 host with a real card got the same events of a random driver that also stops halfway: port, SDMA and ADMA2,
reading and writing. One of them was saved and put into a new model now and then.

| Test | Result |
|---|---|
| 2. | equal in 10 runs of 3000 events with 612 restores: registers, interrupt line, memory, X and the image |
| 3. | each member left out made a difference. For `t.paused` and `adma_error` the random runs did not. S03, and a failed ADMA2 table, did |

The state test checks F against both models, including the BCM2712 configuration words with and without a waiting transfer.

### Existing bugs: the code differs from F

| | Code | F and its source | Seen by the program |
|---|---|---|---|
| N2 | A command is sent although the SD clock and the bus power are off (`:512-555`) | K12: the card gets nothing. ADV-SDMMC-B001: with `power_on` and `clock_enable` | a driver that forgets them works here only |

### Open: the source is missing or says nothing

F has what the code does. The third column is another possible way. It has no source, so it is not a requirement.

| | Code | Another way | Seen by the program |
|---|---|---|---|
| N1 | While a transfer waits, every command but CMD12 with ABORT is refused with COMMAND INDEX ERROR (`:523-526`, K02), or without a word if that is not enabled. PRESENT says at the same time that the command line is free (`:178-179`: bit 0 is 0) | a command without data, as CMD13, is allowed then | a driver that asks for the status meanwhile gets an error |
| N3 | PRESENT shows a card when the node exists, also without an image (`:175-177`) | an empty slot | time spent on a card that never answers |
| N5 | A bad address of SDMA is told as an ADMA error (`:348-350, 368-370`) | an error of its own kind | the wrong text in a driver's log |
| N6 | After W05 or T06 the card is not told and stays in the state that it had, as DATA or RCV (`:147-152`) | nothing is said. ADV-SD-002 has only the good case | CMD13 tells it until CMD12 |

### Simplifications: intended, and part of this specification

| | What | Source |
|---|---|---|
| N4 | No transfer takes time. It is an exception to `spec/models/sdmmc.yaml`, where completion follows the bus clock | the comment in line 15 of the code |
| N7 | ADMA2 uses 32-bit descriptors only. The BCM2712 clears bit 28 of 0x15EAC832, giving 0x05EAC832. The second word is 0x80002570 | [Board values](https://dmesgd.nycbug.org/dmesgd?do=view&id=8519) |
| N8 | The BCM2712 has no command queue here. Host offsets 0x100 to 0x25F read as zero | the extra registers are undocumented |
| N9 | The card is always the node's child. Forced detection (0x000 bits 31 and 30), slot pins (0x044 bits 1:0) and the fast-mode clock (0x1AC bits 31 and 0) have no effect. Configuration starts at zero | edk2-platforms, `BrcmStbSdhciDxe.h` (BSD-2-Clause-Patent). Reset values are undocumented |

## 7. Decisions

What was considered where F could have been written in another way. A line changes only together with F.

| | Considered | Decided, and why | Issue |
|---|---|---|---|
| N2 | F as the code, or as ADV-SDMMC-B001 | as ADV-SDMMC-B001, our own requirement. What the program sees instead is open | #275 |
| N1, N5 | another way, or as the code | as the code. The SD specification is not used, and memory is not a source | #275 |
| N3, N6 | an empty slot without an image, and a card that is told of an aborted transfer, or as the code | as the code. No source says something else | #275 |
| N4 | transfers with the time of the bus, or at once | at once. Drivers wait for the end of a transfer and not for a time, and it is faster | none |

None of these points adds a value to the saved state when it is corrected.
