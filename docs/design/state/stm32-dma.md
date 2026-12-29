# STM32 DMA controller

Code: `src/models/stm32_dma.c`, `src/protocol_dma.c`, `src/channel.c`, for the F7 and the H7. Manuals: RM0410, 8 (F7) and RM0433, 15 (H7),
with [DMAMUX1](stm32-dmamux.md). Board rules: `docs/spec/model-dma-controller.md`, ADV-DMA-B001 to B009, and `docs/spec/items-dma.md`,
ADV-DMA-001 to 005. Tests: `tests/state/stm32_dma.c`, `tests/test_stm32_dma_state.c`, `tests/test_stm32_dma.c`, `tests/test_stm32_dma_spec.c`.

DMA1 and DMA2 have eight streams each. One request moves one item of the port's width.

## 1. Parameters P

| Name | From | Meaning |
|---|---|---|
| `base` | `reg` | one window of 0x400 bytes |
| `irq[s]` | `interrupts` | one line for each stream |
| `h7` | board | the H7. The model does not know it (N11) |
| `links` | `dmas` of the others | who asks which stream on which channel. On the H7 the mux asks, on channel 0 |
| events | CPU, others, bus | read, write, reset, the level of a request, what an access of the DMA gives. **An access can raise and lower requests within the call** |

There is no tick, and nothing depends on the clock. RM0410 8.3.4, tables 27 and 28, says which part asks where.

## 2. Hidden state X

For each stream `s`:

| Name | Type | Meaning |
|---|---|---|
| `cr, fc` | u32 | CR and FCR with all their bits |
| `pa, ma[0], ma[1]` | u32 | PAR, M0AR, M1AR |
| `r` | u16 | NDTR, what is still to be moved |
| `f` | bits | HT, TC, TE, and FE (N13), as they are in LISR and HISR |
| `req` | bit for each channel | the last level that was told, also while the stream is off |
| `n` | u32 | the count at the start. While on |
| `p0, m0, ch0, tx0, loop0, inc0` | | PSIZE, MSIZE, CHSEL, DIR, CIRC and MINC as they were at the start (N1). While on |
| `q` | up to 3 bytes | read from one side and not yet written to the other. While on, if the two widths differ |

### Conditions

| | |
|---|---|
| C01 | LISR and HISR have only the bits of TE, HT and TC |
| C02 | no item is on its way, and no stream is being served |
| C03 | r is at most 0xFFFF. While on, n is not 0 and r is at most n |

### Worked out, never saved

```text
CR   EN,DMEIE,TEIE,HTIE,TCIE,PFCTRL = bits 0 to 5   DIR = bits 7:6   CIRC,PINC,MINC = bits 8,9,10   PSIZE,MSIZE = bits 12:11,14:13
     PINCOS = bit 15   DBM,CT = bits 18,19   PBURST,MBURST = bits 22:21,24:23   ch = bits 28:25 of the F7, 0 on the H7
FCR  FTH = bits 1:0   DMDIS = bit 2   FS = bits 5:3   FEIE = bit 7
p, m    = 2^PSIZE, 2^MSIZE bytes          h = 4 * (FTH + 1) bytes
direct  = not DMDIS                       room = p if direct, else 16
send    = DIR is 1                        copy = DIR is 2
bank    = CT with DBM, else 0
port    = pa + (PINC ? (n - r) * (PINCOS ? 4 : p) : 0), 32 bits
memory  = ma[bank] + (MINC ? (n - r) * p, + |q| to send, - |q| to receive : 0)
FS      = 4 if direct or q is empty, 5 if q has 16 bytes, else |q| / 4
line(s) = a flag of HT, TC, TE whose enable in CR is set, or FE with FEIE
the flags of s are in LISR (s < 4) or HISR at 0, 6, 16, 22 for s mod 4 :  FE,DME,TE,HT,TC = 0,2,3,4,5 above it
```

### What F needs in addition

| Name | Type | Meaning |
|---|---|---|
| `n` | u16 | also while off (N3) |
| `q` | up to 16 bytes | (N6) |

F does not need `p0` to `inc0`: these bits of CR cannot change while the stream is on.

## 3. F

For address `A`, size `z` and value `w`: `D = A - base`, `j = D & ~3`, `b = 8 * (D & 3)`, `mask = ((1 << 8z) - 1) << b`, cut to 32 bits,
`v = (old & ~mask) | (w << b & mask)`. LISR, HISR, LIFCR and HIFCR are at 0 to C, the words CR, NDTR, PAR, M0AR, M1AR, FCR of a stream
at 0x10 + 0x18 * s.

Reset, accesses and the interrupt, RM0410 8.5, RM0433 15.5, ADV-DMA-B007:

```text
Z01  reset : X := 0, but fc := 0x21.  Then I01
M01  D outside 0..0x3FF, z not 1,2,4, no place for the result, or a request with fewer than 2 cells, s > 7 or channel > 15 : return -1
M02  else go on with the word at j.  A read returns it >> b
R01  read LISR or HISR : the flags of the four streams
R02  read a word of a stream : cr, r, pa, ma[0], ma[1], or fc with FS in bits 5:3
R03  read another word : 0
I01  after each change of a flag or an enable : if line(s) has changed : -> irq[s]
I02  write LIFCR or HIFCR : the flags whose bits are 1 go
```

Writes, RM0410 8.3.10, 8.3.13, 8.3.18, 8.5.5 to 8.5.10, RM0433 15.3.11, 15.3.14, 15.3.19, 15.5.5 to 15.5.10, ADV-DMA-B008, B009:

```text
W01  NDTR, PAR, M0AR, M1AR with EN = 0 : the word := v.  NDTR : n, r := v & 0xFFFF
W02  the same with EN = 1 : nothing, but not for W03 and W04
W03  M0AR, M1AR with EN and DBM, the one that CT does not name : := v
W04  the one that CT names : D07
W05  FCR : fc := v without FS.  With EN only FEIE
W06  CR with EN = 0 : cr := v, without bits 28:25 on the H7.  EN is 1 now : B01
W07  CR with EN = 1 : only bits 4:0 change.  EN is 0 now : S01
B01  start : r := n,  q := empty
B02  copy : DMDIS := 1, PFCTRL := 0
B03  DBM : CIRC := 1
B04  direct : MSIZE := PSIZE, MBURST, PBURST := 0.  With direct or PBURST : PINCOS := 0
B05  n = 0, or a width field is 3 : EN := 0;  stop here
B06  MBURST is not 0 and h is not a multiple of m * 2^(MBURST + 1) : FE := 1, EN := 0;  stop here
```

After B06 a stream that sends does D01, and one that copies does an item at once, n times or until EN is 0. Then G03.

Requests, RM0410 8.3.3 to 8.3.7, RM0433 15.3.4 to 15.3.8, ADV-DMA-001, B001, B002. A request is a level. An access to the port stands for
the acknowledge, and the part lowers its request within it.

```text
G01  a request : req[s, channel] := level.  High : G03
G02  within an item of this DMA : G03 does nothing.  The pass that runs sees the change
G03  one pass, for s = 0 to 7 : EN, r not 0 and req[s, ch] : one item, D02 or D03
G04  an item was moved in the pass, and less than 0x40000 in all : another pass
```

One item, RM0410 8.3.7 to 8.3.14, 8.3.19, RM0433 15.3.8 to 15.3.15, 15.3.20, ADV-DMA-002 to 004, B003 to B006. Bytes go lowest first:

```text
D01  fill : while |q| + m <= the smaller of room and r * p : read m bytes at memory, put them at the end of q
D02  send : take p bytes from q, write them to port;  r := r - 1.  q has too few : it fails
D03  receive or copy : read p bytes at port, put them at the end of q;  r := r - 1.  direct, |q| >= h or r = 0 : D04
D04  drain : while |q| >= m : take m bytes, write them to memory.  r = 0 : what is left too, with zeros above it
D05  after D02, with EN, r not 0, and direct or |q| <= h : D01
D06  an address of memory past 32 bits : nobody is asked, and the item fails.  No flag, EN stays
D07  the bus refuses an access : TE := 1, EN := 0, q := empty.  D02 and D03 : r as before the item
H01  n - r = n / 2, rounded down, and r is not 0 : HT := 1
H02  r = 0 : TC := 1.  Without CIRC EN := 0
H03  r = 0 with CIRC : with DBM CT changes.  r := n, q := empty.  Send : D01
H04  n = 1 : HT := 1 too, after TC
S01  EN is cleared : an item on its way ends first.  Then S02, S03
S02  receive or copy : D04, with what is left
S03  TC := 1, q := empty.  r stays
```

## 4. Test specifications

### 1. As F says

Ports are at 256 and 288, the memory of a stream at 1024 or 2048. Byte `a` of the memory is `a + 1`, and the ports give 1, 2, 3 and so on.
PINC and MINC are off unless named. "Ask" is a request that falls at the next access to the port.

| Test | Lines | Do | Then |
|---|---|---|---|
| F01 | Z01, M01, M02, R01 to R03 | read the words after a reset, write LISR, bad accesses and requests | FCR 21, the others 0. -1 for each bad one |
| F02 | W01, W05, W06 | all ones into every word, without EN. Other values into all 48 words | F7: CR FFFFFFFE, H7: E1FFFFFE. NDTR FFFF, FCR FFFFFFE7 |
| F03 | W02, W05, W07, B04 | direct, p 2, m 4, bursts and PINCOS. Then write everything while on | m is 2, no burst, no PINCOS. Only the enables change |
| F04 | B05, G03 | enable with n = 0, ask, NDTR := 8 | EN 0, no access, r 8 |
| F05 | G01, G03 | a pulse while off, then on, ask on another channel, then on the right one. A second stream that is asked before its start | one item each |
| F06 | D03, D04, H01, H02, I01 | receive 4 times 2 bytes, PINC, MINC, HTIE, TCIE | 256 to 1024, then +2 each. The line rises at the second item and once only. r 0, EN 0 |
| F07 | R01, I01, I02 | n = 1 on streams 0, 1, 2, 3, 7. Clear HT, then TC. TE with TEIE set later. Reset | LISR 0C300C30. The line falls with the last flag, rises with TEIE, and falls with the reset |
| F09 | D01, D02, D05 | direct, send 4 bytes | a read at the start, one after each of the first three items |
| F10 | D03, D04, R02, H01 | receive 1 to 4 bytes, n 8, h 8 | no write before item 8, two words then. FS 1 at 4 bytes |
| F11 | D01, D05 | send 4 to 1 bytes, n 20, h 8 | four words at the start, the fifth at item 8 |
| F12, F13 | D03, D04 | receive 4 to 1, n 2, h 16. Receive 2 to 1 with PINCOS | eight writes at the end. Ports 256 and 260 |
| F14, F30 | D01, D05, R02 | send 2 to 4, n 6, h 16. Send 2 to 1, n 18 | 16 bytes at the start, read on while it is at most h. FS 5, then 3 |
| F15 | H03 | circular, send 2 bytes, again and again | at the end the first byte is read again, r 2 |
| F16 | B03, W03, H03 | DBM, CT 1, change M0AR, later M1AR | the passes come from 2048, 3072, 4096. CIRC is 1 |
| F17 | W04 | DBM, write the address that is used | the old address, TE, EN 0 |
| F18, F19 | S01 to S03 | FIFO, receive 6 of 12 to halves, 3 of 8 to words, stop | the bytes are written, the last word with a zero above. TC |
| F20 | B01, S01 | send 2 of 6, stop, start again. Stop, another address, NDTR 4, start | r is 6 again, then 4 |
| F21 | B02, D03, D04 | copy 6 halves to words, h 8 | all at the enable: 4 reads, 2 writes, 2 reads, 1 write. EN 0 |
| F22 | B06 | a burst that does not fit into h, with FEIE | FE, the line, EN 0 |
| F23 | D07 | no answer at each of the four kinds of access | TE, EN 0, r as before |
| F24, F25 | G02 to G04, H03 | an item that raises the request of another stream. One that raises its own again in its last access | served in the next pass, after the access. With DBM the next buffer goes on |
| F26, F27 | G03, W06 | channel 8 on the F7. Bits 28:25 on the H7 | asked on 8 only. The bits read 0 |
| F28 | H01, H04 | n = 5, ask 6 times | HT at 2, TC at 5, nothing at 6 |
| F31 | G04 | circular, n = 1, the request stays high | 262144 items, then no more. Another high: as many again |
| F32, F33 | W07 | change channel, widths, DIR while on. Clear CIRC while on | as before |
| F34, F40 | D06 | the memory ends at 32 bits | the byte that was read is lost, EN stays, no TE |
| F35 | D04 | receive 3 bytes to words | one word, with a zero above |
| F36 | M02 | bytes of PAR. FCR := 0 and 28 | only that byte. FCR reads 20 |
| F37 | S01 | a stream that writes its own CR, EN clear | the item counts, then EN 0 and TC |
| F38 | G01 | two parts on one channel, one lowers | low, for both. A request for three accesses moves three items |
| F39 | B04 | a burst on the port, PINCOS. M1AR without DBM. Stop without an item | PINCOS 0, M1AR as before, TC |
| F42 | W07, I01, B05 | enable with TC and TCIE set. A width of 3 | the line rises. EN 0 |

### 2. Goes on the same

| Test | Moment | Then |
|---|---|---|
| S01 | after HT, before the end | the same items, TC |
| S02 | in the middle of sending | the next address |
| S03 | three bytes wait for the memory | the word |
| S04 | bytes of a word wait for the port | the next byte, without a read |
| S05 | circular, after a pass | from the beginning of the buffer |
| S06 | DBM | |
| S07 | off with something left | NDTR, and a new start |
| S08 | off, with a request that is high | served at the enable |
| S09 | after TE | |
| S10 | on, the channel changed since the start (N1) | nothing moves, until it is changed back |
| S11 | on with r = 0 (N1) | nothing moves |
| S12 | several streams on | |

### 3. Nothing too much

| Left out | Then |
|---|---|
| `isr` | wrong flags |
| `stream`, each of the 48 words | a wrong readback |
| `requested` | nothing is moved at the enable |
| `ndtr_start`, `peripheral_width`, `memory_width`, `directions` | refused |
| `selection`, `circular`, `memory_increment` | after a change of CR while on: another channel, reload or address |
| `packed`, `packed_bytes` | wrong bytes, or a read too much |

## 5. Comparison with the code

| Member | Class | Meaning |
|---|---|---|
| `base, target_ops, target, irq, endpoint` | P | |
| `isr`, `stream[s][]`, `requested` | X | `f`, the words, `req` |
| `ndtr_start` | X while on | `n`. A start takes r (N3), so it is dead while off |
| `transferred` | worked out | n - r while on |
| `servicing, moving, stopped, bus_error` | worked out | only within a call |
| `channel, protocol` | worked out | they exist while on, and are made anew by a restore |
| `config.peripheral_width, memory_width, selection, directions, circular`, `memory_increment` | X while on | `p0, m0, ch0, tx0, loop0, inc0` |
| `packed, packed_bytes` | X while on | `q` |
| `initial_address, memory_address, remaining, started, open` | worked out | from ma[0], n, r, q and the settings |
| `fifo, cycles, half_reported, completed, completion_time` | not state | empty between calls, or without a reader |

### Existing bugs

The toggles of the test. The formula with all of them set is the code.

| | Code | F and source | Seen by the program | X may change | Issue |
|---|---|---|---|---|---|
| N1 | `dma_write` replaces CR while on, and the running item keeps the settings of the start | W07, B009, RM0410 8.5.5, RM0433 15.5.5 | F32: nothing moves until the channel is changed back. F33: without CIRC it stops, with r reloaded. CIRC set: EN 1 with r 0 | yes, six values fewer | #281 |
| N2 | `raise` tells the line at each flag, and never that it falls | I01, B007, RM0410 table 35, RM0433 table 116 | F06: twice. F07: an enable set later gives nothing | no | #281 |
| N3 | a start takes r | B01, RM0410 8.5.6, RM0433 15.5.6: the last count written | F20: 4 instead of 6. After a normal end another enable does nothing | yes, n while off | #311 |
| N4 | direct mode does not set MSIZE, the bursts and PINCOS | B04, 8.5.5, 15.5.5 | F03 | no | #311 |
| N5 | FCR is stored as it is written, also while on | R02, W05, 8.5.10, 15.5.10: FS is read-only, FTH and DMDIS are locked | F36: FS can be written. F10: it never changes | yes, FS | #311 |
| N6 | nothing is read ahead, and a word is written as soon as it is complete | D01, D03, D05, 8.3.7 and 8.3.13, 15.3.8 and 15.3.14 | F09: the first read comes with the first request. F10: a word at 4. F11: reads at 1, 5, 9 | yes, up to 16 bytes | #311 |
| N7 | DBM and CT do nothing | B03, W03, W04, H03, B008, 8.3.10, 15.3.11 | F16: it stops after a pass from M0AR. F17: no TE | no | #311 |
| N8 | PINC does nothing | `port`, 8.3.8, 15.3.9 | F06: always 256 | no | #281 |
| N9 | DIR = 2 receives, and waits for a request | B02, 8.3.7, 15.3.8 | F21: nothing moves | no | #281 |
| N10 | three bits of the channel are used | `ch`, 8.3.4 table 27, 8.5.5 | F26: 8 is 0 | yes, the requests of 8 to 15 are read | #311 |
| N11 | the H7 keeps bits 28:25 and selects with them | W06, 15.5.5 | F27: they read as written, and no request comes through | yes, these bits | #311 |
| N12 | EN cleared: what is left is lost, without TC | S02, S03, 8.3.14, 8.3.15, 15.3.15, 15.3.16 | F18, F19, F20 | no | #281 |
| N13 | no check of the threshold | B06, 8.3.13, 15.3.14 | F22: it starts | yes, FE | #311 |

A stream that wrote its own CR used freed memory (#310). That is corrected, see S01 and F37.

### Open

F does what the code does.

| | Question | X may change | Issue |
|---|---|---|---|
| O01 | Short and unaligned accesses, words that are not there, and reserved bits: the manual wants words, and does not say what else happens | reserved bits | #311 |
| O02 | CIRC and the enables while on: CIRC has no text that locks it. F locks it with the rest, B009. The enables can change | no | #311 |
| O03 | A circular stream whose request stays high would not end. G04 ends it, and only another high goes on. Should it go on by itself later? | perhaps a clock | #281 |
| O04 | Two parts on one stream and channel: the last level counts. RM0410 8.3.4 and RM0433 17.4.4 forbid it for a program | only if shared | #281 |
| O05 | HT of an odd count is rounded down, and with n = 1 it comes after TC. The manual says neither | no | #311 |
| O06 | A stop with part of a word: the bytes above it. The manual calls them undefined, F writes 0 | no | #311 |
| O07 | Does an item whose write is refused count? Is there a TC with it? F says no to both | no | #311 |
| O08 | An address of memory past 32 bits is not refused as others are: no TE. What the code then keeps cannot always be saved: if the port's width is above the memory's and the stream receives, up to 6 bytes wait and the next address is not worked out. **More than 3 bytes are refused at the save.** With 2 bytes after a failed write a restored stream would write once more. No driver does this. It goes with the correction | no | #281 |
| O09 | n = 0, a width of 3, DIR = 3, and counts that do not fill a word of memory. To send 3 bytes from words the code reads one word, sends one byte and stops. F sends nothing | no | #311 |
| O10 | The bindings name bit 20 ACK. It is reserved on the F7 and TRBUFF on the H7. The code uses it for nothing | no | #311 |

### Simplifications

| | What | Written in |
|---|---|---|
| L1 | The bus is always free: no waiting, no priority PL, no bursts, no PFCTRL, no DME, no FIFO error by overrun | `stream_error`, `docs/spec/model-dma-controller.md` |
| L2 | An access to the port stands for the acknowledge. Streams are served in order | the comment at the top of `stm32_dma.c`, `athrill_device_if.h`, ABI 1.14 |
| L3 | A request is served within the call that raises it, so items take no time | the same comment |

## 6. Decisions

A line changes only together with F.

| | Considered | Decided, and why |
|---|---|---|
| today's values | save them, or save F's | today's, with their bugs. The layout gets a new version when a correction changes them |
| FIFO | a simplification, or a bug | a bug (N6). It was written nowhere that it is left out, and a program can see FS and the first read |
| O08 | save the address too, or refuse | refuse. It is one more value for a case that no driver reaches |

### Checked by running

`tests/state/stm32_dma.c` compares F with the code in 60 runs and 41 scripts, and a restored part with one that was not interrupted. Each of
the 60 values is needed, and 2000 saves with broken values do no harm. The accesses of the scripts were worked out by hand from F.
F24 with two controllers, one served within an access of the other, is in `tests/test_stm32_dma_spec.c`.
