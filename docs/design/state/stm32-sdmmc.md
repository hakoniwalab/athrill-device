# STM32 SDMMC host

Code: `src/models/stm32_sdmmc.c` (F7, and what both share), `src/models/stm32h7_sdmmc.c` (H7), `src/protocol_sd.c`. Manuals: RM0410, 39 (F7)
and RM0433, 55 (H7). Board rules: `docs/spec/model-sdmmc.md`, ADV-SDMMC-B001 to B006, and `docs/spec/items-sd.md`, ADV-SD-001 to 004.
Tests: `tests/state/stm32_sdmmc.c`, `tests/test_stm32_sdmmc_state.c`, `tests/test_stm32_sdmmc.c`, `tests/test_sdmmc_errors.c`.

The host between the processor and the [card](sd-card.md). The card has the image and its own state. A command is answered at once, and all the
data of a transfer moves at its end. So a save is always before or after a transfer.

## 1. Parameters P

| Name | From | Meaning |
|---|---|---|
| `base` | `reg` | one window of 0x400 bytes |
| `h7` | `athrill,stm32h7-sdmmc` | the H7, else the F7 |
| `rate` | board | the clocks of a second. The kernel clock is 48 MHz on the F7, 240 MHz on the H7 |
| `irq` | `interrupts` | one line |
| `dma` | `dmas` | F7: the requests rx and tx, or none |
| `D0` | `athrill,d0-gpios` | a line that a reset drives high, or none |
| `card` | child | or none. It is silent then |
| events | CPU, DMA, card, memory | read, write, tick, reset, answers and errors. **The DMA answers a request within the call that tells it**, with accesses of its own |

## 2. Hidden state X

| Name | Type | Meaning |
|---|---|---|
| `r` | u32 | the words 0 to 80 as they were written, without STA and ICR, and on the F7 without FIFOCNT and FIFO |
| `flags` | u32 | the flags of STA that stay until ICR clears them |
| `p` | none, read, write | the data that a command has offered |
| `due` | clock or 0 | when the transfer ends |
| `permit` | bit | the card still waits for `p`. A later command takes its place (O4) |
| `q` | none or bytes | F7: what was received and not yet read, or what is there to be written. It can be there and empty |
| `size` | u32 | F7, while writing: DLEN at the first word. `q` does not grow beyond it |
| `tx` | bit | F7: the last request to write that was told (O3) |
| `started` | bit | H7: the path was started, by CMDTRANS or later by DTEN |
| `seen` | bit | H7: DPSMACT at the last look at the interrupt (N12) |

### Conditions

| | |
|---|---|
| C01 | `due` only with `p`, and not before now |
| C02 | `permit` only with `p` |
| C03 | `flags` has only the bits that the code sets |
| C04 | `started` only with `p` |
| C05 | `seen` only with DPSMACT in MASK |
| C06 | no `q` while a read is offered |
| C07 | while writing q has at most `size` bytes |

### Worked out, never saved

```text
CMD    index = bits 5:0    WAITRESP = bits 7:6 of the F7, 9:8 of the H7    CPSMEN = bit 10 of the F7, 12 of the H7    CMDTRANS,CMDSTOP = bits 6,7 of the H7
DCTRL  DTEN,DTDIR = bits 0,1    DMAEN = bit 3 of the F7        IDMACTRL  IDMAEN = bit 0
STA    DCRCFAIL,CTIMEOUT,DTIMEOUT = bits 1,2,3    CMDREND,CMDSENT,DATAEND,DBCKEND,DABORT,DPSMACT = bits 6,7,8,10,11,12    IDMATE = bit 27
       F7 : TXFIFOHE,RXFIFOHF,TXFIFOE,RXFIFOE,RXDAVL = bits 14,15,18,19,21
on     = POWER bits 1:0 are 3, and on the F7 CLKCR bit 8
room   = the smaller of size and DLEN, DLEN without q
filling = write, due = 0, DTEN and not DTDIR             received = q is there, and p is none
rx     = DMAEN and received                              tx = DMAEN, filling and |q| < room
status = flags,  H7 : DPSMACT with due
         F7 : received : RXDAVL, or RXFIFOE if q is empty.  RXFIFOHF from 8 words.  filling without DMAEN : TXFIFOHE, TXFIFOE
card   = 48 MHz / (CLKCR bits 7:0 + 2), 48 MHz with bit 10.  H7 : 240 MHz / (2 * bits 9:0), 240 MHz for 0.  Rounded down
width  = 1, 4, 8, 1 for CLKCR bits 12:11 of the F7, 15:14 of the H7
delay(n) = (8 * n / width + 100) * rate / card + 1, each division rounded down
```

### What F needs in addition

Nothing for the lines below. Section 5 has a list of what the bugs without a line would add.

## 3. F

For address `A`, size `z` and value `w`: `D = A - base`, `j = D & ~3`, `b = 8 * (D & 3)`, `mask = ((1 << 8z) - 1) << b`, cut to 32 bits,
`v = w << b & mask`. `T` is now.

Reset, accesses and the interrupt, RM0410 39.8, RM0433 55.10, ADV-SDMMC-B005:

```text
Z01  reset : X := 0.  The card is looked up again.  With D0 : -> GPIO high
A01  D outside 0..0x3FF, z not 1,2,4 or no place for the result : return -1
A02  H7, z is not 4 : return -1
A03  read : T01, T02, then R01 to R04 or P01;  return it >> b
A04  write : T01, T02, then W01 to W08, P03 or P04
T01  H7 : D02, if it can start now
T02  due is not 0 and T >= due : E01
T03  tick : T01, T02.  prior := status & MASK.  prior is not 0, and the interrupt is not active : -> irq.  Return the clocks to due
I01  look at the interrupt : level := status & MASK.  level has a bit that prior has not, or is not 0 while the interrupt is not active : -> irq
     prior := level
I02  F7 with a DMA : rx and tx as they are now.  rx has changed : -> the DMA.  Then tx has changed : -> the DMA
R01  STA : status
R02  F7 FIFOCNT : |q| / 4, rounded up
R03  another word up to 80 : r
R04  ICR, and what is above 80 : 0
```

Writes:

```text
W01  ICR : the flags whose bits are 1 go, bits 10:0 and 22 of the F7, 28:21 and 11:0 of the H7.  I01
W02  STA, RESPCMD, RESP1 to RESP4, DCOUNT, above 80, F7 FIFOCNT : nothing.  H7 POWER, if it is on : nothing
     H7 with due : CLKCR, DTIMER, DLEN, DCTRL, IDMACTRL, IDMABASE0 : nothing
W03  another word : r := (r & ~mask) | v.  DLEN has 25 bits
W04  CMD with CPSMEN : K01
W05  MASK : I01
W06  F7 DCTRL : DTEN : D01.  Else, with due : due := 0, p := none, q := none.  Then I02, I01
W07  H7 DCTRL, DTEN is 1 in v, p is there : started := 1
W08  H7 DCTRL, DLEN, IDMACTRL, IDMABASE0 : without IDMAEN due := 0.  Then D02
```

Commands, RM0410 39.3.1, RM0433 55.5.4, 55.6.2, ADV-SDMMC-B001, ADV-SD-001:

```text
K01  not on : nothing at all
K02  H7, with DTEN, or with CMDTRANS and DLEN = 0 : nothing is sent.  The second one clears DTEN
K03  F7 : index 12, H7 : CMDSTOP, and p is there : p, q := none, due, started := 0.  F7 : DTIMEOUT := 1, H7 : DABORT := 1
K04  -> card : index, ARG.  H7 : CPSMEN := 0.  No card, or it fails : silence, and permit stays.  Else permit := it offers data
K05  WAITRESP = 0, F7 : also 2 : CMDSENT := 1
K06  else silence : CTIMEOUT := 1.  Else RESPCMD := index, 63 for one without.  RESP1 to RESP4 := the answer, bit 0 of RESP4 is 0.  CMDREND := 1
K07  it offers data : q := none, p := its direction, DCOUNT := DLEN, started := CMDTRANS.  D01 or D02.  An earlier due stays
     Then I02, I01
```

The data path, RM0410 39.3.1, 39.3.2, RM0433 55.5.4 to 55.5.6, ADV-SDMMC-B002 to B004, ADV-SD-002, 003:

```text
D01  F7 : p is there, due = 0, DTEN, DTDIR fits to p.  A write also needs |q| >= room : D03
D02  H7 : p is there, due = 0, started, IDMAEN, DTDIR fits to p, DLEN is not 0 : D03
D03  due := T + delay(DLEN), for a write of the F7 delay(room).  H7 : I01
E01  the end : n := DLEN, for a write of the F7 room
E02  read : q := none.  -> card : n bytes.  Without permit, with n = 0 or if it fails : DTIMEOUT := 1
E03  H7 : -> memory at IDMABASE0 : the bytes
E04  F7 : q := the bytes
E05  write : the bytes are q on the F7, <- memory at IDMABASE0 on the H7.  -> card.  Without permit or q, with n = 0 or if it fails : DCRCFAIL := 1
     q := none
E06  the data has moved : -> card : done.  DCOUNT := 0, DATAEND := 1, DBCKEND := 1.  The memory gave an error : IDMATE := 1
     H7 : DTEN := 0.  p := none, permit, started, due := 0.  Then I02, I01
```

The FIFO of the F7, RM0410 39.8.15. All words from 80 on are the same:

```text
P01  read, received : up to 4 bytes from q, the first one lowest, zeros above.  I02, I01
P02  q is empty now : q := none
P03  write, filling, and with DMAEN |q| < room : q is none : size := DLEN, q := empty.  Up to 4 bytes of v go to q, up to room.  D01, I02, I01
P04  another write : nothing.  Another read is R03 or R04
```

## 4. Test specifications

### 1. As F says

8 bytes on one line unless named. That takes 2953 clocks on the F7 and 3281 on the H7. The bytes of the card and of the memory count up.

| Test | Lines | Do | Then |
|---|---|---|---|
| F01 | Z01, A01, K01 | CMD0 without power, without clock, with both. Reset | sent only with both. D0 rises |
| F02 | A02, R02 to R04, W02, W03 | bytes of ARG, writes of STA, RESP2, FIFOCNT. A value into all words | the F7 takes bytes, the H7 refuses. RESP2 0, DLEN 1FFFFFF |
| F03 | K04 to K06, W01 | CMD0, CMD8, CMD2 and one with WAITRESP 2 on the F7 | RESPCMD 8 and 63, RESP4 is even |
| F04 | K04 to K06 | H7: WAITRESP 2, a bad answer, a card that fails, no card | an answer, then CTIMEOUT. The old answer stays |
| F05 | I01, T03, W01, W05 | MASK after the flag. A tick while the interrupt is active, one while not. Another flag | told at MASK, at the new flag, and at the tick while it is not active |
| F06 | K02, W02, T01 to T03 | H7: CMDTRANS with DLEN 0, DTEN before the command, then settings during a transfer | not sent. The settings stay |
| F07, F08 | D01, D03, E02, E04, E06, I02, P01, P02 | F7: read with and without the DMA | the DMA takes two words, the request falls. The CPU sees RXDAVL and FIFOCNT 2 |
| F09 | D01, E05, P03, P04 | F7: write with and without the DMA | it starts at the last word. A word more does nothing |
| F10, F11 | D02, E03, E05, W07 | H7: write by the IDMA. Read, started by DTEN after the command | it starts at DTEN. DTEN is 0 at the end |
| F13 | E06 | H7: the memory gives an error | IDMATE |
| F14 | E02, E05, E06 | the card refuses a read, a write, and the done | DTIMEOUT, DCRCFAIL, and an end as without it |
| F15 | K03 | CMD12 during a transfer, on the H7 with and without CMDSTOP | DTIMEOUT, DABORT. Nothing moves. Without CMDSTOP it goes on |
| F16 | W06 | F7: DTEN cleared while filling, and after the last word | it goes on with DTEN. Then all is gone |
| F17 | D01, W03, I02 | F7: DLEN made smaller while the DMA is asked | the request falls and the write starts at the next write of DCTRL |
| F18 | K07, E02 | CMD13 during a read. A second read command | DTIMEOUT. The second address at the time of the first |
| F20 | P01, P03, E04 | F7: 5 bytes, and byte accesses | the fifth with zeros above. A byte counts as a word |
| F22 | D03 | 512 bytes on four lines, the clock is changed during it. Then bypass | 20233 clocks as at the start |
| F23 | D02, T01, I01 | H7: a wrong direction first, address 0 | it starts when the direction is right |
| F25, F26 | P03, D01, E05 | F7: DLEN 0 before the first word. DLEN larger after it | DCRCFAIL. Only the first length moves |

### 2. Goes on the same

| Test | Moment | Then |
|---|---|---|
| S01 | after a long answer | it reads back |
| S02 | in the middle of a read | the end at its clock |
| S03 | some words of a write are there | the rest, and the write |
| S04 | H7: the path was not started | it waits for DTEN |
| S05 | F7: `tx` is not what the formula says | the request falls at the next look |
| S06 | another command took the permit | an error at the end |
| S07 | F7: a write was stopped (N10) | its bytes are read as if they had been received |
| S08 | a part of what was received is read | the next word |
| S09 | H7: IDMAEN was cleared during a transfer (N12) | the next start does not raise the interrupt again |
| S10 | H7: started, but it waits for a setting | it starts with the setting |
| S11 | F7: q is there and empty (N10) | RXFIFOE, until a read |
| S12 | DLEN is larger than `size` | the first length |

### 3. Nothing too much

| Left out | Then |
|---|---|
| `regs`, each word | a wrong readback, answer, address or length |
| `sta` | wrong flags |
| `pending`, `permit`, `done_at`, `started` | no transfer, another clock, or an error instead of data |
| `present`, `length`, `fifo` | wrong bytes or flags |
| `fifo_size` | refused |
| `tx_request` | a request too few or too much |
| `seen` | an interrupt too much |

## 5. Comparison with the code

| Member | Class | Meaning |
|---|---|---|
| `base, h7, h7_half, d0, has_d0, host, resources, context, rate` | P | |
| `regs, sta, pending, done_at` | X | `r, flags, p, due`, in `SdmmcType` and in `H7Sdmmc` |
| `fifo, fifo_len, fifo_pos` | X | `q`. Bytes that were read are not saved, `fifo_pos` is 0 after a restore |
| `fifo_size` | X while writing | `size` |
| `tx_request` | X | `tx` |
| `rx_request` | worked out | `rx`. Each change of it is told at once |
| `started` | X | |
| `asserted` | worked out | `prior` is status & MASK. Only DPSMACT of the H7 can differ: `seen` |
| `protocol->pending, data_moved` | X | together `permit` |
| `now` | worked out | the clock of the last call |

### Existing bugs

The toggles of the test. The formula with all of them set is the code.

| | Code | F and source | Seen by the program | X may change | Issue |
|---|---|---|---|---|---|
| N1 | commands are sent without power or clock | K01, B001, RM0410 39.8.1, 39.8.2, RM0433 55.6.7 | F01 | yes, the warm-up | #312 |
| N3 | RESP1 to RESP4 can be written, and bit 0 of a long answer is the card's | W02, K06, 39.8.6, 55.10.6 | F02, F03 | no | #312 |
| N4 | H7: WAITRESP 2 is no answer, and CPSMEN stays | K04, K05, 55.10.4 | F04 | no | #312 |
| N5 | H7: short accesses and all writes are taken at any time | A02, W02, 55.10.1 to 55.10.9 and 55.10.17 | F02, F06 | no | #312 |
| N6 | H7: it sends with DTEN and with DLEN 0, and DTEN stays | K02, E06, 55.10.4, 55.10.8, 55.10.9 | F06, F11 | no | #312 |
| N10 | F7: DTEN cleared during a write leaves q, and it is read as received data | W06, 39.3.1, table 264 | F16: RXDAVL, and a request to the DMA | no | #281 |
| N11 | H7: address 0 does not start a transfer | D02, 55.10.17 | F23 | no | #312 |
| N12 | H7: IDMAEN cleared stops the transfer, set again it starts from the beginning | W02, 55.10.15 | F06 | yes, `seen` goes | #281 |
| N13 | H7: an error of the memory is not told | E06, 55.5.6 | F13 | no | #281 |

Not in F, as the whole data path would be another one:

| | Code | Source | X may change | Issue |
|---|---|---|---|---|
| N2 | a command and its answer take no time, without a gap between two | 39.3.1, 55.5.4 | yes, the command on its way | #312 |
| N7 | F7: FIFOCNT, DCOUNT, RXACT, TXACT and the full flags do not follow the transfer | 39.8.10, 39.8.11, 39.8.14 | yes | #312 |
| N8 | F7: the FIFO takes a whole transfer, and its flags and requests are not those of 32 words | 39.3.1, 39.3.2, B003 | yes, the FIFO | #312 |
| N9 | several blocks move at once, with one DBCKEND | B002, ADV-SD-003 | yes, the block | #312 |
| N11 | H7: no FIFO for the CPU. Without the IDMA nothing moves | 55.10.19 | yes, the FIFO | #312 |
| N13 | H7: only the first buffer, never IDMABASE1 | 55.5.6, 55.10.16 to 55.10.18 | yes, the buffer | #281 |
| N14 | H7: a stop, and an error with CMDTRANS, end the path at once | 55.5.4, 55.6.2 | yes, the stop | #312 |

What the manuals say about this path is in section 7.

### Open

F does what the code does.

| | Question | X may change | Issue |
|---|---|---|---|
| O1 | The F7 has no CMDSTOP. With CMD12 the code ends the transfer with DTIMEOUT at once, not after DTIMER | no | #312 |
| O2 | How many words a burst of the F7 needs, and when the H7 starts to send: two places of each manual differ | no | #312 |
| O3 | F7: DLEN changed during a transfer. The model looks at the request and at the start only at the next access of DCTRL or the FIFO | `tx` could go | #281 |
| O4 | Another command during a transfer: CMD13 ends it with an error, a data command takes its place at the old clock | `permit` could go | #281 |
| O5 | F7: short accesses of the FIFO count as words. ICR reads 0. What is not there keeps what is written | no | #281 |
| O6 | IDMATE has no bit in MASK according to 55.10.13, and one according to the register map | no | #312 |
| O7 | The card refuses `transfer_done`. DATAEND is set anyway. The [card](sd-card.md) never refuses it | no | #281 |

### Simplifications

| | What | Written in |
|---|---|---|
| L1 | SD memory cards only: no MMC, SDIO, streams, read wait, boot, voltage switch or card detect | `docs/spec/model-sdmmc.md` |
| L2 | No bit errors, no busy card, and DTIMER does nothing. A call that fails stands for an error of the data | the comments in `finish` |
| L3 | A transfer takes its bits and 100 more | `transfer_clocks`, `COMMAND_BITS` |
| L4 | H7: DTEN after the command starts the path too, as ChibiOS does | the comment in `command` |

## 6. Decisions

A line changes only together with F.

| | Considered | Decided, and why |
|---|---|---|
| the manual's data path | in F, or in a list | in a list. It moves bits, the model whole transfers. Both would share hardly a line |
| `size` | save it, or work it out | saved since #278. DLEN can have changed after the first word |
| DLEN above 25 bits, `length` above `size` | take them, or refuse | refuse. Both lead past the end of a buffer |

### What a correction would add to X

| | |
|---|---|
| N1, N2 | the warm-up, the command on its way, its answer, the gap |
| N7, N8, N9, N11, N14 | where the data path is, the bits that are left, the FIFO, the block, the stop |
| N13 | the second buffer and how far it is |

`seen` and `tx` would go.

### Checked by running

`tests/state/stm32_sdmmc.c` compares F with the code in 60 runs and 28 scripts, and a restored part with one that was not interrupted. Each of
the 74 values is needed, and 2000 saves with broken values do no harm.

## 7. The data path of the manuals

For the correction of N2, N7 to N9, N11, N13 and N14. **No test compares it with anything.** An edge is one of the card's clock. F and H name
the two manuals. A tie of data and command is open. RX and TX are read and write.

```
J08  warm-up : 74 edges after power on before use.  F7 CPSMEN clear cancels a command.  Leave eight idle edges between commands
J09      send for 48 edges, then K04 with index and ARG taken at start.  F7 wait 0,2 or H7 wait 0 : CMDSENT now
J10      else wait up to 64 edges for start, then take 48 edges for short or 136 for long including start
         no start : CTIMEOUT at expiry, keep old reply.  While busy show CMDACT F7 or CPSMACT H7
J11  K06 : short takes word 1, H7 clears the other three.  Long clears bit 0 of word 4.  H7 wait 2 takes short without CRC
     Bad CRC when checked : CCRCFAIL instead of CMDREND.  The card gives no CRC errors
J12  W06, K07 : F7 DTEN written 1 at idle arms data.  H7 CMDTRANS arms RX at send end, TX at good reply end
     H7 later DTEN also arms (L4).  No wait for IDMA or a nonzero base.  Arm takes the direction from DCTRL
J13      at arm load DCOUNT := DLEN, clear q and shifter.  F7 FIFOCNT := ceil(DLEN/4), subtract one per port word
J14      data active : F7 RXACT bit 13 or TXACT bit 12, H7 DPSMACT.  Use FIFO below.  At idle clear active and H7 DTEN
J15  F7 DTEN clear during data : stop data, discard queue and shifter.  H7 CMDSTOP takes effect at send end, see J24
J16  wait for read start, or for TX data and at least two edges after reply.  Consume one start edge
J17      each payload edge move width bits, subtract one from DCOUNT per whole byte.  F7 set DATAEND at zero
J18      each block of 2^DBLOCKSIZE bytes : 16 check edges and one end edge.  TX wait for good status and free D0
J19      good block : DBCKEND (B002).  Repeat from J16 if bytes left.  Last block : wait for RX queue to drain
J20      H7 set DATAEND now.  Finish data.  For CMD18/25 the card stays open until CMD12
J21  H7 missing write status start for 8 edges : DTIMEOUT.  H7 command busy : sample D0 at reply end and two edges later
J22      low : show BUSYD0 and DPSMACT until release, then BUSYD0END.  Card here always gives free D0
J23  H7 error in CMDTRANS : hold active for stop, even after ICR.  Final bad check ends at empty RX or free D0
J24  H7 stop : if normal final drain or in or past last two bits of final transfer, continue to normal end
J25      else stop new blocks.  In payload allow two more RX clocks or one last TX bit and end bit
J26      TX flush and stop IDMA.  RX put remaining bytes in FIFO, drain by IDMA or CPU.  With IDMA off require FIFORST
J27      after these steps, empty FIFO and free D0 : DABORT, idle.  FIFORST at 2C bit 13 flushes, clears on idle
Q01  depth := F7 ? 32 : 16 words.  One queue at 80+4*i, 0<=i<depth.  H7 with IDMA off : CPU as on F7
Q02  active TX : take a word if room and bytes still owed.  Active RX : give a word if present.  P01,P03 byte order
Q03  TX load up to 4 bytes into shifter when empty.  RX pack bytes, put a word in q every four or at last byte
Q04      no TX word when needed : TXUNDERR.  No RX space for a word : RXOVERR.  F7 stop, H7 J23
Q05  active TX : TXFIFOHE bit 14 if >=8 places free, TXFIFOF 16 if full, TXFIFOE 18 if empty
Q06  active RX : RXFIFOHF bit 15 if >=8 words, RXFIFOF 17 if full, RXFIFOE 19 if empty
Q07  F7 add TXDAVL 20 or RXDAVL 21 if queue nonempty in that direction.  DMAEN : request while a burst fits
         TX if space for 4 words and owed, RX when 4 words ready or final tail.  Use I02 on change
M01  H7 IDMAEN : use 8 words at a time if at least 32 bytes left to move and room or data for eight
M02      final part under 32 bytes : single words as ready.  TX reads a full word, RX writes only valid bytes
         short RX : half word for two, byte for one, both in that order for three
M03      start at base 0 in single mode.  Double : start at IDMABACT bank.  Advance address by bytes moved
M04      double only : after 32*IDMABNDT bytes in a bank toggle IDMABACT, set IDMABTC, start at other base
M05      memory fault : stop access and further moves.  Set IDMATE with the next data error, DABORT or DATAEND
M06  after each port word or burst check drain and stop.  Check IRQ on each change of enabled flags
     Try service on arm, after each wire word enters or leaves q and on a new tail.  Run a ready burst within the call
```
