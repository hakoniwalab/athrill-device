# STM32 DMA controller

Code `src/models/stm32_dma.c`, `src/protocol_dma.c`, `src/channel.c`. F7 (STM32F765/767) uses RM0410 Rev 5, chapter 8. H7 (STM32H743) uses RM0433 Rev 9, chapter 15 and [DMAMUX1](stm32-dmamux.md).
See `docs/spec/model-dma-controller.md`, `items-dma.md` and both `bindings-st-stm32-dma-v1` files. B001 means ADV-DMA-B001.
DMA1 and DMA2 each have eight streams. One request moves one port item. Save after all calls at T.

## 1. Parameters P

| Name | From | Meaning |
|---|---|---|
| `chip, unit, base, irq[s]` | board, reg, interrupts | F7 or H7, DMA1 or DMA2, 0x400 bytes, one line per stream in order |
| `links` | dmas, dma-names | tuple order and names. F7 uses stream and channel. H7 gets stream and 0 from the mux |
| events | CPU, DMA, machine | read, write, reset, T and order of calls |
| events | parts, bus | request levels, read values, write results, faults and calls made during an access |

F7 links follow RM0410 8.3.4, tables 27–28. A name sets all its tuples in order (`athrill_device.c`, `resource_dma_request`, ADV-DMA-005). The bus answers by address and width, including at PAR. H7 DMA1 and DMA2 cannot reach ITCM or DTCM (RM0433 2.1.6, table 3). No tick.

## 2. Hidden state X

One row per stream. The names omit DMA_Sx. Use section 5 for a save.

| Name | Type | Meaning |
|---|---|---|
| `cr, fc` | u32 each | CR and FCR. In F use cm and 0x87, with FS worked out. Keep raw words for the code |
| `pa, ma[0], ma[1]` | u32 each | PAR, M0AR, M1AR |
| `r, n` | u16 each | NDTR now and the count to reload. Use n = r if omitted. Keep n only when it can differ from r and still matter |
| `f` | bits 0,2,3,4,5 | FE, DME, TE, HT, TC. The code has only TE, HT, TC |
| `req` | bit per channel | last level told to this stream, even while off or unselected |
| `q` | bytes, oldest first | in flight. F has up to 16. The code keeps up to three packed bytes in normal use, up to seven in O08 |
| `past` | bit | O08 only. The item crossed the limit before a failed write. See section 5 |
| `p0, m0, tx0, inc0, ch0, loop0` | widths 1,2,4, three bits and channel 0..7 | N1 only. Settings at enable. Keep only differences from the current code settings |

| | |
|---|---|
| C01 | 0 <= r <= n in F. Off gives empty q. A count write sets both counts. A normal end leaves r = 0 |
| C02 | In F, live with n > 0 gives 1 <= r <= n. DBM forces CIRC. Direct forces MSIZE = PSIZE, both bursts and PINCOS zero |
| C03 | Valid DIR, PSIZE, MSIZE are 0..2. Align bases to p and m, use 4 for pa with PINC and PINCOS. In FIFO mode m divides n*p |
| C04 | Copy uses DMA2 on F7, either unit on H7. No loop or DBM. A copy ends within the call |
| C05 | Clear flags before start. One active stream per source. No call or item in flight at a save |
| C06 | Code with EN set has a channel and protocol. If r = 0 it is stuck (N1). Otherwise 1 <= r <= n and the channel has r left |
| C07 | Code q has length < max(p0,m0) except on a failed receive past the bus. With equal widths it is empty. No saved channel queue |

C03–C05 are rules for use. RM0410 8.3.4 and 8.3.7–13, tables 30–34, RM0433 15.3.8–14, tables 111–115 and 17.4.4. A circular memory burst needs n*p a multiple of its byte size.

```text
cm       = F7 ? 0x1FEFFFFF : 0x01FFFFFF
EN, DMEIE, TEIE, HTIE, TCIE, PFCTRL, DIR, CIRC, PINC, MINC = cr bits 0,1,2,3,4,5,7:6,8,9,10
PSIZE, MSIZE, PINCOS, PL, DBM, CT, PBURST, MBURST = cr bits 12:11,14:13,15,17:16,18,19,22:21,24:23
ch       = F7 ? cr bits 28:25 : 0                       H7 bit 20 is TRBUFF
FTH, DMDIS, FEIE = fc bits 1:0,2,7
direct   = not DMDIS
p, m     = 2^PSIZE, 2^MSIZE
h        = 4*(FTH+1)                                    bytes
send     = DIR = 1
copy     = DIR = 2
bank     = DBM ? CT : 0
done     = (n-r)*p
Paddr    = pa + (PINC ? (n-r)*(PINCOS ? 4 : p) : 0)
Maddr    = ma[bank] + (MINC ? done + (send ? |q| : -|q|) : 0)
FS       = |q| = 0 ? 4 : |q| = 16 ? 5 : floor(|q|/4)
shift(s) = [0,6,16,22][s mod 4]
status(j)= sum of f[s] << shift(s) for s = 4*j..4*j+3
line     = (f & (((cr & 0x1E)<<1) | FEIE)) != 0
```

F uses 32-bit port sums. See O08 for memory sums past the bus. In a settled live pass with r > 0 direct send holds p bytes, direct receive none. FIFO receive holds `done mod h`. FIFO send holds `min(r*p, 16 - (done mod max(p,m,16-h)))`. These sizes assume valid widths and no fault. See section 5 for the code.

## 3. F

### Reset, reads and flags
RM0410 8.4–5, tables 35–36. RM0433 15.4–5, tables 116–117. Use aligned words. Offsets 0,4,8,12 are LISR, HISR, LIFCR, HIFCR. At 0x10 + 0x18*s the words are CR, NDTR, PAR, M0AR, M1AR, FCR. Apply I01 after each change of flags or masks, including reset (B007).
For the model's short accesses (O01) use offset `(A-base) & ~3`, `b = 8*(A & 3)`, `mask = (2^(8*k)-1)<<b` cut to u32. Use `w = (data<<b) & mask`, `v = (old & ~mask) | w`. A read returns word >> b at the port. The caller takes the low k bytes.

```text
Z01  reset : cr, pa, ma, r, n, f, req := 0;  fc := 1;  q := [] for each stream
R00  outside [base,base+0x400), size k other than 1,2,4 or null read result : return -1
R01  read LISR or HISR : return status(0) or status(1)
R02  read CR, NDTR, PAR, M0AR, M1AR : return cr, r, pa, ma[0], ma[1] in order
R03  read FCR : return fc | ((direct ? 4 : FS)<<3)
R04  read clear port or unused word : return 0.  Write status or unused word : ignore
I01  line changed : -> irq[s](line)
I02  write LIFCR or HIFCR : j := 0 or 1.  For s = 4*j..4*j+3 : f[s] := f[s] & ~(w >> shift(s))
```

A valid write returns 0. Use old EN. For O01 keep reserved CR and FCR bits as written, except H7 bits 28:25. See O02 for live masks.

### Writes and start
RM0410 8.3.10, 8.3.13, 8.3.18–19, 8.5.5–10, table 33. RM0433 15.3.11, 15.3.14, 15.3.19–20, 15.5.5–10, table 114. B008–B009.

```text
W01  write NDTR with EN = 0 : n, r := v & 0xFFFF
W02  write PAR with EN = 0 : pa := v
W03  write MjAR with EN = 0 or (DBM and CT != j) : ma[j] := v
W04  write MjAR with EN and DBM and CT = j : E01
W05  other writes to NDTR, PAR or MjAR with EN : ignore
W06  write FCR with EN = 0 : fc := v & 0x87
W07  write FCR with EN = 1 : keep FTH and DMDIS.  FEIE := v bit 7
W08  write CR with EN = 1 : update bits 4:1 from v.  If v bit 0 = 0 : D01
W09  write CR with EN = 0 : cr := v & cm.  If EN = 1 : B01
B01  start : r := n;  q := [];  if DBM : CIRC := 1
B02      if copy : DMDIS := 1;  PFCTRL := 0
B03      if direct : MSIZE := PSIZE;  MBURST, PBURST := 0
B04      if direct or PBURST != 0 : PINCOS := 0
B05      if MBURST != 0 and h mod (m * 2^(MBURST+1)) != 0 : f.FE := 1;  EN := 0;  stop
B06      if n = 0 or a width field was 3 at entry : EN := 0;  stop (O09)
B07      if send : L01.  If stopped : return
B08      if copy : run items until EN = 0 or r = 0
B09      else : G03
```

### Requests and calls back
RM0410 8.3.3–7, RM0433 15.3.4–8, 17.4.4. ADV-DMA-001, B001–B002. ABI 1.14 gives a level. A port access stands for ack. The part can lower its line during it. A held level can give more items. A pulse that ends while off leaves no work. See O03–O04.

```text
G01  null line, fewer than two cells, s >= 8 or c >= 16 : return -1
G02  otherwise req[s,c] := level.  If high : G03.  Return 0
G03  service : if this unit is already serving : return.  Else begin a pass with total 0
G04  visit s = 0..7 in order.  If EN, not copy, r > 0 and req[s,ch] : try one item
G05      count each success.  If any success this pass and total < 0x40000 : repeat G04
G06  end service.  No further call or tick is due
G07  calls during a bus access take effect at once.  A different unit can serve inside it
```

Test each level at its turn. An earlier stream waits for the next pass. Finish a pass even if it crosses the limit. Separate calls at T use their given order.

### Data and end of a pass
RM0410 8.3.7–11,13–14,18, tables 29–32, figure 28. RM0433 15.3.8–12,14–15,19, tables 110–113, figure 82. ADV-DMA-001 to 004, B001, B003–B005, B008.
Read k bytes as `[(value >> (8*i)) & 255 for i = 0..k-1]`. Write `sum(byte[i] << (8*i))`. Use the addresses just before each access. A bus failure goes straight to E01. Copy uses memory at both ports.

```text
L01  fill : while |q| + m <= min(direct ? p : 16, r*p) :
L02      append m bytes from -> read(Maddr,m) to q
A01  item, if send : -> write(Paddr,p,first p bytes of q);  drop those bytes
A02      else : append p bytes from -> read(Paddr,p) to q
A03      the access at Paddr answers the part.  No answer on a copy
A04  r := r-1
A05  if not send and (direct or |q| >= h or r = 0) : M01
A06  if send and r > 0 and (direct or |q| <= h) : L01
M01  drain : while |q| >= m : -> write(Maddr,m,first m bytes of q);  drop those bytes
H01  if n > 1 and n-r = floor(n/2) : f.HT := 1
H02  if r > 0 : end item
H03  if not CIRC : EN := 0
H04  else : if DBM : CT := 1-CT.  r := n;  q := []
H05  f.TC := 1;  if n = 1 : f.HT := 1 (O05)
H06  if EN and send : L01 for the new pass
```

Run A01 or A02, then A03–A06 and H01–H06. L01 and M01 return to the caller. HT uses the count mark of B003. TC waits for the last write. See O05 for odd counts.

### Stop and faults
RM0410 8.3.13–15, 8.3.19, RM0433 15.3.14–16, 15.3.20. B006, B009.

```text
D01  stop : finish the item in hand, if any.  Take no new one.  Defer D02–D04 until then
D02      receive or copy : M01.  If 0 < |q| < m : M02
M02      -> write(Maddr,m,bytes of q with high lanes zero);  q := []
D03      send : q := []
D04      EN := 0;  f.TC := 1.  Keep r, n and bases
E01  bus fault or W04 : if A05 failed : undo A04.  EN := 0;  f.TE := 1;  q := [];  stop
```

A fault in A06 or H06 keeps the item already sent. A driver can read r, move the bases and write r back to resume. Enable alone uses n. See O06–O08.

## 4. Test specifications

### 1. As F says

Use both chips unless named. Start from reset. Align P, M, K for PAR, M0AR, M1AR. Set PINC and MINC unless stated. Sizes are p then m. Use FIFO for h tests, direct otherwise. Use a valid link, single items and a low line before start. Each port access lowers its line unless stated. Clear flags before a new start.

| Test | Lines | Stimulus | Expected |
|---|---|---|---|
| F01 | Z01, R00–R04, I01 | reset with IRQ high. Write status and unused word. Read clear ports. Try size 3, base−1, base+0x400 and null read | IRQ low, FCR 0x21, other words zero. Bad calls -1 |
| F02 | W01–W03, W06, W09, R02–R03 | write all ones off, EN clear | bases all ones, r 65535. Masked CR cm & ~1, FCR 0xA7. O01 gives CR 0xFFFFFFFE on F7, 0xE1FFFFFE on H7, FCR 0xFFFFFFE7 |
| F03 | W05, W07–W08, B01, B03–B04 | direct n 4, p 2, m 4, both bursts and PINCOS set. Try to change widths, DIR, CT, count, bases and FTH. Set TCIE and FEIE | both sizes 2, bursts and PINCOS zero, only masks change |
| F04 | B06, G02–G06 | n 0, enable, ask, write NDTR 8 | O09 gives EN 0, r 8, no access |
| F05 | G01–G06, B09 | pulse while off, enable n 4, ask on wrong channel. Repeat with right line held at start. Try null, one cell, s 8, c 16 | first no move, second one at enable. Bad lines -1 |
| F06 | G02–G06, A02–A05, M01, H01–H03, H05, I01 | direct receive n 4, p 2, HTIE and TCIE. Ask at 5,7,9,11 | P to M then offsets 2,4,6. r 3,2,1,0. HT at 7, TC and EN 0 at 11. IRQ high from 7 |
| F07 | I01–I02, R01 | HT and TC enabled and set on 0,1,2,3,7. Clear 0x10 then 0x20 in LIFCR, then 0xC00000 in HIFCR | LISR 0x0C300C30, 0x0C300C20, 0x0C300C00. IRQ0 falls on second clear. HISR 0x0C000000 throughout |
| F08 | I01–I02, R01, W09 | clear 0x0C000000 in HIFCR after F07. Set TEIE off-stream with TE set | HISR zero, LISR same. IRQ rises on mask write |
| F09 | B07, L01–L02, A01, A03–A04, A06, H03, H05, K03 | direct send n 4. Change M after enable. Ask four times | old first value. Reads at enable and after first three writes. No fifth read |
| F10 | A02–A05, M01, H01, R03, K04 | receive 1,4, n 8, h 8. Bytes 1..8 | at four HT, FS 1, no write. At eight 0x04030201 then 0x08070605, FS 4, TC |
| F11 | L01–L02, A01, A04, A06, H01–H03, H05 | send 1,4, n 20, h 8. Words spell 1..20 | four reads at enable, one at item 8. Bytes 1..20, HT at 10, TC at 20 |
| F12 | A02–A05, M01, H05 | receive 4,1, n 2, h 16, PINC clear. Give 0x44332211 then 0x88776655 | both reads at P. Eight writes at M..M+7 on last item, 0x11 through 0x88 |
| F13 | B04, A02–A05, M01 | receive 2,1, n 2, h 4, PINCOS set, MINC clear | P and P+4. Four writes to M, low byte first for each half |
| F14 | B07, L01–L02, A01, A06, R03 | send 4,2, n 6, h 16 | FS 5 at enable and after one and two items, 3 after three. Reads M..M+22 by twos |
| F15 | B01, H04–H06, I02 | circular direct send n 2. Clear HT and TC after first pass. Ask again | r 2, EN 1 at TC. Preload M again. Next item P, r 1, HT |
| F16 | B01, W03, H04–H06 | DBM send n 2, CT 1, CIRC 0. Change M0AR to J in first pass. Change M1AR to V after TC | CIRC 1. Passes K, J, V. CT 0,1,0 at the ends |
| F17 | W04, E01, I01 | DBM receive n 4, write selected base for each CT, TEIE on | old base, EN 0, TE and IRQ high |
| F18 | D01–D02, D04, M01, W08, R02 | receive 1,2, n 12, h 16. Stop after six bytes by writing CR 0 | three halves to M, M+2, M+4 at stop. r 6, TC, old widths |
| F19 | D01–D02, D04, M02 | receive 1,4, n 8, h 8. Stop after bytes 1,2,3 | write 0x00030201, r 5, TC |
| F20 | D01, D03–D04, B01, W01–W03 | send n 6, stop after two. Clear and enable alone. Stop after two again, clear, advance bases by two, write r and enable | first stop r 4. First restart r 6 at old bases. Second r 4 at new bases |
| F21 | B02, B08, A02–A05, M01, H01–H03, H05 | F7 DMA2 or either H7 unit, copy 2,4, n 6, h 8, DMDIS 0 and PFCTRL 1 | DMDIS 1, PFCTRL 0. Six reads and three writes at enable. HT at third read's clock, TC, r 0, EN 0. No ack |
| F22 | B05, I01–I02 | FIFO h 4, n 4, p 4, m 4, MBURST 1, FEIE on. Clear FE | FE and IRQ, EN 0, no data. Clear drops IRQ |
| F23 | E01, L02, A01–A02, M01 | direct n 4, fault in preload, first port read, first port write or first drain in separate runs | TE, EN 0, no more items. r 4,4,4,4. Earlier writes stand |
| F24 | G03–G07 | stream 5 sends, write raises stream 2. Repeat across units. Also give two separate calls at T in both orders | same unit reads after 5 returns, other unit inside its write. Separate calls follow input order |
| F25 | G04–G07, H03–H06 | n 2, direct send. Part drops then raises request inside last write. Run with and without DBM | DBM next item from new bank at T. Without it no extra move |
| F26 | G02, W09 | F7 DMA1 s5, CHSEL 4 then 1. Ask USART2_RX and I2C1_RX. Repeat s0 with 8 and I2C3_TX | only USART2_RX then only I2C1_RX. Channel 8 works on s0 (table 27) |
| F27 | G02, W09, R02 | H7 DMA2 s0, C8CR ID 37. Write CR bits 28:25. Ask SPI1_TX then SPI1_RX | bits read zero, only SPI1_RX moves |
| F28 | A04, H01–H03, H05 | direct n 5, ask six times. Repeat n 1 with both masks | r 4,3,2,1,0,0. HT at 2, TC at 5. Both at 1 in second run |
| F29 | I01–I02, R01 | give FE, DME, TE on s6, all masks on. Write 0x50000 then 0x80000 to HIFCR | HISR 0xD0000, 0x80000, 0. IRQ falls on second clear |
| F30 | L01–L02, A01, A06, R03 | send 1,2, n 18, h 16. Ask twice | eight reads at enable. FS 3 after one byte. Read M+16 after two, FS 5 |
| F31 | G02–G06, H04 | circular n 1, held high, no release. Then release or repeat high | 262144 items, r 1. Low alone adds none. New high gives 262144 more |
| F32 | W08, G04, H04–H05, K01–K02, K06–K07 | F7 n 2 receive, ch 1. Write live CR changing channel to 2, widths to 2, DIR to send, MINC off, CIRC on. Ask on 2 then 1 | only 1 moves a byte to M. N1 stalls on both. Write ch 1 back with other changes, ask twice. N1 uses old settings, EN 1 r 0 |
| F33 | W08, H03–H05 | n 2 circular, clear CIRC live, ask twice | reload and EN 1. N1 gives EN 0, r 2 |
| F34 | G02–G06, A02, M01 | n 3 receive 1,1, M = 0xFFFFFFFF. Ask twice. Bus accepts first. Repeat send | O08 code: first item succeeds, r 2. Second receive reads P again and loses byte, no write. Send has no second read. EN 1, no TE |
| F35 | G02, A01–A02, M01, K03–K05 | invalid n 3, FIFO 1,4. Ask three times in both directions with bytes 1,2,3 | O09 code: receive writes 0x00030201 on third. Send reads one word, sends first byte, then stalls at r 2 |
| F36 | R02–R03, W06 | write byte 0x12 at PAR+1 of 0x44332211. Read byte there. Write FCR 0 while off. Try setting FS to 5 | PAR 0x44331211, raw 0x443312. Direct FCR 0x20 both times. N5 gives 0 then 0x28 |
| F37 | G02–G07, D01, D03–D04 | send one word from M to own CR with EN clear, n 2. Use no PINC | one item, r 1, TC, off. N14: undefined today, so it is left out of a comparison |
| F38 | G02–G06, H02 | two sources share one tuple. Both raise while off, one drops. Enable. Then raise again and hold for three items | O04 no move at enable, three at new high. With two ready streams visit each once per pass |
| F39 | B04, W05, W08 | FIFO p 1, m 1, PBURST 1, PINCOS set. Try live M1AR with DBM off. Stop with no item | PINCOS 0, old M1AR, TC. See O02 |
| F40 | G02–G06, A01–A06, K03–K05 | send 4,2, n 2, M = 0xFFFFFFFE, first half read succeeds. Ask again. Also receive 1,2, n 6, M = 0xFFFFFFFE, ask five times | O08 code: send one read, no port write, r 2. Receive first pair written, next pair lost, fifth byte held, r 3 |
| F41 | A02–A06, E01 | direct receive n 4, first destination write fails. Then try send with fault on second memory read | TE, r 4 then 3. First port write stands. With N6 the second read fails on the next request |
| F42 | W09, B01, B09 | start with old TC and TCIE, no held input. Repeat with reserved width 3 | IRQ high at start. O09 gives EN 0 for bad width |
| F43 | I02, G02–G06, H04 | n 1 circular on streams 0,1. Hold both via two highs inside the first access of stream 0. Clear flags after return | each moves 131072 items, both r 1. No more work on clear |
| F44 | G02–G06, A02, M01, K04–K05 | O08, receive 4,2, n 3, h 8, M = 0xFFFFFFFE. Ask five times | first low half written. r stays 3. After each try q length 0,2,4,6,6. Fifth port read fails to append. No TE |

### 2. Goes on the same

Use the same parts, bus, mux, IRQ state and call order. Compare each access, its time, flags and outputs.

| Test | Moment | What follows |
|---|---|---|
| S01 | F06 before and after HT, then after TC | same writes, IRQ calls and clears |
| S02 | F09 after changing M | code reads the new byte on first request |
| S03 | F10 after three bytes, then at HT | first word at four, second at eight |
| S04 | F11 after one byte, then after eight | next three bytes from the first word, then next read at nine |
| S05 | F15 after TC | r 2, next read at M |
| S06 | F16 before first end, then after it | code sends from M and stops, old bases stay |
| S07 | F18 before stop and F20 after stop | no code flush. Restart alone takes r 4 in F20 |
| S08 | F05 with high while off, F31 at limit | enable serves held line. No spontaneous restart at limit |
| S09 | F23 after TE, before clear | flags stay, no further move |
| S10 | F32 after live write, before changing ch back | still stalled on 2, then old settings on 1 |
| S11 | F33 before last item, F32 after r 0 | same split of EN and count. No further work in stuck stream |
| S12 | F40 after partial failure and F44 after first try | no repeated memory read on send. Receive keeps fifth byte in F40 and makes no second write in F44 |
| S13 | F24 after return | no extra service, next call sees both counts |

### 3. Nothing too much

| Left out | At | What differs |
|---|---|---|
| `cr, fc` | S01 before HT, S03 | no item or wrong readback |
| `pa, ma[0], ma[1]` | S01, S03, S06 with K nonzero | port, drain address or M1AR readback |
| `r` | S07 after stop | NDTR or count at enable |
| `n` | S01 after one of four | HT at wrong item. Also try a circular reload |
| `f` | S01 after HT, S09 | status readback |
| `req` | S08 before enable | no item |
| `q` | S03, S04 with nonzero data | first word or next byte |
| `past` | S12 after F44 first try | another write to 0xFFFFFFFE |
| `p0, m0` | S10 with ch 1, n 4, change each width alone | port or memory size |
| `tx0, inc0` | S10 with ch 1, n 4, change each alone | direction or second memory address |
| `ch0` | S10 with only ch changed | wrong line moves |
| `loop0` | S11 before last item, only CIRC changed | wrong reload or stuck count |

## 5. Comparison with the code

Restore live streams from their saved settings, then put back count and bytes. No bus, IRQ or service call. The target owns pending IRQ. See [channel.md](channel.md) O01–O03, Q01–Q07 and N02–N05. Only COMPLETE reaches DMA.

| Member | Class | Meaning |
|---|---|---|
| `DmaType.base, target_ops, target, irq[].value` | P | `dma_create`, `dma_connect` |
| `isr[2], stream[][6]` | X | status from f, mask 0x0E380E38 each. Words cr, r, pa, ma[0], ma[1], fc |
| `requested[]` | X | req. Keep bits 0..7 for arbitrary calls. With fixed links keep only driven bits. Bits 8..15 are written but never tested |
| `ndtr_start[]` | X | n while EN and r > 0. Else dead. The code takes r on every start |
| `transferred[]` | worked out | n−r when live, else zero. On the last item the local moved count survives a reload, the member does not |
| `servicing, bus_error[]` | worked out | false outside service. Zero bus_error before each try, old value dead |
| `endpoint[].controller, stream` | P | this controller and s |
| `channel[], protocol[]` | worked out | allocate if EN and r > 0. Drop old objects on stop, error, reset or next start. After normal end the code can leave dead objects |
| `shifts, endpoint_ops, dma_provider, dma_mmio` | P | fixed tables. Endpoint calls are memory_read, memory_write, peripheral_read, peripheral_write |
| `AthrillDmaProtocol.channel, ops, context` | worked out | this stream's channel, endpoint_ops and endpoint |
| `initial_address, memory_address` | worked out | ma[0] and a below, with past only on a partial failure |
| `packed, packed_bytes` | X | q in low bytes, rest zero. Length is its size. See the dead bytes below |
| `memory_increment` | X | inc0, taken from MINC at start |
| `started, cycles` | worked out | true for a live object. Set cycles to zero in both objects |
| `AthrillChannel.config.peripheral_width, memory_width, selection.value` | X | p0, m0, ch0 |
| `config.circular, directions` | X | loop0, to child if tx0, to owner otherwise |
| `config.count, remaining` | worked out | n, r |
| `config.capacity, threshold, burst, selection.kind, count_kind` | P | 1, 1, 1, REQUEST, FIXED |
| `config.notifications, notify, notify_context, protocol_ops, protocol_context` | P | COMPLETE, stream_notify, endpoint, null, null |
| `fifo[].items, head, fill, overflow, underflow, ready` | worked out | each has one dead slot, head and fill zero, all flags false. Push and pop pair within each call |
| `open, half_reported, cycles` | worked out | true, r <= floor(n/2), zero. HALF has no listener. Only a change of cycles counts |
| `completed, completion_time` | not state | never used by this owner. Set to zero. The stand-alone protocol can report time |

Use `live = EN and r > 0`. With EN and r = 0 requests fail before any access. Restore without objects then. The six settings default to `p,m,send,MINC,(cr>>25)&7,CIRC` in order. N1 alone needs the old values. Use `d = (n-r)*p0` and this 64-bit address.

```text
a = ma[0] + (inc0 ? (tx0 ? d + |q| : m0*floor(d/m0)) : 0)
if past : a = ma[0] + m0*ceil((2^32 - ma[0])/m0)
```

On a failed receive the write has already taken bytes from q. If part of the item was written first, the formula can point back inside the bus. Set past only if the actual address exceeds 0xFFFFFFFF and the first formula does not. Keep the first address outside the bus. Clear past at start, reload or stop.
Normally the length is `(-d) mod m0` for send and `d mod m0` for receive. If a send partly fills q and then fails past the bus, the bytes are dead. Use zeros and keep their length for the address formula. For receive with p0 > m0 and a past the bus use an empty q on restore. Every try reads the port once and fails. With p0 <= m0 keep the actual length and data because a short group can still count.

### Was missing in F

| Lines | Change |
|---|---|
| R00–R04, G01–G07 | Short accesses, bad inputs, held levels and call order. `dma_read`, `dma_write`, `dma_request`, `service`. See `test_stm32_dma.c` and `test_stm32_dma_spec.c` |
| B02–B05, W03–W04 | A copy forces DMDIS even if direct was selected. Use the two DBM exceptions to B009. RM0410 8.5.10, 8.3.10 and RM0433 15.5.10, 15.3.11 |
| H01, I01 | HT uses B003. RM0410 8.3.18 and RM0433 15.3.19 put it at the destination. F10 shows the gap. The IRQ test uses the level rule in B007 |
| D01–D04, M02 | A stop sets TC even without a flush. The last short write uses m bytes. RM0410 8.3.13–15, RM0433 15.3.14–16 |

### Code choices for tests 2 and 3

Use all choices together. Names are in `stm32_dma.c` unless marked P for `protocol_dma.c` or C for `channel.c`.

```
K01  dma_write : block all four live count and base writes.  Store raw CR and FCR.
     On EN falling discard q and objects.  On rising set n := r, latch the six settings, q := [].
     Clear EN on zero count, size 3 or failed setup.  Else G03.  No service on a live CR change.
K02  service : try if EN and req[s,(cr>>25)&7] and objects exist.  Fail without
     access if r = 0 or (cr>>25)&7 != ch0.  Use pa and a, widths p0,m0.
     Use K03 if tx0, K04 otherwise.  Recheck ch0 against CR at the port.
K03  P memory_to_peripheral : if r*p0 < |q| fail.  While |q| < p0 read m0
     bytes into q.  Advance a by m0 if inc0 after each read.  Take p0 bytes
     from q and write them to pa.
K04  P peripheral_to_memory : read p0 bytes at pa.  If |q|+p0 > 8 fail.  Else append.
     While |q| >= m0
     or (r = 1 and q nonempty), take up to m0 bytes, pad high lanes with
     zeros and write m0 bytes at a.  Advance a by m0 if inc0 after success.
K05  On failure leave r and moved count as before.  Stop this try.  Only a
     bus refusal sets TE and clears EN, discarding the objects and q.  An address
     above 0xFFFFFFFF fails before the bus call.  Neither TE nor EN changes then.
K06  On success let t := n-r+1.  C athrill_channel_report_completion reduces remaining by 1.
     At zero stream_notify sets TC, then if current CIRC resets moved and
     writes n, else writes zero and clears EN.  Raise for TCIE now.
K07  If last and loop0 : C reloads remaining to n, P resets a to ma[0] and
     q to [].  Copy remaining to r.  Set HT at t = max(1,floor(n/2)).
     Raise for HTIE then.  Count the success even if EN fell.
```

K03–K04 use the channel's single slot for each read. No count change is visible inside an access. For N2 send TRUE at each enabled TE, HT or TC event even with the flag already set. No low on any call.

### Existing bugs

| | Code | F and source | Seen by the program | X may change |
|---|---|---|---|---|
| N1 | `dma_write` replaces live CR, even on stop. `stream_create` froze the six settings. `stream_requested` uses current ch, `athrill_dma_request` checks ch0 | W08, B009, RM0410 8.5.5, RM0433 15.5.5 protect widths, direction, MINC, CT and other fields. F7 protects CHSEL | F32 stalls until ch matches again. F33 can stop with r reloaded | drop six settings |
| N2 | `raise` sends TRUE at each enabled flag event only. No low on clear, mask or reset | I01, B007 and device-tree-design, Resource rules. Tables 35,116 give the masks | F06 gives two calls. F07 never lowers IRQ. F08 misses a late enable. `test_flags_and_interrupts` expects two calls | none |
| N3 | `dma_write` takes current r at enable | B01, RM0410 8.5.6, RM0433 15.5.6 reload the last count written | F20 starts at 4 instead of 6. After normal end a new enable alone fails | keep n off |
| N4 | `stream_create` takes both widths and leaves burst and offset bits alone | B03–B04, both 8.5.5 and 15.5.5 force these fields | F03 keeps m 4, bursts and PINCOS. Two half items can give only one write | none |
| N5 | `dma_write` stores all FCR bits, `dma_read` returns them unchanged | R03, W06–W07, RM0410 8.5.10, RM0433 15.5.10. FS is read-only, FTH and DMDIS locked while on | F36 can write FS. F10 reads empty at four. Live FTH changes | drop stored FS |
| N6 | `memory_to_peripheral` reads on demand. `peripheral_to_memory` drains each whole word | B07, L01, A05–A06, RM0410 8.3.7,13 and RM0433 15.3.8,14 give preload and thresholds | F09 sends new data. F10 writes at four. F11 reads at 1,5,9,13,17 | q up to 16 |
| N7 | `stream_create` uses M0AR and CIRC only. `dma_write` blocks both banks. `stream_notify` never switches | W03–W04, B01, H04, B008, RM0410 8.3.10,19 and RM0433 15.3.11,20 | F16 sends M then stops. F17 misses TE and stays on | none |
| N8 | `endpoint_peripheral_read` and `endpoint_peripheral_write` always use pa | Paddr, RM0410 8.3.8 and RM0433 15.3.9 give the two strides | F06 reads P four times. F13 reads P twice | none |
| N9 | `stream_create` treats DIR 2 as receive, waits for a request, leaves DMDIS and PFCTRL | B02, B08, RM0410 8.3.7, 8.5.5,10 and RM0433 15.3.8, 15.5.5,10 | F21 stays on at r 6 with no copy | none |
| N10 | `stream_requested`, `stream_create` and `stream_move` mask ch to 7 | G04, RM0410 8.3.4 table 27 and 8.5.5 give 16 channels | F26 ignores 8 and can take 0 instead | req bits 8..15 |
| N11 | `dma_write` stores H7 bits 28:25, low three select a line | W09, RM0433 15.5.5 reserves them. The DMA file comment says CHSEL reads zero on H7 | F27 reads 0x1E000000 in those bits and misses channel 0 | drop these bits |
| N12 | `dma_write` calls `athrill_dma_stop` and frees both objects. No flush or TC | D01–D04, RM0410 8.3.13–15, RM0433 15.3.14–16 | F18 lacks TC. F19 loses three bytes. F20 lacks TC too | none beyond N6 |
| N13 | `stream_create` skips threshold check | B05, RM0410 8.3.13,19 table 33 and RM0433 15.3.14,20 table 114 require FE and disable | F22 stays on, no FE or IRQ | FE |
| N14 | **memory error**: `dma_write` frees the active protocol on a write to its own CR. `athrill_dma_request` then uses it | D01, RM0410 8.3.15, RM0433 15.3.16 finish the item first | F37 uses freed memory (seen with the address sanitizer), and can crash | none at a save |

### Open

| | Code and question | X may change |
|---|---|---|
| O01 | `dma_read`, `dma_write` take short or unaligned accesses, clear ports read zero. 8.5 and 15.5 require words. Direct FS has no meaning. For writes to reserved bits keep the written bits outside N11. F02 shows the masked fields. What should invalid accesses return? | drop reserved bits |
| O02 | `dma_write` takes live masks. The EN rule bars writes, but mask fields lack the lock text. CIRC also lacks it. Use the EN rule for CIRC and the field rule for masks. M1AR lists CT = 0 without a DBM test in 8.5.9 and 15.5.9. B009 protects addresses in ordinary use | none |
| O03 | `service` stops after a pass with at least 0x40000 successes. A new high or successful enable restarts it. The file comment guards against an endless loop. Should a held line resume later? No project rule for that edge | perhaps a due call |
| O04 | `dma_request` has one bit per tuple pair, last level wins. No rule for two senders on one pair, or for a nested high and low before the next turn. RM0410 8.3.4 and RM0433 17.4.4 bar shared active use | per sender if shared |
| O05 | `stream_half` rounds down, at least one, as its comment and `test_stm32_dma.c` show. For n = 1 the code calls TC first. Neither manual gives the rounding or tie order | none |
| O06 | Short stop uses m bytes. High lanes are unspecified in 8.3.13 and 15.3.14. Use zero as in `write_packed_memory` for a short final write. No stop flush in code | none |
| O07 | `stream_error` keeps the old count even on a failed drain. Is the failed item counted? Does a fault on stop also give TC? Use the code's count for a failed drain, no TC for that item | none |
| O08 | `endpoint_memory_read` and `endpoint_memory_write` reject a > 0xFFFFFFFF before setting bus_error. Use K03–K05 for a sum past the bus, with 64-bit memory sums. No wrap rule. F34, F40 and F44 show no TE. B006 covers a refused bus access | drop past if handled |
| O09 | `stream_create` clears EN on zero count, size 3 or failed allocation. 8.5.6 and 15.5.6 only bar moves at zero. DIR 3 acts as receive. Bad alignment goes to the bus. Incomplete width groups break tables 32,113. F35 uses K03–K05 | none |
| O10 | Both generated bindings name ACK on streams 1..7, omit bit 20 on 0. RM0410 8.5.5 reserves it, RM0433 15.5.5 calls it TRBUFF. Use the manuals for valid use | none |

### Simplifications

| | What | Source |
|---|---|---|
| L1 | No bus waits, priority timing, burst moves, peripheral flow control or MDMA. PL and PFCTRL have readback only. No DME or FIFO clash | model scope, `stream_error` comment. No clock gates, cache or TRBUFF timing written nowhere until now |
| L2 | Port access stands for ack, no ack call. Held levels, scan order and no recursion on one unit | DMA file comment, ABI 1.14. See `test_stm32_dma.c` and `test_two_controllers_chained_request` |
| L3 | The channel's own half notice, clocks and cycle totals have no user here | `stream_create`, `stream_notify`, `athrill_dma_request`. `test_dma_protocol.c` uses a different channel |

## 6. Decisions

A line changes only together with F. N14 is hakoniwalab/athrill-device#310. The points that #281 does not have are in hakoniwalab/athrill-device#311. The points of hakoniwalab/athrill-device#281 about the DMA:

| Point of #281 | Decided | X may change |
|---|---|---|
| CR written while EN = 1 | bug N1 | yes, six values fewer |
| the interrupt is sent once | bug N2 | no |
| the service limit | open, O03 | perhaps |
| memory to memory, PINC | bugs N9 and N8 | no |
| an address over 32 bits | open, O08 | one bit fewer |
| two requesters on one stream and channel | open, O04: a rule for use | only if shared |
| bytes left when EN is cleared | bug N12, with TC | no |

| | Considered | Decided, and why |
|---|---|---|
| today's values | save them, or save F's | save today's, with their bugs. Version 2 when a correction changes them |
| FIFO | leave it out as a simplification, or a bug | a bug (N6): it was written nowhere that it is left out, and FS and the direct mode's first read can be seen by a program |

### Checked by running

Not yet. The part has no state function. Only N14 was run. The other expected values are worked out by hand.
