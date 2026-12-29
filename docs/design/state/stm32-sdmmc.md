# STM32 SDMMC host

Code: `src/models/stm32_sdmmc.c` (F7 and the common part), `stm32h7_sdmmc.c` (H7), `src/protocol_sd.c`.
Manuals: RM0410 Rev 5, 39 (F7), RM0433 Rev 9, 55 (H7). F and H before a section number name these manuals.
Board: `docs/spec/model-sdmmc.md` (ADV-SDMMC-B001 to B006, below B1 to B6), `items-sd.md` (ADV-SD-001 to 004)
and the two `bindings-st-stm32-sdmmc-*.md`. Numbers below have the prefix `ADV-SD-`.

One host per node. The [card](sd-card.md) owns the image, its place and the command state. Save between calls.

## 1. Parameters P

| Name | From | Meaning |
|---|---|---|
| `chip, base` | node | H7 v2 with `athrill,stm32h7-sdmmc`, else F7 v1. `reg` gives a 400h byte window |
| `rate, hz` | host, model | machine clocks per second at reset, positive. Kernel clock 48 MHz F7, 240 MHz H7 |
| `irq, active` | first interrupt, host | line and result of each `irq_is_active` call |
| `dma, D0` | resources | F7 `rx`, `tx` requests, optional `athrill,d0-gpios` on either chip |
| `card` | child at reset | `zephyr,sdmmc-disk` or none. Calls below, including failures. No image gives silence (004, B6) |
| events | machine, CPU, DMA | reset, tick, reads and writes at T. A request can lead to more accesses within the call |
| events | H7 memory | read and write results, including bytes supplied on a failed read |

T is the tick argument or host clock at access, never decreasing between resets. The card, machine, DMA, GPIO and RAM keep their own state.

## 2. Hidden state X

Save these values **today**. See section 6 for additions. Offsets and masks are hex. Register names denote words of `r`.

| Name | Type | Meaning |
|---|---|---|
| `r` | u32 per word | offsets 00..30 by 4, 3C, 40..7C by 4 except F7 48, also H7 80. Full words, even gaps |
| `flags` | u32 | held STA bits, subset of 5CE F7 or DCE H7 |
| `p` | none, read, write | host's pending data, even before the path can start |
| `due` | u64 | end clock, 0 for none |
| `permit` | bit | the protocol will let `p` through. Needed because a new command can take its place (O4) |
| `q` | F7, absent or bytes | unread RX suffix or TX prefix in order. Empty and present is possible |
| `tx` | F7, bit | last TX request, needed only because DLEN alone can leave it stale (O3) |
| `started` | H7, bit | CMDTRANS or a later DTEN write started the path |
| `seen` | H7, bit | bit 12 of the last masked status. Needed only because disabling IDMA can leave it stale (N12) |

### Conditions

| | |
|---|---|
| C01 | Reset gives zero, absent or none. A nonzero `due` implies `p` and is later than the last call's T. It can equal the machine clock before the next call |
| C02 | `p` absent implies no permit and no start. H7 can have a deadline with `started=0` after a second data command |
| C03 | F7 read pending implies no queue. A present queue with no pending command counts as RX, even after a TX stop |
| C04 | Normal blocks have DLEN positive, a multiple of 2^DBLOCKSIZE, exponent 0..14, width 1 or 4. Keep settings fixed in flight |
| C05 | F7 normal TX has at most DLEN bytes, all but the last word whole. RX loses four at a time. A change of DLEN can break the bound |
| C06 | H7 `seen` implies MASK bit 12. With a deadline it equals that bit. F7 `tx` can differ from the formula only after a length change |
| C07 | No call is open at save. Restore without sending a request, raising an IRQ, driving a pin or calling the card |

### Worked out, never saved

`[x]` is 1 if true. Bit numbers are decimal. DTEN is DCTRL bit 0, H7 CMDTRANS and CMDSTOP are CMD bits 6 and 7, IDMAEN is IDMACTRL bit 0. A flag name in a sum or a set means its bit. STA bits 0..8 in order are CCRCFAIL,
DCRCFAIL, CTIMEOUT, DTIMEOUT, TXUNDERR, RXOVERR, CMDREND, CMDSENT, DATAEND. DBCKEND is 10.
H7 adds DABORT 11, DPSMACT 12, CPSMACT 13, BUSYD0 20, BUSYD0END 21, IDMATE 27, IDMABTC 28.

```text
on       = POWER[1:0]=3 and (H7 or CLKCR[8])
div      = F7 ? (CLKCR[10] ? 1 : CLKCR[7:0]+2) : max(1,2*CLKCR[9:0])
width    = [1,4,8,1][F7 ? CLKCR[12:11] : CLKCR[15:14]]
wait     = F7 ? CMD[7:6] : CMD[9:8]             enable = CMD[F7 ? 10 : 12]
read     = DCTRL[1]                              dma_on = F7 and DCTRL[3]
n        = |q|, 0 if absent                      words = ceil(n/4)
rxq      = q present and p=none                  fill = p=write and due=0 and DCTRL[0] and not read
want_rx  = dma_on and rxq                        want_tx = dma_on and fill and n<DLEN
live F7  = rxq ? (words ? RXDAVL : RXFIFOE) | [words>=8]*RXFIFOHF : (fill and not dma_on ? 44000h : 0)
live H7  = [due!=0]*DPSMACT
STA      = flags | live                          level = STA & MASK
prior    = F7 ? level : (level & ~1000h) | (seen << 12)   between calls
cycles   = 100 + 8*DLEN/width                    delay = floor(cycles*rate/floor(hz/div))+1
```

RXDAVL is 21, RXFIFOE 19, RXFIFOHF 15. Today the product in `delay` and its sum with T must fit in u64. The code wraps, with zero meaning none.

## 3. F

The code differs from the rules of the project in many places (whole transfers, no FIFO), so both are written: **Today** and **Right**.
Use **Today** for the model, assuming successful allocation and valid storage. For F replace the affected steps by **Right**. Section 5 names each difference. Open points and simplifications apply to both.

### Today. Reset, access and lines

```text
Z01  reset : clear X, take card and rate again.  D0 wired : -> GPIO high
A01  read or write : start outside window, size other than 1,2,4 or null read result : error, stop
A02      else o := offset & ~3, s := 8*(offset & 3), m := low 8*size bits shifted left s in u32
A03      run T01 first.  Write uses v := (input << s) & m.  Read returns whole result >> s, no size mask
T01  tick or A03 : H7 run D01.  If due!=0 and T>=due run E01-E05 once before the access
T02  tick only : prior := level.  If level!=0 and not active : -> irq(true)
I01  update : rise := level & ~prior.  prior := level.  If level!=0 and (rise!=0 or not active) : -> irq(true)
I02  F7 update requests : take both want values now.  If no callback : stop.  Else in order rx,tx :
I03      if changed, store that level and -> dma(name,level).  Return from each call before the next
```

On entry use the formulas for `prior` and RX (false without a callback). Keep the actual levels during nested calls. At return save only `seen` and `tx`.
No IRQ low. Ignore IRQ and request results. A tick reports time left to `due` if set. The [runtime](runtime.md) owns tick plans.

### Today. Registers

```text
R01  34 : STA.  38 : 0.  F7 48 : words.  F7 o>=80 and rxq : P01
R02  otherwise o in r : r[o].  Else 0
V01  F7 o>=80 : P02 and stop.  38 : flags &= ~(v & (F7 ? 4005FFh : 1FE00FFFh)); I01; stop
V02  10,30,34 and F7 48 : ignore.  Else o<=80 : r[o] := (r[o] & ~m) | v.  Above 80 : ignore
V03  0C with enable after merge : K01-K05.  3C : I01.  No other effect except V04,V05
V04  F7 2C : if DTEN=0 and due!=0 : due,p,permit := 0,none,0.  Else if DTEN=1 : D01.  I02; I01
V05  H7 2C,28,50,58 : if 2C and v bit 0 and p present : started := 1
V06      if IDMAEN=0 : due := 0.  Then D01.  No I01 unless D01 starts
P01  take up to four bytes from q, low first, pad above with zeros.  If empty now : q := absent.  I02; I01
P02  if fill and (not dma_on or n<DLEN) : make q present, append low min(4,max(0,DLEN-n)) bytes of v
P03      D01; I02; I01.  Otherwise ignore the write
```

### Today. Command and data

```text
K01  F7 index 12 or H7 CMDSTOP, with p present : clear p,permit,due,started,q; set F7 DTIMEOUT or H7 DABORT
K02  G01 with CMD[5:0],ARG.  If wait=0 or 2 : CMDSENT.  Else if silence : CTIMEOUT
K03      else RESPCMD := has_index ? CMD[5:0] : 63;  RESP1..4 := all four words;  CMDREND
K04  if data offered : q := absent;  p := direction;  DCOUNT := DLEN;  H7 started := CMDTRANS;  D01
K05  F7 I02.  Both I01.  Flags add to old ones.  K04 leaves an existing due in place
D01  if p absent, due!=0 or read != (p=read) : stop
D02  F7 : need DTEN and (read or n>=DLEN).  H7 : need started, IDMAEN, IDMABASE0!=0 and DLEN!=0
D03  if ready : due := T+delay.  H7 I01 now, even if K05 will do it again
E01  take current DLEN and H7 IDMABASE0.  Start with end := DATAEND | DBCKEND
E02  read : F7 drop q.  G02 read DLEN bytes.  Failure : end := DTIMEOUT
E03      success : F7 q := bytes.  H7 -> memory.write(base0,bytes), ignore result
E04  write : H7 -> memory.read(base0,DLEN) into zeroed bytes, ignore result.  F7 use q (absent means null).  G02 write DLEN bytes
         failure : end := DCRCFAIL.  F7 drop q in either case
E05  on success only : G03, ignore its result, DCOUNT := 0.  Always clear p,permit,started,due, add end.  F7 I02.  Both I01
```

F7 TX storage starts zeroed. If DLEN grows within that space, unwritten bytes are zero. Outside it see O3.
D03 takes clock and width. E01 takes length and address. H7 uses a single memory call. F7 DMA can empty q inside E05 before the outer I01.

### SD protocol

The helper needs all four calls at reset. Its own state is `pending` (none, read, write) and `data_moved` (bit), both clear at reset.

```text
G01  if helper : -> card.command(index,arg).  Missing, failure or kind or direction out of range : silence, no data, helper unchanged
     else take kind, has_index, words and direction.  pending := direction; data_moved := 0
G02  no helper, null buffer, zero length, wrong pending or data_moved : fail without a card call
     else -> card.read(length) or card.write(bytes).  On success data_moved := 1.  Else fail
G03  need helper, pending and data_moved.  -> card.done.  On success clear both.  On failure keep both
```

G01 calls the card before checking its result. Silence from a successful call still replaces pending.
After G01 and at return use `permit = p present and pending=p and not data_moved`. Restore helper pending = `p` if permitted, else none, moved = 0.
The next data command sets both before use. A failed command leaves the gate as it was. The host never queries helper pending.

### Right. Changes to the steps above

Use card edges at multiples of `rate*div/hz` clocks from enable or divider change, rounded up. No edges while off. Settle all through T before access.
Start steps on the next edge. At a tie run data then command (O1). Tests give a reply or read start on the next edge, good checks and no busy unless stated.

```text
J01  A01 H7 : byte or half word gives a bus fault.  V02 both : ignore writes to RESP1..4
J02  H7 POWER : keep PWRCTRL if already 3 or new value 1.  DIRPOL writable only at 0, VSWITCHEN only with CPSMEN=0
J03      on entry to power 3 : wait 74 edges before use.  H7 CLKCR, DTIMER writable only with both paths idle
J04  H7 ARG, ACKTIMER and CMD index, WAITRESP, CMDTRANS, CMDSTOP writable only with CPSMEN=0
J05  H7 DLEN, DCTRL bits 12:0, IDMACTRL and size at 54 writable only with data idle
J06      bases at 58,5C : low two bits zero.  Ignore writes to the bank in use with IDMA enabled
J07  H7 CMD : clear CPSMEN on idle.  DTEN=1 blocks sending.  CMDTRANS with DLEN=0 blocks sending and clears DTEN and CPSMEN
J08  K02 : only send with on and warm-up over.  F7 CPSMEN clear cancels a command.  Leave eight idle edges between commands
J09      send for 48 edges, then G01 with index and ARG taken at start.  F7 wait 0,2 or H7 wait 0 : CMDSENT now
J10      else wait up to 64 edges for start, then take 48 edges for short or 136 for long including start
         no start : CTIMEOUT at expiry, keep old reply.  While busy show CMDACT F7 or CPSMACT H7
J11  K03 : short takes word 1, H7 clears the other three.  Long clears bit 0 of word 4.  H7 wait 2 takes short without CRC
     Bad CRC when checked : CCRCFAIL instead of CMDREND.  The card gives no CRC errors
J12  V04, K04 : F7 DTEN written 1 at idle arms data.  H7 CMDTRANS arms RX at send end, TX at good reply end
     H7 later DTEN also arms (S4).  No wait for IDMA or a nonzero base.  Arm takes the direction from DCTRL
J13      at arm load DCOUNT := DLEN, clear q and shifter.  F7 FIFOCNT := ceil(DLEN/4), subtract one per port word
J14      data active : F7 RXACT bit 13 or TXACT bit 12, H7 DPSMACT.  Use FIFO below.  At idle clear active and H7 DTEN
J15  F7 DTEN clear during data : stop data, discard queue and shifter.  H7 CMDSTOP takes effect at send end, see J24
J16  wait for read start, or for TX data and at least two edges after reply.  Consume one start edge
J17      each payload edge move width bits, subtract one from DCOUNT per whole byte.  F7 set DATAEND at zero
J18      each block of 2^DBLOCKSIZE bytes : 16 check edges and one end edge.  TX wait for good status and free D0
J19      good block : DBCKEND (B2).  Repeat from J16 if bytes left.  Last block : wait for RX queue to drain
J20      H7 set DATAEND now.  Finish data.  For CMD18/25 the card stays open until CMD12
J21  H7 missing write status start for 8 edges : DTIMEOUT.  H7 command busy : sample D0 at reply end and two edges later
J22      low : show BUSYD0 and DPSMACT until release, then BUSYD0END.  Card here always gives free D0
J23  H7 error in CMDTRANS : hold active for stop, even after ICR.  Final bad check ends at empty RX or free D0
J24  H7 stop : if normal final drain or in or past last two bits of final transfer, continue to normal end
J25      else stop new blocks.  In payload allow two more RX clocks or one last TX bit and end bit
J26      TX flush and stop IDMA.  RX put remaining bytes in FIFO, drain by IDMA or CPU.  With IDMA off require FIFORST
J27      after these steps, empty FIFO and free D0 : DABORT, idle.  FIFORST at 2C bit 13 flushes, clears on idle
```

J16 needs the offered direction for the first start. Extend G02–G03 for B2 and 003. Keep a multi-block offer through all blocks, call the card and done per block.
Take RX bytes at block start, give TX bytes at acceptance. Refusal gives DTIMEOUT or DCRCFAIL as in E02,E04. No general timer (S2). Use good status and free D0.

### Right. FIFO and IDMA

```text
Q01  depth := F7 ? 32 : 16 words.  One queue at 80+4*i, 0<=i<depth.  H7 with IDMA off : CPU as on F7
Q02  active TX : take a word if room and bytes still owed.  Active RX : give a word if present.  P01,P02 byte order
Q03  TX load up to 4 bytes into shifter when empty.  RX pack bytes, put a word in q every four or at last byte
Q04      no TX word when needed : TXUNDERR.  No RX space for a word : RXOVERR.  F7 stop, H7 J23
Q05  active TX : TXFIFOHE bit 14 if >=8 places free, TXFIFOF 16 if full, TXFIFOE 18 if empty
Q06  active RX : RXFIFOHF bit 15 if >=8 words, RXFIFOF 17 if full, RXFIFOE 19 if empty
Q07  F7 add TXDAVL 20 or RXDAVL 21 if queue nonempty in that direction.  DMAEN : request while a burst fits
         TX if space for 4 words and owed, RX when 4 words ready or final tail.  Use I02,I03 on change
M01  H7 IDMAEN : use 8 words at a time if at least 32 bytes left to move and room or data for eight
M02      final part under 32 bytes : single words as ready.  TX reads a full word, RX writes only valid bytes
         short RX : half word for two, byte for one, both in that order for three
M03      start at base 0 in single mode.  Double : start at IDMABACT bank.  Advance address by bytes moved
M04      double only : after 32*IDMABNDT bytes in a bank toggle IDMABACT, set IDMABTC, start at other base
M05      memory fault : stop access and further moves.  Set IDMATE with the next data error, DABORT or DATAEND
M06  after each port word or burst check drain and stop.  Check IRQ on each change of enabled flags
     Try service on arm, after each wire word enters or leaves q and on a new tail.  Run a ready burst within the call
```

H7 IDMACTRL bits 1,2 are IDMABMODE and IDMABACT. IDMABNDT is bits 12:5 at 54. A double buffer needs a nonzero size.
Use I01 on changes and T02 on ticks. H7 excludes hardware-only bits from IRQ. Clear by writing ones, F7 5FF or H7 18200DFF for flags with sources here.

## 4. Test specifications

Each row gives F first, then today where different. Unless stated reset, power 3, F7 CLKEN, four lines, div 4 or 10, rate 216 or 480 MHz (F7 or H7).
One edge takes 18 or 20 clocks. Start on an edge after warm-up. Use 512-byte blocks, bytes 00..FF twice, good short replies with index and H7 IDMA at 24000100h.
Clear flags between commands. `t` is the command write or last setup for D03 as named. Compare every call, including calls within a request.

### 1. As F says

| Test | Lines | Stimulus | Expected |
|---|---|---|---|
| F01 | Z01,A01–A03,J01–J03,J08 | reset with D0, bad size, past 3FF, CMD0 off. Power on, H7 write 0 then try before edge 74 | high, errors, no send. H7 stays 3, disabled for 74. Today sends even off and accepts 0 |
| F02 | A02–A03,R02,V02,J01 | ARG=11223344h, write AAh at +1, read byte there. Write 7 to RESP2 | F7 ARG 1122AA44h, raw result 1122AAh. H7 faults on both narrow calls. RESP2 stays 0. Today both as F7, RESP2=7 |
| F03 | V02–V03,K02–K05,G01,J04,J07–J11 | CMD0 wait 0, CMD8 arg 1AAh wait 1 after gap. Write ARG 7 at edge 24 | sent at 48, next send at 56, echo at 152. H7 ARG unchanged, CPSMEN clears. Today flags at writes, ARG 7, CPSMEN stays |
| F04 | K02–K03,J09–J11 | CMD2 wait 3, then CMD3, then no image CMD8. Also wait 2 with OCR | long at 184, index 63, RESP4 even. Short at 96, H7 clears upper words. Timeout at 112 keeps reply. F7 wait 2 sent, H7 short. Today long odd, H7 wait 2 sent |
| F05 | T01–T02,I01,V01,V03,R01 | mask CMDREND after CMD8, tick active then inactive, add enabled CMDSENT while active, clear both | IRQ on mask, again on inactive tick and new bit, none on clear. ICR reads 0. Today same, no low call |
| F06 | J04–J07,V05–V06 | H7 CMDTRANS with zero length, CMD8 with DTEN set, then fresh active read. Write CLKCR, DTIMER, DLEN, DCTRL, IDMACTRL, size, both bases | neither first command sent. Active controls and base 0 stay, base 1 changes, low bits zero. Today sends and stores all |
| F07 | J12–J14,Q01–Q07,I02–I03,V04 | F7 DTEN+DMAEN RX before CMD17. Hold off service until 8 words then take 4 | count 128 at arm, RXACT, request at 8, then low at 4 (O2). Today count 0 until end, then 128, request until empty |
| F08 | D01–D03,E01–E03,E05,P01,R01,J16–J20 | F7 CMD17 as F07, no DMA, keep last word | first 03020100h at edge 105, DATAEND at 1121, DBCKEND at 1138, RXACT until drain. Today at t+20233 both, STA 208540h, count 128, after last 540h |
| F09 | P02–P03,V04,D01–D03,E04–E05,J12–J20 | F7 CMD24 then DTEN, write 128 words. Also repeat with DMA and stream ready | first word can start TX. Today CPU STA 44040h while filling, DMA requests high then low, deadline from last word, one write then done |
| F10 | T01,E01–E05,J12–J20,M01–M03,M06 | H7 CMD17 then CMD24. Change first RAM word after its fetch, before end of write | RX arm at 48, TX at 96. First RX burst at 161, 16 bursts, end at 1138. Today one call at t+22481, TX sees late RAM |
| F11 | V05–V06,D01–D03,J07,J12,Q01–Q04 | H7 CMD17 without CMDTRANS then DTEN. Repeat with CMDTRANS, no IDMA, read FIFO | first starts at DTEN by S4, DTEN clears at end. Second gives 03020100h. Today first needs IDMA and keeps DTEN, second sits idle, port reads stored word |
| F12 | J05–J06,M01–M04,M06 | H7 double RX, IDMABNDT=1, 32 bytes each, change inactive base | first 8 words to old base 0, next 8 to new base 1, toggle each, 16 switches, IDMABTC. Today 512 at base 0, no switch |
| F13 | M01–M06,J23–J27 | H7 fail second TX fetch. Separately fail final RX store. In a third run stop a read with 3 bytes left in q | stop moves, IDMATE with error or end. Tail half word then byte. Today ignores fault, can give DATAEND, no tail on stop |
| F14 | G01–G03,E02–E05,J23 | refuse read, then write. Also refuse done, fail command, use no child and invalid reply | DTIMEOUT, DCRCFAIL, neither with end. Today keeps DCOUNT, no done on failed move. Refused done still gives 540h end bits. Bad command or no child gives silence |
| F15 | K01,J15,J24–J27 | CMD12 during second block, RX then TX. H7 with and without IDMA. Repeat in final drain | H7 abort after send and cleanup, CPU reset needed without IDMA. Final drain normal. Today immediate DABORT or F7 DTIMEOUT if pending, no move |
| F16 | V04,I02–I03,R01,P01,J15 | F7 clear DTEN on scheduled TX with DMA, read FIFO | no RX. Today RX request, RXDAVL, original TX bytes. Clear during fill before schedule instead : pending stays, rearm resumes |
| F17 | V02,V04–V06,D01–D03,I01–I03 | F7 shrink DLEN to filled length, then rewrite DCTRL. H7 clear IDMAEN with MASK bit 12 set, reenable before tick with IRQ active | F7 stays high until DCTRL (O3). H7 ignores both writes. Today H7 cancels then starts afresh, I01 sees no rise, unlike after a tick in between |
| F18 | G01–G02,K04–K05,E02,E04 | CMD13 during read or write. Separately replace CMD17 by CMD17 at new address | today CMD13 removes permit, no card data call, DTIMEOUT or DCRCFAIL. Replacement uses second address, first deadline |
| F19 | J13–J20,G02–G03 | CMD25 for 1024 bytes, CMD12, CMD18 for 1024, CMD12. Different blocks, clear DBCKEND between | two 512-byte moves and ends per direction, DATAEND once, same data in order. Today one 1024-byte call and one DBCKEND |
| F20 | A02–A03,R01–R02,P01–P03 | F7 5 bytes, read at 84 then byte at FC. Repeat at 100, and narrow TX. H7 80 then 84 idle | 03020100h then 04h. Today 100 aliases too, narrow still takes up to four. TX byte 33h at 81 gives 00 33 00 00. H7 80 stored, 84 zero |
| F21 | J16–J23,Q03–Q06 | one TX word then starve, RX full then one more word, H7 no status for 8 edges or D0 low at second sample | TXUNDERR, RXOVERR, DTIMEOUT, or BUSYD0 then BUSYD0END at release. Today no such wire inputs, no FIFO limits |
| F22 | T01,D03,E01–E05 | use test fixture rates, F7 div 3 then H7 div 10, 512 bytes on 4 lines. Check at delay−1 then delay | today 1124 cycles, F7 15174 then 15175, H7 22480 then 22481. No end then end. F7 bypass gives 5059, reset clocks 37765 F7 and 8393 H7 |
| F23 | V02–V06,D01–D03,T01,I01 | wrong direction then correct, H7 base zero then set, F7 8-byte read at div 2 width 1. Tick late or read STA at due | today no start until ready, F7 1477 clocks. Finish before access, once only. H7 CMDTRANS start raises twice if active reads false and MASK=1000h |
| F24 | G01–G03 | helper alone, fail read then retry, repeat move, fail done then retry, command without data | only first success moves, failed done keeps both, retry clears. New command replaces pending. Zero length, null and wrong direction fail before card call |
| F25 | V02–V04,P02–P03,R01,I02–I03 | F7 CPU TX with DLEN 8, shrink to zero before first port write, then clear DTEN. Repeat with no DMA callback | today q present empty, RXFIFOE, first port read returns 0 and drops q. No callback means no requests |

### 2. Goes on the same

Restore the other parts too. Compare X, read results, card and memory calls, requests and IRQs in order and at their clocks.

| Test | Moment | Next |
|---|---|---|
| S01 | F04 after long reply, F05 after mask, F06 with both bases nonzero | read every word, tick and clear |
| S02 | F08 one clock before end, then after one port read | one finish, then 07060504h |
| S03 | F09 after one TX word, then after last | rest of queue, one write at due |
| S04 | F11 after command before DTEN, F23 with base zero | no move until the missing setup |
| S05 | F17 after shrink or disable, before any tick | TX falls, or H7 restarts without a new IRQ |
| S06 | F18 after CMD13, before due | error without a data call |
| S07 | F16 after stop, then after first drain word | RX still sees TX bytes |
| S08 | F22 after deadline set, change divider and tick late | original end, no second move |

### 3. Nothing too much

| Leave out alone | At | Difference |
|---|---|---|
| `r`, one word at a time | S01, write a distinct nonzero word to each writable slot, use CMD2 for 10 and 14..20, CMD17 for 30 | read the slot. Use idle writes for gaps, CPSMEN clear for the CMD probe |
| `flags` | S01 with CMDREND set | STA and IRQ |
| `p`, `due` | S02 before end | lost move or no finish at due. On H7, losing due can also start a new wait |
| `permit` | S02 before end | DTIMEOUT instead of data |
| `q` | S02 after read, S03 in fill, F25 after stop | missing word, TX prefix or RXFIFOE |
| `tx` | S05 F7 | no falling request at DCTRL |
| `started` | S04 H7 with zero base and CMDTRANS | no start when base arrives |
| `seen` | S05 H7 | extra IRQ at reenable |
| helper `pending`, `data_moved` alone | F24 after failed done | done retry refused or duplicate read allowed. Standalone helper only |

### 4. Survives broken values

Check lengths before adding four, allocating or copying. Reject a bad direction or a queue too large for its storage. F7 needs space for live bytes and DLEN+4.
Try growth after one word, 0xFFFFFFFC, a failed allocation and short TX at finish. A restore check alone cannot guard later writes (O3).

## 5. Comparison with the code

`Sdmmc`, `SdmmcType`, `H7Sdmmc`, `Stm32SdmmcHost` and `AthrillSdProtocol`. The host files have separate functions with the same names.

| Member | Class | Meaning |
|---|---|---|
| `base, h7, has_d0, d0.value, f7.resources, f7.context` | P | create and connect. H7 uses only resources and context in f7 |
| `h7_half, host.target_ops, host.target, host.irq.value, rate.hz` | P | chosen half, host and clock. The unused half is not state |
| `protocol, ops, context` | P | make at reset, bind the same card. The pointer values do not matter |
| `regs` | X | `r` by offset divided by four. Other slots are zero (`f7_write`, `stm32h7_sdmmc_write`) |
| `sta, pending, done_at` | X | `flags, p, due` on both hosts |
| `now` | worked out | use T at entry. `advance_to` takes max(old,T) before any use. Restoring at machine time or zero gives the same next T |
| F7 `fifo, fifo_len, fifo_pos` | X | `q` including presence. Keep only [pos,len), restore pos=0, len=n. The old prefix is dead |
| F7 `rx_request` | worked out | callback present and want_rx. Every change goes through `update_requests` |
| F7 `tx_request` | X | `tx`, even after DLEN alone changes. Always zero without a callback |
| H7 `started` | X | same name. Even with CMDTRANS clear, DTEN can have started it |
| F7 `asserted` | worked out | level. Every change ends in `update_interrupt` or `f7_tick` |
| H7 `asserted` | X | only `seen`, rest from prior. V06 can skip the update |
| helper `pending, data_moved` | X | G01–G03 for the helper itself. Here only `permit` survives as state, by the formula after G03 |
| `sdmmc_mmio`, model table | not state | constants. Local response and memory buffers die within the call |
| none | missing | command time, counters and FIFO steps, second bank progress and faults, see section 6 |

### Was missing in F

| Lines | Change |
|---|---|
| J01–J07 | H7 word access applies to all registers. DTEN blocks commands, is for data without a command and clears on completion. Zero length also clears CPSMEN. H 55.10, 55.10.4, 8, 9 |
| J11,J13 | RESP4 bit 0 is always clear on both. F7 FIFOCNT loads on DTEN at idle, not at the reply. F 39.8.6,14 and H table 483 |
| J21–J23 | H7 timer starts two clocks after the read command or block end, not at arm. Final bad TX waits for release. H 55.5.4, table 472. Only the fixed status limit applies here |
| G01–G03,I01–I03 | Separate card permit, IRQ reassertion and DMA calls within calls. The card supplies no wire events. Both bindings store DTIMER only |
| D03,E01 | F7 bypass uses the kernel clock. The kernel rates are fixed. The current deadline uses a whole transfer, with the extra clock in `transfer_clocks` |

### Existing bugs

`test_stm32_sdmmc.c` and `test_sdmmc_errors.c` use immediate commands with power and clock controls at reset. The tests here are by reading and calculation.
At four lines the fixtures check F7 at 15188 and H7 at 22500. Both are late (F22). F7 div 3 uses CLKDIV=1, outside the even values in F 39.8.2.

| | Code | F and source | What a program sees | X may change |
|---|---|---|---|---|
| N1 | both `command` paths ignore power and clock | J08, F 39.3.1, 39.8.1–2, H 55.6.7, B1 | F01 sends while off | yes, warm-up |
| N2 | both `command` answer on write | J08–J10, F 39.3.1 tables 257–260, H 55.5.4 tables 464–470, model Timing | F03–04 no active time, gap or 64-clock wait | yes, command |
| N3 | both write paths store RESP words, both `command` pass odd RESP4 | J01,J11, F 39.8.6 table 287, H 55.10.6 table 483 | F02, F04. Card CID and CSD end in 1 | no |
| N4 | H7 `command` treats wait 2 as none, `stm32h7_sdmmc_write` keeps CPSMEN | J07,J11, H 55.10.4 | F04 CMDSENT, no OCR. A later write with enable still set sends again | no |
| N5 | H7 `stm32h7_sdmmc_write` accepts narrow writes and all stores, `sdmmc_read` accepts narrow reads | J01–J06, H 55.10, 55.10.1–4,7–9,14–18 | F02,F06 no fault, active writes change settings, power can turn off | no |
| N6 | H7 `command` sends with DTEN or zero DLEN and CMDTRANS. `stm32h7_sdmmc_write` keeps DTEN | J07,J14, H 55.10.4,8,9 | F06 sends, F11 DTEN stays set | no |
| N7 | F7 `command`, `f7_read`, `status` count only queued words, omit active and full flags | J12–J14,Q05–Q07, F 39.8.10–11,14 and tables 263–264 | F07 count 0 at arm, F08 no RXACT, F09 no TXDAVL | yes, count and phase |
| N8 | F7 `fifo_write_mode`, `dma_write_mode`, `finish` stage the whole transfer | Q01–Q07, F 39.3.1–2, 39.8.15, B3 | F07–09 no service during RX, TX takes 128 words at once. No overrun or underrun | yes, FIFO |
| N9 | both `finish` use one move and one pair of end flags | J17–J20, B2, 003, F table 262, H table 472 for DATAEND | F19 misses the first block end. F08 sets both together | yes, block progress |
| N10 | F7 `f7_write` leaves scheduled TX in RX | J15, F 39.3.1 receive FIFO and table 264 | F16 reads bytes never received, can trigger DMA | no |
| N11 | H7 `try_start` requires IDMA and nonzero base, `stm32h7_sdmmc_read/write` have no FIFO | J12–J14,Q01–Q06, H 55.5.4–5 table 474, 55.10.19 | F11 no active path or CPU data. F23 zero base stalls even with a valid address there | yes, FIFO |
| N12 | H7 `stm32h7_sdmmc_write` lets IDMAEN stop and restart an active path, skips IRQ update | J05, H 55.10.15 | F17 new deadline, lost rise. Same for live DLEN or active base changes in N5 | yes, drop seen |
| N13 | H7 `finish` uses base 0 only, ignores memory result | M01–M05, H 55.5.6, 55.10.15–18 | F12–13 wrong bank, no toggle, silent loss or bad write, no IDMATE | yes, bank and fault |
| N14 | H7 `command` drops pending data at once, `finish` clears path on error | J23–J27, H 55.5.4 tables 472–473, 55.6.2 | F14–15 no wait for stop, no RX tail or reset, early DABORT | yes, stop and error |

### Open

| | Case | Decision for now |
|---|---|---|
| O1 | command overlap, gap writes, sampling ARG and D0, partial word at stop, new clock phase and tied edges | use the steps above. The card supplies no bit times. F7 short unused words take the card's zeros. F7 CMD12 alone gives immediate DTIMEOUT on pending data as in `command` (#114) |
| O2 | F7 burst and flag timing, H7 TX start | F 39.3.2 gives four beats, tables 263–264 give eight for half flags. Use four and drain the tail. H 55.5.4 gives both one word and full or all data. Use one. H7 idle FIFO flags follow the code |
| O3 | F7 notes 1,5,6 and H7 note 3. Live length changes, reserved bits, allocation failure | F7 DLEN alone does not retry or refresh TX. Shrink to 0 before a CPU FIFO write to get a present empty q. F7 allocates DLEN+4 at first TX write or at RX finish. Growth beyond that or wrap can corrupt memory. Allocation failure can crash TX on either chip. No defined result then (hakoniwalab/athrill-device#278). H7 active writes are N5 and N12 |
| O4 | F7 notes 3,4 and H7 note 2. CMD13 or another data command before end | use G01,K04,K05. No clear rule for replacing a live move in this helper. The old deadline survives, even if H7 started goes low. Keep permit |
| O5 | F7 note 8. Narrow FIFO, gap words, ICR reads, reserved bits, H7 ID and version | use A02–A03,R01–R02,V01–V02. F 39.8.15 gives word ports but no narrow result. H7 narrow accesses are N5. Outside named fields software must keep reserved bits at reset |
| O6 | H7 DBCKEND, base protection, partial last bank and IDMATE IRQ | B2 wins over H table 472 and 55.10.11 on block ends. Use 55.5.6 for base protection, toggle only full banks, omit bit 27 from MASK for IRQ as in 55.10.13 despite table 482 |
| O7 | F7 note 7, both `finish` calls ignore failed done | no fault rule. The board's `card_transfer_done` always returns success. No difference here. Even with a test card the helper fields are dead after E05 |

### Simplifications

| | What | Source |
|---|---|---|
| S1 | No MMC, SDIO, stream, read wait, boot, voltage switch, card detect or write protect. Other control bits stored only. No feedback, DDR, flow control or power save | model scope and bindings. Stream and extra command modes written nowhere until now |
| S2 | DTIMER stored, no wire faults, CRC generator, R1b busy or status bits. A failed card call stands for a data error | bindings, F7 file header, both `finish` comments. Fixed H7 status limit has no missing token here |
| S3 | One deadline with 100 extra edges. No clock crossing or write spacing. F7 TX data comes in early, RX arrives at end. H7 IDMA uses one call at end. No MDMA or RCC input | both file headers and `transfer_clocks`. The parts with visible differences are N2, N8, N9 and N13. MDMA and RCC written nowhere until now |
| S4 | H7 also accepts later DTEN on an SD command, despite H 55.10.9. D0 driven high if wired. No explicit low IRQ, host checks active | H7 `command` comment and `test_idma_blocks`, F7 header and both tick functions |

## 6. Decisions

Use B1–B5 and the manuals for the supported paths, the bindings for stored fields. Keep later H7 DTEN for the second driver order in the tests.

A line changes only together with F. The points of hakoniwalab/athrill-device#281 about the SDMMC:

| Point of #281 | Decided | X may change |
|---|---|---|
| F7: DTEN cleared during a write leaves the FIFO | bug N10 | no |
| CMD13 during a transfer ends it as an error | open, O4 | yes, if `permit` goes |
| a second data command ends at the first one's time | open, O4 | no |
| F7: only DLEN made smaller does not start the write | open, O3 | yes, if `tx` is worked out |
| a refused `transfer_done` | no difference, O7: the card never refuses | no |
| F7: a short FIFO access moves on by 4 | open, O5 | no |
| H7: a failed access of the IDMA ends with DATAEND | bug N13 | yes |
| H7: DLEN and IDMABASE0 are read at the end | bug N5: writes during a transfer have to be ignored | no |
| H7: IDMAEN cleared and set again starts from the beginning | bug N12 | yes |

The buffer that is too small after DLEN grew is hakoniwalab/athrill-device#278. The other points are in hakoniwalab/athrill-device#312.

### What a correction adds to X

| | Added |
|---|---|
| N1–N2 | phase within a card clock, warm-up, command step, edges left, sent index and ARG, reply in hand, idle gap |
| N7–N9,N11,N14 | data step, bits left, shifter, block bytes and offset, check or stop time, offer and error hold, F7 remaining words, H7 queue |
| N12–N13 | bank offset and fault pending or stopped. With protected settings and live updates, `seen` and `tx` can be worked out |

Save the current values first. Change the version and refuse older files when a fix needs new values.

### Checked by running

Not yet. The part has no state function. The expected values are worked out by hand.
