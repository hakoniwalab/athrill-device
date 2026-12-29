# AM1808 McASP0
Numbers below have the prefix ADV-MCASP-. Code is in `src/models/am1808_mcasp.c` (bare
line numbers), `am1808_serial.h`, the calls in `am1808_pruss.c`, `src/protocol_uart.c`
and `src/channel.c`. Manual references are to SPRUH82C. See also SPRS653E 3.7.15,
tables 6-6, 6-49, 6-50 and figures 6-30, 6-31. UART rules are ADV-UART-003 to 005
(`docs/spec/items-uart.md:10-12`). Board links are in `boards/ti-am1808/am1808.dtsi:21-25,241-247`,
`boards/lego-ev3/ev3.dts:122-139` and its README lines 158-162.

A word can end halfway through a byte. Use F for test 1 and K for tests 2 and 3. X is for today’s model.
## 1. Parameters P
| Name | From | Meaning |
|---|---|---|
| A,H | clocks | AUXCLK 24000000 Hz on EV3, machine clocks per second. Positive, with products and times fitting u64. Never advance to ∞ = 2^64−1 |
| i,d | chip | pin 0..15, direction X sends, R takes |
| tx,rx | `athrill,axr` | up to 8 disjoint pairs in attach order. Port 3 uses 4,2 and port 4 uses 3,1 |
| gate | board | low enables the path from the brick to pin 5. Pin 6 carries the reply. See D2 |
| baud0 | `current-speed` | default 2400. Use 1..min(H,2^31−1), 8N1. Kit 4.4 gives 2400..230000 on these ports |
| events | CPU, PRU, machine | register access, reset, advance, tick, link to PRUSS |
| events | child | offer byte, change baud, return success or failure, any calls made during delivery |

Use internal clocks and sync, burst or 2..32 slots. No DMA link. See schematic sheets 2 and 4 and Kit 4.4.
## 2. Hidden state X
| Name | Type | Range | Meaning |
|---|---|---|---|
| reg | u32 words | offsets 0..0x2FFC by 4 | all stored words, including spare storage. Fields below are parts of reg |
| flags | u8 per d | bits 0,1,4,5,6,7 | STAT latches, including the code's burst sync fault |
| ready | u16 per d | subset of active | individual empty X or full R buffers |
| pins | u16 | 0..65535 | serial drive held across edges, even under GPIO |
| warnings | bits | 1,2,4,8 | settings already reported |
| run | per d | off or (w,m,l,D) | latched width, slots, delay, divider. D=0 means off |
| slot,bit | per d | 0..max(1,m)−1, 0..w+delay−1 | next slot and bit including lead-in |
| cursor | per d | 0..16 | next DMA search starts here |
| edge | per d | exact time | first unprocessed edge, including any skipped bits. Retain the clock origin for the code arithmetic |
| skip | per d | 0..31 | number of bits deferred before the next call |
| shift | u32 per pin and d | bits in the slot | X word and R prefix, in code order |
| baud | u32 per child | 1..min(H,2^31−1) | current rate, shared with UART helper |
| q | sequence per child | 0..64 records (start,rate,byte) | scheduled replies including the one on the wire and any spent records still in the queue |
| take | per child | none or (start,rate,j,data) | falling edge, rate then, next sample 0..9, bits taken |
| freeX | clock per child | u64 | UART time free for sending to the child. Needed for the helper's completion time and overflow refusal |
### Conditions
| | |
|---|---|
| C01 | reg includes GBLCTL, GPIO, role, cfg, flags and both sets of buffers. Keep XBUF as written and RBUF as formatted by the code. No second copy of flags |
| C02 | ready need not agree with DATA. A STAT write can clear DATA alone. Do not infer cursor from ready after a slot boundary or a change of port |
| C03 | When off, slot, bit, cursor and skip are 0 at stop. A subsequent DMA access can move cursor. Ignore stale w,m,l,edge and shift then |
| C04 | While running, bit+skip < w+delay. With skip > 0, bit ≥ delay. Keep a separate exact edge even with a shared divider. Keep the divider across later control writes |
| C05 | In ordinary use only unfinished shift bits count. Keep the code's word if FMT or TDM can change mid-slot. A disabled slot made active halfway through can use an old shift |
| C06 | q is in order, end = start+frame(rate), no overlap. Expiry is lazy. A spent entry can still prevent skipping. take holds its old rate through a baud change |
| C07 | A snapshot is between calls. No UART helper item remains in either FIFO. The caller supplies the clock of each new access. See K01 for a lazy clock |
### Worked out, never saved
Offsets are hex. For X add 40 to R offsets 60..8C. Use 24.1.1 to 43 and tables 24-7, 8.

```text
g[d] = GBLCTL(44) >> (X ? 8 : 0) & 31
role[i] = reg[180+4i] & 15;  active[d] = pins with role&3 = (X ? 1 : 2)
idle = role bits 3:2 = 0,2,3 : free, low, high
cfg = MASK,FMT,AFS,ACLK,AHCLK,TDM,INTCTL at 64..7C in order
w = 2*(1+FMT bits 7:4)       legal 8,12,16,20,24,28,32
l = FMT bits 17:16           0,1,2
m = AFS bits 15:7            0 or 2..32;  n = max(1,m)
delay = slot = 0 ? l : 0;  live(s) = TDM bit s;  next = (slot+1) mod n
port = FMT bit 3 ? named : 2000;  r = 4*(FMT & 7)
D = (1+AHCLK bits 11:0)*(1+ACLK bits 4:0) with both dividers released
step = D*H/A;  edge(k) = ceil(e+k*step) from exact first edge e
sync width = AFS bit 4 ? w : 1;  active level = not AFS bit 0
fill(v) = FMT bits 14:13 = 0,1,2 : 0,1,v bit (FMT bits 12:8)
mask(v) = (v & MASK) | (fill(v) ? ~MASK : 0)     32 bits
rev(v) = FMT bit 15 ? reverse 32 bits : v
out(v) = rev(rotate_right(mask(v),r))
raw = sum of wire bit j times 2^(32-w+j), j = 0..w-1
read(v) = mask(rotate_right(rev(v),r))
STAT = flags | (slot even ? 8 : 0) | (flags & 0x87 ? 0x100 : 0)
sources = (flags & 0x37) | ((flags & 64)<<1) | ((flags & 128)>>4)
irq = any d with (sources[d] & INTCTL[d]) != 0
SRCTL[i] = role[i] | (ready[X][i]<<4) | (ready[R][i]<<5)
frame(b) = ceil(10*H/b);  sample(j) = take.start + ceil((2*j+1)*H/(2*take.rate))
U(v,j) = j=0 ? 0 : j=9 ? 1 : v bit (j-1)
put(j) = start + ceil(j*H/rate) for j=0..10
```

Use AHCLK bit 15, ACLK bit 5 and AFS bit 1 for internal sources. With ACLKX bit 6
clear, R shares X sync and inverted clock. Match frame length, mode and width. With
it set, R runs apart. Bit 7 selects falling for X and rising for R when set, opposite
when clear. Shared R ignores CLKRP (24.0.21.1.5, tables 24-25, 37). For the code
use K03-K06 instead. Format follows 24.0.21.4, tables 24-4, 5, 22, 34 and figures 24-19,
20, 29, 30. Bits outside the supplied word have no defined data here.
## 3. F
### Reset and access
```text
Z01  reset : clear reg, flags, roles, ready, run, position, cursor, shift and pending work
Z02          ACLKR := 0x20; ACLKX := 0x60; AHCLK both := 0x8000; SLOT R := 0, X := 0x17F
Z03          release drives;  -> irq(0) if changed
Z04  machine reset : also clear q and take, set freeX := 0;  keep baud and warnings
V01  read 00 : -> 0x44300A02;  read 44 : -> recognized g[X]<<8 | g[R]
V02  read 60 or A0 : -> both halves with pending writes visible
V03  read 10,14,18 : -> PFUNC,PDIR,PDOUT respectively;  1C : -> actual pin levels
V04  read SRCTL, SLOT, STAT : -> as above;  read cfg : -> stored fields;  EVTCTL : -> 0
V05  write 10,14,18 : replace addressed value with v & 0xFE00FFFF
V06  write 1C : PDOUT |= v & 0xFE00FFFF;  write 20 : PDOUT &= ~v
V07  write SRCTL[i] : role[i] := v & 15;  clear ready for any role left
V08  write cfg : replace fields within 24.1.1;  ignore writes to REV and SLOT
V09  write STAT : clear bits v & 0xF7;  a simultaneous set wins;  I03
V10  write 44 : request both halves;  60 : R only;  A0 : X only
V11      take the addressed five bits into pending g;  recognize by G
```

Masks of cfg in order are 0xFFFFFFFF, 0x3FFFF, 0xFF93, 0xBF (X 0xFF), 0xCFFF,
0xFFFFFFFF, 0xBF. PDOUT holds even for inputs. Use aligned words. For a byte or half
word within one word, read the whole word with its effects and extract the addressed
bytes, or write only those lanes. EVTCTL bit 0 stays zero (tables 24-32, 44).
### Release, service and data
```text
G01  recognition : g := pending g;  forget the request
G02  bit 1 rises : start high divider;  bit 0 rises : use bit divider
G03  bit 0 clear : pass input;  bit 1 clear : hold high divider
G04  bit 2 clear : clear serializers and ready for d
G05  bit 2 rises : X ready := active[X];  request X data;  R ready := 0 on R release
G06  bit 3 clear : wait for sync, X uses idle;  clear zero on X reset
G07  bit 3 rises : arm slot 0;  X with slot 0 active : preload by B01-B03
G08  bit 4 clear : hold frame generator;  rises : enable sync;  with bits 2,3 set start by F
P01  X write or R read : wrong port : ignore, read gives 0 (O4)
P02  named : i := (offset - (X ? 0x200 : 0x280))/4
P03  2000 : take lowest active pin ≥ cursor;  cursor := i+1
P04      none : cursor := 16;  set DMA error;  read gives 0;  stop
P05  X : XBUF[i] := out(v);  ready[X][i] := 0
P06  R : b := read(RBUF[i]);  ready[R][i] := 0;  -> b
P07  all served : clear DATA and LAST (O4)
B01  load X : any X ready : set underrun;  zero := 1
B02      shift[i] := zero ? 0 : low w bits of XBUF[i] for each X
B03      ready[X] := active[X]
B04  finish R : any R ready : set overrun
B05      RBUF[i] := raw from the bits taken;  ready[R] := active[R]
B06      request R data;  slot = n-1 : set RLAST
```

Poll 44 after each release. Typical wait is two bit and two bus clocks (24.0.21.1.2
to 4). Clear STAT before G05, fill X before G07. Table 24-17 gives the immediate
load. Inactive slot 0 is a special case (O2). Buffer rules are in 24.0.21.3 and 6.
### Frame and bit edges
```text
F01  burst : wait for prior slot end and all buffers served, or first preload (O5)
F02  sync : set STAFRM;  drive sync for its width
F03  first sync or burst : wait l bit times before first data
F04  later TDM sync : keep the old word in progress until it ends
T01  slot start : cursor := 0;  report slot;  inactive : idle X, no R transfer
T02      active X : use preload once, else B01-B03
T03      active R : start empty prefixes
T04      TDM X and live(next) : request X data;  next = n-1 : set XLAST
T05  active X bit : drive bit j of shift, j = 0..w-1
T06  active R bit : take pin level into raw, in wire order
T07  last active R bit : B04-B06
T08  last bit : slot := next;  burst : wait by F01
T09  burst X : request next word at T02 (O2)
T10  advance exact edge by step, including through waits
```

Sync repeats every n*w bits in TDM. It precedes slot 0 by l bits, even when these
overlap the last slot. An inactive slot can request the next word. See 24.0.21.2,
figures 24-23 to 26 and 24.0.21.5.1-2. LAST names the word requested or received.
### Requests and pins
```text
I01  request data : set DATA;  -> one AXEVT or AREVT even if already set
I02  first enabled source for d : -> request;  while outstanding : hold further requests
I03  write STAT for d : service it;  still enabled and active : -> new request
I04  shared line : -> irq(irq) on change (O6)
J01  GPIO output : PDOUT;  GPIO input : outside level
J02  serial X inactive or held in reset : idle;  free pin : outside level
J03  pin or gate change : partner sees tx if enabled, else high;  fall : U01
```

24.0.21.5.5 gives separate requests. The combined line is IRQ 54 and PRUSS event
31 (SPRUH82C pp. 343 and interrupt list, SPRS653E table 6-6). DMA events are
channels 0 R, 1 X (table 24-6). Allow up to five system clocks at the boundary.
### Partner
```text
U01  tx falls and take empty : take := (T,baud,0,0)
U02  sample(0) high : drop take;  low : j := 1
U03  sample(j), j=1..8 : data bit j-1 := tx;  j += 1
U04  sample(9) low : drop take;  high : valid stop
U05  at start+frame(rate) : deliver byte once to child;  drop take
U06  child offers v : trim expired q;  full : refuse;  else append (max(T,last end),baud,v)
U07  change rate : reject outside range;  else baud := new rate for later offers and starts
U08  rx at T : for first unexpired frame covering T use U(v,floor((T-start)*rate/H));  else high
U09  break from child : hold rx low through break, then release (D2)
```

Use the rate at the start of a received character. A queued reply keeps its rate
at offer. Directions are independent. The kit gives a break of at least 500 ms
and a speed change after ACK. U05 uses ADV-UART-003 and 004 for the delivery time.
### K: code rules for tests 2 and 3
```text
K01  CPU access or offer : sync through T. With PRUSS use pruss_time. PRU access uses that time
K02  advance : while earliest due <= T, set now to due, sample children in order, then R then X
     at that clock. End with now := T, with PRUSS at the last due until the next access.
     PRUSS takes serial before either core on a tie
K03  G and role writes take effect at once. Recompute active both ways. If bits 2,3,4 not all set
     or active empty : stop, clear slot,bit,cursor,D;  X sets idle pins for active or changed
K04  otherwise if D=0 : latch w,m,l,D and start := now, edge := 0 in half AUXCLK units
     use X clock for shared R, g bits 0,1 clear give factors 1. Bad format or external source : warn, stop
K05  schedule if running, no due, and not (burst and DATA). If edge <= clock, choose first
     strictly later multiple of 2D for X or odd multiple of D for R. clock := floor((now-start)*2A/H)
K06  due := start+ceil((edge+2D*skip)*H/(2A));  no due if stopped or burst at bit 0 with DATA. Next := min of
     both dues and take samples. Tick gives deadline and next-now, or NONE with PRUSS
K07  at due apply skip first. At bit=delay in a live slot : begin, cursor := 0;  slot 0 : set frame
     X : check ready for fault, format current XBUF into shift, set all X ready and DATA
     R : clear shift. No preload at G07, only check X ready for fault
K08  live bit j := bit-delay, reversed to w-1-j for FMT bit 15. X drives shift bit j,
     R ORs pin bit into shift bit j. X lead-in or inactive : idle. Drive calls J below
K09  bit += 1; edge += 2D. At w+delay : live R checks overrun, stores mask(rotate_right(shift,r))
     and sets ready and DATA. Burst with ready sets sync fault. Wrap to slot 0 with live
     and ready sets LAST. Reset bit, advance slot, drop due and schedule by K05
K10  before next bit set skip := 0. If live, past lead-in and at least two bits remain,
     skip all but last if X past first bit and all remaining levels equal pins, or R has
     no active output, no queued child, and is past first bit or (named and (slot != 0 or frame set))
K11  apply k skipped : R at first bit begins by K07, then OR k ones at their bit positions.
     Both : edge += 2D*k; bit += k; skip -= k
K12  flush : if skip, apply min(skip,max(0,1+floor((clock-edge)/(2D)))) then set skip := 0
     and recompute due. Before write below 1C0 except STAT flush both. RSTAT bit 6 clear and offer flush R
K13  J : output = PFUNC ? PDOUT : pins;  input = high on AXR except child rx by U08, else 0
     trim expired entries when rx input is sampled. Idle low only for DISMOD=2. No gate here
K14  drive after G, SRCTL, GPIO or X bit : test falling tx by U01. PDIN and R samples use J
K15  ready set : DATA := 1 if any, else clear DATA and LAST. Service clears one ready,
     only on last clear both flags. STAT clear alone leaves ready. Recheck irq on each change
K16  U04 high : call child now with byte, using helper end := max(start,freeX)+frame(baud).
     On success freeX := end. On failure leave freeX. No pending stop. Offer uses U06
     with cap 64, reject overflow of end. Baud change does not sync
K17  reset : zero all registers, pins := 0xFFFF, now := 0;  peer levels high, close and
     reopen helpers at 0. Keep warnings and baud. IRQ follows K15
K18  warn once per bit : 1 format or mode, 2 external clock or sync, 4 reserved role,
     8 nonzero write result at 48,4C,50,1000,1008. Keep ordinary stored words even in gaps
```

In K03 bit 2 clear clears ready. On its rise set all X ready, clear R ready. Adding
pins adds their X ready bits or clears all R ready bits. Removed pins lose ready.
In K10 the first data bit itself can be skipped only for R. For X compare the
remaining bit mask with the held pins, including the last bit. In K12 a write of
1 to RSTAT bit 6 clears that flag. In K15 use the OR level at each call to
`interrupt`. In K16 the helper pushes and pops one byte before calling the receiver.
A child callback can offer a reply before the helper reports completion. It syncs through the T of the
call from outside, so after a late tick the reply starts at the tick.
## 4. Test specifications
Use H=A=24 MHz, D=24, separate clocks, 8 bits, no delay, two active slots,
X on 3,4 and R on 1,2, matching PDIR, named buffers, MASK=0xFF, XROT=0,
RROT=6. Use low bit first. Start X at 24 and R at 12 after release at 0.
Use internal sources and poll releases in order. Test 1 counts bit times from
first sync unless given clocks. Supply the wire bits at the sample edges.
### 1. As F says
| Test | Lines | Stimulus | Expected |
|---|---|---|---|
| F01 | Z01-Z04,V01-V04,V08 | reset, read REV, 44, clocks, SLOT, EVTCTL. Write REV, SLOT | 44300A02, 0, 20,60,8000 twice, 0,17F,0 (hex). Writes ignored |
| F02 | V02,V07-V11,G01-G08,B01-B03 | A0 writes 200,300,700, fill X, F00,1F00. Release R too. Then 60 := 0 and 44 := 0 | alias shows write at once, 44 after recognition. Both XRDY and DATA at 700, clear after service, DATA set again at F00. Both halves 1F1F, then 1F00,0 |
| F03 | P01-P05,P07,I01 | X DMA, at 700 write A3,5C, then a third. Try named write | 3 then 4, DATA clear after second. Third sets 0x180. Named ignored |
| F04 | T01-T08,B04-B06,P01-P04,P06-P07 | R DMA takes 81,42 in slot 0. Read thrice, try named | at clock 180 both RRDY, one AREVT. 81 then 42, DATA clears. Third gives 0 and sets 0x180. Named gives 0 |
| F05 | P05,T05-T06,P06 | X A3, R same bits. Repeat MSB first with XROT=2,RROT=0 | wire 11000101 then 10100011. Raw A3000000 then C5000000. Both reads A3 |
| F06 | P05-P06 | X mask 0x0F, A5, pad 0 then 1. R 85, mask FF, pad bit 7 | X 05 then F5 low bit first. R FFFFFF85 |
| F07 | F02-F04,T01-T08,T10 | four slots, TDM=5, l=2, DISMOD=3. Clear STAFRM after first data, service each request | first data at 2, idle high at 10..17 and 26..33. X requests at 10,26, R at 9,25. Sync at 32, data at 34 |
| F08 | B01-B06,V09 | preload FF, miss subsequent X4, leave R2 unread. Next R2 word 35, MSB first, RROT=0. Clear DATA then fault | X sends zeros on miss. Both faults mask 0x101. R2 reads 35. Faults stay until bit 0 cleared |
| F09 | F01-F03,T08-T10,P05-P07 | burst, serve one of each pair after first slot. Clear DATA, serve rest later | no second sync until all served. One new slot per sync. Use O5 for gap flags |
| F10 | V03-V06,J01-J03 | PFUNC=PDOUT=0x40000018, PDIR=0x40000008. Free inputs high. Clear then set 8 | PDOUT 0x40000018,10,18 with high bit kept. PDIN masked by 0x40000018 gives same three values |
| F11 | I01-I04,V08-V09 | both DATA enabled and set. Serve X then R. Enable RLAST and RDATA, clear only RDATA | shared 1,1,0. RLAST requests again. Set wins on tie |
| F12 | G02,T10,K01-K06 | H=1 MHz, D=80, e=0. Check k=0..9,300. Code starts at 0 | 0,4,7,10,14,17,20,24,27,30,1000. Code X starts at k=1, R at 2,5,9,12 |
| F13 | U01-U05,J03,K16 | H=1 MHz, tx sends A3 at 57600 from 0. Hold each bit through sample | samples 9,27,44,61,79,96,113,131,148,165. A3 at 174 |
| F14 | U06-U08 | H=1 MHz, offer 40,1D,A2 at 0, 2400 baud | edges 0,417,834,1250,1667,2084,2500,2917,3334,3750. Starts 0,4167,8334. Idle 12501 |
| F15 | U01-U04,U07-U09 | H=1 MHz. False start, low stop, break at 0 for 500000. Try baud 0 and 1000001 | no byte on either error. Low during break then high. Both rates refused |
| F16 | T04,T07,B06 | clear LAST, two active slots, inspect before service | XLAST with request for 1, RLAST at end of 1 |
| F17 | K03-K09,K13-K15 | GPIO tx high, then low. R input unconnected, no child on that pin. Reset after first R word | falling edge starts take, R word FF. Reset stops both and raises tx, cancels take |
| F18 | U06-U08,K16 | H=1 MHz, offer 04 at 0, 02 at 200, change from 2400 to 57600 at 500, offer 01 | ends 4167,8334,8508. First two at old rate |
| F19 | K07-K12 | X all ones. R all high, no q. At 60 offer a byte for R1, at 72 change PDIR | after first edges skip=6 each. Offer applies R at 36,60, due 84. PDIR flushes X at 48,72, due 96 |
| F20 | K01-K02,K06,K16 | tie peer, R, X and PRU. Offer 64 bytes now, then one more. Read PDIN after first ends, retry | peer,R,X,PRU order. Refusal then success. Linked tick NONE, stand-alone reports next interval |
| F21 | K03-K05,K18 | bad width, then external clock, reserved role 3, write 1 at 48. Repeat and reset | warnings 1,2,4,8 once each. Bad starts stopped. Read 48 gives 1 before reset |
| F22 | K09,K13-K15 | R burst, TDM=1, input high, RROT=0. Leave word unread, clear DATA, read STAT | code after last bit 0x17A, after clear 0x15A, RRDY still set. Next slot scheduled |
| F23 | K01,K12,K16-K17 | read and write one byte of 18, then set baud, reset, read 18. Write 1 to RSTAT bit 6 while R skipped | byte changes one lane. Reset clears PDOUT, keeps baud. R skip flushed |
| F24 | T01,P03-P04 | N7, last R1 word 0x81. Read at the start of slot 2 | 0x81, DMA fault clear. Code gives zero, DMA fault set |
### 2. Goes on the same
Compare after every call, including next deadlines and callback order. Use K.

| Test | Moment | What follows |
|---|---|---|
| S01 | F02 at 700, F00 and before first edge | same flags, first word and due |
| S02 | F03 or F04 after one DMA access | next pin 4 or 2 |
| S03 | F05 MSB first after three bits, write new X word. For the code use XROT=0 (N13) | remaining 00011, R reads A3, next slot uses new word |
| S04 | F07 at first lead-in, inactive slot and wrap | next data at code bit times 2,18,36 |
| S05 | F08 after DATA clear with R2 unread | RRDY survives, another miss sets fault |
| S06 | F09 while waiting, then after DATA clear | same resumption edge, no early service |
| S07 | F12 after X edge 1 | next X at 7, then 10 |
| S08 | F13 after sample 2, change rate, then save before 165 | old sample times, one callback at 165 |
| S09 | F14 halfway through payload, F18 after rate change | same pending edges and rates |
| S10 | F11 with both lines active | last clear lowers shared line |
| S11 | F19 before offer, then after it | same split, R1 sees start low at 84 |
| S12 | F21 after reset | no second warning |
| S13 | F14 after 12501 without a pin read | spent entries prevent R skip until trimmed |
| S14 | F13 with change to 2400 before stop sample, save after callback | freeX=4167. Next accepted frame starts no earlier than this |
### 3. Nothing too much: leave one out
| Left out | At | What differs |
|---|---|---|
| reg including flags, roles, g, cfg, both buffers | F02,F05,F10,F21 with each word set | readback or next shift. For spare words write then read 0x100 |
| ready | S05 | SRCTL or overrun |
| pins | S03 after the fourth bit is low, then switch to GPIO | PDIN after returning to serial |
| warnings | S12 | repeat warning |
| run | S04, omit each latched value | width, slot wrap, delay or next period. For D clear bit 0 after start, then restore |
| slot,bit | S04, S03 | wrong slot or bit |
| cursor | S02 | same pin twice. After a slot boundary ready can still name the second pin |
| edge,skip | S07,S11 | edge moves or bits applied early. With skip lost the next due changes |
| shift | S03, each direction | word in progress changes |
| baud | S09 after F18 rate change | next offered frame lasts 4167 instead of 174 |
| q | S09,S13 | wrong pin or skip. Drop each record's start, rate or data in turn |
| take | S08 | no byte, wrong clock or value. Drop start, rate, j or prefix separately |
| freeX | S14 | next helper end changes. Near ∞ this can change acceptance |
### 4. Survives broken values
| Change | Harm and check |
|---|---|
| slot=32, slots=32 | shift by 32 in TDM. Bound slots−1 at :949, zero for burst |
| width=33 or bit+skip ≥ width+delay | bad bit shift at :376-378,566-569,608-620. Width bound and :965-968 |
| bit=0, delay=2, skip=1 | unsigned underflow in R skip. Refused at :966-968 |
| active=0x10000 | pin 16 outside shift at :385,574,618. Bound :955 |
| cursor=17 | search can return 17 or shift too far on a later call. Bound :952. Buffer caller also guards pin ≥16 |
| due finite, D=0 | with skip=1 a flush divides by zero. Refused at :965. With skip=0 the edge alone need not cause harm |
| due=∞, D=0, width=8, bit=1, skip=1, delay=0 | **missing check**. At now ≥ start with edge=0 write PFUNC. Flush divides by zero at :590. Require skip=0 when D=0 |
| queue baud=0, end > start+frame, or receiving=0 with due finite | zero divisor or bit index beyond byte at :155,177-178. Refused at :984-987,992-998 |
| sample=33 or receiving=2^31 | shift by 32 or doubled rate wraps to zero. Bounds :990-992. Zero current baud refused at :997 and UART :168 |
| count=65 or FIFO fill=2 | refused at :976 and channel :427. Modulo protects arrays but a huge count can stall a load |
| due=0 with start far ahead, or edge near u64 limit | no check for a false clock. Time products can wrap. Never pass ∞ to advance, since even an idle loop would repeat at :657 |

Test each refusal alone. Excess values return zero on refusal (`include/athrill_state.h:50-56`). Some bounds only check consistency.
## 5. Comparison with the code
Mcasp, Stream, Peer and Character at :26-64. Helper members in `protocol_uart.c:8-16`
and `channel.c:16-34`. Members grouped by owner.

| Member | Class | Meaning |
|---|---|---|
| Mcasp.device (node,target_ops,target,resources,context,base), pruss, irq.value, rate.hz, aux, count | P | links, H,A, peer count (:293-336,673-676,881-912, `am1808.h:8-15`) |
| Mcasp.registers, pins, warnings | X | reg, held drives and warning bits (:76-81,186-199,623-629,716-811) |
| Mcasp.now | worked out | current event clock in calls. Replaced at sync, transfer or due before use (:244-252,654-670,824) |
| Mcasp.interrupt | worked out | irq above (:85-101). Compare old and new at each call |
| stream[2].width,slots,delay,divider,slot,bit,cursor,shift,skipped | X | run, position, port, words and skip (:428-492,495-553,597-637,694-713) |
| stream.start,edge | X | exact edge in K04-K06. Together one time. Keep both for the code's split arithmetic |
| stream.active,due | worked out | role mask, K06 including deferred bits. Waiting burst has no due (:339-413) |
| stream.ready | X | masks independent of DATA (:104-133,769-782) |
| peers[].mcasp,ops,child,channel,protocol,rx,tx | P | attachment (:293-336) |
| peers[].queue[].start,baud,data | X | q in order. End worked out by frame (:169-183,211-217) |
| peers[].head,count | worked out | head 0 in a packed copy, count = size of q. Unused cells have no effect |
| peers[].baud,receiving_baud,start,sample,data | X | baud and take while busy (:152-166,227-241,282-290) |
| peers[].due,level | worked out | sample(j) or ∞ if idle, tx by K13 at last drive. The idle tag is part of take |
| UART.channel,receive,receive_context,timing.clock_hz,data_bits,stop_bits,parity | P | H,8,1,false and links (:322-329) |
| UART.timing.baud,frame_ticks,open | worked out | peer baud, frame(baud), true after reset |
| UART.ready_time | X and worked out | to child freeX. From child last end, or ≤ now when empty. Use now then (`protocol_uart.c:99-127`) |
| channel.config | P | widths, capacity, threshold and burst all 1, exchange. count_kind selection, count,circular,selection,notifications zero, notify,notify_context,protocol_ops,protocol_context null |
| channel.open,remaining,cycles,half_reported | worked out | true,0,0,false. No fixed count (`channel.c:178-198,345-367`) |
| channel.fifo[].head,fill,ready,overflow,underflow,items | worked out | 0,0,false,false,false,empty at save. Capacity 1, push then pop |
| channel.completed,completion_time | not in the specification | increment and last end on success. No reader here. A status client would need both |
| pending g, preload, zero, sync phase, request latches, pending stop, break | missing | chip or wire rules only. See section 6 |
### Checked by running

`tests/state/am1808_mcasp.c`: the scripts of test 1 with their expected values, 2 random runs of 32 events and 35 scenes.
All 84 lines of F were used.

| Test | Result |
|---|---|
| 1. next X, outputs, values read | equal in all, with the code's way in N1 to N13. Each alone makes runs differ |
| 2. saved and put into a new model | equal in all. All 22 moments were met |
| 3. one member left out | each of the 3352 saved values makes runs differ, the fewest: `warnings`, `pins`, `peers.start` and others: 1 of 37 |
| conditions on what is saved | always hold |
| 4. broken values | 160, 65 of them accepted: no harm **with the missing check below added to a copy of the model**. The model as it is divides by zero |

Left out one at a time were 6 registers, 2 of the 32 shift words and the first 3 places of a queue. The others of their kind are saved by
the same loop, and are compared in test 2 after every step. The table of test 4 has the one check that is missing (skipped bits with a divider of 0). Until it is there,
`state-broken-am1808_mcasp` is expected to fail. The limits of `pins`, `delay`, `cursor`, `skipped`, `divider`, `ready`, the two speeds and `count_kind` could go.

### Was missing in F
| Lines | Correction |
|---|---|
| Z02,V01,V04 | Include ACLK defaults and XSLOT from figures 24-50,62,67. Use STAT bit numbers for flags and remap only the enables |
| P05-P06,T04 | Format before X storage and after R storage. XLAST belongs to the requested word (24.0.21.4 and 5.1) |
| K01-K15 | Include storage in gaps, independent clock starts, held pins, skipped bits and flushes, lazy queue expiry and warnings |
| U06-U08,K16 | Rate at offer, not at start of a waiting reply. F18 ends the second at 8334. The helper has separate free times |
### Saved
Version 1, :942-1035, `docs/spec/state-not-saved.txt:339-380`. No ask hook.
Reset on a fresh instance clears registers and pins and opens the local helpers at 0.
The old irq is false by calloc, so :923 sends nothing. No child call on open with this
config. Loading sets the members. Loaded rebuilds FIFO ready and frame ticks only
(`channel.c:440-445`, `protocol_uart.c:177-179`). The child must restore its own rate
and message state. PRUSS keeps the level separately (`am1808_pruss.c:132-140,626`).
No replay of a line, byte or clock. The next access uses the machine or PRUSS clock
(:244-252,814-824,844-878). PRUSS checks the saved serial deadlines before running
either core and owns the next tick (`am1808_pruss.c:449-457,487-498`).

| Set | Values and proof |
|---|---|
| In both | reg including flags, pins, warnings, run, slot,bit,cursor,edge with start,skip,shift,ready,baud,q,take including its idle tag, freeX. The queue is packed from head, even for spent entries (:976-996) |
| Only in X | None for K. At S11 the two skipped R bits are still due even though their edges have passed. Saving skip, bit, edge and due lets the offer apply exactly those two. At S08 the new baud leaves the saved receiving rate intact |
| Only saved | now, irq, active, dues, queue count and ends, idle take fields, inactive stream data, duplicate baud and helper times and counters as above. The channel stores even empty FIFO flags and fixed config. No narrow limit found for a run with fitting clocks |

A good 32-bit slot with delay 2 can reach bit 33, and skip can reach 31 at bit 2.
Both fit. Cursor can reach 16 after pin 15. A reply offered before a speed change
keeps its own baud and end. The limit at :986 uses that baud, so F18 still fits.
The channel and UART bounds are in `channel.c:413-437` and `protocol_uart.c:164-174`.
### Existing bugs
| | Code | F and source | Seen by the program |
|---|---|---|---|
| N1 | zero register bank, slot zero, REV writable (:730-732,748,801-803,918-922) | Z02,V01,V08, figures 24-35,50,51,62,63,67 | F01 reads 0 for REV, both ACLK, both AHCLK and XSLOT instead of 44300A02,20,60,8000,8000,17F. Write 1 to REV, read 1 instead of 44300A02 |
| N2 | R rotates the low slot bits at finish (:136-149,527-530,608-620) | P06,B05, table 24-5(g), figure 24-30 | F05 LSB A3, RROT=6, mask FF reads 0 instead of A3. F06 reads 0 instead of FFFFFF85 |
| N3 | X loads only at first data, R formats at finish (:495-515,527-530,744-746,777-780) | P05-P06,G07, 24.1.42-43, table 24-17 | F02 after F00 XDATA=0 instead of 1. Write 5C after preload of A3, first word 5C instead of A3. In F05 MSB, change RMASK to 0 after reception, read A3 instead of 0 |
| N4 | X always reloads its word on miss (:503-510) | B01-B02, 24.0.21.6.2 | F08 miss after FF sends FF instead of 00 with XUNDRN set |
| N5 | X requests on every active slot, LAST at wrap (:495-516,541-547) | T04, 24.0.21.2.2.1, figure 24-24, 24.0.21.5.1 | F07 after service at 2, XDATA at 10 is 0 instead of 1. F16 after first load, XLAST is 0 instead of 1 |
| N6 | adds l every frame, frame flag only on active data (:350-354,500-502,602-635) | F02-F04, tables 24-23,35, figures 24-23,24 | F07 after clearing frame, at 32 STAFRM=0 instead of 1, next data 36 instead of 34 |
| N7 | cursor resets only on active start (:506,539-550,705-713) | T01, table 24-8 | With four slots, TDM=3, use R DMA, MSB first, RROT=0. Read both R words after slot 1. At the start of inactive slot 2 read again. Code gives 0 and DMA fault instead of the first stored word and no excess read |
| N8 | burst waits on DATA alone (:129-133,769-772) | F01, 24.0.21.2.1 | F09 clear DATA with R2 unread. Next sync starts instead of waiting. At next finish R2 overwritten instead of retained |
| N9 | an input or serial pin above bit 15 reads 0 in PDIN (:186-191) | V03,J01, 24.1.5-6 | F10 with the free inputs high reads 4000FFFF instead of FE00FFFF. GPIO outputs read right |
| N10 | valid stop calls child immediately (:227-234,220-224, `protocol_uart.c:111-127`) | U05, ADV-UART-003,004 | F13 child gets A3 at 165 instead of 174. A reply offered at once can start nine clocks early, or after a late tick at the clock of the tick |
| N11 | reserved bits of the GPIO and configuration registers are stored (:797-803) | V05,V08, 24.1.3-8, 24.1.13-20, 24.1.25-32 | writes 10000 to PFUNC, reads 10000 instead of 0 |
| N12 | EVTCTL stores its writes (:797-803) | V04, tables 24-32, 44 | writes 1 at 8C, reads 1 instead of 0 |
| N13 | with XRVRS the slot starts at bit w-1 of the rotated word, not at bit 31 (:136-149, `shift_bit`) | P05, table 24-4(e), figure 24-29 | F05 MSB first with XROT=2 sends 00000000 instead of 10100011. With XROT=0 the wire has 10100011 instead of zeros. Slots of 32 bits are the same |
### Open
| | Code | Question |
|---|---|---|
| O1 | :721-723,760-768,339-343,402-412 | 24.0.21.1.4 says wait, but gives only typical timing. Use immediate recognition and K05 for first edges. Which bus and bit clocks set the delay? |
| O2 | :443-454,495-515 | Table 24-17 and init step 8 differ on inactive slot 0. Use G05, no special preload for disabled slot 0. When does burst request again? |
| O3 | :724-731 | Tables 24-29,41 say low bit and also 1 for even. Use even. Slot changes at the last bit. When does the counter become visible? |
| O4 | :105-126,694-713,739-746 | Use 0 for wrong port and repeat the stored word on a second named read. LAST clears with final service. Does it stay until written? The DMA rule for service across a boundary needs a chip |
| O5 | :415-425,535-547 | Use high for free pins, held last bit during burst waits and a gap fault with ready. 24.0.21.6.1 calls late sync in burst of little use. How long do zeros persist? |
| O6 | :85-101, `am1808_pruss.c:132-140` | Use OR level. How do the separate requests reach the shared line, especially when a STAT write leaves a source set? |
| O7 | :152-183,227-241,257-290 | Use drop on bad stop, no new start until a fall, rate at offer and 64 places. What if baud changes during take? The helper uses the new speed for its end |
| O8 | :339-413,554-637 | A write can split a skipped run. At H<A, several edges can share one clock. Which are visible to a bus access? Use K02 and K12 |
### Simplifications
| | What | Source |
|---|---|---|
| D1 | No external clocks, clock check, DIT, mute, loopback, FIFO, or 384 slots. Some writes just store data | warnings :472-480,807-810. Clock check written nowhere until now |
| D2 | Only AXR pins. No gate or break input here. No DMA wire. A child can offer bytes only | :4-8,293-336 and board node for the links. The omitted signals are written nowhere until now |
| D3 | No clock or sync wave at pins. Polarity and sync width stored only. Shared R uses X divider but a separate start | :468-492,597-637. Written nowhere until now |
| D4 | No recognition delay. IRQ changes only with the combined level. No separate request pulses | :92-101,760-768. Written nowhere until now |
## 6. Decisions
Use the register and format tables for chip tests. Use K on open points and restore. Test gate and break at the board boundary. A change in saved fields needs a new version (snapshot rule 8).
### What a correction adds to X
| Bug | Added |
|---|---|
| N13 | None, but the saved shift word is kept in the other order: a new version |
| N1,N2,N5,N7,N8,N9,N11,N12 | None. Change defaults, formatting, request and cursor rules, wait test, pin read and masks |
| N3 | Preloaded X word before sync and a tag for its first use. Use existing shift and buffer words for the data |
| N4 | Zero stream latch if it survives fault clear. Otherwise use fault and current shift |
| N6 | First lead-in versus steady frame, or one sync phase if independent of the data position |
| N10 | Valid stop awaiting end, with byte and due clock. Keep the rate at start. If starts can overlap delivery, keep the pending byte apart from take |
