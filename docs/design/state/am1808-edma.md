# AM1808 EDMA3

Manual. SPRUH82C 17.1–17.6. Data sheet SPRS653E, tables 3-2, 6-6 and 6-12 to 6-15.
Board rules in `docs/adding-a-board.md` and `docs/device-tree-design.md`. Prefix `ADV-EDMA-`.

One CC per unit. A write or a new high input can run a whole transfer, with calls back into
the CC. A save is between calls. The board gives the TC windows to register blocks with idle
status (adding-a-board.md, lines 245–249). The TC rules give the order within a transfer and
show where a real TC can wait. The model has no such wait across calls.

## 1. Parameters P

| Name | From | Meaning |
|---|---|---|
| `unit` | `ti,edma3-tpcc`, first `reg` | 0 at 0x01C00000, queues 0 and 1, TCs at 0x01C08000 and 0x01C08400. 1 at 0x01E30000, queue 0, TC at 0x01E38000 |
| `irq` | `interrupts` | completion lines in region order from 0, then CC error. ARM sees region 0 and CC error on 11, 12 or 93, 94. TC errors on 13, 32 or 95 |
| `event` | `dmas`, table 6-12 | first cell gives the channel. MMCSD0 read, write are 16, 17 on unit 0. MMCSD1 uses 28, 29 on unit 1 |
| `dbs`, `pri` | SYSCFG, 17.2.11.1.1, 17.2.13.4 | TC burst limit 16, 32 or 64 bytes and master priority 0..7 for the bus rules |
| events | CPU, DMA, parts | register access, writer ID, line level, reset, T and order at T |
| events | bus | bytes, success or fault, nested calls. For the TC rules, order and tags of replies |

## 2. Hidden state X

| Name | Type | Range | Meaning |
|---|---|---|---|
| `ram` | 128 sets | 8 u32 each, word 7 low 16 only | PaRAM. In F the writer ID is in OPT. The code stores the supplied bits there |
| `map` | 8 pairs | 0..127, 0..7 | QCHMAP set and trigger word |
| `route` | 40 fields on unit 0 | 0..7, use 0 or 1 | queue per DMA and QDMA channel |
| `priority` | u8 | mask 0x77 | QUEPRI readback only |
| `drae`, `qrae` | 4 u32, 4 u8 | any | shadow access masks |
| `high` | u32 | any | DMA inputs last seen high |
| `er`, `esr`, `cer`, `eer` | u32 each | any | external, manual, chain and external enables |
| `qer`, `qeer` | u8 each | any | QDMA events and enables |
| `ser`, `qser` | u32, u8 | any | secondary bits, including a null set's block |
| `emr`, `qemr` | u32, u8 | any | missed events |
| `ier`, `ipr` | u32 each | any | enabled and pending completion codes |
| `slot` | 16 bytes per queue | kind and number, table 17-39 | last event in each place, even after use |
| `head`, `used` | u8 each per queue | 0..15, 0..16 | first place and live count |
| `direct` | optional byte per queue | absent or one event | bypass still due at the loop limit |
| `limit`, `peak` | u8 each | 0..31, 0..16 | threshold for both fields, most entries since clear per queue |
| `ccerr` | u32 | bits 0, 1 for queues present, 16 | threshold and completion count errors. Bit 16 also holds the loop limit in the code |

### Conditions

| | |
|---|---|
| C01 | A slot or direct byte has bit 5 clear. DMA numbers are 0..31, QDMA 0..7. No queue 1 on unit 1 |
| C02 | At a save, live entries or direct events require the loop limit, with CCERR bit 16 set. The direct event precedes the slots. An empty queue still has a head and history |
| C03 | `peak >= used` except after a clear with entries still live. Limit 17 disables the test. 18..31 are reserved but read back |
| C04 | A secondary bit can stand alone. A clear inside a call can leave a live entry without its bit, or let the same channel enter twice |
| C05 | A link in use is 0xFFFF or has low 5 bits zero and `(LINK & 0x3FFF) < 0x1000`. Valid TCC is 0..31. These are rules for use, not checks on saved words |
| C06 | With SAM or DAM, FWID is 0..5. Each constant side has an address and B step divisible by 32 in a valid request. The code accepts other values |
| C08 | `map` gives a set 0..127 and a word 0..7, so QCHMAP is at most 0xFFC. A larger one would leave the PaRAM |
| C07 | A queued event keeps its queue and kind. Mapping and PaRAM can change before service. A pending bit may be set with its secondary bit clear or set |

### Worked out, never saved

The fields below use tables 17-14 to 17-22. `lo,hi` split a word into halves. The B and C steps are signed
16-bit byte offsets. Address sums wrap at 2^32. A queue entry holds the event kind and number.
The current PaRAM is read on submission, so a write while an event waits can still change its transfer.

```text
word 0     OPT: SAM 0, DAM 1, SYNCDIM 2, STATIC 3, FWID 10:8, TCCMODE 11, TCC 17:12,
           TCINTEN 20, ITCINTEN 21, TCCHEN 22, ITCCHEN 23, PRIVID 27:24
words 1,3  SRC, DST
word 2     lo ACNT, hi BCNT
word 4     lo SRCBIDX, hi DSTBIDX
word 5     lo LINK, hi BCNTRLD
word 6     lo SRCCIDX, hi DSTCIDX
word 7     lo CCNT
set(e)     = e.n for DMA, map[e.n].set for QDMA
queue(e)   = unit = 1 ? 0 : route[e.channel]
QCHMAP[n]  = map[n].set << 5 | map[n].word << 2
DMAQNUM[i] = sum of queue(DMA,8*i+j) << (4*j) for j = 0..7
QDMAQNUM   = sum of queue(QDMA,j) << (4*j) for j = 0..7
QWMTHRA    = sum of limit[q] << (8*q) for q = 0,1
live(q)    = [slot[q,(head[q]+i) mod 16] for i = 0..used[q]-1]
ready      = (er & eer, cer, esr) without ser, and qer without qser
pending(j) = ipr & ier & drae[j] for each wired region j
error      = (emr | qemr | ccerr) != 0
QSTAT[q]   = head[q] | used[q]<<8 | peak[q]<<16 | ccerr[q]<<24
QxEy       = slot[x,y].kind << 6 | slot[x,y].n       ER 0, ESR 1, CER 2, QER 3
REVID      = CC 0x40015300, TC 0x40003B00
CCCFG      = 0x213344 on unit 0, 0x203344 on unit 1
TCCFG      = 0x212 on unit 0, 0x213 on unit 1       tables 17-12 and 17-66
TCSTAT     = 0 in the board's idle window
CCSTAT     = bit 0: ((er & eer) | esr | cer) != 0; bit 1: (qer & qeer) != 0
             bit 2: processing or submitting a request; bit 3: write status in flight
             bits 13:8: normal codes outstanding; bits 16+q: used[q] != 0
             bit 4: any of these fields is nonzero                         table 17-42
```

For a set `p` at submission, use its old values throughout. A request is one array in A mode and one
frame in AB mode (17.2.2, 17.2.3.6, tables 17-3 and 17-4).

```text
null      = ACNT = BCNT = CCNT = 0
dummy     = not null and min(ACNT,BCNT,CCNT) = 0
AB        = SYNCDIM = 1
last      = null or dummy or (CCNT = 1 and (AB or BCNT = 1))
code      = (TCC, last ? TCINTEN : ITCINTEN, last ? TCCHEN : ITCCHEN)
early     = TCCMODE or null or dummy
a,b       = ACNT, (AB ? BCNT : 1)
total     = a*b
addr(x,i) = base[x] + floor(i/a)*Bstep[x] + (constant[x] ? (i mod a) mod 2^FWID : i mod a)
            x is source or destination, constant is SAM or DAM
linear(x) = incrementing and Bstep[x] = a and a <= dbs and a is a power of 2 and b <= 1023
left(x,i) = total-i if linear(x), else a - (i mod a)
size(x,i) = min(left(x,i), dbs - (addr(x,i) mod dbs))        incrementing
```

The two sides can have different sizes (17.2.11.1.2, 17.2.14.2, table 17-13).
For a constant port use the wrap above and the port's size. The code has a common size for
both sides. At offset `i` within an array it uses the largest of 4, 2, 1 that fits the bytes
left, divides both addresses and, if either side wraps, is at most `2^FWID`.

## 3. F

### Steps that events have in common

Compare just before and after the change. A pulse asserts and releases in order. No read of
IPR or an error flag clears it (17.2.9, tables 17-30 to 17-38 and 17-52 to 17-57).

```text
I01  pending(j) goes from zero to nonzero on IPR or IER change : -> pulse(completion,j)
I02  error goes from false to true : -> pulse(CC error)
I03  (fault & enable) goes from zero to nonzero : -> pulse(TC error)
I04  emit(code) : interrupt enabled : ipr[TCC] := 1
I05               chain enabled     : latch(CER,TCC)

E01  latch(kind,n) : kind = QER and not qeer[n] : stop
E02  same bit already set and kind = QER : qemr[n] := 1
E03  same bit already set and kind != QER and (kind != ER or eer[n]) : emr[n] := 1
E04  set the bit of kind at n. A set wins over a clear at the same clock
E05  input n goes low : high[n] := 0
E06  input n goes high from low : high[n] := 1; latch(ER,n); drain
E07  written(set,word) : for every matching map[n] : latch(QER,n)
E08  linked(set) : for every map[n] pointing there : latch(QER,n) once
```

A repeated high alone does nothing. A second edge while ER is disabled leaves just one bit.
Different kinds can wait on one channel (17.2.4, 17.4.2.5.1, 17.4.2.7.1).

### Register reads and writes

Offsets are in bytes. CC registers use table 17-23. The channel window starts at 0x1000 for global
access or 0x2000 + 0x200 times the region number. Each window shows the same bits subject to its mask.
Use 1, 2 or 4 bytes within one word at offsets below 0x8000. Return -1 for an invalid access.
For a write, shift the value up by 8 times the byte offset within the word. Use zero outside
the lanes for set and clear ports. Merge stored fields with their old bits. For reads shift
down by the same amount and take just the requested bytes (am1808.h, lines 86–107).

```text
R01  channel window : mask := all channel bits in global, else qrae[j] for QDMA, drae[j] for DMA and IRQ
R02  IEVAL has no mask. Read a channel register : its value & mask
R03  read PaRAM at 0x4000 + 32*set + 4*word : the word, including the writer ID in OPT
R04  read QxEy, QSTAT, CCSTAT, CCCFG, REVID, QCHMAP, DMAQNUM, QDMAQNUM, QWMTHRA : as worked out
R05  read other stored fields : as stored. Unknown offsets and write-only ports : zero
R06  TC window : read TCSTAT idle, REVID and TCCFG as above. See the board limit below

V01  channel write : v := v & mask as in R01, except IEVAL
V02  ESR : latch(ESR,n) for each one in v;  ECR : er := er & ~v
V03  EESR, EECR : set, clear the ones in eer;  QEESR, QEECR : likewise in qeer
V04  SECR : ser := ser & ~v;  QSECR : qser := qser & ~v; qer := qer & ~v
V05  IESR, IECR : set, clear the ones in ier;  ICR : ipr := ipr & ~v
V06  IEVAL bit 0 : pulse each addressed region with pending(j) != 0. Global : all wired regions
V07  DRAE, QRAE : replace the selected region mask
V08  QCHMAP[n] : map[n] := (v bits 11:5, v bits 4:2)
V09  DMAQNUM, QDMAQNUM : route := the queue in bits 2:0 of each addressed nibble on unit 0
V10  QWMTHRA : limit[q] := the field of 5 bits at 8*q for q = 0,1 on both units
V11  EMCR, QEMCR : clear the ones in emr, qemr respectively
V12  CCERRCLR : ccerr := ccerr & ~v;  each queue bit in v : peak[q] := 0
V13  EEVAL bit 0 and error : -> pulse(CC error)
V14  PaRAM write : merge the addressed bits; word 7 := low 16 bits; OPT.PRIVID := writer ID
V15                written(set,word) after the write, even for the same value
V16  TC RDRATE, ERREN : rate := v & 7, enable := v & 0xD respectively
V17  TC ERRCLR : fault := fault & ~v;  v bit 0 : detail := 0
V18  TC ERRCMD bit 0 and fault != 0 : -> pulse(TC error)
V19  read or write an invalid CC or TC address : TC fault.MMRAERR := 1
V20  QUEPRI : priority := v & 0x77
V21  after every valid CC write, even if ignored : drain
```

The set and clear ports act only on ones. A write to a read-only field has no effect. QDMA trigger
writes to OPT, SRC or DST must be whole words. See table 17-1, 17.2.4.2, 17.4.2 and 17.4.3.4.
The TC ports in R06 and V16–V19 are rules for the TC window. The CC has no TC registers.

Channel offsets within each window are ER 0, ECR 8, ESR 0x10, CER 0x18, EER 0x20,
EECR 0x28, EESR 0x30, SER 0x38, SECR 0x40, IER 0x50, IECR 0x58, IESR 0x60,
IPR 0x68, ICR 0x70, IEVAL 0x78, QER 0x80, QEER 0x84, QEECR 0x88, QEESR 0x8C,
QSER 0x90 and QSECR 0x94. A bad DMA line (no cell or first cell above 31) returns -1.
Other requests return zero.

### Taking events

A nested write or input changes the bits at once. It leaves the next scan to the outer call.
The scan order is DMA then QDMA, lowest number first. For one DMA number take ER, CER, ESR
in that order (17.2.10, 17.2.12 and 17.2.13).

```text
Q01  drain : already draining : return. Else enter, with local transfers := 0
Q02  scan ready once in order, at most one kind per channel. For each e let q := queue(e)
Q03      q absent or used[q] = 16 : leave e pending, go on to the next channel
Q04      set ser or qser for e. Empty queue and TC free : direct[q] := e; skip Q05–Q06
Q05      slot[q,(head[q]+used[q]) mod 16] := e; used[q] := used[q]+1
Q06      peak[q] := max(peak[q],used[q]); used[q] >= limit[q] : ccerr[q] := 1
Q07  choose lowest q with direct or used and able to take a request. None : leave drain
Q08  transfers = 65536 : ccerr[16] := 1; leave drain with the work still due
Q09  direct present : e := direct[q]; clear direct[q]
Q10  else e := slot[q,head[q]]; head[q] := (head[q]+1) mod 16; used[q] := used[q]-1
Q11  submit(e,q); transfers := transfers+1; go to Q02

S01  submit(e,q) : k := set(e); p := ram[k]; clear just the bit of e.kind at e.n
S02  null : DMA : emr[e.n] := 1; keep ser[e.n] set
S03         QDMA : qemr[e.n] := 1; keep qser[e.n] set
S04  not null : clear the corresponding ser or qser bit
S05  not STATIC and not last and not AB and BCNT > 1 :
         ram[k].BCNT := BCNT-1;  SRC,DST := SRC+SRCBIDX,DST+DSTBIDX
S06  not STATIC and not last and (AB or BCNT = 1) :
         ram[k].CCNT := CCNT-1;  SRC,DST := SRC+SRCCIDX,DST+DSTCIDX
S07      not AB : ram[k].BCNT := BCNTRLD
S08  not STATIC and last : ram[k] := LINK = 0xFFFF ? zero set with LINK 0xFFFF
                                                    : ram[(LINK & 0x3FFF) >> 5]
S09                      linked(k) after all eight words have changed
S10  early : emit(code)
S11  neither null nor dummy : run TC on p; on success and not early : emit(code)
```

In A mode C starts at the last array. In AB mode it starts at the first. The link is one change
even with a trigger on word 0. A null or dummy set sends no bus request. Both can give a code
and link (17.2.3.3–17.2.3.7, table 17-2, 17.2.5 and 17.5). For a null set the block lasts
until V04. A new event can latch behind it. The code advances and links before S02–S04.

Q04 uses the first free place in the TC. In the model this means no direct event and an empty
queue. The scan fills both queues before the first copy. Q08 is a stop for the simulator.
The next drain starts its count at zero. A read or a falling edge alone never starts it.

### The transfer within S11

The bus calls carry the writer ID and priority of the request. For the bus rules below, `r,w` count bytes issued. Keep returned bytes in order of issue,
leaving a hole for each read still due. Keep the code and last-write mark with each write
tag. The bus may call back after a command. These are local values. The model waits for each
reply inside the call. The manual allows up to four requests per TC, one more in the program
set, and a data FIFO of 128 bytes on unit 0 or 256 on unit 1 (17.2.11, 17.2.12).

```text
T01  constant side with base or B step not divisible by 32, or zero ACNT or BCNT in a
     request reaching the TC : fault.TRERR := 1
T02  accept request : r := w := 0; start the next request's reads only after the last read issued
T03  read when r < total : n := size(source,r); wait for room for n bytes and
     [0,4,8,16,32][rate] idle clocks between reads. Reserve n, advance r and read addr(source,old r)
T04  read reply : fill its hole with the bytes in bus order
T05  write when w < total : wait for size(destination,w) ready bytes at the head. Take them,
     advance w and issue the write at addr(destination,old w), last if w = total
T06  good write reply : retire its tag. Last write acknowledged : finish this request
T07  bus error : fault.BUSERR := 1; detail := status | TCC<<8 | TCINTEN<<16 | TCCHEN<<17
T08  both errors on one TC clock : use the write status for T07
T09  if 32 normal codes are outstanding : ccerr[16] := 1. At 63 hold new requests until below 63
```

S02–S04 keep zero counts out of the TC. T01 uses table 17-68. T07–T08 use table 17-71. Further service after a
fault is open. The model stops the copy at the first failed call, with no normal completion.
Earlier writes and early codes stand. CPU halt leaves EDMA running (17.2.18).

### Reset

```text
Z01  hardware reset : ram and slot := zero; limit := 16 per queue of the unit, 0 for the absent one (O4)
Z02                   all other fields := 0 or absent; no pulse
```

PaRAM and slot contents are undefined on the chip (17.2.16, table 17-39). Use zero here.

## 4. Test specifications

Use unit 0, region 0 wired, aligned words and good bus replies unless stated. Give each valid
set ACNT 4, BCNT and CCNT 1, separate aligned source and destination, and LINK 0xFFFF unless
changed. Use STATIC for repeated requests with no count update. Start each test at
reset. For tests with several events in one scan, set them in a nested call or give the scan
the listed bits. Run test 2 at every call boundary. TC tests with separate bus turns test the
manual rules within a transfer. Only the CC calls give save points.

### 1. As F says

| Test | Lines | Stimulus | Expected |
|---|---|---|---|
| F01 | Z01-Z02, R03-R06 | reset both units after writes | zero words and slots, CCCFG 0x213344 and 0x203344, QSTAT 0, QWMTHRA 0x1010 and 0x10, TCSTAT 0, TCCFG 0x212 and 0x213 |
| F02 | E03-E06, V03, Q01-Q04, Q07-Q09, Q11, S01 | pulse disabled event 16 twice, enable it with a valid set | ER bit 16 once, EMR clear, one request, ER clear, no log entry |
| F03 | R01-R02, V01-V07, I01, I04 | DRAE0 bit 3 only, ESR bits 3 and 5 through shadow 0. Set 3 uses TCINTEN and TCC 5. Enable 5 globally, add DRAE0 bit 5, write IEVAL0 | only 3 starts. Global IPR shows 5, shadow hides it until allowed, then one pulse on IEVAL0. ICR through shadow clears global bit 5 |
| F04 | E04-E06, I02, V11-V13 | with null sets on 4 and 6, enable 4, pulse 4 then write ESR 6, then EEVAL, clear 4 then 6 | EMR bits 4 and 6, one error pulse and one more on EEVAL. Clearing 4 alone leaves error |
| F05 | V08-V09, V14-V15, E01-E02, E07, Q01-Q04 | QDMA 2 maps set 40 word 7 to queue 1. Write word 7 disabled, enable, write word 6, then 7 twice inside one nested call | map 0x51C, QDMAQNUM 0x100. Only the last two writes set QER then QEMR bit 2. TC1 takes one request |
| F06 | Q01-Q07, Q09-Q11, V10, V12, R04 | queue 0 limit 2. Give one scan ESR 7, ER 7 and 2 enabled, QER 0 mapped to 40. Read during copy of 2, then drain | 2 direct, ER 7 then QER 0 in slots 0 and 1 (7 and 0xC0). QSTAT 0x01020200, CCERR 1. ESR 7 waits behind ER 7. At end QSTAT 0x01020003. Clear bit 0 leaves 3 |
| F07 | Q03-Q07, Q09-Q11, R04 | ESR all 32, one valid set per channel, default queue and limit | 0 direct, 1..16 fill slots. No overwrite while full. At end head 15, slots 0..14 are 0x51..0x5F, slot 15 is 0x50. QSTAT 0x0110000F |
| F08 | S01, S04-S07, T02-T06 | A, a=4, BCNT=2, CCNT=2, BCNTRLD=3. SRC 100, B step -4, C step 20. Five events | reads start at 100, 96, 116, 112, 108. After two, BCNT=3, CCNT=1 |
| F09 | S04, S06, S08, T02-T06 | same in AB, two events, LINK 0xFFFF | reads at 100, 96, 120, 116. BCNT stays 2 after first event, then only LINK is nonzero |
| F10 | S01-S04, S10, V04, V11 | all counts zero, STATIC, final IRQ enabled. Repeat for QDMA. Clear the errors, secondary and IPR. Try ACNT 0, BCNT and CCNT 1 | null gives IPR and miss, SER or QSER stays set. Clear miss and secondary. Dummy gives IPR without a miss or bus call |
| F11 | S08-S09, E08, V08 | QDMA set 40 triggers on OPT. Link to set 41 at 0x4520, whose STATIC is 1. Enable after setup, then write OPT | all eight words of 41 in 40 before next trigger. Next request uses 41, no third one |
| F12 | I01, I04-I05, S04-S05, S08-S11, T06 | two A events on 3, BCNT 2, ITCCHEN and TCINTEN, TCC 9, EER 9 off. Try early and normal | first sets CER 9, second IPR 9. Use a valid set on 9, with IER and DRAE bit 9 set. At submission in early mode, on last write reply in normal mode |
| F13 | I01, V05-V06 | completions 1 and 2 enabled in region 0, clear 1, write IEVAL0, clear 2, finish 1 again | one pulse for the pair, one on IEVAL, one after both cleared |
| F14 | T02-T06, V16 | DBS 32, a=64, b=1, SRC 31, DST 513. Return second read first | reads 1,32,31 bytes. No write across the hole. Writes 31,32,1 in byte order. Rate 2 gives 8 idle clocks between reads. Model calls are 64 pairs of 1 byte |
| F15 | T01, T07-T08, I03, V16-V19 | enable 0xD. Bad constant alignment, invalid TC address, then read error 1 and write error 9 together, TCC 3, TCINTEN set | flags 4, 8, 1. ERRDET 0x10309. Clearing 4 keeps detail, clearing 1 clears it. ERRCMD with 8 set pulses |
| F16 | T09, R04 | TC rule with 32 normal codes outstanding, then 63 | CCERR bit 16 at 32, count fields 0x2000 and 0x3F00. At 63 no new submission until one code returns. The model has no such backlog |
| F17 | V14-V15, S04, T03, T05 | write set 3 with ID 5 and OPT = 8, then write only SRC with ID 2. Use STATIC and repeat ESR after completion | PRIVID reads 2, both calls carry ID 2. Set unchanged by service |
| F18 | Q01-Q07, S01, T02-T05 | ESR 0, 1, 2. Route 2 to queue 1. During copy of 0 read ESR and SER, rewrite SRC of 1 and post ESR 1 again | order 0, 1, 2. 1 uses new SRC. ESR and SER bit 1 visible before submission. EMR bit 1, one copy of 1 |
| F19 | S04, T01-T06 | constant source at 0x1000, FWID 2, a=8, B step 0, incrementing destination | source bytes 0x1000 to 0x1003 twice. Eight successive destination bytes. Swap SAM for DAM to test the other wrap |
| F20 | E05-E06, V02-V03, R02, R05 | raise 4 twice without release. Clear ER while high, enable 4, release then raise, disable | no service until the last rise. EER and ER clear at end. A read of ECR is zero |
| F21 | V07-V10, V20-V21, R01-R05 | map 7 to set 127 word 7. Write queue 1 for DMA 31, QDMA 7. Write 0xFF to QUEPRI and 0x11 to low byte of QWMTHRA. Set QEER through shadow with QRAE bit 7 only | 0xFFC, 0x10000000 in each route word, 0x77, 0x1011, QEER 0x80. Unit 1 ignores both routes. Write 0x1000 to its threshold and read back 0x1000 |
| F22 | Q01-Q11, I02, I05, S11, V21 | STATIC one-byte set 0 chains to 0. Write ESR 1 (bit 0). Repeat with set 1 chaining to 1 and ESR 3 | first run 65536 pairs, direct CER 0, QSTAT 0. Second run 65536 pairs, head 15, slots 15 and 0 hold 0x80 and 0x81, QSTAT 0x0002020F. Both set CCERR 0x10000 once |
| F23 | E02-E04, V04, V11, R04 | block 3 with null ESR, then post ESR 3 twice. Repeat with QDMA 2 mapped to static null set 40. Read CCSTAT, then clear secondary and misses | ESR 8, QER 4, both miss bits set, CCSTAT 0x13 with QEER on. QSECR drops QER, SECR services the waiting ESR. Use a valid set 3 before SECR |
| F24 | T03-T07, S10-S11 | copy 8 aligned bytes with TCINTEN. Fail the second write in the model. Repeat with early code, then fail the first read | first four bytes stay written. Normal IPR absent, early IPR set. Failed read sends no write. TC rule reports BUSERR, write status 9 or read status 1 for address errors |
| F25 | T02-T06, V14, R03 | AB, a=8, b=8, DBS 32, SRC 64, DST 191, steps 8 and 10. Then change a to 3 | first run reads 32 twice, writes 8 eight times. With a=3 and steps 3,3, no merge. Model uses paired calls, limited by both alignments |
| F26 | I01, V05-V07, V14-V15, E07 | enable two regions for code 5, post one completion, use global IEVAL. Trigger QDMA by a halfword write to CCNT of a valid set with no code | each region gets two pulses in all. Word 7 keeps only low 16 bits. One trigger on the halfword |
| F27 | V03, V08, V14-V15, E07-E08, S08-S10 | use QDMA 0 on set 40, word 0. Write the lower half of OPT, then a whole word with STATIC clear and LINK 0xFFFF. Disable QDMA after drain | halfword does not fire. Whole word copies once, then the null link triggers once. QEMR and QSER bit 0 set, QEER clear after disable |
| F28 | V03, E03-E06, R01-R04 | enable ER 5. During a copy post two pulses of 5 before another scan. Read ER then EMR | ER and EMR bit 5, one copy of 5. With EER off keep ER only until enabled |
| F29 | Q01-Q11, V04, R04 | in F22 first run, read CCSTAT. In the second read CCSTAT, QSTAT and slots. Clear the secondary of 0 during the next copy of 1, then read QSTAT before return | first direct is not logged. Second has EVTACTV, QUEACTV0 and ACTV (0x10011). A secondary clear leaves slot 0 live |
| F30 | V09-V10, V12, R04, Q04-Q07 | use route 1 on DMA 0 and 1, limit 1 on Q1. Write ESR 3. Clear error 2 | one bypass and one logged ESR 1, Q1E0 0x41, QSTAT1 0x01010001. Clear gives 1. Q0 stays empty |

### 2. Goes on the same

| Test | Moment | What follows |
|---|---|---|
| S01 | F02 with ER 16 disabled, before EESR | one copy without another edge |
| S02 | F20 with the line high and ER cleared | another high does nothing until low |
| S03 | F07 after drain | head 15, history and peak survive the next write |
| S04 | F23 with both secondary bits set and new events pending | blocked until clear. QSECR drops its event |
| S05 | F08 after one and then two submissions | next array, then the reloaded frame |
| S06 | F11 before the first trigger and after the linked copy | two copies at the trigger, then the static set stays |
| S07 | F13 with both codes pending | silence until IEVAL or a fresh rise |
| S08 | F22 after either limit. Read, then clear CCERR with a write | read leaves work waiting. The write resumes it, sets bit 16 again and gives one new error pulse |
| S09 | F22 second run, write OPT of 0 to stop its chain, with 1 still chaining | 1 goes first. For a finite test, use a nested write to clear OPT of 1 too |
| S10 | F04 before EEVAL | one more error pulse. No pulse on restore |
| S11 | F18 before the outer write | same nested reads, new SRC and ordered copies |
| S12 | F21 after setup | same readback and shadow gates |

### 3. Nothing too much

| Left out | At | What differs |
|---|---|---|
| `ram` | S05, use nonzero fields in turn | readback, address, count, link or code |
| `map`, `route` | F05 before word 7 | trigger or route readback |
| `priority` | S12 | QUEPRI |
| `drae`, `qrae` | S12 with DRAE0 bit 3 set too | shadow reads of EER and QEER with both bits enabled |
| `high` | S02 | another high sets ER |
| `er` | S01 | no copy |
| `eer` | F20 after enable | no copy on the next edge |
| `esr`, `qer` | S04 | pending bit or service after SECR |
| `cer` | block 9 by a null set before F12, then take the first event | CER 9 missing, no copy after SECR |
| `qeer` | S06 before trigger | no copy |
| `ser`, `qser` | S04 | secondary readback, or service on the next unrelated write |
| `emr`, `qemr` | S04 before EMCR and QEMCR | miss readback |
| `ier`, `ipr` | S07 | IEVAL pulse or pending bits |
| `slot`, `head`, `peak` | S03 | history or QSTAT |
| `used` | S08 with both slots live | QSTAT and copies |
| `direct` | S08 with only the direct event | no further copy |
| `limit` | F06 after setting 2, F21 on unit 1 | no threshold error or wrong readback |
| `ccerr` | S08 or S03 | error readback or EEVAL |

## 5. Comparison with the code

Line numbers below are in `am1808_edma.c` unless named. The model uses the DMA provider
directly (313–333, 590–606). `athrill_device.c:2033–2065` calls it on each change.
`protocol_dma.c:7–18, 187–224, 254–293` belongs to the stream model
(`stm32_dma.c:308`). Its channel, packing, address and cycle state do not enter this CC.

| Member | Class | Meaning |
|---|---|---|
| `Edma.device` | P | `Am1808Device.node, target_ops, target, resources, context, base` from create and connect (`am1808.h:8–15, 41–58`) |
| `Edma.completion, error, regions` | P | resolved lines, number of completion lines (590–606) |
| `Edma.queue_count` | worked out | 1 at 0x01E30000, else 2 (585) |
| `Edma.state` | X | `Controller` below, lines 27–36 |
| `sets[].word` | X | `ram`, `ParameterSet` at 17–19. Keep raw OPT even for N1 |
| `mapping, queue_number, threshold, priority` | X | `map, route, limit, priority`, packed as above (423–448). Unit 1 route words are zero. Keep the high threshold field there too (O4) |
| `queues` | X | `Queue` at 21–25. On unit 1 the second queue is all zero |
| `entry, head, count, watermark` | X | `slot, head, used, peak`. All slots count, including old ones (243–249, 460–467) |
| `bypass, direct` | X | `direct` present exactly when bypass is true. Otherwise the byte is dead, use zero (238–241, 300–307) |
| `pending[0..3], enabled, quick_enabled` | X | `er, esr, cer, qer, eer, qeer` in that order (10, 335–357) |
| `secondary, quick_secondary` | X | `ser, qser`. A clear can separate them from the slots (229–234, 379–380, 405–407) |
| `missed, quick_missed, error` | X | `emr, qemr, ccerr`. Keep a false miss from N2 too |
| `lines` | X | `high` (320–326) |
| `access, quick_access` | X | `drae, qrae` |
| `interrupt_enable, interrupt_pending` | X | `ier, ipr` |
| `draining` | worked out | false at a save, true only inside the outer drain (278–310) |

For unit 1 the code lets `limit[1]` read back even though queue 1 is absent. In the code
test use both bytes of `threshold` in QWMTHRA. The direct event, live count and secondary
bits cannot be recovered from history. At the limit a pending bit may be clear even when
its event is in a slot (N3). Never add it back on restore.

### Was missing in F

| Lines | Change |
|---|---|
| E05–E06, Q01, V21 | The input keeps its last level. A nested call can post work before the outer one scans again (281–287, 313–328, 573) |
| Q02–Q11 | One scan can fill both queues. The bypass can still be live at the limit (216–310). Test F22 |
| V20, R04 | QUEPRI and CCCFG readback (445–448, 472–473). The master priority comes from SYSCFG, 17.2.13.4 |
| R01–R05, V08 | Byte lanes, the two channel masks and the seven usable set bits (412–428, 524–571, table 17-26) |
| T03, T05 | The merge needs all the tests in table 17-13. A step equal to ACNT alone is too little |
| V18–V19, T07 | ERRCMD uses any fault, even disabled. A bad CC address can also cause MMRAERR. ERRDET uses the TC options (17.2.11.2, tables 17-68, 17-71 and 17-72) |

### Existing bugs

F gives the rule. For tests 2 and 3 use the actual bits and calls below.

| | Code | F and source | Seen by the program |
|---|---|---|---|
| N1 | `am1808_edma.c:564–570` stores OPT as written. 153–167 passes only address, data and size | V14, R03. Table 17-15, PRIVID, on every PaRAM write | A write of SRC by ID 2 leaves the old ID in OPT. The bus sees no such ID |
| N2 | `am1808_edma.c:72–80`, 323–326 reports every repeat of a pending ER bit | E03, 17.4.2.5.1. The repeat needs EER | Two pulses with EER off set EMR and can pulse CC error. `test_am1808_edma.c:194–204` expects this |
| N3 | `am1808_edma.c:229–234` clears the event on entry, before 300–307 takes it. 76–80 tests only the pending word | S01, 17.2.4.1–2, 17.2.12 steps 2–4, 17.4.2.5.3 and 17.4.2.7.1 | In F18 the nested read sees ESR 0 with SER 2. The repeat starts a second copy of 1 instead of setting EMR. ER, CER and QER have the same early clear |
| N4 | `am1808_edma.c:480–482` gives only the two queue bits and 0x14 during drain | R04, table 17-42. Enabled events and the active bit must show | F23 reads zero for CCSTAT while ESR and enabled QER wait. Even the active bit is missing for a live queue at the limit |

### Open

| | Code and question |
|---|---|
| O1 | 51–59, 386–397, 493–498. DRAE gates pulses but a DRAE write alone sends none. Global IEVAL tests all wired regions. 17.2.9.1.1 expects a fixed DRAE. Table 17-57 gives examples for shadow IEVAL only |
| O2 | 379–380, 405–407 leave the slot in place when clearing secondary. ECR clears only ER. Tables 17-44, 17-51 and 17-63 give the bits but the fate of a queued copy is unclear |
| O3 | 113–125, 188–197. Null and dummy use the final code. Only a link sets QER again. Table 17-2 says QER is set for both, even though a static dummy should stop. 17.2.5.3 leaves the code choice unclear for mixed counts |
| O4 | 423–448, 472–473, 494–497. CCCFG says one queue on unit 1. Table 17-25 gives two, and table 17-41 gives both threshold fields without a unit split. QUEPRI stores 0x77 at most. Does the second threshold field exist on unit 1? F keeps it, with 0 after a reset, as the code does |
| O5 | 119–125, 221–226, 564–571. Bad links give a null set, bad routes wait, OPT keeps even reserved bits. Table 17-15 and 17.2.3.2.12 give valid use. The writer ID for a link copy is unclear |
| O6 | 248–250, 508–515. Threshold is tested on entry only. Does lowering it or clearing while still over it raise an error at once? Table 17-41 gives the level. Tables 17-34 and 17-42 give 31 and 63 for distinct limits. The count for early codes is unclear |
| O7 | 153–172, 199–213. A failed call stops the copy. The manual gives the fault but leaves the fate of the rest and the code unclear. Ports that take constant mode and their sizes need a board rule |

### Simplifications

| | What | Source |
|---|---|---|
| L1 | The whole drain runs in one call, scanning all channels each time. No TC overlap, clock, PSC gate or bus wait survives. A nested call sees the live CC, including the updated PaRAM. T02–T06 and T09 give the chip rules | nested calls at 281, bypass at 235–236 and order at 255. The rest was written nowhere until now |
| L2 | Paired reads and writes of 1, 2 or 4 bytes (153–170). No DBS split, master priority, RDRATE pace, read holes, write tags or TC data FIFO. The bus can see a different order and size from F14 and F25 | written nowhere until now |
| L3 | No TC fault checks or error reports, even for bad alignment or a failed bus call (153–172, 202–213). No TC history, address check or error port in this model. The board owns the windows | idle status in adding-a-board.md, lines 248–249. The rest was written nowhere until now |
| L4 | Q08 yields after 65536 transfers, using TCCERR even with no code outstanding. A write or fresh edge resumes it | comment at 295 and code at 296–298 |
| L5 | Reset picks zero for undefined content (609–613). Unused CC offsets read zero. Bad DMA line numbers fail. No chip timing for ties between separate calls | written nowhere until now |

## 6. Decisions

A line changes only together with F. All points are in hakoniwalab/athrill-device#287.

| | Considered | Decided, and why |
|---|---|---|
| N1 to N4 | as the code, or as the manual | as the manual, which is clear |
| O1 to O7 | a guess, or as the code | as the code, until a chip tells |
| L1 to L5 | a TC with time, or a drain in one call | one call. The rules of the TC stay here for reference |

### What a correction adds to X

The state is saved as the model has it today. When one of these points is corrected, the values are added and the version of the part's saved
state goes up. A file with the older version is refused.

| | Added | Why not now |
|---|---|---|
| N1 | perhaps the writer of a queued event, if O5 finds that a link copy needs it | the saved OPT words have room for the ID |
| L1, L2 | requests under way: bytes read and not written, tags and the pace | left out on purpose: a drain ends within its call |
| L3 | the fault bits, their enables and the detail of each TC | the board gives idle windows |

None of the other points adds a value.

### Checked by running

`tests/state/am1808_edma.c` applied all 73 lines of F, 15 moments, 49 saved values: every line was used, every moment was met, and each value made a difference
when left out. With broken values the restore took 185 of 200 states, and none did harm. Its runs are slow, so there are fewer states.
