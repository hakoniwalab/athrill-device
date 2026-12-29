# AM1808 MMC/SD controller

Manual: AM1808 Technical Reference Manual, SPRUH82C, 26.1–26.4. Data sheet: SPRS653E,
tables 6-6, 6-12 and 6-39. Board rules: `docs/adding-a-board.md`, `docs/device-tree-design.md`,
ADV-SD-001 to 004 and ADV-SDMMC-B001 to 003 and B005. Numbers below have the prefix `ADV-MMC-`.

One host and one SD card. The card in [sd-card.md](sd-card.md) answers at once. Its bytes, address and
command state are there. Here the clock runs between calls. The board guide gives each FIFO burst its
own deadline. The manual also gives the order at the two ends of a block. A save is between calls, even when EDMA can call back inside a burst.

## 1. Parameters P

| Name | From | Meaning |
|---|---|---|
| `base` | `ti,da830-mmc`, `reg` | MMCSD0 at 0x01C40000 or MMCSD1 at 0x01E1B000 |
| `mmc_hz`, `machine_hz` | function clock, machine | clocks per second, both positive |
| `power` | PSC | on for this model. No PSC input reaches the host |
| `irq`, `sdio` | `interrupts` | MMC then SDIO, 16 and 17 or 72 and 73 |
| `rx`, `tx` | `dmas` | EDMA0 events 16, 17 or EDMA1 events 28, 29 |
| `card` | `zephyr,sdmmc-disk` child | `command(index,arg)`, `read(n)`, `write(bytes)`, `done` |
| events | processor, DMA | register reads and writes, with the byte lanes used |
| events | card | immediate response and data direction, bytes on a read. No card or no image gives silence |
| events | clock | T, tick, reset and the order of calls at T. Within a tick the command wins a tie |

The board has no removal, bad CRC or SDIO function (adding-a-board.md, lines 258–264).
The host still has read wait. The card's own state is in [sd-card.md](sd-card.md).

## 2. Hidden state X

| Name | Type | Range | Meaning |
|---|---|---|---|
| `ctl` | u16 | mask 0x7C7 | reset, width, edge and byte order |
| `clk` | u16 | 0..0x3FF | MMCCLK |
| `im` | u16 | mask 0x3EFF | MMCIM |
| `tor`, `tod` | u32, u16 | 0..0x3FFFF, any | MMCTOR and MMCTOD |
| `blen`, `nblk` | u16 each | 0..4095, 0..65535 | block length and count. Zero length is prohibited |
| `cmd`, `arg` | u16, u32 | bit 6 clear, any | MMCCMD without DMATRIG, MMCARGHL |
| `rsp` | 4 u32 | any | MMCRSP01, 23, 45, 67, low word first |
| `idx`, `drsp` | u8 each | any | MMCCIDX and MMCDRSP |
| `drr`, `dxr` | u32 each | any | data port latches |
| `ioctl`, `ioen`, `istat` | u8 each | 0..3, 0..3, 0 or 2 | SDIOCTL, SDIOIEN, SDIOIST |
| `fctl` | u8 | 0..31 | MMCFIFOCTL |
| `flags` | u16 | mask 0x161F | MMCST0. Only bits 0..4, 9, 10 and 12 have sources |
| `fifo` | bytes | at most 64 | oldest first, for either direction |
| `nb` | u16 | any | MMCNBLC, also readable at rest |
| `c` | choice | idle, send, reply, timeout | command phase |
| `sent_arg` | u32 | in send only | argument at the command write |
| `answer` | reply | in reply only | short or long, has index, one or four words high first, data direction |
| `c_time`, `d_time` | pair each | u64 due, rest 0..mmc_hz-1 | clock and fraction, including a reusable last edge |
| `d` | choice | idle, timeout, payload, trailer, program, wait start, waiting | data phase. Idle can mean stalled |
| `length`, `left` | u16 each | 0..4095 | latched block size and bytes left, including a burst in flight |
| `chunk` | u8 | 1..64 in payload | size chosen when armed |
| `writing`, `endless` | bool each | | direction and stream choice at data start |
| `dma` | bool | | trigger set, even if no data yet |
| `requested` | u8 | 0..64 | bytes still owed on the current FIFO request |

### Conditions

| | |
|---|---|
| C01 | Only send uses `sent_arg`. Only reply uses `answer`. A short answer has one word. No reply with TOR zero leaves the command idle |
| C02 | `left > 0` means `1 <= left <= length`. Idle with bytes left is a stall. A trailer or program has `left = 0`. Program needs a write |
| C03 | While a block is live, `nb > 0`, and `endless` gives `nb = 0xFFFF`. A finite count can also be 0xFFFF |
| C04 | In payload `chunk <= left`. A timed read has room for the chunk and a timed write has its bytes. Keep the size even if FIFOLEV changes. With the wrong port direction a program can break the room or data rule (N6). A restore refuses such a state |
| C05 | `requested` is independent of ready bits and DMA. A request can outlast data. Clearing a ready bit need not end it |
| C06 | Only send, reply and command timeout have a command deadline. Only data timeout, payload, trailer, program and wait start have a data deadline. Waiting has no deadline |
| C07 | The SD bus uses 1 or 4 bits. Width code 2 is for MMC. Keep the programmed length, direction and width fixed during normal data (26.4.8, tables 26-6 and 26-13) |
| C08 | The register masks above apply. Read wait can set SDIOIST bit 1 even without an SDIO card |
| C09 | A clock stop freezes both paths. A running deadline is at or after the clock last settled. The clock products and sums fit u64 |
| C10 | A data timeout has no block in flight. Drop `length` and `endless` when no block is live. Keep `writing` even at rest. A later port access can use the last direction after STOP or reset |
| C11 | Without a card there is no payload, trailer, program or wait, and `left = 0` |

### Worked out, never saved

```text
DATRST, CMDRST, WIDTH0, DATEG, WIDTH1, PERMDR, PERMDX = ctl bits 0,1,2,7:6,8,9,10
CLKRT, CLKEN, DIV4 = clk bits 7:0,8,9
div          = (DIV4 ? 4 : 2) * (CLKRT+1)
card_hz      = mmc_hz / div
width        = WIDTH1 ? 8 : WIDTH0 ? 4 : 1
TOR          = tor & 255
TOD          = (tor >> 8) << 16 | tod
CMD, PPLEN, BSYEXP, RSPFMT, DTRW, STRMTP, WDATX, INITCK, DCLR = cmd bits 5:0,7,8,10:9,11,12,13,14,15
send_clocks  = (INITCK ? 80 : 0) + 48
reply_clocks = [0,48,136,48][RSPFMT]
FIFORST, FIFODIR, FIFOLEV, ACCWD = fctl bits 0,1,2,4:3
level        = FIFOLEV ? 64 : 32
access       = 4 - ACCWD
burst        = min(left,level)
data_clocks  = 8 * burst / width + (left = length ? 1 : 0)
more         = endless or nb > 1
need         = left + (more ? length : 0)
free         = 64 - |fifo|
FIFOEMP      = |fifo| < access
FIFOFUL      = free < access
DRFUL        = not FIFODIR and free = 0
DXEMP        = not FIFODIR or fifo = []
CLKSTP       = not CLKEN or (left != 0 and d = idle)
BUSY         = d = program
MMCST1       = FIFOFUL<<6 | FIFOEMP<<5 | DRFUL<<3 | DXEMP<<2 | CLKSTP<<1 | BUSY
SDIOST0      = 1 | (d = waiting)<<2
ready        = flags & 0x600
irq_level    = (flags & im) != 0
next         = earliest active due if CLKEN, else none
```

The two FIFO tests count whole accesses (26.2.4, table 26-29). The shifter flags use the
model's burst boundaries. DAT3 reads low, DAT1 high. At hardware reset the figure gives
MMCST1 = 2 (figure 26-20). The code uses the formulas at once and reads 0x26. See N1.

A span of `n` card clocks costs `n * div * machine_hz` parts of a machine clock, with
`mmc_hz` parts per clock. The first burst pays one start clock. The trailer costs 16
CRC clocks and one end clock (tables 26-2 and 26-3). A 32-byte burst on four pins
takes 64 payload clocks. See W01 and the clock tests for rounding.

## 3. F

The names in MMCST0 and MMCIM use the same bits (tables 26-8 and 26-10). Bits 0..4
are DATDNE, BSYDNE, RSPDNE, TOUTRD and TOUTRS. Bits 9..13 are DXRDY, DRRDY, DATED,
TRNDNE and CCS. Give IRQ changes before a DMA call. A receiver can use the FIFO during
the call. Continue with the new state on return.

### Steps that events have in common

```text
I01  irq_level changes : -> irq(irq_level)
I02  DAT3 rises with DATEG bit 0 or falls with bit 1 : flags.DATED := 1
I03  command completion signal, where supplied : flags.CCS := 1

G01  request(n) : requested != 0 or n = 0 : stop
G02      requested := n; set DXRDY if writing, else DRRDY
G03      dma : pulse tx if writing, else rx
G04  pulse a DMA line : if active, mark repeat and return. Else mark active
G05      clear repeat; -> high; -> low; if repeat go to G05. Clear active
G06  ask for write : need > |fifo| and |fifo| < level : request(min(level,need-|fifo|))
G07  port takes or gives n bytes : requested := max(0,requested-n)
G08  after receive : if requested = 0 and (|fifo| >= level or (|fifo| > 0 and left = 0)) :
         request(|fifo|)
G09      after the last read request is served, if nb = 0 and d = idle and fifo = [] : dma := 0

W01  schedule(path, phase, t, n) : use path's (due,rest). If idle and due != t : rest := mmc_hz-1
W02      parts := n*div*machine_hz + rest; due := t + floor(parts/mmc_hz); rest := parts mod mmc_hz
W03      set phase; -> request_tick
W04  arm(t) : left = 0, d != idle or FIFORST : stop
W05      read and free < burst, or write and |fifo| < burst : wait for a whole burst, stop
W06      else chunk := burst; schedule(data,payload,t,data_clocks)
```

G01–G09 use port accesses as service, including CPU access. The request takes the byte
count before the call. A short final read counts too. If more bytes arrive while service
is due, G08 can send the next request at the last access. The falling edge comes first
(26.2.6–7, figures 26-9 and 26-10, am1808.h, lines 21–38).

For a new access use `t = T`. In a tick use the edge time for the next span. An access
inside a callback still uses the machine's now. A stopped clock holds the same distance to
each edge. In the formulas use due times shifted forward by the time spent stopped, even
for an idle path. The clock helper adds `rest` before division (athrill_clock_rate.h,
lines 95–106). A fresh span rounds up. An unbroken path carries its fraction.

```text
T01  tick(T) : if CLKEN, take the earliest active edge <= T, command first on a tie
     If there is no such edge go to T03
T02      run its K, B, D or L step at the edge; go to T01 with the new state
T03  return deadline, can skip, interval := next-T or no event if next is absent
```

### Register access

Offsets are in bytes (table 26-5). Within 0x1000 use 1, 2 or 4 bytes that fit in one
word. Return -1 for an invalid access. Shift writes up by 8 times the byte offset in
the word and merge stored fields. Shift reads down by that amount and take just the
requested bytes. Unknown offsets read zero and ignore writes. A partial read of ST0
clears the same flags as a full read. On a data port let `w = min(size,access)`.
Byte i has weight `2^(8*i)`, or `2^(8*(w-1-i))` with the matching PERM bit set.
DXR uses the low bytes of the value as supplied. DRR packs into the low bytes before
lane extraction (26.2.5, figure 26-8, am1808.h, lines 86–107).

```text
R01  0x08 MMCST0 : return flags, then flags := ready
R02  0x0C MMCST1, 0x68 SDIOST0 : as worked out
R03  0x24 MMCNBLC : nb
R04  0x28 MMCDRR : if empty, FIFODIR or FIFORST : return drr
R05      else take n := min(w,|fifo|) bytes; drr := packed value, fill unused bits with zero
         clear DRRDY; G07, G08, G09; arm(T); return the packed value from this read
R06  0x30 MMCCMD : cmd, bit 16 always zero
R07  0x38 + 4*i : rsp[i], i = 0..3; 0x48 MMCDRSP : drsp; 0x50 MMCCIDX : idx
R08  0x70 SDIOIST : istat; 0x2C MMCDXR : dxr; other stored controls : as stored

V01  0x00 MMCCTL : ctl := v & 0x7C7; -> request_tick after V02 and V03
V02      CMDRST : c := idle; cmd, arg, idx, rsp := 0; clear RSPDNE, TOUTRS, CRCRS, CCS
V03      DATRST : stop data; clear FIFO; set DXRDY; clear DATDNE, TRNDNE, TOUTRD, BSYDNE,
         CRCRD, CRCWR; nb := 0xFFFF; drr, dxr, drsp := 0
V04  0x04 MMCCLK : clk := v & 0x3FF; pause or resume both paths on CLKEN change; -> request_tick
V05  0x10 MMCIM : im := v & 0x3EFF
V06  0x14 MMCTOR : tor := v & 0x3FFFF; 0x18 MMCTOD : tod := v & 0xFFFF
V07  0x1C MMCBLEN : blen := v & 0xFFF; 0x20 MMCNBLK : nblk := v & 0xFFFF
V08  0x2C MMCDXR : dxr := v; if not FIFODIR or FIFORST or free < w : stop
V09      append w bytes in PERMDX order; G07
         DXRDY := |fifo| < level and not (left > 0 and not more and |fifo| >= left); arm(T)
V10  0x34 MMCARGHL : arg := v; 0x28 MMCDRR : drr := v
V11  0x38 + 4*i : rsp[i] := v; 0x48 : drsp := v & 255; 0x50 : idx := v & 255
V12  0x64 SDIOCTL : ioctl := v & 3; if RDWTRQ clears in waiting : d := idle; arm(T)
         0x6C SDIOIEN : ioen := v & 3
V13  0x70 SDIOIST : clear the ones written
V14  0x74 MMCFIFOCTL : fctl := v & 31; FIFORST : clear FIFO
         if also in payload : d := idle; -> request_tick
V15      if not FIFORST : if left and writing and dma : ask for write; then arm(T)
V16  0x30 MMCCMD : start(T,v)
V17  clear FIFO : fifo := []; requested := 0; clear DRRDY and DXRDY
```

The two ready bits survive ST0 reads (26.4.3 and the board guide). For CPU writes put
the first data in the FIFO before the command. No threshold event starts a CPU write
(26.2.7.2, 26.3.2). The table on DXRDY and the interrupt text disagree on a write.
V09 uses the code's threshold rule. A write that sets DXRDY here must also obey I01.

### Command and answer

```text
K01  start(t,v) : CMDRST or no power : stop
K02      v bit 16 and (v = 0x10000 or (v & 0xFFBF) = cmd and c != idle) :
         dma := 1; if left and writing : ask for write
         else if requested and not writing : pulse rx; stop this command write
K03      cmd := v & 0xFFBF; sent_arg := arg; DCLR : clear both ready bits
K04      WDATX : stop data; dma := v bit 16
K05      schedule(command,send,t,send_clocks)
K06  send edge : answer := card.command(CMD,sent_arg), or none with no card
K07      CMD 0 or 12 : stop data
K08      RSPFMT = 0 : c := idle; go to K13
K09      no answer : TOR != 0 : schedule(command,timeout,t,TOR); else c := idle; stop in either case
K10      answer present : schedule(command,reply,t,reply_clocks)
K11  timeout edge : c := idle; set TOUTRS
K12  reply edge : c := idle; idx := answer.has_index ? CMD : 63
         short : rsp[3] := answer.words[0]; replace bits 23:16 of rsp[2] by 1
         long : rsp[3-i] := answer.words[i] for i = 0..3
K13  command done : set RSPDNE; if BSYEXP also set BSYDNE
K14      if not WDATX or DATRST : stop
K15      answer.data = (DTRW ? write : read) and blen != 0 : begin data(t)
K16      else if not DTRW and TOD != 0 : schedule(data,timeout,t,TOD)
```

A match in K02 ends the write. A command posted with CLKEN off waits for the clock.
The card supplies no gap or command busy time. K12 uses the card's kind for placement,
the requested format for the time (tables 26-18 to 26-24). In a short response the last
byte belongs in bits 7:0 of MMCRSP5, hence bits 23:16 of `rsp[2]` by figure 26-34.
The code writes the low byte instead (N2). The host uses 1 for the end bit here, with
no CRC from the card.

### Data and the clock

```text
B01  begin data(t) : writing := DTRW; endless := STRMTP or nblk = 0
B02      nb := endless ? 0xFFFF : nblk; length := blen; left := length; requested := 0
B03      writing and dma : ask for write
B04      arm(t)
B05  data timeout edge : stop data; set TOUTRD

D01  payload edge : n := chunk; left := left-n; d := idle
D02      read : append card.read(n) to fifo; request(|fifo|)
D03      write : -> card.write(first n bytes); remove them; ask for write
D04      left != 0 : arm(t); stop
D05      read and not more : set TRNDNE
D06  last word of a finite write enters the shifter : set TRNDNE (separate event)
D07  after D04 with left = 0 : schedule(data,trailer,t,17)
D08  trailer edge, read : finish block(t)
D09  trailer edge, write : drsp := 5; schedule(data,program,t,1)
D10  program edge : set BSYDNE; finish block(t)

L01  finish block(t) : -> card.done; d := idle; if not endless : nb := nb-1
L02      nb = 0 : keep_rx := dma and not writing and requested != 0 and |fifo| > requested
         stop data; dma := keep_rx; set DATDNE; stop
L03      left := length; writing : ask for write
L04      read and RDWTRQ : schedule(data,wait start,t,2); stop
L05      arm(t)
L06  wait start edge : d := RDWTRQ ? waiting : idle
L07      waiting and RWSEN : istat |= 2; -> pulse(sdio)
L08      arm(t)
L09  stop data : left := 0; d := idle; dma := 0
```

D06 is a separate shifter event (26.2.9.7.8, table 26-4). The model has only a burst boundary and
sets the bit after the card write there. D05 and D06 precede DATDNE, which waits for
the check and any programming (26.4.3, note 2). The card gets done at each block. It
returns to TRAN for a single block. A multiple transfer still needs CMD12 (26.3.6–9,
sd-card.md C10 and D06). L09 leaves `nb`, FIFO bytes, ready bits and `requested` alone.
L02 keeps DMA only for a final read still behind another request (N4).
The separate read wait lasts until V12 clears RDWTRQ. The status bit needs V13 as well
(tables 26-25 to 26-28).

### Reset

```text
Z01  hardware reset : zero registers, phases idle, fifo := []; clk := 0xFF; blen := 512
Z02      reset data as in V03; both (due,rest) := (0,mmc_hz-1); clock stopped at T
         -> request_tick; MMCST1 reads 2 at reset
Z03  emulator software reset : no change
```

See 26.2.8, figures 26-17 to 26-26 and 26-42. Reset of the host does not send CMD0.

## 4. Test specifications

Use `mmc_hz = machine_hz`, CLKRT 0, DIV4 clear, CLKEN on. One card clock is two
machine clocks. Use four pins, 32-byte bursts, little endian, a selected card and one
block for data unless stated. Set FIFODIR for writes. Use the correct response format.
Read ST0 after a command before checking data flags. Run test 2 at every call boundary.
Times for bursts start at data start. The values in parentheses give code results where
they differ. A test of a chip signal needs a source for that signal.

### 1. As F says

| Test | Lines | Stimulus | Expected |
|---|---|---|---|
| F01 | Z01-Z03, R01-R03, R06-R08 | hardware reset, then software reset during a command | CLK 0xFF, BLEN 512, NBLC 0xFFFF, ST0 0x200, ST1 2 (0x26), SDIOST0 1. Software reset leaves the command running |
| F02 | V01-V04, V10, V16, K01, K03-K08, K13-K14, T01-T03 | CLKRT 0, then CMD0 with INITCK while off, enable at 20. Repeat with CMDRST set | no call while off. With clock on, 80 + 48 card clocks, call at 276, RSPDNE with no reply. CMDRST prevents posting |
| F03 | K05-K06, K10, K12-K14, R07, V11 | CMD8 with arg 0x1AA. Fill response words with ones before reply | send at 96, reply at 192. CIDX 8, RSP67 0x1AA, RSP45 0xFF01FFFF (0xFFFFFF01). Other words unchanged |
| F04 | K06, K10, K12, R07 | stub gives CMD2 with R2 bits 127:0 equal to 0x00112233445566778899AABBCCDDEEFF | reply at 368. CIDX 63, words from 0x38 up are 0xCCDDEEFF, 0x8899AABB, 0x44556677, 0x00112233 |
| F05 | V05-V06, K09, K11, I01, R01, T03 | CMD5, TOR 7, enable TOUTRS. Repeat with TOR zero | no flag at 109, TOUTRS at 110. Read drops IRQ. Zero gives no timeout or next edge |
| F06 | V06, K15-K16, B05 | CMD13 with read data requested, TOR register 0x100, MMCTOD 2 | TOD 65538, TOUTRD 131076 clocks after reply, at 131268. Zero TOD gives no deadline |
| F07 | I01-I03, K13, R01, V05 | inject DAT3 rise then fall with DATEG 3, CCS, then CMD7 with BSYEXP and no busy. Enable mask after flags set | DATED, CCS, RSPDNE and BSYDNE give 0x2806 plus ready bits. IRQ high on mask write, low on read. No pin or CCS input in model |
| F08 | V07, V14-V16, B01-B04, W01-W06, D01-D02, D04, R04-R05 | CMD17, read one word at first burst, then seven more | 32 bytes at 130, DRRDY clears on first read, second 32 at 258. Next interval 128 |
| F09 | R04-R05, V08-V09, R02, V15 | put 1,2,3,4,5 in FIFO via DXR, switch to receive. Read a word, then in a new run two halves. With one byte left set ACCWD to 3 then 0 | word 0x04030201, halves 0x0201 and 0x0403. FIFOEMP false then true |
| F10 | G01-G05, G07-G08, D01-D02, D04, I01, R01, R05 | DMA read, enable DRRDY. Read one word inside the first call. Leave 28 owed past second burst, then read seven words | high IRQ before rx, low on read. No second call at 258. Last access requests 32 bytes, one new rx pulse. Next burst due at 386 if room |
| F11 | W04-W06, R04-R05, D01-D02, D04, R02 | leave two bursts in FIFO. Free 28 bytes, then 4 at T | ST1 0x4E while full. No third burst at 28 free. With 32 free, due at T+128 |
| F12 | V14-V16, K03-K04, K15, D01-D02, D05, D07-D08, L01-L02, L09, G09 | CMD55 then ACMD51, BLEN 8, NBLK 1, DCLR and DMATRIG | at 34, DRRDY and TRNDNE, one rx event. At 68, DATDNE, NBLC 0. Last 8 bytes still readable, first word 0x3502 |
| F13 | V08-V09, G06-G07, D01, D03-D04, D06-D07, D09-D10, L01-L02 | prefill 32 bytes, CMD24 by CPU, refill on each tx ready | no start event. 15 refills, first at 130. TRNDNE on last word (at 2050). DRSP 5 and BUSY at 2084, BSYDNE and DATDNE at 2086 |
| F14 | B01-B04, L01-L05, L09, K06-K07 | CMD18, two blocks, drain each burst, then CMD12. Repeat with NBLK 0 and stop after two | NBLC 2, 1 at 2084, 0 at 4168. Stream stays 0xFFFF. CMD12 stops data at send edge, card returns to TRAN |
| F15 | V01-V03, V12-V15, V17, R08 | write both SDIO controls, reset FIFO with a ready read pending, then reset data and command | controls read back, SDIOIST 0. FIFO reset clears both ready bits and owed count. Data reset sets DXRDY and NBLC 0xFFFF. Command reset clears CMD, ARG, CIDX and responses |
| F16 | V01, V04, V15, W01-W06 | 64 bytes, level 64, DIV4 and CLKRT 2, one pin, then four | 6156 and 1548 clocks to payload end, including start. Trailer adds 204 in each |
| F17 | K02-K05, V16, R06, G03 | issue read, then repeat same word with DMATRIG before send edge. Try trigger alone after first burst in a new run | bit 16 reads zero. One command. First run pulses rx at first burst. Second pulses rx at trigger for the outstanding bytes |
| F18 | G01-G09, D02, D05, L02, R05 | CMD55 then ACMD13, BLEN 64, DMA. Leave first 32 owed until after DATDNE. Drain those 32, then the rest | two bursts at 130 and 258, done at 292. Last 32 still present, a second rx event due (DRRDY set but no DMA pulse). After the rest, no request or DMA |
| F19 | T01-T03, K11, D01-D02, R01 | during CMD18 post CMD5 at 148 with TOR 7. Read ST0 after the tick at 258. Repeat with CMD12 at 162 instead | timeout first, both TOUTRS and DRRDY visible after tick. CMD12 cancels the tied burst, no card read then |
| F20 | V01, V08-V09, R04-R05, R08 | write 0x01020304 with PERMDX and FIFODIR, switch to receive, read with PERMDR off then on in a new run | bytes 1,2,3,4. Words 0x04030201 and 0x01020304. DXR reads 0x01020304 |
| F21 | V12-V13, L01-L08, R02, R08 | CMD18, two 64-byte blocks, level 64. Set RDWTRQ and RWSEN. Drain first block, clear status, release at 400 | first block done at 292. At 296 SDIOST0 5, SDIOIST 2 and one SDIO pulse. Write 1 leaves 2, write 2 clears. Release gives SDIOST0 1, second done at 692 |
| F22 | K04, K15, B01-B04, G01-G07, D03, L03 | CMD25, DMA, two 512-byte blocks, empty FIFO, supply 32 at every tx pulse | first tx at data start, then 31 more, last at 1922 in block two. Each block costs 2086. Done at 4172, CMD12 still needed |
| F23 | W01-W03, V04, T01-T03 | CMD8 at 0, stop at 30, resume at 80 with CLKRT 1 | no deadline while off. Send at 146, reply at 338. Divider change affects only the new span |
| F24 | R04-R05, V08-V10, V14-V15, V17 | write DRR 0x12345678, read empty. Try DXR with wrong direction. Set ACCWD 1 and FIFODIR, send 0x44332211, switch to receive | DRR returns 0x12345678. Wrong direction stores DXR only. Three bytes 11,22,33 hex, read 0x00332211. FIFO reset empties it |
| F25 | W01-W06, V14-V15, D01-D02 | CMD17, change FIFOLEV to 64 before first 32 arrive. Reset FIFO during a new burst, then release | first chunk still 32 at 130. Next waits for 64 free. Reset cancels a running burst, release arms from that clock |
| F26 | K06, K10, K12, R07 | CMD55 then ACMD41, then CMD2, CMD3. Post CMD8 with 0x1AA, change ARG to 0x155 during send | OCR 0xC0FF8000, CIDX 63. R6 0x12340500, CIDX 3. CMD8 uses argument at posting |
| F27 | V05, R01, I01, G02 | enable RSPDNE and DRRDY, leave RSPDNE set through a read burst. Then read ST0 and DRR | IRQ stays high through ST0 while DRRDY remains. First DRR lowers it (model pulses once per fresh enabled flag) |
| F28 | V04, W01-W03, T01-T03 | use 3 Hz function, 2 Hz machine, timed CMD17 and 32-byte bursts. Leave two bursts in FIFO then free 32 at the second edge | send 64, reply 128, bursts 215, 300, 386. Data rests 1, 2, 0. Freeing at 301 instead gives 387 |
| F29 | V01-V03, V06, V10, V16, K01-K05, K09, K11, K14-K16 | CMD5 with data, TOR 1 and DMA, then CMDRST. Separately use DATRST during CMD17 reply | TOUTRS at 98, no data. CMDRST clears command flags. DATRST leaves the reply but blocks data |
| F30 | V08-V09, G06-G07, D03-D04, W04-W06 | CPU write with 16 bytes at start. Add 16 at T. Then supply a full refill after the first burst | no burst until T+130. No move while empty. Next 32 take 128 clocks from refill |
| F31 | V06, K09, K11, K16, B05, T01-T03 | no image, CMD8 with TOR 2, then no data for a read with TOD zero | first timeout at 100. For the data case supply a short reply with no data, no data deadline or flag |
| F32 | V01, V05, R01-R02, R04-R05, R08 | read byte 1 of ST0 with RSPDNE and DRRDY set, DXRDY clear, then read low byte. Read DRR offset +1 as a byte with 0x12 first | 4 then 0. First read clears RSPDNE for the whole word. DRR consumes 0x12, returns 0 after lane shift |
| F33 | G01-G05, G07-G08, K02, R05 | CMD17, two bursts, DMA off. At 258 trigger alone. During its rx high, read 32 bytes, then read the other 32 on the next high | high, low, high, low. First read group gives a new request of 32. No nested high on the same line |
| F34 | W01-W03, K05, K10, K12, T01-T03 | function 5 Hz, machine 1 Hz. CMD8 at 0, repeat at 39, then again at 80 | first send 20, reply 39, rest 1. Second send 58, reply 77. Third send 100, reply 119 |
| F35 | W01-W06, R02, V04 | change BLEN to 64 after the first burst of a two-block read. Drain each burst. Stop clock before second burst, resume 50 clocks later | first block still 512, second burst at 308, second block still 512. No tick interval while stopped |
| F36 | D02, D04-D05, D07, L01-L03, R02, V07 | CMD18 with count 0xFFFF, then repeat with STRMTP set. Use 512-byte blocks | after one block, NBLC 0xFFFE then 0xFFFF. Neither has TRNDNE or DATDNE |
| F37 | V08-V09, G06, R02, R08 | fill all 64 bytes before a write. Write a further word. Separately post a DMA write with empty FIFO, no service | full flag set, extra word goes only to DXR. Empty write stalls, one tx request, CLKSTP and DXEMP set |
| F38 | I01, V05, V08-V09, D03, G02 | prefill 32 bytes, enable DXRDY, CPU write of 512 bytes. After first tx ready, write just one word, then seven | DXRDY set at first burst. A service write clears it by 26.2.10.1, but table 26-8 and 26.2.9.7.2 support the model's 1 while below threshold. At 32 it is clear |
| F39 | K06, K09, K11, K12, K15-K16, B05 | CMD5 with data and DMA, TOR 1. Then repeat with CMD13 instead, read requested and TOD 2 | TOUTRS at 98 leaves dma set. Second run TOUTRD at 196 clears dma. Neither calls card.read |
| F40 | Z01-Z02, V08-V09, R05, G08 | reset after a write, put 8 bytes in FIFO by hand, post CMD0 with DCLR, change to receive and take 4 | old direction survives. The request for the remaining 4 sets DXRDY, not DRRDY. DCLR makes the change visible |
| F41 | V01, V04, V07, B01-B04, D01-D02, D05, D07-D08 | card stub returns 8 bytes, WIDTH1 alone, ACCWD 2, read one word | payload ends at 18, done at 52. DRR consumes 2 bytes. This is the MMC width, outside the SD board setup |
| F42 | V12, L04-L06, L08, T01-T03 | as F21, clear RDWTRQ at 294 before the wait edge. Tick at 296 | no RWS or pulse, SDIOST0 1. Arm at 296, second done at 588 |
| F43 | K01-K05, V04, T01-T03, W01-W03 | stop clock at 30 during CMD8, post CMD3 at 50 while still stopped, resume at 80 | only CMD3 goes out at 176. Reply at 272 |

### 2. Goes on the same

Use both models with the same card state, same clock and the same bus calls. Compare the
tick result as well as output order. For tests 2 and 3 use the code's choices for N1–N5
and the limits below. No call can be cut in the middle of an IRQ, card or DMA callback.

| Test | Moment | What follows |
|---|---|---|
| S01 | F26 during send, ARG changed | original argument at the card, new one on readback |
| S02 | CMD3 in reply, card already STBY | R6 0x12340500, no second command |
| S03 | F05 just before and just after timeout | one timeout and one read that clears it |
| S04 | F08 just before and just after first burst | one request, then the bytes in order |
| S05 | F10 after one word inside the call has been taken and the call returns | 28 still owed, then one more request |
| S06 | F11 with FIFO full | no progress until room, then the third burst |
| S07 | F30 with half a write burst, then one clock before its edge | no lost or repeated bytes |
| S08 | F14 halfway through block two and after TRNDNE | remaining bursts, one last check, done |
| S09 | F12 after done, before DRR | eight bytes, no new command or pulse |
| S10 | F14 endless read with CMD12 in flight | stop at send edge, card returns to TRAN |
| S11 | F28 at 215 and 300, including the stall at 300 | next burst 300 or 386. Same-clock release uses the old fraction |
| S12 | F19 before the tie | command first, then only a still due burst |
| S13 | F21 before wait start and in waiting | one SDIO pulse, status persists until clear |
| S14 | F23 at 50, clock still off | 66 clocks to send after resume |
| S15 | F34 at 39 with idle command, before repeat | send at 58, not 59 |
| S16 | F25 after the level change, before first edge | only 32 bytes in the first burst |
| S17 | F13 while busy at 2084 | at 2086 BSYDNE, done, DATDNE |
| S18 | F35 after changing BLEN, before stopping | 512-byte blocks despite 64 on readback |
| S19 | F39 before the data timeout | TOUTRD, no card read |
| S20 | F33 after two bursts, before trigger | two pulses, each with its own falling edge |

### 3. Nothing too much

| Left out | At | What differs |
|---|---|---|
| `ctl`, `clk`, `fctl` | F16 after setup | width, divider or level, also readback |
| `im`, `flags` | S03 after timeout with mask on | mask readback or ST0 |
| `tor`, `tod` | F06 after both writes | count and timeout |
| `blen`, `nblk` | F12 before ACMD51 | readback, length or count |
| `cmd`, `arg` | S01 | command or ARG readback |
| `sent_arg` | S01 with original 0x1AA | wrong echo |
| `rsp`, `idx`, `drsp` | F04 after reply and S17 | response words, index or token |
| `drr`, `dxr` | F24 after storing both | empty DRR or DXR readback |
| `ioctl`, `ioen` | F21 before first block ends | wait request or SDIO pulse |
| `istat` | S13 after wait starts | SDIOIST 2 missing |
| `fifo` | S05 and S07 with nonzero data | next word or bytes written |
| `nb`, `left` | S08 in block two | NBLC or end of block |
| `c`, `c_time` | S01, S14 | command lost or wrong clock |
| `answer` | S02, also F04 and F12 in reply | R6, long words or data direction lost |
| `d` | S04 before edge, S13 waiting, S17 | missing burst, wait or busy end |
| `d_time` | S04 before edge, S19 | wrong burst or timeout clock |
| `length` | S18 | next block size or start clock |
| `chunk` | S16 | wrong bytes or no progress |
| `writing` | S07 with a full burst, also F40 after reset | read instead of write, or DRRDY instead of DXRDY |
| `endless` | F36 with STRMTP | NBLC decrements |
| `dma` | F17 before burst | no rx event |
| `requested` | S05 | pulse at second burst too soon |
| `c_time.rest` | S15 | next send at 59 if set to fresh fraction 4 |
| `d_time.rest` | F28 before 215, where it is 1 | second burst at 301 if set to fresh fraction 2. At 215 and 300 it is 2, the same as a fresh one |

## 5. Comparison with the code

Line numbers below are in `am1808_mmc.c` unless named. `Mmc` is at 38–53, `Deadline`
at 33–36 and `Phase` at 29–31. The host takes the child's `AthrillSdCardOps` at reset
(636–645), then calls it at 230, 235, 253 and 346–347. `sdcard.c:28–74` passes the
answer and the bytes through. `protocol_sd.c:7–12, 42–97` has its own pending direction
and one-move check. This host never creates that wrapper. The card's image, offset, register
bytes and command state belong to [sd-card.md](sd-card.md).

| Member | Class | Meaning |
|---|---|---|
| `device` | P | `Am1808Device.node, target_ops, target, resources, context, base` from create and connect (am1808.h, lines 8–15, 41–58) |
| `irq, sdio_irq, card, card_context` | P | resolved lines and child (636–645, 668–679). With no card the context is unused |
| `rate.hz, frequency` | P | `machine_hz, mmc_hz` (672–674). Function clock from clock-frequency, fixed clock or target in that order (am1808.h, lines 60–77) |
| `registers` used slots | X | `ctl, clk, flags, im, tor, tod, blen, nblk, nb, drr, dxr, cmd, arg, rsp, drsp, idx, ioctl, ioen, istat, fctl` at their offsets (10–15, 502–621) |
| other `registers` slots | worked out | zero backing words. ST1 and SDIOST0 are computed on read (135–156, 515–523, 646) |
| `command.phase` | X | `c`, with SEND, RESPONSE and RESPONSE_TIMEOUT for send, reply and timeout |
| `data.phase, waiting` | X | `d`. READ_WAIT is wait start. Waiting means IDLE with waiting true. Other phases give waiting false (270–302) |
| `command.due, command.rest, data.due, data.rest` | X | `c_time, d_time`, with the clock shift below (95–108, 404–449) |
| `stopped` | worked out | on restore set to T if stopped, else zero. See the shift below |
| `argument` | X | `sent_arg` in SEND only (347, 393) |
| `response.kind, has_index, words, data` | X | `answer` in RESPONSE only, `athrill_protocol_sd.h:25–30`. Use zero for unused words (308–334, 345–355) |
| `fifo, used` | X | `fifo` in order. Used is its length. Outside the sequence use zero (224–237, 458–490) |
| `block_length, remaining, chunk` | X | `length, left, chunk`. Keep the latched length while a block is live and chunk only in PAYLOAD (185–194, 215–216, 226–227, 260) |
| `writing, streaming, dma` | X | `writing, endless, dma`. Keep the direction as in C10, even when the command changes (212–213, 385–388) |
| `requested` | X | `requested`, even after L09. Keep the owed count even with DMA off, as in N4 (117–123, 161–170, 472–476, 492) |
| `rx_event, tx_event` | worked out | `active, repeat` both false outside a call (am1808.h, lines 17–39) |

At a save at T, use `due = raw_due + (CLKEN ? 0 : T-stopped)` for both paths. Restore
the shifted value as the raw one. This gives the same distance to each edge, also when
a new command is posted while stopped. If idle, only a due equal to the next start can
matter. With all earlier clocks settled, drop an idle pair if its shifted due is before
T, or if its rest is already `mmc_hz-1`. Use `(0,mmc_hz-1)` for a dropped pair. Keep a
future idle edge after a cancel. W01 can reuse it exactly. This also explains why simply
saving the next tick interval loses state. The tick request itself belongs to the runtime
(`athrill_device.c:2635–2642`).

The code leaves some old values after reset (117–133, 636–653). Use zero for dead
parts. Keep the old `writing` even after reset. F40 shows how a later port access can
use it (O7).

### Was missing in F

| Lines | Change |
|---|---|
| R04–R08, V08–V11 | Both ports have readable latches. The response words are writable. A narrow access has a lane shift as well as a FIFO width (26.4.11–12, 26.4.15–17, 458–527, 571–588) |
| V01, worked out width | WIDTH1 and the full mask 0x7C7. The 8-bit choice is for MMC (table 26-6) |
| V02–V04, V14–V17 | Separate resets, pause, FIFO gate and effects on ready and pending bytes (111–133, 437–450, 531–544, 603–615) |
| W01–W06, T01–T03 | Separate carry for each path, even across an idle edge. A tick can serve several edges, command first on ties (95–108, 404–434) |
| G01–G08, K02 | A counted request, a late trigger and a deferred second pulse replace the draft's separate service-end input (159–170, 381–390, 472–476, am1808.h, lines 21–38) |
| K03, K06, K12 | The argument is copied on posting. The card gives words high first and a direction. The short byte belongs to MMCRSP5 (26.4.14–15, figure 26-34, table 26-21) |
| B01–B05, D01–D10 | Latched size and direction, first start bit, check and busy deadlines. Only a read with no matching data takes the data timeout (179–221, 224–247, 270–301, 328–335) |
| L01–L08, V12–V13 | Done per block. A read wait starts two clocks later, with a separate status latch and line (tables 26-25 to 26-28, 250–297, 590–601) |

### Existing bugs

| | Code | F and source | Seen by the program |
|---|---|---|---|
| N1 | `am1808_mmc.c:135–151`, 513–516, 646–652 compute ST1 even at reset | Z02, figure 26-20. Only CLKSTP starts set | First ST1 is 0x26 instead of 2. FIFOEMP and DXEMP are high |
| N2 | `am1808_mmc.c:315–321` puts 1 in bits 7:0 of RSP45 | K12, figure 26-34 and table 26-21. Bits 7:0 of RSP5 are bits 23:16 of RSP45 | F03 reads 0xFFFFFF01 instead of 0xFF01FFFF. The old low byte of RSP4 is lost |
| N3 | `am1808_mmc.c:79–92` pulses only for fresh enabled flags. 512–514 and 558–560 change flags or mask without driving the line | I01, ADV-SDMMC-B005. IRQ stays high while any enabled flag is on. See O1 for the chip wording | A mask written after a flag gives no IRQ. A pulse ends before the flag is read. F27 gets two pulses instead of one high interval |
| N4 | `am1808_mmc.c:163–170`, 235–237 suppress another request. 255–258 and 117–123 clear dma before 475–476 asks again | G08–G09, L02, 26.2.6.1 and the board guide, lines 261–263. The final bytes still need service after the first request ends | In F18 the last 32 bytes stay in the FIFO. DRRDY comes back but EDMA gets no second event |
| N5 | `am1808_mmc.c:227–233`, 243–247 set TRNDNE only after writing the whole last burst to the card | D06, 26.2.9.7.8 and table 26-4. The last word entering the output shifter is the trigger | The program cannot see TRNDNE while that word is still going out. The exact lead in clocks depends on the shifter |
| N6 | `payload` in `am1808_mmc.c` moves the burst without looking at the room again. It was checked only when the burst began (`next_chunk`) | C04. The 64 bytes of the FIFO are all there is. A burst never goes past them, whatever the program does (O7 leaves open which bytes it then has) | A program that turns FIFODIR during a burst and uses DXR or DRR makes the model write or read outside its FIFO. Shown by running, for both directions |

### Open

| | Code and question |
|---|---|
| O1 | 79–92, 493–497. 26.4.3 and 26.4.5 name a rise, while ADV-SDMMC-B005 gives a level. Does this chip pulse? The project level rule decides I01 here. A direct DXR write can set DXRDY without a pulse |
| O2 | 394–395 clears both ready bits on DCLR, as table 26-18 says. Table 26-8 gives DXRDY 1. On a DXR write 493–497 uses the threshold and final count. 26.2.10.1 says service clears the flag, 26.2.9.7.2 says it is set below threshold |
| O3 | 159–170, 197–205, 217–221, 475–476. The code uses the byte count owed, tests the whole FIFO on a read and looks one block ahead on a write. 26.2.6–7 and figures 26-9 and 26-10 leave the split between port accesses and end of EDMA service unclear. A read at exactly the threshold counts |
| O4 | 381–400. A trigger alone or a repeat with bit 16 while busy acts on the old command. Other writes post a command. 26.3.2–9 gives a separate trigger, but 26.4.13 says a write sends the command. Does a repeat after reply start over? |
| O5 | 95–108, 179–194, 437–450. The code carries fractions, freezes both paths and applies a divider change to new spans only. A partial burst waits for a whole one. 26.2.1, 26.2.4 and 26.2.6–7 leave the edge, stall and restart rules unclear |
| O6 | 279–288, 324, 353–364. The token is 5 with one busy clock and no separate token time. Table 26-2 describes a byte with start and end, unlike the short SD status token. BSYDNE is set after each program even without BSYEXP. 26.2.9.7.6 also describes busy on programming. With TOR zero the model goes idle without a flag |
| O7 | 117–133, 212–217, 461–477, 636–653. Direction survives stop and reset. A later read of bytes put in the FIFO by hand can ask for tx. What should happen with mixed port directions? Underflow returns the latch, overflow keeps only DXR, and short accesses use the smaller width. Tables 26-16, 26-17 and 26-29 leave these cases open |
| O8 | 325–335, 349–351, 397–401. CMD0 and CMD12 stop data at send. Other commands can overlap, a new data command cancels the old one. 26.4.3 note 1 and table 26-14 leave partial blocks and new commands unclear. A mismatched read waits for TOD, a mismatched write does nothing |
| O9 | 135–156, 521–522. DRFUL, DXEMP and CLKSTP are burst views. DAT1 is high and DAT3 low. Table 26-9 gives pin and shifter states, but the board gives no pin trace. What should the idle pins show? |
| O10 | 213–214, 255–260. A stream holds NBLC at 0xFFFF. Table 26-14 gives an endless count for zero. What should NBLC show in a stream or after STOP? Does a single-block command with NBLK zero also run on? |

### Simplifications

| | What | Source |
|---|---|---|
| L1 | No removal, CRC errors or SDIO card events. No changing DAT3 or CCS source. Read wait is still present | board guide, lines 258–264, `sdcard_card.h:1–12`. Fixed pins and CCS written nowhere until now |
| L2 | Card replies at once. No gap, command busy time or real CRC in the response. The host gives a short reply the end bit only. The host keeps the answer through a change of card state | 320, `sdcard_card.c:145–161, 239–268` and `sdcard_card.h:1–12` |
| L3 | One accepted token and one busy clock per write. No wait for a real image write result. No extra status clocks | comment at 279, `sdcard.c:52–58` and `sdcard_card.c:336–347`. No extra status clocks written nowhere until now |
| L4 | No PSC gate or live change of function clock. No per-bit shifter. Only complete bursts move across the card boundary. No external service-end call | burst deadlines in the board guide, lines 260–262, ownership at 159–160. The rest was written nowhere until now |
| L5 | The model has one reset entry. The runtime calls it for a machine reset. Z03 needs the caller to skip this host on emulator software reset | `athrill_device.c:3927–3944`, 636–653 and 686–698. The kind of reset at a given caller needs a board rule |

## 6. Decisions

A line changes only together with F. N6 is hakoniwalab/athrill-device#286. The other points are in hakoniwalab/athrill-device#288.

| | Considered | Decided, and why |
|---|---|---|
| N1 to N3, N5 | as the code, or as the manual and the board rules | as the sources, which are clear |
| N4 | DMA ends with the block, or with its bytes | with its bytes. Otherwise the last ones stay in the FIFO |
| N6 | trust the program, or look again | look again. A program must not reach past the FIFO. hakoniwalab/athrill-device#286 |
| O1 to O10 | a guess, or as the code | as the code, until a chip tells |
| L1 to L5 | see each | left out on purpose |

### What a correction adds to X

The state is saved as the model has it today. When one of these points is corrected, the values are added and the version of the part's saved
state goes up. A file with the older version is refused.

| | Added | Why not now |
|---|---|---|
| N5 | perhaps the clock of the last word before the end of a burst | the bug is corrected on its own |
| N4 | perhaps a mark that the last bytes still need a request. `dma` may be enough | as N5 |
| L1 | the levels of DAT3 and DAT1, and the error flags | left out on purpose |
| L3 | the token time and status clocks | left out on purpose |

None of the other points adds a value.

### Checked by running

`tests/state/am1808_mmc.c` applied all 89 lines of F, 26 moments, 55 saved values: every line was used, every moment was met, and each value made a difference
when left out. With broken values the restore took 1,726 of 2,000 states, and none did harm. The test does not use the FIFO in the wrong direction during a burst: that is N6 (#286), which harms an unbroken model too.
