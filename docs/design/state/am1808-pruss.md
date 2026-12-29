# AM1808 PRU subsystem

Code: `src/models/am1808_pruss.c`, `pru_core.c`, `pru_decode.c`. Two small processors (PRU0, PRU1) with an interrupt controller of their
own. On the EV3 their programs make the sound and the software UARTs, through the McASP.

Manual: SPRUH82C, chapter 13. Data sheet: SPRS653E, 6.33. Numbers below have the prefix `ADV-PRUSS-`.

A PRU clock is two clocks of T. Offsets, addresses, words and masks are hex; counts, bit numbers, indices and clocks are decimal.

## 1. Parameters P

| Name | From | Meaning |
|---|---|---|
| `base` | `reg` | 01C30000 |
| `irq[0..7]` | `interrupts` | EVTOUT0 to 7 of hosts 2 to 9 |
| `serial` | the board's link | the McASP: its next deadline, `advance`, `transfer`, and its interrupt level. Only one can be linked |
| `bus` | target | reads and writes outside. It answers within the call, with bytes or an error, and may come back with an access |
| `request`, `end` | target, optional | a tick is wanted now; the batch of instructions under way has to end |
| events | CPU, DMA, PRUs | reads and writes of 1, 2 or 4 bytes within a word |
| events | machine | a tick, reset |

## 2. Hidden state X

One of each for PRU i = 0, 1, down to `wait`. The rest is shared.

| Name | Type | Range | Meaning |
|---|---|---|---|
| `data[i]` | 512 bytes | any | data RAM |
| `code[i]` | 1024 words | any | instruction RAM |
| `r[0..30]`, `carry` | u32, bit | any | registers; carry or borrow |
| `pc, lag` | u16 | any | the next word; the last one fetched, which STATUS shows |
| `entry` | u16 | any | CONTROL.PCRESETVAL, as written |
| `step, count, sleep, en` | bits | | CONTROL |
| `wake`, `by_status` | u32, bit | any | WAKEUP; whether the last SLP can be ended by it |
| `cycles, stalls` | u32 | any | CYCLECNT, STALLCNT |
| `page[24, 25, 28..31]` | 2 of 4 bits, 4 of 16 | | the parts of the constants that can be set |
| `next` | clock | | the next fetch |
| `left` | number | 0..128 | clocks of the last instruction still to pass before it |
| `wait` | bit | | a branch to itself waits for a bit of R31 |
| `raw, on, pol, kind` | 64 bits each | any | events: pending, enabled, SIPR, SITR |
| `ch[0..63]`, `host[0..11]` | bytes | any | CMR, HMR. The last two hosts can only be read back |
| `global, allow, mode` | bit, 10 bits, 0..3 | | GLBLEN, HOSTINTEN, CONTROL.NESTMODE |
| `level[*], level[0..9]` | 9 bits and a bit each | | nesting limits; the bit says that it was written with OVERRIDE |
| `service` | 64 bits | any | events that a host has taken |
| `high` | bit | | the last level of the McASP's interrupt |
| `now` | clock | | everything until then is done |
| `tick_at` | clock or none | | ticks before it do nothing |
| `fault` | bit | | the message about the bus has been given |

### Conditions

| | |
|---|---|
| C01 | `wait` : `en`, `left` = 0, and not `sleep` (N5) |
| C02 | `service` has only events of `raw`, and none outside of modes 1 and 2 |
| C03 | `en` and not `sleep` : `next` is after `now` |
| C04 | `left` > 0 : `next` is after `now` |
| C05 | registers keep to their masks |

C03 and C04 can be broken by a program that writes its own CONTROL (O7).

### Worked out, never saved

```text
due(i)    = en and not sleep and not wait ? next : none
first     = the least of serial.deadline, due(0) and due(1)
run       = en or left > 0
ctl       = entry<<16 | step<<8 | count<<3 | sleep<<2 | en<<1 | 1
slot(h)   = mode = 2 ? * : h;   auto = mode is 1 or 2
valid(e)  = ch[e] < 10 and host[ch[e]] < 10
set(h)    = all e in raw & on with valid(e), host[ch[e]] = h, and (not auto or ch[e] < level[slot(h)])
best(S)   = the e of S with the least ch[e], of these the least e;  80000000 if S is empty
out       = all h with global, allow[h] and something in set(h)
R[0..30]  = r;   R[31] = out[1]<<31 | out[0]<<30
byte(k)   = byte k of R, 0..127, low byte first
C[0..7]   = 4000, 01C20000, 01C22000, 0, 2000, 01C40000, 01C41000, 01C42000
C[8..15]  = 01D02000, 01D06000, 01D0A000, 01D0C000, 01D0D000, 01E00000, 01E25000, 01E10000
C[16..23] = 01E12000, 01E28000, 01F00000, 01F02000, 01F04000, 01F06000, 01F07000, 01F08000
C[24..27] = page[24]<<8, 01D00000 | page[25]<<8, 01D04000, 01D08000
C[28..31] = 11000000 | page[28]<<8, 40000000 | page[29]<<8, 80000000 | page[30]<<8, C0000000 | page[31]<<8
mask(n)   = 2^n - 1
```

The outputs, and the bits 30 and 31 of R31, follow `out` when I02 and I03 say so, not in between.

## 3. F

### Reset and time

```text
Z01  reset : now, tick_at, fault, data, code, raw, on, kind, ch, host, global, allow, mode, service, high := 0;  pol := all ones
Z02          level[*] := 10, level[0..9] := 0;  -> irq[0..7](0);  Z03 for both PRUs
Z03  reset of a PRU : all from r to wait := 0

T01  tick(T), T >= tick_at : sync(T);  tick_at := first + 300, or none
T02  -> the time until tick_at
T03  a write to 4000..7FFF from outside : after it tick_at := now, -> request, -> end
T04  sync(T), T >= now, not within a sync : for each clock t <= T, in order : now := t, then T05 to T07.  At the end now := T
T05      serial.deadline = t : serial.advance(t)
T06      PRU0 does what it has at t : a fetch (K), a stall (C02) or one more look at a wait (C03)
T07      then PRU1.  It sees what PRU0 did, and PRU0 sees at its next clock what PRU1 did
T08  within a sync : whatever comes back from the bus or from the serial port is done at once, at t
```

An access of the CPU at T comes after everything up to T. Only the interrupt of the CPU can be late: up to 300 clocks, if nobody accesses
the part meanwhile. `tick_at` is not worked out: an access lets time go on and leaves it, so a tick before it still does nothing (S12).

```text
L01  the serial port is accessed from outside : first sync(T).  It takes now for its time
L02  its deadline gets earlier by a write or a byte to send, not within a sync : tick_at := now, -> request.  A byte also -> end
```

### Counters and fetch

```text
C01  a clock of the PRU, count and en : cycles + 1, but not past FFFFFFFF.  At FFFFFFFF : count := 0
C02  a stall, at next - 2*left : C01, stalls + 1 if cycles was counted;  left - 1
C03  wait, at next : C01;  next + 2
K01  fetch at next, pc < 1024 and code[pc] valid (D) : lag := pc;  pc + 1;  do it (A, J, S, B), it costs n clocks
K02      then C01, as if en were still set;  left := n - 1;  next + 2*n
K03      step : en := 0, wait := 0
K04  else -> "PRU%u stopped at PC 0x%04x, undefined code 0x%08x\n" with i, pc, code or 0;  en := 0, left := 0.  Not counted
```

### Accesses from outside

```text
M01  not within base..base+FFFF, or not 1, 2 or 4 bytes within a word : refused.  Nothing changes, not even now
M02  else sync(T), then the access to the word that holds it
M03  read : the bytes of the word
M04  write of 1 or 2 bytes : the word is read first, with what a read does.  The other bytes stay as read
M05  0000, 2000 : data[0], data[1], 200 bytes each
M06  4000..6FFF : W and H.  7000, 7800 : registers of PRU0, PRU1, V and R
M07  8000, C000 : code[0], code[1], 1000 bytes each, while not run
M08  anything else, or code while run : reads as 0, a write does nothing

R01  000 CONTROL : ctl | run<<15
R02  004 : lag;  008 : wake;  00C : cycles;  010 : stalls
R03  020 : page[25]<<16 | page[24];  028 : page[29]<<16 | page[28];  02C : page[31]<<16 | page[30]
R04  400 + 4*j : R[j];  480 + 4*j : C[j], j = 0..31, while not run

V01  000 with bit 0 = 0 : Z03, then pc, lag := bits 31:16
V02      entry, step, count, sleep, en := bits 31:16, 8, 3, 2, 1.  not en, or sleep : wait := 0
V03      en and not sleep, and before it was not en or sleep, or V01 : V04
V04  goes on : sleep, wait := 0;  next := now + 2.  An instruction that is not finished keeps next
V05  008 : wake := value;  then I05
V06  00C : cycles, stalls := 0
V07  020, 028, 02C : page, as in R03
V08  400 + 4*j while not run : as a write to all of Rj (G)
```

### Decode and fields (13.4, tables 13-7 to 13-26)

```text
D01  f = 8-bit field. j(f) = f[4:0]; selector f[7:5] gives (shift,width) in bits
     (0,8),(8,8),(16,8),(24,8),(0,16),(8,16),(16,16),(0,32)
D02  get(f) = (R[j(f)] >> shift(f)) & mask(width(f)); d,a,b = word[7:0],[15:8],[23:16]
D03  lit = bit 24. x = get(a); y = lit ? b : get(b). Read only the operands in use
D04  format = bits 31:29, sub = bits 28:25. Format 0: sub 0..15 in order
     ADD ADC SUB SUC LSL LSR RSB RSC AND OR XOR NOT MIN MAX CLR SET
D05  format 1: sub 0..5 JMP JAL LDI LMBD SCAN HALT, 15 SLP. JMP/JAL/LDI literal = bits 23:8
D06  formats 2,3 compare, 6 bit test. cond = bits 29:27. delta = signed10(bits 26:25 joined to 7:0)
D07  formats 4,7 burst, constant for 4. load = bit 28. len = bits 27:25,15:13,7 joined in order
D08  not valid: format 5, other sub in format 1, SCAN unless a = d >= E0h, burst if j(d) = 31
G01  put(f,z): m := mask(width(f))<<shift(f); u := (z<<shift(f)) & m
G02  j(f) < 31: r[j(f)] := (r[j(f)] & ~m) | u
G03  j(f) = 31: if u[5] set, E01 for 32+u[4:0]. Nothing is stored
```

Bits without a meaning are ignored. The word 0 is ADD R0.b0, R0.b0, R0.b0.

### One clock (tables 13-2 to 13-6)

```text
A01  LDI: put(d,bits 23:8), even with bit 24 clear
A02  t = carry for ADC,SUC,RSC, else 0. ADD,ADC: z := x+y+t; carry := z > mask(width(d))
A03  SUB,SUC: z := x−y−t; carry := x < y+t. RSB,RSC: exchange x and y first
A04  put(d,z) for A02,A03. All others leave carry alone
A05  AND OR XOR NOT: put(d, x & y, x | y, x xor y, ~x respectively)
A06  k = y & 31. LSL LSR: put(d, x<<k, x>>k respectively), zero fill
A07  MIN MAX: put(d, min(x,y), max(x,y) respectively)
A08  CLR SET: put(d, x & ~(1<<k), x | (1<<k) respectively)
A09  LMBD: put(d, highest bit of x equal to y[0] within width(a), or 32 if absent)

J01  compare: test = y > x ? 4 : y = x ? 2 : 1. Bit test: test = x[y & 31] ? 2 : 1
J02  if cond & test: pc := low 16 bits of lag+delta
J03  taken bit test, delta = 0, j(a) = 31, lit or j(b) != 31, y & 31 < width(a): wait := 1, for bit shift(a) + (y & 31) of R31
J04  JMP,JAL: target = lit ? bits 23:8 : y. For JAL put(d,pc) first. pc := low 16 bits of target
J05  HALT: pc := lag; en := 0
J06  SLP: by_status := bit 23. If not by_status or wake & R[31] = 0: sleep := 1
```

### SCAN (tables 13-5, 13-15, 13-16)

```text
S01  read start,fc,fw,fs from x, low byte first. tested := 0; result := FFh
S02  if fw in {1,2,4} and 1 <= fs <= 4, try j = 0..fc−1 in order
S03      p := start+j*fs. Stop if p+fw > 128. Else tested += 1
S04      if sum(byte(p+k)<<8*k, k = 0..fw−1) = y & mask(8*fw):
S05          result := p | (fc−j)<<8; stop
S06  put(d,(x & FFFF0000) | result); cost := 2 + (fw = fs ? (tested*fw+3)/4 : tested)
```

### Burst (tables 13-3, 13-23 to 13-26)

```text
B01  addr := low 32 bits of (constant ? C[j(a)] : R[j(a)]) + y;  p := 4*j(d) + d[6:5], the first register byte
B02  n := len < 124 ? len + 1 : byte(len - 124).  At most up to the end of R30.  n = 0 : nothing, cost 1
B03  all bytes 0..1FF : data[i];  all 2000..21FF : data[1-i] at addr - 2000
B04  4 bytes at a multiple of 4 in 4000..6FFF : W or H for the whole word
B05  else in parts, one after the other : 4 bytes where addr and the rest allow, else 2, else 1
B06      below 10000 : the word as in M03 and M04, with the RAMs exchanged for PRU1.  A store reads the word first, also a whole one.
         8000 and above : a load gets 0, a store does nothing
B07      from 10000 : serial.transfer, if the port knows the address;  a hit : -> end first
B08      else -> bus.  An error : a load gets 0;  not fault : -> "PRU%u bus error at 0x%08x\n" with i, address;  fault := 1
B09  cost 1 + ((addr & 3) + n + 3)/4, one more for a load from 10000 on
```

All bytes move at the fetch. Each part uses the registers and the memory as the part before left them.

### Interrupts (13.7, 13.8.2)

```text
E01  event e comes : raw[e] := 1;  I
E02  the level of the McASP changes : high := it;  high = pol[31] : E01 for 31
I01  I : high, pol[31] and not kind[31] : raw[31] := 1
I02      out[0] or out[1] changes : R31 of both PRUs, then I04 and I05 for PRU0, then PRU1
I03      out[2..9] changes : -> irq[h - 2](out[h]) for each h that changed, in order
I04  the bit that a wait looks at changes : wait := 0.  next stays
I05  sleep and by_status and wake & R31 != 0 : V04, also without en

H01  000 : 1;  004 : mode << 2;  010 : global;  1500 : allow
H02  01C : level[*];  1100 + 4*h : level[h].  OVERRIDE reads as 0
H03  080 : best of all set(h);  900 + 4*h : best(set(h)).  Neither looks at global or allow
H04      a read of 900 + 4*h, auto, e found : service[e] := 1;  N01;  I
H05  200, 204 : raw;  280, 284 : raw & on;  300, 304, 380, 384 : on;  D00, D04 : pol;  D80, D84 : kind
H06  400..43C : ch, 800..808 : host, one in each byte.  Anything else : 0

W01  004 : mode changes : service := 0.  mode := bits 3:2;  N01
W02  010 : global := bit 0;  1500 : allow := bits 9:0
W03  01C, 1100 + 4*h : level := bits 31 and 8:0;  N01
W04  020, 024 : raw[e] := 1, 0;  028, 02C : on[e] := 1, 0;  034, 038 : allow[e] := 1, 0.  e = bits 9:0, one that does not exist : nothing
W05  200, 204 : raw or value;  280, 284 : raw and not value;  300, 304 : on or value;  380, 384 : on and not value
W06  D00, D04, D80, D84 : pol, kind := value
W07  400..43C, 800..808 : ch, host := the four bytes
W08  of W05 and W06 only the bytes that are written count
W09  after each write to 4000..6FFF, also to nothing : an e of service is not in raw any more : it leaves service, N01.  Then I

N01  auto : each level without OVERRIDE := 10, and then the least ch[e] of all e in service with valid(e) and slot(host[ch[e]]) = it
```

Here h = 0..9, e = 0..63.

## 4. Test specifications

### 1. As F says

Each case starts after a reset, with words written at 0 and the program at word 0. U, I, D and P are the offsets 7000 (control), 4000
(interrupts), 7400 (registers) and 8000 (code); PRU1 has 7800, 7C00 and C000. CONTROL := 0B starts the PRU, its first fetch is at 2. A pair
in parentheses is (cycles, stalls). "Route e, c, h": event e on channel c, channel c on host h, `on`, `allow` and `global` set. Each program
ends with HALT. "Code" is what the code does at a bug.

| Test | Lines | Program or calls | Expected |
|---|---|---|---|
| F01 | Z01-Z03, T01, T02, H01, H02, H05, H06, R01-R04 | Link twice. Reset, tick 0. Read both cores, all C and INTC defaults | link 0,−1. Eight lows. ∞, now 0. ctl 1, other fields 0, C as above. REVID 1, pol all ones, global limit 10, host limits 0. Code: 10 |
| F02 | M01-M08, T03, V08, G01-G03, E01, I03 | At 3 reject size 3, 2 at +3 and base+10000. Write 11223344 at 0, half 5566 at 1, byte AA at 3. Read 200,9000. Write D+7C = 21 then 1. Write D+80 | rejects −1, now 0. Word AA556644, half 5566. Holes 0. Only event 33 set, R31 0, C0 4000. Each D write requests then ends |
| F03 | V01-V04, V07, V08, R01-R04, M07, M08 | U00 = 30000. Pages 000D000A,56781234,87654321. LDI R1,1234h at 3. U00 = 30B. Try code and debug at 1 | C24,25 = A00,01D00D00. C28..31 = 11123400,40567800,80432100,C0876500. Locked. At 2 R1 1234, lag 3, ctl 109 |
| F04 | D01-D05, G01, G02, K01, K02, A01, A02, A04, A05 | R1 = 44332211. For each selector s use ADD R2,R1.s,0 then OR R3,R0,R1.s. With R4 = 76543210 use NOT R4.s,R0. LDI R5.w1,ABCDh | At 8 R2 = R3 in order 11,22,33,44,2211,3322,4433,44332211. R4 = 765432FF,7654FF10,76FF3210,FF543210,7654FFFF,76FFFF10,FFFF3210,FFFFFFFF. R5 ABCD00 |
| F05 | A02-A04 | R1 all ones. ADD R2,R1,1; ADC R2,R0,0; ADD R1.b1,R1.b1,1; ADC R2.w1,R1.w2,0; SUB R2,R0,1; SUC R2,R0,R2; RSB R2,R1,0; RSC R2,R0,1 | At 2..16 by 2, R2 = 0,1,1,1,FFFFFFFF,0,FF01,0. R1 FFFF00FF from 6. Carry 1,0,1,1,1,1,1,0 |
| F06 | A05-A09 | R1 = 80000003. To R2 from R1 use LSL 33, LSR 63, AND 5, OR 4, XOR 3, NOT, MIN 4, MAX 4, CLR 31, SET 2. Then LMBD on R1 for 1,0, R0 for 1, R1.b0 for 0 | At 2..28 by 2, R2 = 6,1,1,80000007,80000000,7FFFFFFC,4,80000003,3,80000007,31,30,32,7. Carry unchanged |
| F07 | D06, J01, J02, J04, J05 | At 9 compare R1 = 5 with 4,5,6, cond 0..7, delta −3. Test bits 2,1 for set and clear. At 7 JAL R2.w2,20; at 20 JMP R2.w2; HALT at 8 | At 2 PC 6 for cond containing 1,2,4 respectively, else 10. Set takes bit 2, clear bit 1. Link 00080000. PCs 20,8,8 at 2,4,6. Restart at 6 halts again at 8 |
| F08 | S01-S06, C02 | R3 = 33441122, R4 = 55667788. SCAN R5,R3.w2 with R5 = 0202030C. Then independent SCAN R5,FFh with 0401040C,01010000,01030000,0202027E,00000000 | At 2 first result 0202020E, next 8. Misses keep upper half, low FF, next 14,6,6,8,6. With 0101017F and pattern 0, hit 017F in R31 |
| F09 | D08, K04, J04 | Try A0000000,30000000,28E4E5E6,28E40505,F100031F separately. Also JMP FFFFh | At 2 each bad word stops at PC 0000, logs that word, (0,0). Jump stops at 4, PC ffff, logs 00000000, lag 0, (1,0) |
| F10 | J06, V02-V05, I05 | SLP with bit 23 set; LDI R1,7; HALT. At 4 set route 32→0→0. At 5 write wake 40000000. Repeat with bit 23 clear, then U00 = 0B at 9 | Asleep at 2, PC 1. Wake at 5, LDI at 7, halt at 9. Forced sleep waits for 9, then 11,13. With route and wake set at 0 no sleep, halt at 6 |
| F11 | J03, C03, I04, T04-T06 | QBBC self,R31,30; LDI R30,1234h; HALT. Route 1→0→0 except raw. Read then set raw at 10000. Repeat with 31 instead of 1, serial high at 4 | At 10000 (5000,0), wait, next 10002. At 10006 (5003,0), R30 1234. Serial case retries at 4, LDI at 6, HALT at 8, (4,0) |
| F12 | T04-T08, E01, E02, I02, G03 | Route 31,32 to hosts 0,1 without raw. Serial high at 2. Both MOV R1,R31. PRU0 LDI R31.b0,20h. PRU1 MOV R2,R31. Both HALT. Clear 32 at 4 | Both R1 40000000. PRU1 R2 C0000000. Read raw high word at 4 before clear gives 1, after 0. Both see bit 30 only at 6. MOV here is OR with zero |
| F13 | C01, C02, V06, R02 | LBBO R2,R1,1,7 with R1 = 10000. Start cycles FFFFFFFD, stalls 4 by hand. At 4,6,8 read. Clear by writing U0C at 9 | At 2,4,6,8 cycles FFFFFFFE,FFFFFFFF,FFFFFFFF,FFFFFFFF. Stalls 4,5,5,5. Count off at 4. Both zero at 9 |
| F14 | K03, C02, M07, M08, R01 | Step U00 = 10B on LBCO R2,C3,0,4, data 7. Read ctl and debug at 2 and 4. Try a code write at 2 | At 2 CONTROL 8109, R2 reads 0, code locked. At 4 109, R2 7, (1,0). Code: 109, R2 7 and the write works at 2, then (2,1) |
| F15 | V02-V04, K02, C01, C02, R01 | LBCO R2,C3,0,8; HALT. At 3 write U00 = 9. Read at 4,6. Repeat with U00 = 0B at 3 after disabling | At 4 bit 15 is 1, at 6 0, (1,0). Restart: HALT at 8. Code: 0 at 4, (3,2), HALT at 5 |
| F16 | D07, B01-B03, B09 | R0 = 04030201, R1 = 1. Four LBCO R2.b0,C3,R1 with len 124..127, bytes 1..4 at 1. Then SBBO R30.b3,R1,0,8; HALT | Loads at 2,6,10,14, R2 = 1,0201,030201,04030201. Store at 20 writes one byte. Halt at 24, (12,6). With R0 zero first load costs 1 |
| F17 | B03, M05, T07 | PRU0 SBCO R1,C3,0,4, R1 = 12345678. PRU1 LBCO R2,C4,0,4 then SBCO R2,C3,0,4. Both halt | At 2 bank 0 has 12345678. At 6 PRU1 R2 and bank 1 same. Counts at 10 (3,1),(5,2). Swap roles: PRU0 reads old 0 |
| F18 | B04-B06, B09, H03, W04 | SBCO R1,C0,20h,4 with R1 = 7. LBCO R2,C0,0,4. LBBO R3,R4,0,4 with R4 = 1FFh, last byte 55. Then load at 8000h; HALT | Raw 7 at 2, R2 = 1 at 6, R3 = 55 at 10, hole 0 at 16. Halt at 20, (10,5). In auto mode with 0 pending and on, store 4 to 4900h skips H04. Store 1 there takes 0 |
| F19 | B05, B08, B09 | LBBO R2,R1,0,7 at 10001h. Bus gives 11,2233,error. SBBO same address, all writes fail. HALT. Repeat load at FFFFFFFFh, size 3 | Calls at 2 and 10, sizes 1,2,4. R2 = 00223311. One log at 00010004. Halt at 16, (8,5). Wrap gives one bus byte then two own bytes, cost 3 |
| F20 | B05-B08, M02-M04, T08 | LBBO R2,R1,0,4 at base, bus calls M03 for word 7. SBBO R2,R1,4,4. HALT. Repeat at 01D00000h with serial hit | Bus at 2 and 8, halt 12, (6,3). Nested write no request or end. Serial hits at 2,8, each ends batch first. Halt at 12 |
| F21 | H01, H03, H05, H06, W01-W07, E01, I03 | I400 = 03020203, I800 = 02020000, I200 = F, I300 = F, I10 = 1, I34 = 2. Read both indices before and after each of I24 = 1, I380 = 4, I280 = 9 | IRQ 0 rises. Indices 1,2,0,80000000. Raw 4, enabled 0, on B. IRQ falls. Read all maps and gates |
| F22 | H02-H04, W01, W03, W04, W07, W09, N01 | Route 0,1,2 via 6,3,5 to 2,2,3. Map 4 to 2. I04 = 4. Read I908 twice. Disable 1, clear 1, read I908, remap 0 to 4. I04 = 8, read I908, I1C = 80000002 | Limit 3 even disabled, 10 after clear, then stale 6. Mode 2 clears service, then limit 4, host 3 blocked. Override reads 2 |
| F23 | H03, H05, H06, W02-W08, I03, M04 | I43C = 09000000, I808 = AB010900, I1500 = 200h, I10 = 1, I204 = I304 = 80000000. Bytes 1 at ID81, 0 at ID07. Clear via I384, I284. Try index 64 | Host 9 rises then falls, index 63 then NONE. Maps round trip, kind low 100, pol high 00FFFFFF. Ignore 64. I28,2C set then clear 63. I38 clears 9. I1100 holds 7 |
| F24 | L01, L02, E02, I01, I02, H04, W04-W06, N01 | At 2 serial high. Clear 31, set kind[31], clear again. Clear pol[31], drop level. Enable 31 on host 0, mode 1. Read byte I901. Try serial read, write and send | Raw 31 returns on first clear only, then sets on fall. Byte 0 takes 31, level 0. Earlier read or any write requests. Earlier successful send requests then ends |
| F25 | T01-T04, M01, M02, E01, I03 | Route 32→2→2 except raw. 40 ADD R1,R1,1; LDI R31,20h; HALT. Tick 0,64. Read count at 81, tick 82. Read raw at 82. Repeat without reads | Intervals 302,238,220. At 81 count 40, no IRQ. Read at 82 raises once. Without reads tick 302 raises, returns ∞. With LDI first, IRQ at 302 is 300 late |
| F26 | T06, T07, C03 | Route 33, 0, 0. PRU0: QBBC itself, R31, 30. PRU1: LDI R1, 0, then LDI R31.b0, 21 at 4 | PRU0 looks once more at 4, and goes on at 6. Code: at 4 |
| F27 | V02, V04, C03 | F11's program waits for bit 30. At 4 CONTROL := 0F, at 24 0B | CYCLECNT stays 2 while asleep, and is 3 at 26. Code: it goes on counting |

In F08 also 0102FF00 with the pattern FF: no match after 127 tests, `left` is 128 at 2, the next fetch at 260. In F11 also R31.b3 with bit 6,
which waits for bit 30, and with bit 8, which does not wait and keeps fetching. In F12 use channels 0 and 1 for 31 and 32.

### 2. Goes on the same

| Test | Moment | What follows |
|---|---|---|
| S01 | F17 at 2, different code, bank 1 set to 1 before start | same peer bytes and fetches, then both halt |
| S02 | F05 at 2, before ADC | carry goes into ADC. For lag use F07 at 2, lag 7 and PC 20 |
| S03 | F03 after page writes and step enable, before fetch. Use U00 = 3010B | same constants, locked reads, step and stop |
| S04 | F13 at 2 | one counted stall, saturation, then no more counts |
| S05 | F10 asleep with mask 40000000 before route change. Also after wake with sleep clear | same wake, and a forced sleep by U00 = 0F uses the last SLP choice |
| S06 | F11 at 10000, before raw set | next 10002, retry then halt at 10006 |
| S07 | F14 at 2, step already stopped, also F15 at 3 | stall still counts. Restart uses the new phase |
| S08 | F08 after first SCAN at 2 | result already in R5, next at 8 |
| S09 | F21 after both enables. Also F23 before clear | same maps, masks, indices and falling edge |
| S10 | F22 just after taking 1. Also after overriding global limit | clear restores 10, override holds even after clear |
| S11 | F24 high, before clear. Also after low polarity write, before fall | reassert on clear, then event on fall |
| S12 | F25 at 81, also at 82 after read | old tick gate 302 in both. No second rise |
| S13 | F19 just after first failed group | no more logs even on a failed store from PRU1 |
| S14 | F12 after both fetches at 2, before the tie at 4 | PRU0's pulse reaches PRU1 before its read, then outside clear |
| S15 | F25 after early tick 64, no read | now still 0. A time query returns 0, then read at 81 gives 40 |
| S16 | F26 between 2 and 4 | the look at 4 |

### 3. Nothing too much

Left out one by one, also each register, each byte of a map and each constant that can change: every one has to make a difference at one of the
moments above. `now` and `tick_at` show at S12, `left` at S07, `service` at S10, `high` at S11, `fault` at S13.

### 4. Survives broken values

`intc.outputs` has to be limited to ten hosts: the difference to it selects a line. No other value needs a limit: `pc` is compared with 1024 at
each fetch, bytes of `ch` and `host` with 10, and a `next` in the past only means many fetches. The decoded words are made again after a
load.

## 5. Comparison with the code

| Member | Class | |
|---|---|---|
| `ram`, `now`, `next_tick`, `bus_error` | X | `data`, `now`, `tick_at`, `fault` |
| `intc.pending`, `enabled`, `polarity`, `type` | X | `raw`, `on`, `pol`, `kind` |
| `intc.channel`, `host`, `level`, `global_level` | X | `ch`, `host`, `level`, with OVERRIDE in bit 31 |
| `intc.hosts`, `control`, `global`, `servicing`, `mcasp` | X | `allow`, `mode << 2`, `global`, `service`, `high` |
| `intc.outputs`, `registers[31]` | worked out | `out` as last told, and its bits 0 and 1. Saved, as a restore must not tell anybody |
| `registers[0..30]`, `carry`, `pc`, `status` | X | `r`, `carry`, `pc`, `lag` |
| `constants` | X | `page` in entries 24, 25 and 28 to 31. The others never change: saved without need |
| `control` | X | `ctl` |
| `wakeup`, `wake_on_status`, `cycles`, `stalls`, `next`, `pending_stalls`, `waiting`, `code` | X | |
| `wait_mask` | worked out | the bit of J03, from the word at `pc`. Saved |
| `decoded` | worked out | D of each word, made again after a load |
| `shared_access`, `running`, `syncing` | not state | only used within a call |
| `lines`, `mcasp`, `context`, `ram` of a core, `id`, `event`, `transfer`, `device` | P | |

`now` is saved, not taken from the machine: a tick before `tick_at` leaves it behind.

### Checked by running

`tests/state/am1808_pruss.c`: F01 to F27, and random programs for both PRUs with accesses from outside. The McASP is a stand-in with a
deadline, a level and three registers.

| Test | Result |
|---|---|
| 1. next X, interrupts, bus accesses, messages, results | equal in all, with N1 to N5 as the code has them. Once also in 1500 random runs of 340 events |
| 2. saved and put into a new part | equal in all. The moments S01 to S16 were all met |
| 3. one value left out | each makes runs differ, also each register, map and constant. The 52 constants that never change were left aside |
| 4. broken values | 200, all accepted: no harm. Without the limit of `intc.outputs` the code reads past its lines |

### Was missing in F

| | |
|---|---|
| T01-T08, L02 | the order of the two PRUs, the serial port and the CPU at one clock, and how late the CPU's interrupt can be |
| C02, C03, J03 | a burst or a scan has done its work when its clocks begin to pass; a branch to itself is counted but not fetched |
| M04, B06 | a write of less than a word reads the word first |
| K04, B08 | undefined code stops one PRU; a bus error is told once |
| E02, I01, H04, N01 | the level of the McASP comes back after a clear, and a read takes an event |

### Existing bugs

| | Code | F and source | What a program sees | X may change |
|---|---|---|---|---|
| N1 | only `en` counts for RUNSTATE and the lock, and a restart sets the next fetch to now + 2 (`pru_read`, `read_word`, `write_word`, `resume`) | `run`, V04, R01, table 13-34: the instruction under way is completed first | F15: code and registers are open while a load goes on, and a restart is too early | no |
| N2 | clocks are counted while disabled (`count_cycles`) | C01, tables 13-37 and 13-38: both bits have to be set | F15: (3,2) instead of (1,0) | no |
| N3 | the limits of the hosts are 10 after a reset (`reset`) | Z02, table 13-99: 0 | F01 | no |
| N4 | what PRU1 does at a clock comes before a wait or a stall of PRU0 at the same clock (`shared_access`) | T06, T07: skipping the looks of a wait must not change what it sees | F26: PRU0 goes on one fetch earlier than with a branch that is fetched each time | no |
| N5 | a wait goes on, and is counted, when SLEEPING is written while it lasts (`pru_write`, `pru_advance`) | V02, table 13-34: asleep, nothing is fetched | F27: CYCLECNT counts looks that do not happen | no |

### Open

F has what the code does.

| | Lines | Question |
|---|---|---|
| O1 | B01-B09 | Table 13-1 marks some constants. Which of them work here? A burst past R30 is cut off. The clocks of each target are not told |
| O2 | A01-A09 | Tables 13-7 and 13-8 leave operands of different widths open. F: unsigned, and the carry of the destination's width |
| O3 | S01-S06 | Table 13-5 gives the longest time only. F: by the number of tests. A miss leaves 0 fields and FF |
| O4 | V08, G03 | Table 13-42 speaks of pulses on a write to R30, 13.4 has them on R31. F: R31 |
| O5 | K03, C01, R02, V06, J06 | When does ENABLE go to 0 with a step of several clocks? Do clocks of a sleep count, and can the counters be cleared while they run? F: at the fetch, no, yes |
| O6 | K04 | The manual does not say what undefined code or a PC above 1023 does |
| O7 | B06, V01-V04 | A PRU that writes its own CONTROL. F: at once, in the middle of its own store |
| O8 | T01, L02 | The serial port gets an earlier deadline within the sync of an access: nobody asks for a tick. Nothing is lost, but the CPU's interrupt can then be more than 300 clocks late |
| O9 | E02, I01, 13.7.5.1 | Every event is called a pulse, and type 0 "level or pulse". F: that of the McASP is a level. The EV3's program needs this |
| O10 | H03, H04 | Do the index registers look at `global` and `allow`? F: no |
| O11 | H04, N01, 13.7.5.7 | When is an interrupt taken, and when is it over? F: the read of its index, and its clear. A change of the map leaves the old limit |
| O12 | M04, B06 | A store of a byte to an index register takes an event, as it reads the word first |

### Simplifications

| | What | Source |
|---|---|---|
| S1 | No pins: R30 only keeps its value, R31 has only bits 30 and 31 | written nowhere until now |
| S2 | Of the events from outside only that of the McASP, 31. The programs of the EV3 use no other | written nowhere until now |
| S3 | An access from a PRU to its own subsystem through 01C30000 takes no longer than another one (13.8.1.2: several clocks) | written nowhere until now |
| S4 | SOFTRESET reads as 1 at once, not after one clock (table 13-34) | written nowhere until now |
| S5 | HSTINTENIDXSET for a host that is enabled does not trigger again (13.8.2.9). The outputs are levels | written nowhere until now, as in [the AINTC](aintc.md) |
| S6 | No clock gate, no other clock rate, no emulation halt | written nowhere until now |
| S7 | The CPU's interrupt can be 300 clocks late | the comment at `LATENCY` |

## 6. Decisions

A line changes only together with F. All points are in hakoniwalab/athrill-device#309.

| | Considered | Decided, and why |
|---|---|---|
| time | the code's runs and limits, or one clock after the other | one after the other: runs are a way to be fast and must not show. This found N4 and N5 |
| `next_tick` | work it out from the next fetch, or save it | save it: see T04. Else an interrupt would come earlier after a restore |
| what is worked out but saved | leave it out, or keep it | keep it, it does no harm. `wait_mask` could be left out only with a look at the code word |

### What a correction adds to X

Nothing for N1 to N5. Pins (S1) would add their levels.
