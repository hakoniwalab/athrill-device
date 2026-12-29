# EV3 UART sensors

Code `src/models/ev3_uart_sensor.c` (bare lines), `uart_flow.h`, `include/athrill_protocol_uart.h`. Prefix `ADV-EV3UART-`.
EV3 Hardware Developer Kit 4.4, 12, 14, 15. Public EV3 UART message format. Line SPRUH82C 31.2.4, figure 31-4.
Link rules ADV-UART-003 to 005 in `docs/spec/items-uart.md`. Board `boards/lego-ev3/ev3.dts:102-139` and its README 17-19, 73-75, 99-107, 158-172.

## 1. Parameters P

| Name | From | Meaning |
|---|---|---|
| `kind` | port or compatible | colour, gyro or ultrasonic. Open or touch gives no UART, baud 0, no tick due, no X |
| `H` | machine | clocks/s, 300000000 on EV3. Use H ≥ 57600 with products and due times fitting u64 below ∞ |
| `peer(T)` | bound flow | controller baud, including 0. Without flow, accept any speed |
| `pin` | tx-gpios | optional break drive. The runtime keeps the level |
| `world(T)` | value-source | sample at T, or failure. The script uses the last entry at or before T |
| `desc` | kind | fixed fields below. Use the listed values for gaps in the sources (O1) |
| events | machine, line | reset, tick at T, byte b at the target's time T, line query |

Script light is in percent, RGB in 0..1, distance_mm converted to metres, angle in degrees and rate in degrees/s. Use finite values except +∞ for no echo.
The robot gives RGB means, red in percent for reflected light, zero ambient and no echo for a non-finite range or one beyond 2.55 m. Its gyro starts at zero on board reset, clockwise positive from above.
Ports 1 and 2 use UART1 (also console) and UART0. Ports 3 and 4 use McASP pairs AXR4, AXR2 and AXR3, AXR1. Sensor TX is pin 6, GPIO 15, 13, 30, 31 in order.

### The plan

All ask for 57600 after 2400. Read modes in reverse. Views 3 (gyro open). Decimal fields. SI = raw times scale in binary32.

| Kind, type | Mode | Name | Symbol | Raw | Scale | Count, type, digits, decimals |
|---|---|---|---|---|---|---|
| colour 29 | 0 | COL-REFLECT | pct | 0..100 | 1 | 1,0,3,0 |
| | 1 | COL-AMBIENT | pct | 0..100 | 1 | 1,0,3,0 |
| | 2 | COL-COLOR | col | 0..8 | 1 | 1,0,1,0 |
| | 3 | REF-RAW | raw | 0..1020 | 1 | 2,1,4,0 |
| | 4 | RGB-RAW | raw | 0..1020 | 1 | 3,1,4,0 |
| | 5 | COL-CAL | raw | 0..1020 | 1 | 4,1,4,0 |
| gyro 32 | 0 | GYRO-ANG | deg | −32768..32767 | 1 | 1,1,5,0 |
| | 1 | GYRO-RATE | d/s | −440..440 | 1 | 1,1,4,0 |
| | 2 | GYRO-FAS | d/s | −440..440 | 1 | 1,1,4,0 |
| | 3 | GYRO-G&A | deg | −32768..32767 | 1 | 2,1,5,0 |
| | 4 | GYRO-CAL | raw | −32768..32767 | 1 | 4,1,5,0 |
| ultrasonic 30 | 0, 3, 5 | US-DIST-CM, US-SI-CM, US-DC-CM | cm | 0..2550 | 0.1 | 1,1,5,1 |
| | 1, 4, 6 | US-DIST-IN, US-SI-IN, US-DC-IN | inch | 0..1003 | 0.1 | 1,1,5,1 |
| | 2 | US-LISTEN | bin | 0..1 | 1 | 1,0,1,0 |

Kit 12 and 15 give up to 1000 readings/s. Kit 14 gives about 15 ms at 250 cm, less when nearer. Distance is in tenths of a cm or inch. No echo gives 2550 in mode 0. Listen gives 1 for another unit's sound, else 0. The board has no such input (D2).

## 2. Hidden state X

Use ∞ for NO_EVENT (u64 max). All clocks are absolute u64. X is for today's code. Omit fields outside their use.

| Name | Type | Range | Meaning |
|---|---|---|---|
| `phase` | tag with index | break, announce(i), gap(m), wait, live(m) | position in the plan or current mode |
| `due` | clock | ∞ or finite | next byte end, end of break or gap |
| `watch` | clock | finite in wait and live | ACK or NACK time limit |
| `poll` | clock | finite in live | next reading even if nothing changed |
| `r` | u64 | 0..baud−1 | fraction left **after** booking the current byte. Keep in live even when idle |
| `out` | bytes | 0..10 in live | unsent suffix, first byte still on its way |
| `last` | bytes | 0, 1, 2, 4, 6 or 8 | latest packed data before padding, for this mode |
| `repeat` | bit | 0, 1 | send the latest value when free |
| `force` | bit | 0, 1 | send on the next poll even if equal, needed only for gyro with last present |
| `zero` | binary64 | finite | gyro angle at the last accepted reset of its origin |
| `rx` | bytes | 0..33 | command prefix, header through payload, waiting for the check |

### Conditions

| | |
|---|---|
| C01 | i runs from 0 through the final ACK index. Gap m is 0..modes−2. In live m is 0..modes−1 |
| C02 | Outside live, out, last and rx are empty, repeat and force clear, zero 0, poll ∞. Only wait has watch finite. Only wait has due ∞ |
| C03 | In live, due is finite exactly when out is nonempty. Last is empty or has the mode's data length. Out can be from a past mode or reading |
| C04 | Repeat needs both last and out. Force with empty last is implied by live and empty last. It can coexist with repeat after WRITE |
| C05 | A nonempty rx starts with a command header with legal length n. Its size is at most 1+n. System bytes inside it count as data |
| C06 | At a settled tick all finite clocks are later than T. Just after receive, poll can equal T. A lazy tick can be overdue. Keep the old clocks |
| C07 | In live, with g = gcd(10H,57600), r is g−1 mod g. If g = 57600 use 57599 throughout. The board needs only 19199, 38399 or 57599 |

### Worked out, never saved

Bytes are hex. Counts and clocks are decimal. SYNC 00, NACK 02 and ACK 04 stand alone. Use low byte first, signed values modulo 256 or 65536. Type 0 is signed 8 bits, type 1 signed 16. The info number counts in the check and falls outside the length.

```text
n(h)         = 1 << ((h >> 3) & 7)           legal lengths 1, 2, 4, 8, 16, 32
head(k,m,n)  = k | (log2(n) << 3) | m
pad(s)       = s plus zeros to the least legal length ≥ |s|
check(s)     = FF xor every byte of s
msg(s)       = s + [check(s)]
cmd(h,s)     = msg([h] + s)
info(m,j,s)  = msg([head(80,m,|pad(s)|), j] + pad(s))
data(m,s)    = msg([head(C0,m,|pad(s)|)] + pad(s))
need(rx)     = 1 + n(rx[0]) - |rx|          payload bytes still due
plan         = cmd(40,[type]) + cmd(49,[modes-1, views-1]) + cmd(52,[00,E1,00,00])
               + blocks from modes-1 down to 0 + [04]
block(m)     = info(m,00,name) + info(m,01,raw) + info(m,03,SI)
               + info(m,04,symbol) + info(m,80,format)
first(m)     = first index of block(m) in plan, from 0
start(m)     = 0 if m = modes-1 else first(m)
end(m)       = |plan| if m = 0 else first(m-1)       exclusive
ms(x)        = ceil(x*H/1000)
baud         = live ? 57600 : 2400
break        = phase = break
busy         = announce(i) or out != []
byte         = announce(i) ? plan[i] : out[0]        while busy
next         = min(due,watch,poll)
r in announce(i) = (2399 + (i-start(m)+1)*10H) mod 2400, start(m) ≤ i < end(m)
```

No info 02. A block takes 35 plus both padded text lengths. Each block starts fresh, with type messages in the first. Live keeps the fraction across gaps and mode changes (O9).
From a fresh start the jth byte ends at offset `ceil(j*10H/baud)` in a continuous run. The wire uses start 0, bits 0..7, stop 1. The sensor offers whole bytes. GPIO shows only break.

### Values at a poll

Use binary64. `R(x)` rounds to nearest, ties away from zero, limited to −32768..32767. Pack in order.

```text
colour 0,1   R(reflected), or R(ambient) respectively
colour 2     p := max(red,green,blue)
             first match: p=0 → 0, p<0.1 → 1, min(RGB) ≥ 0.8p → 6, blue=p → 2,
             red and green ≥ 0.6p and blue < 0.6p → (p<0.5 ? 7 : 4), green>red → 3, else 5
colour 3     R(reflected*1020/100), R(ambient*1020/100)
colour 4     R(red*1020), R(green*1020), R(blue*1020)
colour 5     four zeros
gyro         a := R(angle-zero);  v := R(max(-440,min(440,rate)))
gyro 0..4    [a], [v], [v], [a,v], [0,0,0,0] respectively
ultrasonic   mm := distance ≥ 2.55 ? 2550 : R(distance*1000)
mode 2       zero
1,4,6        mm = 2550 ? 1003 : R(mm/2.54)      0,3,5  mm      by the name of the mode (N2, N3)
span         ultrasonic and m != 2 ? ceil(max(1000,6*mm)*H/1000000) : ms(1)
```

Codes in order are none, black, blue, green, yellow, red, white, brown. Span uses mm even for inches.

## 3. F

Query gives (baud,break). Inactive gives (0,false), ignores reset and receive, ticks with skip allowed, NONE and ∞. These are sensor calls. See D1 and O9.

### Power-up or reset at T

```text
Z01  phase := break;  -> set baud(2400);  due := T + ms(500)
Z02  watch,poll := ∞;  out,last,rx := [];  repeat,force := 0
Z03  gyro : zero := angle at T on power-up or full reset (N1), 0 on timeout (O10)
Z04  break := true by phase;  pin present : -> GPIO(0)
```

Kit 4.4 gives at least 500 ms. The baud call sets the McASP rate for new frames. Ignore its result.

### A tick at T, or before taking a byte at T

```text
D01  while next ≤ T and next != ∞ : t := next
D02      t = watch : Z at t;  continue
D03      t = poll : M at t;  continue
D04      break : (pin present : -> GPIO(1));  m := modes-1;  go to D06
D05      gap(m) : go to D06
D06      for D04 or D05 : phase := announce(start(m));  r := 2399;  B01 at t;  continue
D07      b := byte;  for announce take next i, else remove first of out
D08      more in this block or out != [] : B01 at t
D09      else due := ∞
D10      block m > 0 ended : phase := gap(m-1);  due := t + ms(10)
D11      block 0 ended : phase := wait;  watch := t + ms(80)
D12      live and repeat : B02 at t
D13      speed fits : -> uart_send(b), last;  ignore result;  a byte of the EV3 may arrive in it (R)
D14  tick only : -> skip allowed, DEADLINE, interval next - T
```

D08-D12 use the old block and end index. D13 calls out when everything else is done: a controller can first run up to T and hand over a byte that arrived, so D and R run inside the call (#299). Use the flow baud at the call, even for an old t. With no flow the speed fits. Else require `floor(97*baud/100) ≤ peer(T) ≤ floor(103*baud/100)` (O4).
Expiry wins ties, then poll, then byte. A failed poll stops the call with −1.

### M. Poll at t in live(m)

```text
M01  read world(t);  failure : return −1
M02  v := packed values of m
M03  force or v != last : last := v;  force := 0;  repeat := 1
M04  poll := t + span
M05  repeat and due = ∞ : B02 at t
```

A new value replaces a waiting one, never out. A NACK leaves poll alone.

### B. Book a byte, or start a send

```text
B01  (q,r) := divmod(10H+r,baud);  due := t + q
B02  out := data(m,last);  repeat := 0;  B01
```

### Receive b at T after D

W = ms(1000) from `ev3_config.h:7`. Kit 4.4 gives 300 ms between NACKs and five misses before the brick stops asking.

```text
R01  speed fails : stop
R02  wait and b = 04 : phase := live(0);  -> set baud(57600);  r := 57599
R03                    watch := T + W;  poll := T;  force := 1;  go to R18
R04  outside live : stop
R05  rx empty and b = 02 : watch := T + W
R06      last present : repeat := 1;  if due = ∞ then B02 at T
R07      go to R18
R08  rx empty and ((b & C0) != 40 or n(b) > 32) : stop
R09  rx empty : rx := [b];  go to R18
R10  need(rx) > 0 : rx := rx + [b];  go to R18
R11  s := rx;  rx := []
R12  b != check(s) : go to R18
R13  s[0] = 43 and s[1] < modes : phase := live(s[1]);  force := 1
R14                               repeat := 0;  last := [];  poll := T;  go to R18
R15  if (s[0] & C7) != 44 or kind != gyro or s[1] outside {00,01,11} : go to R18
R16  read world(T);  failure : return −1
R17  zero := angle;  force := 1
R18  if provided : -> request_tick
```

Any legal command starts rx. Only exact 43 selects. WRITE uses only the first payload byte. Other commands and invalid modes just do R18.
A cut command waits for completion or reset. After ACK or SELECT the next tick or receive polls, even at the same T. Thus R06 always finds last in a good run.

## 4. Test specifications

H = 300000000 unless stated. Use a bound matching 8N1 peer, pin and tick request. Check line query, X, call order and interval each time.
Live times start at ACK = 0 or a fresh poll in the named mode with r = 57599 and no send pending. Bytes hex. Run both rules for N1.

### 1. As F says

| Test | Lines | Stimulus | Expected |
|---|---|---|---|
| F01 | Z01-Z04,D01,D04,D06-D08,D13,D14,B01 | colour reset at 0, tick at 149999999, 150000000, 150875000, 151250000 | baud 2400 then GPIO 0. Intervals 1,1250000,375000,1250000. GPIO 1 at 150000000, stays high. First 40 at 151250000 |
| F02 | D07,D08,D13 | first 13 bytes for each kind | `40 1D A2 49 05 02 B1`, `40 20 9F 49 04 02 B0`, `40 1E A1 49 06 02 B2`. Each ends with `52 00 E1 00 00 4C` at 166250000 |
| F03 | D05-D10,D13 | colour through first gap | `9D 00 43 4F 4C 2D 43 41 4C 00 41` through 180000000. Mode 5 ends at 225000000. Gap to 228000000, then 9C at 229250000 |
| F04 | D07-D11,D13 | colour mode 0 after name | `98 01 00 00 00 00 00 00 C8 42 EC`, SI with 03 and EE, `90 04 70 63 74 00 0C`, `90 80 01 00 03 00 ED`, 04 |
| F05 | D01,D05-D11,D13 | each plan, compare every byte by §2 | block sizes from mode 0 up. Colour 55,55,55,47,47,47. Gyro 47,55,47,47,47. Ultrasonic 53,55,55,45,47,45,47. Totals 320,257,361. ACK end a = 565000000,483250000,619250000. Watch a+24000000, due ∞ |
| F06 | R02-R04,R18,D02,Z01-Z04 | early 04, then 04 at a+23999999. Separately no ACK or 04 at a+24000000 | early ignored. In time, 57600, live(0), poll now, watch 300000000 later, request. At expiry restart first, 2400, GPIO 0, next start a+174000000 |
| F07 | D01,D03,D07-D09,D13,D14,M01-M05,B01-B02 | colour 10 at 0, 20 from 100000. Tick through 600000 | `C0 0A 35` at 52084,104167,156250. `C0 14 2B` at 352084,404167,456250. No third word. Poll 900000 |
| F08 | R05-R07,R18,D02 | F07, change to 30 at 89999999, NACK at 89999999, no more requests | replay `C0 14 2B` ends 90156249. Poll at 90000000 sets repeat. `C0 1E 21` ends 90312499. Reset 389999999 |
| F09 | R09-R14,R18 | after F07, `43 01 BC`, then `43 01 BD` at 700000, ambient 20 | mode 0 after BC. Then live(1), empty last, poll 700000. Next tick sends `C1 14 2A` through 856250 |
| F10 | R08-R12,R15,R18 | colour `4C 02 04 B5`, again with B4, `44 04 BF`, `43 07 BB`, `40 02 BD`, then 00,04,80,C0,74,7C | first WRITE checked, second bad. All five messages leave mode and watch alone, request on every byte. Six loose bytes ignored without request |
| F11 | R09-R12,R15-R18 | gyro at angle 100. Try `44 00 BB`, `44 01 BA`, `44 11 AA`, `4C 11 02 A0` separately. Try `44 02 B9` and bad check | first four set zero 100 and force. Others leave both. No immediate poll |
| F12 | M01-M05,B01-B02 | gyro 3, angle 4660, rate −10. Also modes 0,1,2 with angles ±40000 and rates ±500 | `D3 34 12 F6 FF 03` ends 312500. Angle clips to FF 7F or 00 80. Both rate modes give B8 01 or 48 FE |
| F13 | D03,D07-D09,D12,D13,M01-M05 | colour 4, RGB 1,2,3 divided by 1020, then 1,2,4 at 300000 | `DC 01 00 02 00 03 00 00 00 23` ends 520834, then `DC 01 00 02 00 04 00 00 00 24` ends 1041667. Poll at 600000 leaves repeat clear |
| F14 | M01-M05 | ultrasonic 0, 2500 mm then 1000 by 300000, no echo by 6300000 | `C8 C4 09 FA`, next poll 4500000 gives `C8 E8 03 DC`, at 6300000 `C8 F6 09 C8`. Next poll 10890000 |
| F15 | M02-M04 | ultrasonic 1,4,6 at 2550 mm, 0,3,5 at 1 mm, 2 at any range. Mode 1 at 1 then 2 mm | `C9 EB 03 DE`, `CC EB 03 DB`, `CE EB 03 D9`. Even distance modes give 01 00. Listen `C2 00 3D`. At 1 then 2 mm, 00 00 then 01 00. Poll every 300000 at short range |
| F16 | R05-R07,D12 | F07, NACK at 100000 and 120000 | repeat 1, watch 300120000. Only one replay `C0 0A 35` through 312500 |
| F17 | B01,D07,D08,D13 | H = 1000000. From live start send F07 first word. Also first three slow bytes from break end | fast ends 174,348,521, r 35199,12799,47999. Slow ends 4167,8334,12500 from break end |
| F18 | R01,R04,D13 | slow peer 2327,2328,2472,2473. Fast 55871,55872,59328,59329. Repeat with no flow, then with bound 0 | only middle two pass in each direction. No flow passes all. Bound 0 drops. A missed send still consumes a byte |
| F19 | R09-R14,M03,D12 | F07, SELECT `43 01 BD` at 120000, ambient 20, tick there | check 35 still at 156250. New poll at 120000, repeat 1. `C1 14 2A` ends 312500. Next poll 420000 |
| F20 | R09-R12,R15-R18 | gyro `6C`, 32 zeros, 93. Pause after 31 and after 32 zeros | need 1 then 0, rx size 32 then 33. Check sets zero to current angle and clears rx |
| F21 | D01-D03,R04-R07 | NACK at watch. Separately, ACK then NACK at 0, colour 10 | first resets, no replay. Second polls before NACK, two copies through 312500 |
| F22 | M02-M05 | colour 0,1 at 9.5, mode 3 at 50 and 100 percent, mode 2 with RGB 000, .05/0/0, 001, 010, 110, 100, 111, .4/.4/0 | 10,10, then FE 01 FC 03. Colour numbers 0,1,2,3,4,5,6,7. Colour 5 and gyro 4 send eight zeros each |
| F23 | Z01-Z04 | F19, reset with a byte on the line and another SELECT cut after 43 | break at once. No old byte or command. No GPIO call if pin absent |
| F24 | Z03,M02 | power up gyro 0 at script angle 100. Hold through ACK, then 120 at second poll. Repeat with a full sensor reset, source unchanged | relative 0 then 20, `C8 14 00 23`. Code sends 100 then 120, `C8 78 00 4F` (N1). On timeout use the code's values (O10) |
| F25 | R16,M01,D03 | fail the sample at poll, then separately on WRITE check | −1, poll still due in first case. In second, rx cleared, zero unchanged, no request on check |
| F26 | D13,D14,R18 | reject first offer, then run without request hook. Try open and touch ports | no retry, next 1D on time. No request call without hook. Inactive query (0,false), no sends, NONE and ∞ |
| F27 | D01-D03,D07,D08,D13,M01-M05,R05-R07 | F07, NACK at 300000 with 20 due. Also F13 with SELECT 4 and tick at 220834, next poll at 520834 with RGB 1,2,5 in raw units | poll before NACK, two 20 words. In F13 poll before final 23, then send only the word with 5 |
| F28 | R09-R14,D01-D03 | F07 holding 10. Select 0 again and tick at 200000. Cut after 43, send 02 at 300000 | another 10 through 356250. 02 is payload, watch still 300000000. With no check, expiry clears rx |
| F29 | D07-D13,R02-R07,B02 | F07 up to 104167, then a NACK arrives while the check 35 is sent at 156250. Separately 04 arrives while the last byte of the plan is sent | 35 once, then `C0 0A 35` again, first byte due at 208334. The ACK counts at once: 57600 and the first poll at the same T |

### 2. Goes on the same

Save between every pair of calls. Compare X, outputs, clocks and order. Include the runtime on the board. Use the code's Z03.

| Test | Moment | What has to follow |
|---|---|---|
| S01 | F01 before break ends, then after release | one release, then 40 at 151250000 |
| S02 | F03 after the name header, then in the gap | 00 and name with check, then 9C at 229250000 |
| S03 | F06 a+23999999 before ACK | same expiry or same switch and request |
| S04 | F07 at 100000, then just after 104167 | 0A then 35, or just 35. Poll at 300000 |
| S05 | F08 just before NACK and after the last reply | old 20 first, then 30. Reset at 389999999 |
| S06 | F09 after 43, then after 43 01 | one check, then select only on BD |
| S07 | F20 just before 93 | one WRITE, no earlier NACK or reset |
| S08 | F16 after the second request | exactly one replay |
| S09 | F19 just after SELECT, then after its poll | old 35, then new mode. Save even with poll = T and a tick requested |
| S10 | F07 after C0, r = 19199. Also idle after F13 first word with no change at 300000 | next end 104167. In idle r = 19199. NACK at 600000 gives first end 652083 |
| S11 | F14 after the first word with a nearer object | still no poll until 4500000 |
| S12 | gyro 0, stable angle 100, after first word, then F11 before next poll | zero 100, force 1. At 300000 send `C8 00 00 37`. At 600000 with angle 107 send `C8 07 00 30` |
| S13 | gyro 1, rate 0, angle 100, WRITE as S12 before 300000 | same rate sent again as `C9 00 00 36` by force alone |
| S14 | F13 but SELECT 4 again at 120000 with raw RGB 1,2,4, then change to 1,2,5 by 420000 | the 420000 poll replaces 4 with 5. First check 23, then only the word with 5 and check 25 |
| S15 | board, mid-break and mid-McASP frame after ACK | no reset drive or rate call. Compare pin, AXR bits, baud and next tick through next NACK |

### 3. Nothing too much

Drop one value. Use reset tag, ∞ for a clock, fresh r, empty list or zero. Compare even if a condition fails.

| Left out | At | What differs |
|---|---|---|
| phase | S02, S09 | wrong plan byte or mode. With live(0) in place of live(1), the new header is C0 |
| due | S04 | no 35 at 156250 |
| watch | S05 after reply | no restart |
| poll | S11 | no nearer word at 4500000 |
| r | S10 after C0 | 104168 instead of 104167 |
| out | S09 after poll | old check absent. Last alone would give the new word |
| last | S05 before NACK | no replay of 20 |
| repeat | S08 | no second word |
| force | S13 | no second zero rate |
| zero | S12 before poll | 100 instead of 0 |
| rx | S06 before BD, S07 | no SELECT or origin change |

### 4. Survives broken values

Use address and undefined behaviour checks including float cast overflow. Change fields with matching list sizes. Check before load. Over limit means refusal and return 0 (`include/athrill_state.h:51-55,115-136`). Disable one check at a time.

| Change | Harm without check | Check |
|---|---|---|
| mode = 6 for live colour, poll due | modes[6] at :298-301,259. Also gap 6 at :140 | :624 uses count−1 |
| written = 129, sent = 0 | output[128] in fields :630-631 | :625 caps at 128 |
| written = sent = 128, due now | output[128] at :370. Also sent 129 with written 128 reads past end | :627-629 rejects equality for nonzero count, :626 caps sent at written |
| expected = 35, received = 33 | two more bytes write command[34] at :487, then :425-426 reads it | :633 caps at 34 |
| received = expected = 34 | next byte writes command[34] at :487 | :634 and :635-637 both refuse. Either suffices. With both counts 3, only :635-637 prevents a stuck prefix that runs off the end after 32 more bytes |
| length = 9 | last[8] at :642-643, also :287,119 on NACK | :641 caps at 8 |
| baud = 0, busy with two bytes left | division by zero on next booking, :278-281,372 and `athrill_clock_rate.h:99-105` | :614-617 |
| zero = quiet NaN, gyro live with finite angle | both bounds fail. Casting round(NaN) to int at :158-166,222 is undefined on poll | **missing** at :647. The F64 call returns 0 and CHECK writes nothing, so CHECK alone cannot inspect it. A test for NaN in `rounded` (:158-166) is enough, tried on a copy |

Phase, boolean and upper baud checks guard meaning. A bad header can change a command but the counts bound access. Check C01-C07 separately.
No time check stops a long catch-up. With poll 0 at T = 3000000000 and later watch, colour takes 10001 polls. Test near ∞ with a step limit since addition can wrap. For fitting clocks, the board's positive intervals and bounded sends give no endless loop.

## 5. Comparison with the code

Members of `Sensor` at :62-83, with `Mode` and `Description` at :18-60.
Here X uses the code's reset. A call cannot be cut at D13.

| Member | Class | Meaning |
|---|---|---|
| target_ops, target, resources, context, source.ops, source.instance | P | clock and links, :537-575, `ev3_ports.h:9-12`, `ev3_ports.c:54-64` |
| kind, description, rate.hz, tx_pin.value, flow | P | kind, desc, H, pin and flow link, :501-505,518-575. Description null for open or touch. Only flow.baud is read. Controller owns RTS (`uart_flow.h:12-16`, `athrill_device_if.h:208-232`) |
| Mode.name, symbol, minimum, maximum, scale, count, type, digits, decimals | P | fixed table in §1 |
| Description.modes, type, count, views | P | mode list, type, number of modes and views |
| phase, mode | X | phase tag. In ANNOUNCING with written = 0 use gap(mode), else i = start(mode)+sent. Ignore mode in BREAK and WAIT_ACK. For live use mode. :331-354,378-386,431-436,463-469 |
| due, watchdog, measure_due | X | due, watch, poll |
| remainder | X | r in live. Else use §2 for announce, 0 when unused. :278-281,352-354,463-469 |
| output, written, sent | X | live out = output[sent..written). Repack with sent 0 and written = size. In announce use plan[start(m)..end(m)), sent = i−start(m), written = end(m)−start(m). Otherwise both 0 |
| last, length | X | last[0..length), length = size. :284-310 |
| command, received | X | rx = command[0..received), received = size. :481-493 |
| expected | worked out | rx empty ? 0 : 2+n(rx[0]). Old count ignored when empty |
| repeat, force, zero | X | as §2. Force implied if live and last empty. Zero only for gyro. :292-311,331-340,431-446,463-479 |
| line.baud, line.break_active | worked out | baud and break by phase, or (0,false) when inactive. :315-340,343-349,463-466,507-510 |
| bytes beyond the live slices, old mode and counts when unused | not in the specification | no reader before overwrite. The code leaves mode, expected and remainder stale on restart (:331-340) |

### Checked by running

`tests/state/ev3_uart_sensor.c`: the scripts of test 1 with their expected values, 6 random runs of 70 events and 54 scenes. The three kinds,
an open and a touch port, two other clocks, and without the flow, the pin or the tick request. All 43 lines of F were used.

| Test | Result |
|---|---|
| 1. next X, outputs, line, interval | equal in all, with the code's way in N1 to N3. Each alone makes runs differ |
| 2. saved and put into a new model | equal in all. All 23 moments were met. No drive, no rate call and no clock is read on a restore |
| 3. one member left out | each of the 117 saved values makes runs differ, the fewest: single bytes of `command`, 1 of 60 |
| conditions on what is saved | always hold |
| 4. broken values | 400, 328 of them accepted: no harm **with the missing check above added to a copy of the model**. The model as it is converts a NaN |

Until the check is there, `state-broken-ev3_uart_sensor` is expected to fail. A saved time far in the past costs one reading for each
missed poll: 10001 readings for 10 s, no endless loop. The limits of `line.baud` and `phase` could go. The check of the bytes to send was not shown to be
needed: the harm needs both counts at 128 at once.

### Was missing in F

| Lines | Correction |
|---|---|
| §1, §2 | Actual symbols matter. One-byte symbols give short plans. Use the table, padding and checks, :18-60,104-156. TYPE, MODES, SPEED take 3+4+6 bytes |
| B01,D06,D13 | Separate the sensor's byte offer from the wire. No bit ticks here. Keep the carry in live, :278-281,343-376 |
| D01-D14,R01-R07 | Separate ACK expiry from due. Run through T before receive. The watchdog is 1000 ms from ACK or NACK, :380-415,456-479 |
| M01-M05,R13-R17 | A poll runs even without change. Keep the old suffix, latest reading and two flags. SELECT starts a poll. WRITE can move the gyro origin, :292-312,421-446 |
| R08-R18 | Any legal command can hold a prefix. A bad check still asks for a tick, :481-497 |

### Saved

Version 1, type `lego,ev3-color-sensor` for all three. No ask, loaded or extra parts
(:608-652, `docs/spec/state-versions.txt:23`). The omitted links and settings in
`docs/spec/state-not-saved.txt:328-338` match P. Inactive ports save no fields.

| Set | Fields and proof |
|---|---|
| In both | phase and active mode, due, watch, poll, live r, unsent live out, last, repeat, needed force, gyro zero and rx. The counts give the three slice lengths (:619-647) |
| Only in X | **None found.** S09 saves 35 even after last becomes 14. S10 saves 19199 for the next end. S12 saves 100 and force. S07 saves all 33 bytes and expected 34. Each survives the cut |
| Only saved | line pair, whole remaining plan and its two counts, sent offset, expected, unused mode, r, force and zero. See §2 and the map above. Keep these for a byte-for-byte second save |

No narrow limit found. First group at most 13+47 = 60, later groups at most 55+1 = 56. A full 10-byte word fits too. Last in flight has sent = written−1. Completion clears both.
After F20 or reset expected can still be 34 with received 0. Mode can still be highest in break. Eight data bytes fit. Baud is 2400 or 57600. No limit on stale r.

Reset with ABI minor ≥36, full ops and true restoring returns before any drive,
rate call or clock read (:578-588). Loading just assigns. The machine supplies T.
The runtime saves GPIO levels, watch levels, tick due, contract, requests and quiet time. Loaded rebuilds the active list. S09 needs the request even if the old tick was later (`athrill_device.c:2640-2649,4056-4104,4131-4144`).
Pin 6 reads as 0 or 3300000 µV. Only a changed level calls subscribers (`ev3_ports.c:266-271`, `athrill_device.c:1584-1603`).

UART binds flow and restores its baud from divisor and oversampling
(`uart_16550.c:320-322,424-430,498-501`, `am1808_uart.c:149-156`).
McASP keeps the peer rate, queued frames with their own rates and receive
progress. Its helper rebuilds frame ticks (`am1808_mcasp.c:976-1004,1025-1031`,
`protocol_uart.c:164-179`). No replay of the sensor's rate change is needed.

### Existing bugs

| | Code | F and source | Seen by the program |
|---|---|---|---|
| N1 | restart clears zero, :331-340,222,225-226 | Z03. Kit 15, gyro angle mode, measures turn since the angle was reset. A fresh sensor starts with no turn | F24. Power up at 100, turn to 120. Code gives 100 then 120, F gives 0 then 20. A board reset that also zeros the source hides it |

| N2 | the unit of modes 3 to 6 comes from the lowest bit of the mode (:264-267), the announcement from the table (:33-41) | §1. The announced name and symbol say what is sent | F15. Mode 3 is announced as US-SI-CM in cm, and sends inches: 1003 at 2550 mm instead of 2550. Mode 4 is announced in inches and sends 2550 |
| N3 | 2550 mm is rounded to 1004 tenths of an inch (:266) | §1. The announced range ends at 1003 | F15. Mode 1 without an echo sends EC 03 instead of EB 03 |

### Open

| | Code | Question and rule for now |
|---|---|---|
| O1 | :18-60,90-156 | Which views for gyro, ranges, symbols, digits and decimals? Use §1, binary32, zero padding and no percent range |
| O2 | :158-239,256-275 | Which colour cuts and raw scales? Is 8 used? Use §2, no 8. FAS gives rate. SELECT keeps the angle origin |
| O3 | :241-266 | Exact echo time, inch rounding and single shot rules? Use 6 µs/mm, 1 ms floor, same polling in all distance modes. No echo gives 1003 in inches (N3) |
| O4 | :357-376,456-461 | What if the rate changes mid-byte? Use the bound rate at the call. No flow passes. Kit 4.4 allows 3%, says little beyond it |
| O5 | :385-386,463-479 | How long is the watchdog? Use 1 s from ACK or NACK. Expiry wins ties. First poll can start at ACK |
| O6 | :292-311,388-389,431-436,472-479 | Does last valid mean last sent or last measured? Use latest poll, one pending send. SELECT can shorten the 1 ms gap. Kit 4.4 gives the brick's data rate, no rule for a forced change |
| O7 | :402-416,450-497 | What ends a cut prefix? Use reset or the stated length. Ignore early ACK, SYNC and bad lengths. A check is consumed once |
| O8 | :421-446 | Which writes reset the angle? Use R15-R17 in any gyro mode, no reply, force at the old poll |
| O9 | :278-281,352-354,466 | Does ADV-UART-003 apply to the sensor's own schedule? Use B01 here. It names uart-protocol, which rounds each frame up. F17 would end at 522 under that rule |
| O10 | :331-340,402-407 | Kit 4.4 calls timeout a reset. Does that also reset the angle count? Use zero = 0 as in the code until this is clear |

### Simplifications

| | What | Source |
|---|---|---|
| D1 | Only break drives GPIO. Whole bytes, no parity or frame errors, no flow control. McASP times a new frame from the offer. A refused offer is lost | :315-328,370-375,513-515, `am1808_mcasp.c:211-225,257-290`. Timing split at :323-324. Rest written nowhere until now |
| D2 | No sound input, listen always 0. No calibration, both CAL modes give zeros. No lamps, noise or sensor error model | inputs in `athrill_device_if.h:245-253`, :215-217,236-238,258-266. Written nowhere until now |
| D3 | Ideal light and gyro, white at 1020, simple colour cuts, sound speed about 333 m/s | :169-170,195,251. Board README 99-107 for the camera and gyro |

## 6. Decisions

Use kit 4.4 for the order, minimum break and 80 ms wait, and its suggested 10 ms gap.
N1 uses the source at power-up or full reset. A turn before that cannot count. O1-O10 use the code until a trace or clearer rule settles them. Issue numbers are open.

### What a correction adds to X

| | Added | Why |
|---|---|---|
| N2, N3 | none | the value follows from the mode |
| N1 | none | set the existing zero at full reset. Keep it in break, announce, gap and wait too. Version 1 already saves it |
| Test 4 | none | reject a non-finite zero before use |
| O6, O7 if changed | last sent value, more requests or prefix expiry as needed | a busy reply or a cut command could depend on earlier events |

A change to saved fields needs a new version. Keep today's X for today's runs.
