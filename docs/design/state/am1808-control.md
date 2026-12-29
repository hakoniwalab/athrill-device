# AM1808 start-up registers

Code: `src/models/am1808_control.c`, `am1808.h` and `am1808_pwm.c`. Numbers below have the prefix `ADV-CTRL1808-`.
Manual: SPRUH82C chapters 8, 7 and 10. Data sheet: SPRS653E 4.2, 6.4, 6.6 and 6.8.
Board: `docs/adding-a-board.md` (AM1808), `am1808.dtsi`, `ev3.dts` and the EV3 board README.
Here a transition ends in the call that starts it. The CPU stays at its board rate.

## 1. Parameters P

| Name | From | Meaning |
|---|---|---|
| `i` | node | 0 or 1 within each pair. Each has a 0x1000 byte window |
| `boot[i]` | PSC `athrill,enabled-modules` | extra modules on at start, empty if absent |
| `plain` | SYSCFG0 `athrill,kick-disabled` | true for revision 2 or later |
| `strap`, `rev`, `id` | board, chip | boot pins u16, chip revision u6, device ID u32 |
| `rate` | CPU and fixed clocks | EV3 CPU 300 MHz, AUX 24 MHz, SYSCLK2 and ASYNC3 150 MHz |
| `map` | `athrill,pinmux` | triples of word, field and value for each PWM output |
| events | bus | read or write of 1, 2 or 4 bytes, privileged |
| events | machine, pins | power-on, warm or software reset, status inputs |

Bases in order 0, 1 are PSC 01C10000, 01E27000, PLL 01C11000, 01E1A000 and SYSCFG 01C14000,
01E2C000. Offsets, masks and words below are hex. Use privileged accesses for the start-up paths.
The board has `boot[0] = {4,7,14}`, `boot[1] = {6,12,31}`, `plain = true` and `rev = 4`.
Use `id = 1B7D102F`, `strap = 0` and no external status changes unless stated.

## 2. Hidden state X

X covers the code, including the values it needs for the differences below. The tables in F give the
chip rules. Use K01-K09 for the code. All offsets and words are hex. Each instance has its own X.

| Name | Type and range | Meaning |
|---|---|---|
| `md[n]` | u32 masked by 80000007, or 80000707 for ARM | MDCTL, all 16 or 32 slots, including unused ones |
| `state[n]` | u3, 0..7 | last NEXT taken by GO, even for fixed or unused modules in the code |
| `local` | bit, PSC0 only | ARM reset bit at last GO, separate from the pending bit |
| `pd[d]` | two u32 | PDCTL0 and 1. Extra bits can be read in the code |
| `pll[r]` | u32 per table word except PLLCMD | raw settings, including bits outside the masks |
| `rs` | u32, PLL0 | last RSCTRL word. Raw echo only for N6 |
| `change` | 7 or 3 bits | sticky divider changes since GO |
| `on` | 7 or 3 bits | divider enables taken at last GO or reset |
| `warned` | bit, PLL0 | fixed clock warning already given |
| `cfg[r]` | u32 per stored word | SYS0 E0..18C and SYS1 00..18 in steps of 4, including holes. Omit computed bits below |
| `kick[0..1]` | two u32, protected SYS0 | last key words |
| `gate` | locked, first, open, protected SYS0 | progress through the key pair |

### Conditions and values worked out

```text
put(r,v) = v & mask[r]             read(r) = stored[r] | (reset[r] & ~mask[r])
next(n) = md[n] & 7                clock(s) = s = 1 or s = 3
released(s) = s = 2 or s = 3       arm = unit 0 module 14
domain(n) = 1 for PSC1 module 31, else 0
initial(n) = n in (defaults[i] union boot[i]) ? 3 : 0
defaults[0] = {6,7,10,11,12}       defaults[1] = {24,25,26,27,28,29,30,31}
fixed[0] = {7,10,11,12}            fixed[1] = {24,25,26,27,28,29,30}
lock[0] = CFGCHIP0 bit 4           lock[1] = CFGCHIP3 bit 5
tb = CFGCHIP1 bit 12               source(c) = (CFGCHIP1 >> (17+5*c)) & 31
field(r,j) = (PINMUX[r] >> (4*j)) & 15
selected(r,j,v) = field(r,j) = v
ready = (VTPIO_CTL & 2040h) = 2000h
usb = (CFGCHIP2 & 8400h) = 0 ? 20000h : 0
```

| | Rule |
|---|---|
| C01 | NEXT and status may differ. MDSTAT = A00h OR state OR (state >= 2 ? 400h : 0) OR (clock(state) ? 1000h : 0) OR (arm and `local` ? 100h : 0) |
| C02 | PLLSTAT is 4. CKSTAT is CKEN & 3 for PLL0, & 2 for PLL1. SYSTAT is `on`. A write can leave `on` different from the new enable bits |
| C03 | `change` can stay set after a write back to the old ratio. `warned` survives reset |
| C04 | For plain SYS0, omit keys and gate. Else let a,b be the tests for the two right words. If a is false, both flags are false. With a true and b false, keep `first_key` and set `unlocked = 0`. With both true, keep both flags: after a right first word, a wrong second word and a right one, both are false (S12) |
| C05 | With both flags true the gate acts just like open alone. The next key replaces the first flag or clears it. K05 gives the exact code. With a wrong first word the gate is locked even if b is true |
| C06 | SYS1 VTP bit 15 is `ready`. SYS0 CFGCHIP2 bits 17:16 are `usb` on write. At reset the same formula gives 0. Other stored bits are raw |

## 3. F

```text
A01  outside 1000h bytes, size other than 1,2,4, crossing a word or null read result : return -1
A02  read the selected bytes, low first. For a write merge those bytes with the old word.
     Holes read zero and ignore writes except as noted. Tick returns NONE
```

Use word writes for commands. For short writes the code uses the merged word even for commands.
### PSC0 and PSC1

SPRUH82C 8.2, 8.3.2 and tables 8-1 to 8-3, 8-6 to 8-8 and 8-14 to 8-24.
States 0,1,2,3 mean reset off-clock, reset on-clock, released off-clock, released on-clock.
Leave PD1 on by 8.2.1. PSC0 skips 8 and 15, PSC1 skips 22 and 23. Keep fixed modules enabled
by 8.2.2.1. Boot here means the state after the board's assumed loader.

| Word | Offset | Mask | Start |
|---|---|---|---|
| MDCTLn | A00 + 4n | 80000007, ARM 80000707 | NEXT = initial(n), ARM bit 8 set after boot |
| PDCTL0 | 300 | 00FF0201 | 001FF101 |
| PDCTL1 | 304 | 00FFF201 | 001FF101 |

```text
P01  reset : md := start words; state[n] := initial(n); local := ARM bit 8
P02          pd := start words
P03  MDCTLn : md[n] := put(r,v); ARM bit 8 changes : -> local reset if clear, release if set
P04  PDCTLd : pd[d] := put(r,v)
P05  PTCMD 120 bit 0 : take NEXT for changing modules of PD0 together
P06         bit 1 : take NEXT for PSC1 module 31 in PD1
P07  neither bit, status write, error clear or evaluation without errors : no change
P08  00 REVID : -> 44825A00; 128 PTSTAT : -> 0
P09  MDCTLn, PDCTLd : -> read(r)
P10  800 + 4n MDSTATn : s := fixed ? 3 : state[n]; l := arm ? local : 0 (O2)
P11      -> A00h | (l << 8) | (released(s) << 10) | (clock(s) << 12) | s
P12  200,204 PDSTAT : -> 301h with reset done and domain on; 400,404 PDCFG : -> 0 (O2)
P13  40 MERRPR0, 60 PERRPR : -> 0 with no errors
```

P05-P06 set `state[n] := next(n)` and give the new reset and clock state to the module.
On PSC0 GO take `local := md[14] bit 8`. See GPIO P01-P02 and ARM local reset in 8.2.2.2.

### PLL0 and PLL1

SPRUH82C 7.2.2 and tables 7-2 to 7-40. A slash gives PLL0 then PLL1. A dash means absent.

| Word | Offset | Mask | Power-on |
|---|---|---|---|
| PLLCTL | 100 | 32B / 2B | B2 |
| OCSEL, PLLM | 104, 110 | 1F | 14, 13 |
| PREDIV | 114 | 801F / – | 8000 / – |
| PLLDIV1..3 | 118, 11C, 120 | 801F | 8000,8001,8002 / 0,1,2 |
| OSCDIV, POSTDIV | 124, 128 | 801F | 8000, 8001 |
| PLLCMD | 138 | 1 | 0 |
| ALNCTL | 140 | 7F / 7 | 7F / 7 |
| CKEN | 148 | 3 / 2 | 3 / 0 |
| PLLDIV4..7 | 160,164,168,16C | 801F / – | 8003,8002,8000,8005 / – |

```text
L01  power-on : pll := power-on words; key := 0; change := 0; cause := 1; take divider enables
L02  warm reset : cause := 2; PLLEN, PLLPWRDN := 0; PLLDIVn := power-on words; change := 0
L03  PLL software reset : cause := 4; -> device reset
L04  lock[i] : stop a write to PLL i
L05  PLL0 RSCTRL E8, key = 0 : key := (v & FFFFh) = 5A69h; stop
L06  PLL0 RSCTRL E8, key = 1 : key := 0; v bit 16 = 0 : L03; stop
L07  PLLDIVn, low five bits change : set bit n-1 of change
L08  word in table : L17 if applicable; pll[r] := put(r,v)
L09  PLLCMD bit 0 set : take divider enables at once; change := 0
L10  read-only word : no change
L11  00 REVID : -> 44813C00 / 44814400; PLL0 E4 RSTYPE : -> cause
L12  PLL0 E8 RSCTRL : -> key ? 1000Ch : 10003h
L13  table word : -> read(r)
L14  13C PLLSTAT : -> 4 after oscillator start; 144 DCHANGE : -> change
L15  14C CKSTAT : -> CKEN & (i ? 2 : 3)
L16  150 SYSTAT : -> on, bit n-1 from PLLDIVn bit 15 at last GO or reset
L17  PLL0 write that changes 110,114,128 or 168 and not warned : -> fixed clock warning; warned := 1
```

L02 takes the reset divider enables. PLLM and divider ratios use the low five bits plus one.
L07 and L16 use O3. OBSCLK also needs OSCDIV bit 15 to toggle (tables 7-24, 7-25, 7-33 and 7-34).
Initially `warned = 0`. L17 checks the whole merged word. The clock stays fixed.

### SYSCFG0 and SYSCFG1

SPRUH82C 10.2, 10.4, tables 10-3 to 10-57 and 14.2.13.1. Reset includes fixed bits outside the mask.

| Word | Offset | Mask | Reset |
|---|---|---|---|
| 0 HOST0CFG | 40 | 1 | 1 |
| 0 MSTPRI0, 1, 2 | 110,114,118 | 00770077, 77077777, 77707707 | 44442222, 44440000, 54604404 |
| 0 PINMUX0..19 | 120 + 4r | FFFFFFFF | 0 |
| 0 SUSPSRC | 170 | 39FF73FF | FFFFFFFF |
| 0 CFGCHIP0, 1 | 17C,180 | 1F, FFFFF00F | 0, 0 |
| 0 CFGCHIP2, 3 | 184,188 | FFFF, 17E | EF00, FF00 |
| 1 VTPIO_CTL | 00 | 000761FF | 77 |
| 1 DDR_SLEW, DEEPSLEEP | 04,08 | F30, 8000FFFF | 0, FFFF |
| 1 PUPD_ENA, PUPD_SEL, RXACTIVE | 0C,10,14 | FFFFFFFF | FFFFFFFF, C3FFFFFF, FFFFFFFF |
| 1 PWRDN | 18 | 1 | FFFFFFFF |

```text
Y01  reset : cfg := reset words; raw, enable, E8, EC, 174, 178 := 0; ready := 0
Y02          protected : kick := (0,0); gate := locked
Y03          give initial settings by Y18-Y20
Y04  plain : ignore key writes
Y05  KICK0R 38 : kick[0] := v; wrong key : gate := locked; right and locked : gate := first
Y06  KICK1R 3C : kick[1] := v; wrong key : gate := locked
Y07      right key after first : gate := open
Y08  other write in either window while protected and not open : stop
Y09  table word : cfg[r] := put(r,v); HOST0CFG write : -> ARM reset if bit 0 clear, release if set
Y10  VTPIO_CTL : CLKRZ = 0 : clear calibration
Y11      READY := ready, immediate on the calibration path (O7)
Y12  IRAWSTAT E0 : raw := raw | (v & 3); IENSET E8 : enable := enable | (v & 3); keep E8 word
Y13  IENSTAT E4 or IENCLR EC : enable := enable & ~v; keep EC word on EC write
Y14  174 or 178 : store v at that offset (O6)
Y15  CFGCHIP4 18C bit 0 set : -> clear McASP0 mute latch
Y16  changed CFGCHIP1 or PINMUX : Y18-Y20 for the affected parts
Y17  read-only words : no change
Y18  reset or change of tb : -> tb to eHRPWM0,1. Start enabled time bases together or stop them
Y19  reset or change of source(c) : -> source(c) to eCAP c. Zero selects the pin
Y20  reset or change of selected(r,j,v) : -> pin drive choice for the corresponding PWM
Y21  SYS0 00,18,20,24 : -> 4E840102, id, strap, rev respectively
Y22  KICK0R, KICK1R : -> last word if protected, else 0
Y23  table word : -> read(r), with USB status usb and DEEPSLEEP bit 30 low (O7)
Y24  VTPIO_CTL : -> read(r) | (ready << 15)
Y25  IRAWSTAT : -> raw; IENSTAT : -> enable; IENSET, IENCLR : -> last writes (O6)
Y26  174,178 : -> stored words (O6); CFGCHIP4 : -> 0
```

Keys are 83E70B13 then 95A4F1E0. Use K05. TBCLKSYNC gates eHRPWM even with free pins (16.2.3.4).
The eCAP clock is separate. PINMUX selects the driver only (10.5.10). For A and B use fields 0 and 1
of words 3 and 5 respectively, value 2. eCAP0, 1 and 2 use (2,7,2), (1,7,4) and (1,0,4).

### Code steps for tests 2 and 3

```text
K01  PSC : use all slots. P04 stores v. P05-P06 take all NEXT fields in the domain, even fixed.
     ARM local follows bit 8 on GO only. Use C01. PDCFG reads 0. No calls to modules
K02  PLL : reset PLLCTL to 72h. RSTYPE reads 0. RSCTRL resets to 0 and echoes writes.
     No software reset or lock check. The model reset is always the same, except warned stays
K03  PLL : write table words raw. PLLCMD reads 0, bit 0 runs L09 only. Use C02 and L17
K04  SYS0 : reset as in F except 40, 110..118 and 170 are zero, 18C is FF00h.
     Always read strap 0, rev 4 and ID 1B7D102F. SYS1 PWRDN starts at 1
K05  protected : write either key word. First key write sets first_key := a; unlocked &= a
     Second key write sets unlocked := (first_key or unlocked) and b; first_key := 0
K06  SYS0 : only E0..18C writable with unlocked or plain. Store raw words, including flags,
     holes and commands, with C06 for USB. Ignore HOST0CFG writes. No mute pulse
K07  SYS1 : always store raw words 00..18, with C06 for READY. No key check
K08  SYS0 reset or a changed word at 120..16C or 180 : call all attached PWM parts in order
K09  each : new gate = one channel or tb; new selected = pin matches. If either changes, settle
     through T using old settings, then install the new ones and commit at T
```

With zero PWM step K09 just installs the bits. A change just to a capture source calls
the parts but gives no new gate or selection. No capture source is passed. An eCAP wave
also needs APWM mode for selection. The clock and wave are owned by PWM.

## 4. Test specifications

Start at power-on. Use the board settings in section 1 unless stated. Words are hex.
For code tests use K01-K09. For each test start at reset unless stated.

### 1. As F says

| Test | Lines | Stimulus | Expected |
|---|---|---|---|
| F01 | P01-P02, P08-P13 | PSC1 read 00, 128, A0C, 80C, 818, 830, 860, 300, 40, 60 | 44825A00, 0, 0, A00, 1E03, 1E03, 1E03, 1FF101, 0, 0 |
| F02 | P03, P05-P11 | PSC1 GPIO NEXT 3, eHRPWM NEXT 2. GO 0, 2, then 1 | both A00 until GO 1, then 1E03 and E02. PTSTAT 0 |
| F03 | P03-P05, P09-P12, K01 | PSC0 write PDCTL0 1, MDCTL4 1, MDCTL7 2. GO 1. Read 300, 810, 81C, 200, 400 | F101, 1A01, 1E03, 301, 0 (O2). Code gives 1, 1A01, E02, 301, 0 |
| F04 | L01, L10-L16, K02 | both PLLs read ID, PLLCTL, PLLDIV2, PLLSTAT, CKSTAT. Write 0 to PLLSTAT | 44813C00, B2, 8001, 4, 3 and 44814400, B2, 1, 4, 0. PLLSTAT stays 4 |
| F05 | L07-L09, L13-L16, K03 | PLL1 write 8003 to PLLDIV2. Read DCHANGE. GO 1 then 0 | ratio 4, DCHANGE 2 then 0, SYSTAT 2 after GO, GOSET 1 then 0. Code reads GOSET 0 twice |
| F06 | Y04, Y08-Y09, Y22, L04, L08, L13, L17 | plain. Write 0 to KICK0R, set CFGCHIP0 bit 4. Write 9 to both PLLM. Clear lock and retry PLL0 | PLLM 13 and 9, then 9 and 9. CPU stays at 300 MHz. Code gives 9 and 9 on the first try |
| F07 | L02, L05-L06, L11-L12 | PLL0 write 5A69 to RSCTRL. Read, write 10000, read. Warm reset | 1000C, 10003. RSTYPE 2, PLLEN and PLLPWRDN 0 |
| F08 | L03, L05-L06, L11 | unlock as F07 then write 0 | device reset, RSTYPE 4 |
| F09 | Y01-Y03, Y05-Y09, Y21-Y23, K05 | protected, rev 1, strap 0. Write KICK1R key first. Try PINMUX3 = 22. Then use both keys in order, try again. Write 0 to KICK1R, try 0 | BOOTCFG 0. PINMUX3 reads 0, 22, 22. KICK1R reads 95A4F1E0 then 0 |
| F10 | Y09, Y16-Y20, K08-K09 | plain, PSC1 A44 := 3, GO 1. Both time bases set to count with equal prescalers. PINMUX3 := 20, PINMUX5 := 22, PINMUX1 := 40000004, PINMUX2 := 20000000. CFGCHIP1 := 401000 then 0 | 0B, 1A, 1B and all three eCAP pins selected. Both time bases start then stop. eCAP1 source 1 then 0, no change to its gate |
| F11 | Y09-Y11, Y24, K07 | VTPIO_CTL := 37, 2037, 37, 2037, read after the last clear and set | 37, A037 after calibration |
| F12 | Y12-Y15, Y25-Y26, K06 | IRAWSTAT 3, IENSET 3, IENCLR 1, IENSTAT 2. Write 5 to 174, 1 to 178. Write FF01 to CFGCHIP4 | raw 3, enables 2 then 0, reads 5 and 1 at 174 and 178 (O6), clear pulse and read 0 |
| F13 | Y09, Y17, Y21, Y23, K04 | plain, rev 4. Write all ones to REVID and F30 to DDR_SLEW, then read each and CHIPREVIDR | 4E840102, F30, 4. With all ones at DDR_SLEW the code echoes all ones (O9) |
| F14 | L04, L08, L13, Y09 | set CFGCHIP3 bit 5 with FF20, write PLL1 PLLM = 7. Clear with FF00, write 7 again | 13 then 7 |
| F15 | P03, P05, P10-P11 | PSC1 write MDCTL3 = 3, GO 1. Read MDSTAT3 on both PSCs | PSC0 A00, PSC1 1E03 |
| F16 | P03, P05-P06, P10-P11 | PSC1 A7C := 2. GO 1, then 2. Read 87C after each | 1E03 then E02 |
| F17 | P03, P05, P09-P11 | PSC0 A38 := 3, read 838, then GO 1. Use an ARM reset sink | reset call on write, bit 8 goes low on GO. Code reads 1F03 then 1E03, no reset call |
| F18 | A01-A02, K01, K06 | read byte 1 of PSC0 ID, write byte A11 := FF, read A10. Read FFC. Try size 2 at 3, size 3 at 0, read 1000. Write SYS0 FC := 5 | 5A, 3, 0. Bad accesses return -1. SYS0 FC := 5 reads 5 in code |
| F19 | L01, L07-L09, L14-L17, K03 | PLL0 write 0 to 118, read 150 and 144. Write 8002 then 8000 to 11C. GO 1. Write 9 to 110 twice, reset and write 9 again | 7F, 0. DCHANGE 2 before GO and 0 after, SYSTAT 7E. One warning, also across reset |
| F20 | Y01-Y04, Y09, Y21-Y24, K04 | read SYS0 40,110,114,118,170,184,188,18C and SYS1 18. Write 0 to 184, 20 to 38, then 1 at 40 | 1,44442222,44440000,54604404,FFFFFFFF,EF00,FF00,0,FFFFFFFF. 184 reads 20000, 38 reads 0, 40 reads 1 |
| F21 | Y05-Y09, Y22, K05-K07 | protected. Write SYS1 04 := 10 before keys. Write first key then wrong second, then right second alone. Try PINMUX3 := 2. Use both keys and repeat | 04 stays 0, PINMUX3 0 then 2. Code gives 10 at 04 |
| F22 | Y10-Y11, Y24, K07 | F11 then set LOCK then POWERDN, keeping CLKRZ | A0B7 then 20F7. READY follows CLKRZ and POWERDN |
| F23 | Y12-Y13, Y25 | write E0 := 1 then 2, E8 := 1 then 2. Read E0,E4. Write EC := 1 then E4 := 2, read E4 after each | 3,3,2,0. Code 2,0,0,2 |
| F24 | L01-L02, L11-L13, K02 | read PLL0 E4,E8. Set PLLM 9, warm reset. Read E4, 110, 100 | 1,10003, then 2,9,B0. Model reset gives 0,0, then 0,13,72 |
| F25 | Y09, Y16-Y20, K08-K09 | after F10 with gate off. Write 400000 at 180 twice. Remove PINMUX5. Check eCAP1 in capture and APWM | source change only, then no change. Code calls all on first write, no commit for source alone. 1A and 1B lose selection. eCAP1 wave selected only in APWM |
| F26 | P03, P05, K01 | PSC1 A0C := 3, GO 1, then NEXT 2, GO 1. Raise GPIO 0 with rise set and bank 0 on. Read GPIO 34 | 0, code gives 1. See GPIO F14 |
| F27 | Y09, Y23, K07 | SYS1 18 := 0. Read 18 | FFFFFFFE, code 0 |
| F28 | L05-L06, L12, K02 | PLL0 E8 := 1, read. Write 5A69, read, then 15A69 and read | 10003, then 1000C, then 10003. Code echoes all three |

### 2. Goes on the same

Use K01-K09. Save at every step. Test each instance alone with the same links and then together.

| Test | Moment | What has to follow |
|---|---|---|
| S01 | F02 after NEXT, before GO | old status, then both changes together |
| S02 | F03 after GO, then change MDCTL4 to 3 without GO | same domain control. 810 stays 1A01 in code |
| S03 | F05 before GO, then after GO 1 | DCHANGE 2 then 0, SYSTAT 0 then 2, GOSET 0 in code |
| S04 | F06 with lock set | code accepts both writes. Keep the lock bit for readback |
| S05 | F07 after first key | E8 reads 5A69 in code, next write echoes 10000 |
| S06 | F09 after the first correct key and after both | second key opens the gate. The open state accepts writes until relock |
| S07 | F10 with both counters running before stop | same pin choices and time bases. No second start or wave on load |
| S08 | F11 before and after the last set | same READY, then F22 |
| S09 | F12 after all writes | E0,E4,E8,EC read 3,2,3,1 in code. 174,178,18C read 5,1,FF01 |
| S10 | F17 before GO | 838 keeps bit 8 until GO |
| S11 | F19 just before GO and just after first warning | 7F then 7E. After reset and new write there is no second warning |
| S12 | F21 after wrong second key, then after right second alone | keep locked in both. The right second alone did not open it |

### 3. Nothing too much

| Left out | At | What differs in the code |
|---|---|---|
| `md, state, pd` | S01, S02, S02 | A0C, 810, 300. Repeat for all slots including 31 with GO 2 and fixed slots with GO 1 |
| `local` | F17 after GO | bit 8 of 838 returns high |
| `pll, rs` | S03, S05 | 11C and E8 |
| `change` | S03 before GO | 144 reads 0 for 2. Write a new ratio then the old one for each divider |
| `on` | S03 after GO, S11 after GO | 150 reads 0 for 2 or 7F for 7E. Test every enable alone |
| `warned` | S11 after first warning | another warning after reset and write 9 |
| `cfg` | S04, S07-S09, F18 | lock, pin choice, VTP setting, flag or hole. For each writable word change a bit from reset and read it |
| `kick` | S06 after both | read either key word. Test each separately |
| `gate` | S06 after both, and after first with second word zero | the next write is blocked, or the next right second key fails to open |

### 4. Survives broken values

Set every word to FFFFFFFF and all flags to 1. Read all offsets, write GO 3, change every divider, then
switch a PWM pin and gate. Counts, units and links come from P. The offset check at `:280-293`,
module bounds at `:63-85` and divider bounds at `:98-101,147-151` are independent of X.
PWM shifts are bounded by the board check in `am1808_pwm.c:24-35`. No saved value in Control
selects an array index, divisor or loop bound. There is no narrower check for the words.
Bad values can break C01-C06 or disagree with the PWM copy. Check those as state errors.

## 5. Comparison with the code

`am1808_control.c:12-21` and `am1808.h:8-15`. Line numbers with no file are in the control file.

| Member | Class | Rule |
|---|---|---|
| `device.node, target_ops, target, resources, context, base` | P | `am1808.h:41-58` |
| `kind, unit, enabled, kick_disabled` | P | name, defaults plus boot, plain, `:223-248` |
| `pwm[], pwm_count` | P | attached in order, limit 5, `:23-37`, `athrill_device.c:3697-3703,3753-3756` |
| `registers` PSC | X | `md, pd` and the `state, local` bits of MDSTAT. Rest by C01 and reset constants |
| `registers` PLL | X | `pll, rs, change, on`. CKSTAT and PLLSTAT by C02. No stored GOSET or cause |
| `registers` SYS | X | `cfg, kick` including command echoes and holes. C06 gives the two status fields |
| `registers` remaining slots | worked out | reset constants, including zeros for untouched words. `:57-70,105-127,159-178,256-271` |
| `first_key, unlocked` | X | `gate` with C04-C05. Else false or redundant |
| `warned` | X | PLL0 only, elsewhere always false |
| PLL lock path, RSCTRL action, PSC outputs, eCAP source, mute pulse | missing | no link or action for these parts of F |
| `key, cause, raw, enable` of F | missing | code uses raw words or zero. See N6-N8 |

### Checked by running

`tests/state/am1808_control.c`: the scripts of test 1 with their expected values, 8 random runs of 16 events and 39 scenes.
All 67 lines of F were used.

| Test | Result |
|---|---|
| 1. next X, outputs, values read | equal in all, with the code's way in N1 to N15. Each alone makes runs differ |
| 2. saved and put into a new model | equal in all. All 17 moments were met |
| 3. one member left out | each of the 675 saved values makes runs differ, the fewest: single registers: 1 of 47 |
| conditions on what is saved | always hold |
| 4. broken values | 200, 200 of them accepted: no harm. There is no check in the state function beyond the bools and none is needed |

### Was missing in F

| Line | Correction |
|---|---|
| P01, P06 | PSC1 module 31 is enabled in PD1 by table 8-2 and SPRS653E table 6-10. It is also in the board list |
| P03, P10 | ARM local control and completed status can differ. `:40-54,72-85` copies the bit on GO |
| L02, L15-L17 | 7.2.2 clears power-down on warm reset. `:91-103,129-155` gives sticky change, last GO enables, CKEN status and one warning |
| Y05-Y07, Y10-Y11 | `:183-205` gives the key order and READY. LOCK alone does not change READY |
| A01-A02, K08-K09 | `am1808.h:86-107` and `:274-310` give byte merges and the exact call sites. `am1808_pwm.c:256-277` gives the order |

### Existing bugs

| | Code | F and source | Seen by the program |
|---|---|---|---|
| N1 | `am1808_control.c:72-79,40-54` takes every NEXT | P05, 8.2.2.1, tables 8-1, 8-2 | F03 PSC0 module 7 after NEXT 2 and GO 1 gives state 2 for 3. Same on PSC1 module 24 |
| N2 | `am1808_control.c:81-82,274-282` stores all of PDCTL0 | P04, figure 8-13, table 8-18 | F03 write 1, read 1 for F101. PDMODE and bit 8 are fixed |
| N3 | `am1808_control.c:40-54,72-86,285-310` changes only words | P03-P06, 8.2.2.2, 8.3.2, 20.2.8.1 and 20.2.12 | F17 gives zero ARM reset calls for one. F26 stops GPIO by A0C := 2 and GO 1. After the rise, GPIO 34 reads 1 for 0 |
| N4 | `am1808_control.c:105-110` resets both PLLCTL to 72 | L01, figures 7-6, 7-7 | F04 bit 7 reads 0 for 1, bit 6 reads 1 for 0. Word 72 for B2 |
| N5 | `am1808_control.c:132-137,274-282` drops GOSET | L08-L09, 7.3.24 and table 7-27 | F05 reads 0 for 1 after GO 1, then 0 after GO 0 |
| N6 | `am1808_control.c:105-126,138-152,256-271` echoes E8 and never sets E4 | L01-L03, L05-L06, L11-L12, tables 7-6, 7-7 and 7.3.4 | F24 reads 0,0 for 1,10003. F07 reads 5A69,10000 for 1000C,10003. F08 continues past the reset write instead of restarting with E4 = 4 |
| N7 | `am1808_control.c:129-156,181-214,285-310` has no PLL lock test | L04, 7.2.2.1, tables 10-45, 10-48 | F06 and F14 write while locked. PLLM gives 9 or 7 for 13 on the locked PLL |
| N8 | `am1808_control.c:206-214` stores independent words | Y12-Y13, Y25, tables 10-12 to 10-15 | F23 reads 2,0,0,2 for 3,3,2,0. In F12 a clear by E4 leaves 2 there for 0 |
| N9 | `am1808_control.c:159-177,206-214` leaves out HOST0CFG, priorities and suspend defaults | Y01,Y09,Y23, figures 10-7, 10-15 to 10-17 and 10-38 | F20 reads 0 at 40,110,114,118,170 for 1,44442222,44440000,54604404,FFFFFFFF. Writing 1 at 40 still reads 0 |
| N10 | `am1808_control.c:176,206-214` echoes CFGCHIP4 | Y15,Y26, 10.5.18 | F12 reads FF01 for 0. No clear pulse. Even before the write F20 reads FF00 for 0 |
| N11 | `am1808_control.c:167,190-192` stores 1 at PWRDN | Y01,Y23, figure 10-52 and table 10-57 | F20 reads 1 for FFFFFFFF. F27 writes 0 and reads 0 for FFFFFFFE |
| N12 | `am1808_control.c:183-193,195-206` bypasses the keys in SYS1 | Y08, 10.2.2 and 10.5.5, tables 10-3, 10-4 | F21 on protected silicon writes DDR_SLEW 10 before either key. Read 10 for 0 |
| N13 | `am1808_control.c:109-126,256-271` has one reset path | L02, 7.2.2 and SPRS653E 6.4.2 | F24 if a warm reset uses this hook, PLLM reads 13 for 9 and PLLPWRDN 1 for 0. No distinct warm input |
| N14 | `am1808_control.c:301-307` and `am1808_pwm.c:256-277` pass no capture source | Y19, table 10-46 and SPRS653E 4.2 | F25 changes CAP1SRC from 0 to 1. The eCAP1 input should switch to McASP0 TX. The code gives no source change. Readback gives 1 in both |
| N15 | `am1808_control.c:183-193` stores bit 30 of DEEPSLEEP | Y23, figure 10-48 and table 10-52 | writes 4000FFFF at SYS1 08, reads 4000FFFF for FFFF |

### Open

| | Code and question |
|---|---|
| O1 | `:63-86,228-236` uses all slots and copies boot into NEXT at every reset. Use that for unused slots and NEXT. States 4,5 are discouraged by 8.2.2.1. Code takes 4..7 as given |
| O2 | `:40-68,274-282` sets non-ARM bit 8 low, ARM status only on GO, PDSTAT 301 and PDCFG 0. Figures 8-15,16 show D, but PD1 is RAM. Use 0 for PDCFG and low non-ARM bit 8 in F. Which reserved and local bits are real? |
| O3 | `:91-103,129-155` uses sticky changes until GO, last GO for enable and CKEN for CKSTAT. Does a write back clear a change? Does CKSTAT require OD1EN? Tables 7-29,37 and figures 7-27,35 differ on reserved bits |
| O4 | `:105-156,256-271` has no reset types. Which other PLL fields survive warm or software reset? Does RSCTRL obey the master lock? Use L04 and the known reset steps only |
| O5 | `:170-175,195-206` gives key echoes, K05 and fixed revision 4 even on protected setups. What value to report on old silicon? Use rev 4 in code, with protection from the node |
| O6 | `:206-214` echoes E8, EC, 174,178 and stores fault words. Tables 10-14,15 give write rules, not clear read values. SPRS653E table 4-1 reserves 174,178. Use the stored words. No fault input |
| O7 | `:159-177,183-191,207-213` gives C06, no sleep status and fixed IDs. Is READY held through power-down? What drives USB, sleep and boot pins? Use C06 and strap 0 |
| O8 | `:23-37,301-307` gives attachment order. `am1808_pwm.c:225-277` settles old waves first. Use that order. No rule for a tie with a PWM edge or for re-entry from a listener |
| O9 | `:81-85,138-155,190-214,274-310` echoes many reserved bits. Use raw words for code tests. F13 tests reserved bits separately. The manual often requires default values there |

### Simplifications

| | Source |
|---|---|
| PSC completes in the write with idle IRQ. Fixed CPU and peripheral rates, no PLL wait | `:320-322,142-145`, `boards/lego-ev3/README.md:17-19`. The PLL wait omission is written nowhere until now |
| No IcePick, emulation counters, bus faults, privilege check, power or real clock tree. Only control words for most pin and power settings | start-up scope `:1-3`. Details written nowhere until now |
| No capture event input, only PWM output selection. No McASP mute latch here | written nowhere until now. See N10 and N14 for the control side |

### Saved

`control_fields` at `:336-350`, version 1, no ask or loaded. All six nodes use the same type name.
`docs/spec/state-not-saved.txt:190-195,208-213` lists the links and settings.

| Set | Result |
|---|---|
| In both | all X, including ARM's last local bit, sticky change and last GO enables, key progress and warning |
| Only in X | None |
| Only saved | all 672 words per node, including constants, unused slots and C01, C02, C06 results. Both key flags even when redundant and `warned` outside PLL0. Full u32 and bool limits fit |

Connect can set a PSC IRQ low (`:315-325`). On restore reset clears the arrays and SYS0 calls all
PWM parts (`:159-177,256-271`). Fresh PWM has no step yet, so K09 can install the initial gate
without a wave. PWM reset can then commit and request a tick (`am1808_pwm.c:59-72,225-277`).
Loading Control does not call PWM. PWM saves gate, selection, current wave and history in its own
state (`am1808_pwm.h:80-147`, `am1808_ecap.c:255-267`, `am1808_ehrpwm.c:539-562`).
Use the machine clock and restored tick plan (`athrill_device.c:4056-4065,4151-4169`). Check S07 before any further write.

## 6. Decisions

The differences and open points are in hakoniwalab/athrill-device#305.

| | Considered | Decided, and why |
|---|---|---|
| N1-N3 | apply each NEXT or respect domains and fixed states | use GO and the fixed list. Keep local reset separate |
| N4-N7, N13 | raw PLL words or command effects | use the manual's reset, lock, key and GO rules. Keep the board rate |
| N8-N12 | separate echoes or register effects | use the named fields and keys. Keep the protected tests separate from EV3 |
| N14 | pin drive or event source | both are distinct. Test the source at the link, even without a capture model |
| O1-O9 | see each | use the code for uncertain reads and order. Test only defined fields on the chip |

### What a correction adds to X

| | Added |
|---|---|
| N1-N4 | None here. The PSC supplies completed state. A stopped GPIO may need its last sample |
| N5 | GOSET bit per PLL, readable until cleared |
| N6 | key bit and last reset cause in PLL0 in place of the raw RSCTRL word |
| N7-N8 | None. Use CFGCHIP locks and shared raw and enable bits |
| N9 | One HOST0CFG bit. Priority and suspend defaults add nothing |
| N10-N12 | None here. A mute latch belongs to its receiver. The existing gate suffices for both windows |
| N13 | None beyond N6 for the known warm effects |
| N14 | None here. The source is in CFGCHIP1. A capture part would own any captured data |
| N15 | None. The sleep logic would give the bit |

A change to saved fields needs a new version.
