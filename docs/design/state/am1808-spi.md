# AM1808 SPI controller

Code: `src/models/am1808_spi.c`. Its chips are on the [SPI bus](spi-bus.md): `select` and `byte` below are its G01 to G06.
Manual: SPRUH82C, 29.2 and 29.3. Data sheet: SPRS653E, 6.17 and table 3-9. Board: `docs/adding-a-board.md`,
ADV-SPI-001 to 006. Numbers below have the prefix `ADV-SPI1808-`.

A word is on the wire for a time, and one more can wait behind it. The received side has two places too. DMA
answers a request within the call.

## 1. Parameters P

| Name | From | Meaning |
|---|---|---|
| `hz` | `clock-frequency` | module clocks per second |
| `rate` | machine | clocks of T per second |
| `lines` | port | chip selects of its own: 0 to 5 on SPI0, 0 to 7 on SPI1 (SPRS653E, table 3-9) |
| `irq` | `interrupts` | INT1 |
| `dma` | `dmas` | receive (`r`) and transmit (`t`) |
| the bus | children | spi-bus.md, P |
| events | CPU, DMA | register reads and writes of 1, 2 or 4 bytes within a word |
| events | machine | a tick, reset |

## 2. Hidden state X

| Name | Type | Range | Meaning |
|---|---|---|---|
| `awake` | bit | | SPIGCR0.RESET |
| `gcr, ena, lvl` | u32 | masks of V01 to V03 | SPIGCR1, SPIINT0, SPILVL |
| `flags` | u32 | bits of 35Fh | SPIFLG: 200h room to send, 100h received, 40h overrun, 1Fh errors |
| `fun, dir, out` | u16 | pins | SPIPC0, SPIPC1, SPIPC3 |
| `delay, def, fmt[4]` | u32 | masks of V08 to V10 | SPIDELAY, SPIDEF, SPIFMT |
| `dat` | u32 | mask of W01 | SPIDAT1: control and data as last written |
| `tx` | word or none | as `dat` | waits for the shifter |
| `run` | word | as `dat` | the word in the shifter, or the last one: its CSHOLD still counts |
| `form` | u32 | as `fmt` | the format taken with `run` |
| `phase` | enum | idle, shift, hold, gap | |
| `sent, reply` | number, bits | 0..1, u16 | bytes of `run` done, and their answers |
| `due` | clock or none | | the end of this phase or of its next byte |
| `rest` | u64 | 0..hz-1 | what the last division left |
| `levels` | u8 | | what the chip select lines are driven to |
| `front` | u16 | | SPIBUF, also after it was read |
| `back` | u16 or none | | a second received word |
| the bus | | | spi-bus.md, X |

### Conditions

| | |
|---|---|
| C01 | not `on` : `phase` = idle and `tx` = none |
| C02 | `back` present : received is set |
| C03 | `tx` present : room to send is clear and `phase` is not idle. `tx` = none in a shift : it is set |
| C04 | `sent`, `reply` have a meaning in a shift only, `form` in a shift, hold and gap |
| C05 | not idle : `due` is not before now, `rest` < `hz` |
| C06 | registers keep to their masks |
| C07 | the interrupt line is `line` |
| C08 | a chip on a line of the controller is selected when its line is low (spi-bus.md) |

### Worked out, never saved

```text
on        = gcr.ENABLE and gcr.CLKMOD and gcr.MASTER and not gcr.POWERDOWN
f(w)      = fmt[w.DFSEL]
n         = form.CHARLEN
div       = form.PRESCALE + 1
bytes     = n > 8 ? 2 : 1
piece(i)  = n <= 8 ? n : (i = 0) = form.SHIFTDIR ? 8 : n - 8        bits on the wire for byte i
place(i)  = bytes = 2 and not form.SHIFTDIR ? 8 - 8*i : 8*i         where byte i is in the word
low       = fun & ~levels & FFh != 0                                a line of its own selects something
line      = flags & ena & lvl != 0
wait(t,c) : p = c * rate + rest;  due := t + floor(p / hz);  rest := p mod hz
```

`rest` starts with `hz - 1`, so that a chain of words ends at the first clock that is not before its exact time.

## 3. F

Offsets are those of table 29-8. For a write, `v` is the register with the written bytes in place, and `bits` only these. An
access outside of a word or of 0..FFFh gives an error. After each access I01.

```text
Z01  reset, or 0 written to SPIGCR0.RESET : awake, gcr, ena, lvl, fun, dir, out, delay, fmt, dat := 0;  def := lines;  Z02
Z02      stop : phase := idle;  tx, back := none;  front, run, flags, dat.data := 0;  E01(def);  I01
Z03  1 written to SPIGCR0.RESET : awake := 1
Z04  any other write while not awake, or to 68h and above : nothing

I01  line changed : -> irq(line)
E01  drive(l) : levels := l;  bus select(levels | ~fun).  In three-pin mode a GPIO selects

V01  SPIGCR1 : gcr := v & 1010103h;  ENABLE = 0 : Z02
V02  SPIINT0 : DMAREQEN goes to 1 and tx = none : M01(t).  ena := v & 101035Fh before that
V03  SPILVL : lvl := v & 35Fh
V04  SPIFLG : flags := flags & ~(bits & 5Fh);  bits & 100h : R01
V05  SPIPC0 : fun := v & (F00h | lines);  E01(levels)
V06  SPIPC1, SPIPC3 : dir, out := v & (F00h | lines)
V07  SPIPC4, SPIPC5 : out := out | bits, out & ~bits, only for pins that are outputs and not functional
V08  SPIDELAY : delay := v
V09  SPIDEF : def := v & lines;  idle and not run.CSHOLD : E01(def)
V10  SPIFMT : fmt[i] := v & 3FF7FF1Fh

W01  SPIDAT0, SPIDAT1 : dat := v & (17000000h | lines << 16 | FFFFh), SPIDAT0 only its data;  ENABLE = 0 : dat.data := 0
W02  the write began in byte 0 or 1 : W03 to W05.  Otherwise it only sets the control
W03      not on, or tx present : nothing more
W04      f(dat).CHARLEN not in 2..16 : flags bit 0 := 1
W05      else flags bit 9 := 0;  tx := dat;  idle : rest := hz - 1;  B01(T)

B01  begin(t) : run := tx;  tx := none;  form := f(run);  sent, reply := 0;  phase := shift
B02      not LOOPBACK : setup := C2TDELAY + 2, if C2TDELAY != 0, a functional line changes, no DISCSTIMERS and the word
             before had no CSHOLD, else 0;  E01(run.CSNR)
B03      wait(t, setup + piece(0) * div)
B04      flags bit 9 := 1;  I01;  M01(t)

M01  request(d) : on and ena.DMAREQEN : -> d high, -> d low.  The DMA acts at the rising edge
M02      asked for again meanwhile : one more pulse after it

D01  tick, for each due <= T in its order, at the clock t = due.  shift :
D02      byte sent of run : LOOPBACK : it comes back.  Else bus byte(run.data >> place) at t.  Its answer to reply.  sent + 1
         another byte : wait(t, piece * div);  stop here
D03      wait(t, T2CDELAY + 1), if T2CDELAY != 0, no CSHOLD, no DISCSTIMERS and low;  A01 with reply;  if it waits : phase := hold
D04  end of the shift without hold, or of the hold :
D05      not run.CSHOLD : E01(def)
D06      gap = run.WDEL ? form.WDELAY + 2 : not run.CSHOLD and low before D05 ? 2 : 0.  gap != 0 : phase := gap;  wait(t, gap)
D07  end of these : phase := idle;  tx present : B01(t), with the rest that is left
D08  -> next tick : due - T, or none

A01  a word arrives : received = 0 : front := word;  flags bit 8 := 1;  M01(r);  I01
A02      else back := word;  I01
A03          back was present : flags bit 6 := 1, the older one is lost
R01  room : flags bit 8 := 0
R02      back present : A01 with back;  back := none

Q01  other registers : as stored, 0 for those without
Q02  SPIPC2, SPIPC4, SPIPC5 : out & dir & ~fun | levels & fun
Q03  SPIDAT0 : dat.data
Q04  SPIBUF : front | not received << 31 | overrun << 30 | (tx present) << 29
Q05      the read began in byte 0 or 1, and received : R01 after it
Q06  SPIEMU : front, nothing changes
Q07  SPIBUF was empty : -> stable read
Q08  INTVEC1, of flags & ena & lvl : an error : 22h.  overrun : 26h.  received : 24h, and R01.  room to send : 28h.  else 0
Q09      26h : flags bit 6 := 0.  The others clear nothing
```

## 4. Test specifications

A word has 8 bits and a bit 4 clocks (PRESCALE 3), line 0 is functional and `hz = rate` unless stated. Chip 0 answers `b xor A5h`,
chip 1 `b xor 5Ah`. A DMA with words left writes 30xxh at each `t` and reads SPIBUF at each `r`.

### 1. As F says

| Test | Lines | Stimulus | Expected |
|---|---|---|---|
| F01 | Z01-Z04, W01 | writes in reset, data while disabled, byte writes to SPIGCR0 | ignored, data stays 0, SPIBUF 80000000h |
| F02 | B, D, W02, Q04 | control alone picks a format of 16 bits, then 1234h | nothing sent. 12h at 32, 34h at 64, then release, 2 clocks, SPIBUF B791h |
| F03 | V05-V07, Q02 | set and clear on a functional pin, an output and an input | only the output changes |
| F04 | E01, spi-bus | GPIO selects, changed between the two bytes of a word, reset | each byte to its chip. The reset does not deselect |
| F05 | W03, W05, D05-D07 | three words at once | the third is lost but can be read back. The second starts at 34 |
| F06 | M01, V02, A01, R02 | DMA requests on, without words | `t` at the enable and at each start, `r` at 32 and when the second word moves up |
| F07 | A02, A03, V04 | three words, none read | the second is lost, the overrun stays until it is cleared |
| F08 | V04, R01 | received cleared by a write | that word is skipped, the next one is there |
| F09 | Q08, Q09, W04, V03 | all flags at once | 22h until cleared, 26h, 24h for each word, 28h |
| F10 | B02, D02 | loopback, 5 bits, then 12 | no chip, 0Dh, BCDh |
| F11 | B02, D03, D06 | setup 6, hold 3, gap 4, first word held | byte at 40, gap 6, at 78, release at 82, end at 88 |
| F12 | B02, D03 | the same with DISCSTIMERS | at 32, release at 32 |
| F13 | V09, Z02 | SPIDEF while a line is held, then disabled | no change before |
| F14 | Q05, I01, W04 | interrupt routed late, byte reads, a length of 1, offsets without a register | |
| F15 | M02 | the DMA writes within a request | one more `t` after the first |
| F16 | D05 | held words | one frame of four bytes |
| F17 | piece, place | 12 bits, low first and high first | 8 then 4 bits, 4 then 8 bits |
| F18 | V01, W03 | power down with a word received | it stays, nothing is sent |
| F19 | V05, V06, V09, W01 | SPI0, all pins | 6 and 7 stay 0 |
| F20 | B02 | from held line 0 to line 1 | no setup |
| F21 | wait | `rate / hz` = 2/3, four words | 22, 43, 64, 86 |
| F22 | W03, B01 | format, control and data changed while words are on their way | they go as they were written |
| F23 | V09, W02 | control and SPIDEF changed while held and idle | the line changes with the next word |
| F24 | D03 | SPIDELAY changed in the hold, a word written | the hold ends as it began |

### 2. Goes on the same

| Test | Moment | What has to follow |
|---|---|---|
| S01 | in a word whose format register has changed, another waits | both bytes, then the other format |
| S02 | `tx` differs from `dat` | the waiting word is sent |
| S03, S12 | idle and held, lines other than SPIDEF, and the same | SPIDEF changes nothing |
| S04, S05 | hold with a word waiting, and one clock before its end | release, then the word |
| S06, S07 | two words received; overrun without a word | the second moves up; the flag stays |
| S08 | enabled, nothing sent yet | room to send is not set |
| S09, S10 | `rest` 0 and 1 | the next word ends at 64 or 86 |
| S11 | a GPIO frame with a byte | it goes on |
| S13 | loopback, lines not driven | no chip |

### 3. Nothing too much

Each value of section 2 is needed by one of these; the values are in the last table of "Checked by running".

### 4. Survives broken values

A word of more than 16 bits, high byte first, has to be refused, in `form` during a shift and in the format of a waiting word.

## 5. Comparison with the code

| Member of `Spi` | Class | |
|---|---|---|
| `device`, `irq`, `rate`, `frequency` | P | |
| `registers[0..6, 8, 15, 18..23]` | X | SPIGCR0, SPIGCR1, SPIINT0, SPILVL, SPIFLG, SPIPC0, SPIPC1, SPIPC3, SPIDAT1, SPIDELAY, SPIDEF, SPIFMT |
| the other `registers` | not state | always 0 |
| `queued`, `full` | X | `tx` |
| `shift` | X | `run` |
| `format` | X | `form`, during a shift |
| `busy`, `releasing` | X | `phase`: shift, hold. There is no gap (N7) |
| `due`, `rest` | X | not when idle |
| `selects` | X | `levels` |
| `receive` | X | `front` |
| `backup`, `backup_full` | X | `back` |
| `irq_level` | worked out | saved so that the line of the restored machine fits |
| `tx_event`, `rx_event` | not state | 0 between two calls |
| `bus` | X | spi-bus.md |
| none | missing | `sent`, `reply` (N9) |

### Checked by running

`tests/state/am1808_spi.c`: F01 to F24, and 40 random runs over SPI1, SPI0, GPIO selects and a machine clock of 2/3.

| Test | Result |
|---|---|
| 1. next X, selects, bytes, requests, interrupts, results | equal in all, with N1 to N9 as the code has them |
| 2. saved and put into a new controller | equal in all. The 13 moments were all met |
| 3. one value left out | each makes runs differ, `rest` in the fewest: 8 of 64. The frame counts of the bus do not, as nobody reads them here |
| 4. broken values | 2000, 1879 of them accepted: no harm. Without the refusal of long words the code shifts by a negative number |

### Was missing in F

| | |
|---|---|
| W05, D02, D06, D07 | a word waits longer than the registers it came from; `rest` lives as long as a chain of words; the gap comes after the release |
| Q07, M02 | the notice of an empty SPIBUF, and requests within a request |

### Existing bugs

| | Code | F and source | What a program sees | X may change |
|---|---|---|---|---|
| N1 | data is stored while disabled (`write_word`) | W01, tables 29-10, 29-20 and 29-21 | SPIDAT0 reads it back | no |
| N2 | POWERDOWN, and leaving master mode, clear everything (`write_word`, `enabled`) | V01, 29.2.16: registers stay | F18: a received word and the data are gone | no |
| N3 | received comes before overrun (`vector`) | Q08, table 29-27 | F09: 24h first, and the word is taken | no |
| N4 | reading an error clears all five (`vector`) | Q09, table 29-13: only a write or ENABLE = 0 does | F09: the second read does not show it | no |
| N5 | set and clear act on every pin (`write_word`) | V07, tables 29-18 and 29-19: general-purpose outputs only | F03 | no |
| N6 | SPI0 has eight chip selects | V05, V06, V09, W01, SPRS653E table 3-9 | F19: bits of missing pins can be set | no |
| N7 | hold and gap are one time, and the release comes after both; without WDEL there is no gap (`finish`, `tick`) | D05, D06, 29.2.5.1.3 and table 29-21 | F11: release at 88 instead of 82, end at 88. F05: the second word starts at 32 instead of 34 | **yes**: the gap |
| N8 | setup also after a held word when another line is selected (`start`) | B02, 29.2.5.1.1 | F20: the byte is 8 clocks late | no |
| N9 | both bytes of a word are exchanged at its end (`exchange`) | D02, 29.2.7, ADV-SPI-003 and 005 | F04: both go to the chip that is selected at the end. F02: 12h comes 32 clocks late | **yes**: `sent`, `reply` |

### Open

| | Lines | Question |
|---|---|---|
| O1 | Z02, V04 | Figure 29-22 and table 29-13 differ about the high bits of SPIFLG after a reset. F: 0 |
| O2 | W03, W04 | A third word is lost although it can be read back; a length outside of 2..16 sets the length error. The manual calls it unknown |
| O3 | B02 | What is "the CSHOLD before" after a control-only write, SPIDAT0 or a reset? The manual wants two writes first. F: that of the last word sent, 0 after Z02. A line counts as changed against its present level |
| O4 | V02, M01 | Is there a first request when DMAREQEN goes to 1? Table 29-11 names loads only, 29.2.13 suggests one. F: yes |
| O5 | A02, A03 | Table 29-13 says that the last word is lost, and that the internal buffer is overwritten. F: the newest stays in `back` |
| O6 | Q05, Q08 | Which bytes of INTVEC1 and SPIBUF have to be read for the effect? F: any, and byte 0 or 1 |
| O7 | Q01 | INTVEC0 at 60h: the data sheet lists it, the manual does not. F: 0 |
| O8 | D02 | Words of 9 to 15 bits: a chip gets whole bytes, so the shorter piece is filled with zeros above. On the wire a chip would see 8 bits and then the rest |
| O9 | V01, D07 | POWERDOWN during a word: software must not do it (29.2.16). F: the words go on |

### Simplifications

| | What | Source |
|---|---|---|
| S1 | Master only, and no module clock gate | the first line of `am1808_spi.c`; the rest was written nowhere until now |
| S2 | No ENA pin, parity, bit errors or their flags; no half clock for PHASE; POLARITY has no effect | written nowhere until now |
| S3 | SPIPC2 has no levels from outside | written nowhere until now |
| S4 | PARPOL can be written without privilege | written nowhere until now: an access has no privilege |

## 6. Decisions

A line changes only together with F. All points are in hakoniwalab/athrill-device#294.

| | Considered | Decided, and why |
|---|---|---|
| the bus | here, or for itself | spi-bus.md, as other controllers have it too |
| missing features | write the ENA, parity and error paths into F, or only name them | S2: no program of the board uses them, and F would be mostly about what is not there |
| `run` when idle | save only its CSHOLD, or the word | the word: it is one member, and the rest does no harm |

### What a correction adds to X

| | Added | Then |
|---|---|---|
| N7 | the phase `gap` | version 2, version 1 is refused |
| N9 | `sent`, `reply` | the same, best in one change with N7 |
