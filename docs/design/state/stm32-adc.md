# STM32 ADC

Code: `src/models/stm32_adc.c`, with `src/models/battery_source.c`. Manuals: RM0410, 15 (F7) and RM0433, 25 (H7).
Board rules: `docs/spec/model-adc.md`, ADV-ADC-B001 to B016, and `docs/configuration.md`, Board voltages.
Tests: `tests/state/stm32_adc.c` and `tests/test_stm32_adc_state.c`.

A conversion begins and ends in the write that starts it. The part has no tick and drives no interrupt and no DMA request.

## 1. Parameters P

| Name | From | Meaning |
|---|---|---|
| `chip` | the compatible | `athrill,stm32f7-adc`: three ADCs, `athrill,stm32h7-adc`: two |
| `base` | `reg` | one window of 0x400 bytes, which begins with ADC1 |
| `pin[c]` | `athrill,adc-channel-microvolts` | the voltage of channel c in µV |
| `bv, sv` | `athrill,adc-battery-voltage-channel` | a channel, and its scale in µV for each volt, 1..1000000 |
| `bi, si` | `athrill,adc-battery-current-channel` | a channel, and its scale in µV for each ampere, 1..1000000000 |
| `ref` | `athrill,adc-reference-microvolt` | 1000000..5000000, 3300000 if not given |
| `bus, load` | `athrill,bus-microvolt`, `athrill,current-microamp` | fixed values for the battery. `bus` is needed for `bv`, `load` is 0 if not given |
| `source` | `value-source` | who knows the motors: volts, amperes, and whether these are known, or that there is no such motor |
| events | CPU, DMA, machine | read, write, reset |

Channels are 0..18 (F7) or 0..19 (H7), each given at most once. A creation refuses anything else.

## 2. Hidden state X

| Name | Type | Meaning |
|---|---|---|
| `word[o]` | u32 per word | every word of the window that is none of the following, also between the registers |
| `cr[i]` | u32 per ADC | CR2 (F7) or CR (H7), at the local offset 8 |
| `flags[i]` | per ADC | SR (F7) or ISR (H7), at the local offset 0 |
| `dr[1]` | u32 | DR of ADC1. It keeps the last result when EOC is cleared |
| `warn[0..2]` | bits | the message about a sequence, about continuous mode, about DMA has been given |

| Word | F7 | H7 |
|---|---|---|
| ADC bases | 0, 0x100, 0x200 | 0, 0x100 |
| Status, enables, control | SR 0, CR1 0x04, CR2 0x08 | ISR 0, IER 0x04, CR 0x08 |
| Format | CR1, CR2 | CFGR 0x0C, CFGR2 0x10 |
| SMPR1, SMPR2, PCSEL | 0x0C, 0x10, absent | 0x14, 0x18, 0x1C |
| SQR1 to last SQR | 0x2C, 0x30, 0x34 | 0x30, 0x34, 0x38, 0x3C |
| DR | 0x4C | 0x40 |
| JDR1..4 | 0x3C..0x48 | 0x80..0x8C |
| CSR, CCR, common data | 0x300, 0x304, CDR 0x308 | 0x300, 0x308, CDR 0x30C, CDR2 0x310 |

Offsets are hex, local to an ADC, except the bases and the common words. RM0410 tables 101 to 103, RM0433 tables 223 to 225.

### Conditions

| | |
|---|---|
| C01 | `flags[i]` has only bits that a conversion sets: 32 (F7), 1F (H7). `cr[i]` has no SWSTART and JSWSTART (F7), and only bits of 7FC10305 (H7) |
| C02 | H7: DEEPPWD and ADVREGEN are not both set, and ADSTART only with ADEN |
| C03 | DR of the other ADCs, CSR and the common data are 0 where they are kept |

### Worked out, never saved

```text
F7  SQ1 = SQR3 bits 4:0;  L = SQR1 bits 23:20;  RES = CR1 bits 25:24;  SWSTART = CR2 bit 30
    ADON, CONT, DMA, EOCS, ALIGN, EXTEN = CR2 bits 0,1,8,10,11,29:28
    n = [12,10,8,6][RES];  shift = ALIGN ? [4,6,8,2][RES] : 0
    watch = EOCS or DMA;  blocked = watch and OVR
    CSR = sum of (flags[i] & 0x3F) << (8*(i-1))
H7  keep = 0x7FC10300
    SQ1 = SQR1 bits 10:6;  L = SQR1 bits 3:0;  RES = CFGR bits 4:2
    DMNGT, EXTEN, OVRMOD, CONT = CFGR bits 1:0,11:10,12,13
    ADEN, ADDIS, ADSTART, ADSTP, ADVREGEN, DEEPPWD, ADCAL = CR bits 0,1,2,4,28,29,31
    n = [16,14,12,10,8,14,12,8][RES];  shift = CFGR2 bits 31:28
    CSR = sum of (flags[i] & 0x7FF) << (16*(i-1))
both  c = SQ1;  limit = 2^n
      selected = i = 1 and c is listed and (F7 or PCSEL bit c = 1)
      code(u) = min(limit-1, floor(u * limit / ref))
      result(u) = code(u) << shift
      modes = (L != 0) + 2*CONT + 4*(F7 ? DMA : DMNGT != 0)
      micro(x) = clamp(round(1000000*x), -542551296285, 542551296285) for finite x
```

F7 SR bits 0..5 are AWD, EOC, JEOC, JSTRT, STRT, OVR. H7 ISR bits 0..10 are ADRDY, EOSMP, EOC, EOS, OVR, JEOC, JEOS, AWD1, AWD2,
AWD3, JQOVF. Ties are rounded away from zero. The limit of `micro` leaves room for the sum of 16 motors.

## 3. F

For address a, size z and value w: `d = a - base`, `o = 4 * floor(d / 4)`, `p = 8 * (d mod 4)`, `mask = 2^(8z) - 1`, `m = mask << p`,
`bits = (w << p) & m`. `old` is the word before a write, `v = (old & ~m) | bits`. A read gives `(word >> p) & mask`.

RM0410 15.13, RM0433 25.6 and 25.7, ADV-ADC-B001 to B003, B006, B008, B009:

```text
Z01  reset : word, cr, flags, dr := 0 for the whole block
Z02      F7 : HTR := 0xFFF on each ADC
Z03      H7 : CR := 0x20000000;  CFGR := 0x80000000;  HTR1, HTR2, HTR3 := 0x03FFFFFF on each ADC
A01  d outside 0..0x3FF, z not 1,2,4, (a mod 4)+z > 4 or null read result : return -1;  stop here
A02  read CSR : return CSR.  Read common data or JDR : return 0 (N1)
A03  read DR : take dr[i] for the reply;  flags[i].EOC := 0;  return the chosen lanes
A04  other read : return the lanes of flags[i], cr[i] or word[o] at this address
A05  write CSR, common data, DR or JDR : nothing (N1)
A06  write F7 SR : flags[i] := flags[i] & (~m | bits)
A07  write H7 ISR : flags[i] := flags[i] & ~bits
A08  write at local 0x08 : F7 : W01.  H7 : H01
A09  other write : word[o] := v
```

A read of any byte of DR clears EOC.

F7, RM0410 15.3.1, 15.3.5 and 15.13.3, ADV-ADC-B007 and B008:

```text
W01  write CR2 : cr[i] := v & ~0x40400000
W02      ADON = 0 or bits.SWSTART = 0 : stop here
W03      M01;  blocked : stop here
W04      B01
```

H7, RM0433 25.4.6, 25.4.8 to 25.4.19 and 25.6.3, ADV-ADC-B004 and B005:

```text
H01  write CR : cr[i] := (v & keep) | (old & 5)
H02      DEEPPWD : ADVREGEN := 0
H03      bits.ADCAL : calibration ends here;  ADCAL reads 0
H04      bits.ADDIS and ADEN : ADEN, ADSTART := 0;  stop here
H05      bits.ADEN and not ADEN and ADVREGEN and not DEEPPWD : ADEN := 1;  flags[i].ADRDY := 1
H06      bits.ADSTP : ADSTART := 0;  stop here
H07      not ADEN or not bits.ADSTART or old.ADSTART : stop here
H08      EXTEN != 0 : ADSTART := 1;  stop here
H09      M01;  B01;  ADSTART := CONT
```

The message and the voltage, ADV-ADC-B010 to B016:

```text
M01  for bit j = 0,1,2 in order : if modes[j] and not warn[j] : -> message(j);  warn[j] := 1
B01  take SQ1 : not selected : u := 0;  go to D01
B02      c in pin : u := pin[c];  go to D01
B03      V := bus if supplied, else 0;  I := load;  first := true
B04      with motor status, for j = 0..15 in order : -> motor(j);  failure : end loop
B05          first and finite volts > 0 : V := micro(volts);  first := false
B06          has_current and finite amperes : I := I + micro(amperes)
B07      c = bv : u := min(ref, floor(V * sv / 1000000));  go to D01
B08      c = bi : u := min(ref, floor(max(0,I) * si / 1000000));  go to D01
```

A voltage is asked for also when the result is then lost. `floor(x * s / 1000000)` has to be worked out without an overflow.

The end, RM0410 15.8 and 15.13.1, RM0433 25.4.27 and 25.6.1, ADV-ADC-B006 and B008:

```text
D01  end : lost := flags[i].EOC and (H7 or watch)
D02      lost : flags[i].OVR := 1
D03      not lost or (H7 and OVRMOD) : dr[i] := result(u)
D04      flags[i].EOC := 1;  F7 : flags[i].STRT := 1
D05      H7 : flags[i].EOSMP, flags[i].EOS := 1
```

**For today's code** JDR1 to JDR4 are ordinary words: A04 and A09 (N1).

## 4. Test specifications

Channels 0 to 3 have 825000, 1650000, 3300000 and 1649999 µV, 18 (F7) or 19 (H7) has 2475000. The battery has ref 4 V, channel 2
with 125000 and 3 with 500000, 16 V and 0.5 A. Compare the results, X, the messages, and which motors are asked for in which order.

### 1. As F says

| Test | Lines | Stimulus | Expected |
|---|---|---|---|
| F01 | Z01–Z03, A04, A09 | write some registers, reset, read | F7: HTR FFF. H7: CR 20000000, CFGR 80000000, three HTR 03FFFFFF. The rest 0 |
| F02 | A01, A04, A09 | a word, then a halfword and a byte in it. Wrong sizes, offsets, a halfword over the end of a word, no result slot | EFABCD78. −1 and nothing changed |
| F03 | W01–W04, D03, D04 | F7: SWSTART alone, ADON with JSWSTART, then ADON, SWSTART and EXTEN 3 together. All ones | SR 0, 0, 12. DR 1024. The start bits read 0: BFBFFFFF |
| F04 | H01–H03, H05, H07 | H7: CR 30000001, 1, 10000006, DFC10300, a byte 1 | 20000000, 0, 10000000, 5FC10300, 5FC10301. Only then ISR 1 |
| F05 | H05, H07, H09, D03–D05 | H7: enable and start in one write. Clear ADRDY, enable again | ISR 0F, then 0E and it stays. DR 16384 |
| F06 | H04, H06–H08 | H7: start with EXTEN 1, take EXTEN away, start again, stop. The same with EXTEN 3 and ADDIS | ADSTART stays set until the stop, no conversion. 10000000 after ADDIS |
| F07 | M01, H07, H09, D04, D05 | a sequence and continuous mode, start, wait | two messages, one result. H7: ADSTART stays until the stop |
| F08 | A03, A05, D01–D05 | H7: two conversions without a read, with OVRMOD 0 and 1. A write to DR, a read of its top byte, another conversion | ISR 1F, DR 16384 or 32768. The read makes room: then 32768, OVR stays |
| F09 | A06, W03, D01–D04 | F7: two conversions without a read, with nothing, EOCS or DMA. Clear all but OVR, start | without: DR is replaced. With: OVR, DR stays, and the next start is ignored |
| F10 | A03, A06, A07 | clear EOC by the status register, convert. Read DR by bytes. Write the bytes of the status register | no OVR. Any byte clears EOC, DR stays |
| F11 | A02, A03, A05, B01 | all ADCs convert. Read and write CSR and the common data | CSR has the flags of each. The others convert 0 |
| F12 | B02, D03 | every resolution, with both alignments (F7) or shifts of 3 and 15 (H7). PCSEL clear (H7) | right: 3072, 768, 192, 48. left: 49152 three times, 192. H7: 49152, 12288, 3072, 768, 192, 12288, 3072, 192, 393216, 60000000. 0 with PCSEL clear |
| F13 | B01, B02, D03 | H7: just below half, half, full, a channel without a voltage, channel 31, ADC2 | 32767, 32768, 65535, 0, 0, 0 |
| F14 | B03–B08 | H7: the battery without a source, and with motors: none, one, three, sixteen, with NaN, very large and negative values | fixed: 32768 and 4096. The first positive voltage counts, all known currents are added. Asked in order up to the first that is not there. Nobody is asked with PCSEL clear |
| F15 | W03, B03, D01–D03 | F7: the motor's voltage changes between the start and the read. Two unread conversions, then a start that is ignored | the voltage at the start. The second asks although its result is lost, the third does not ask, but gives its messages |
| F16 | A02, A05, A09 | write and read JDR of ADC1 and of the last ADC, and the same places outside an ADC | 0, and an ordinary word (N1: what was written) |
| F17 | H01–H07, H09 | H7: several commands in one write | see O4. ISR and CR as the lines say |
| F18 | M01, Z01 | a start while off, then on. A reset, the same again. The three reasons one at a time | no message while off. Each once, also after the reset |
| F19 | A04, A05, A09 | write and read every word | as the lines say |

### 2. Goes on the same

Put X into a fresh part at any moment. Nobody is asked and no message is given while X is put back. These moments have to come up in
the random runs:

| Moment | |
|---|---|
| S01 | H7: OVR is set and EOC is not |
| S02 | H7: a start waits for its trigger |
| S03 | H7: ADSTART is set after a continuous conversion |
| S04 | DR was just read and is not 0 |
| S05 | H7: enabled, with ADRDY cleared |
| S06 | a reset after a message |
| S07 | F7: OVR with EOCS |
| S08 | ADC1 and ADC2 have different flags |
| S09 | a motor changes before the result is read |

### 3. Nothing too much

Each of the 256 words is left out, one at a time, and each message. Only CSR (word 192) is 0 on both chips and changes nothing: it is
saved because the function takes the window as one array.

### 4. Survives broken values

Nothing is refused. RES and the shift are masked, the channel is compared with the number of channels, and the loop over the motors
has a fixed end.

## 5. Comparison with the code

| Member of `Adc` | Class | How to get it |
|---|---|---|
| `reg[i][k]` | X | the word at 0x100 * i + 4 * k. For CSR, the common data and DR of the other ADCs it is always 0 |
| `warned_sequence, warned_continuous, warned_dma` | X | `warn`. A reset leaves them |
| `node, family, base, reference_uv` | P | `create` |
| `inputs[]` | P | `read_channels`: `pin`, `sv` and `si` |
| `battery` | P | `battery_source_read`, `battery_source_connect`: `bus`, `load`, `source` |

The motors belong to another part, which saves them.

### Existing bugs

| | Code | F and source | What a program sees | X may change |
|---|---|---|---|---|
| N1 | `write_register` stores what is written to JDR1 to JDR4. #324 | A02, A05. RM0410 15.13.13, RM0433 25.6.18: they can only be read, and nothing converts into them here | F16: 1234 instead of 0 | yes, these words then need not be saved |

### Open

These are to be decided in #324.

| | Lines | Question and choice |
|---|---|---|
| O1 | A04, A09 | The words between the registers, and reserved bits, keep what is written. ADV-ADC-B002 does not speak of them |
| O2 | H01 | BOOST has two bits. That is right for revision V of the H7. Revision Y has only bit 8 (RM0433 25.6.3) |
| O3 | H05 | ISR has no LDORDY, which revision V sets when the regulator is ready (RM0433 table 206) |
| O4 | H04–H07 | Several commands in one write: ADDIS wins, then ADEN acts, then ADSTP wins over ADSTART. The manual allows none of these writes |
| O9 | H07 | A start while one is armed is ignored, and the power bits can change while the ADC is on |
| O10 | A07 | RM0433 25.7.1 says that writing 0 clears a flag of ISR, 25.6.1 says 1. The model takes 1 |

### Simplifications

| | What | Source |
|---|---|---|
| L1 | No time for power, calibration, sampling and conversion | board rules, Timing |
| L2 | Only the first entry of a sequence, once. No trigger from outside. A program that waits for the next result waits for ever | ADV-ADC-B005, B007, B010 |
| L3 | No interrupt, no DMA, no DFSDM | ADV-ADC-B002, B010 |
| L4 | H7: one result waits, not eight (RM0433 25.4.27) | ADV-ADC-B006 |
| L5 | No injected conversions, watchdogs or work of two ADCs together | board rules, Out of scope |
| L6 | No offset, differential input, oversampling and automatic delay. Calibration changes nothing | board rules, Out of scope |
| L7 | Only ADC1 has voltages. The internal channels have none of their own | ADV-ADC-B011 |

## 6. Decisions

| | Considered | Decided, and why |
|---|---|---|
| words | Save only those that a program can write | Save the window. It is one array in the code, and only a few words are always 0 |
| `warn` | Leave it out, as the program does not see it | Save it. ADV-ADC-B010 gives each message once |
