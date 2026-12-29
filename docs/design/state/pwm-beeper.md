# PWM beeper

Numbers below have the prefix ADV-BEEPER-. Code is in `src/models/pwm_beeper.c` (line numbers
without a file), `pwm_beeper_speaker.c` and `include/athrill_clock_rate.h`.
Sources are Buzzer in `docs/configuration.md:51-68` and `docs/adding-a-board.md:214`,
`docs/design/tick-skip.md:70-74`, `docs/design/snapshot.md:99-123` and
`include/athrill_device_if.h:66-70,99-110`.

The PWM gives the pitch and the share of a period spent high. The enable line gates the sound.
The text can show a tone that both audio outputs play as silence.

## 1. Parameters P

| Name | From | Meaning |
|---|---|---|
| `H` | machine | clocks per second, positive u64. Use rates and times for which the clock products fit (O4) |
| `valid,p,h` | one `pwms` link | enabled, period and high time in clocks, u64 with 0 ≤ h ≤ p |
| `watch` | PWM ops | ABI minor ≥ 35, room for and presence of `watch_changes` |
| `gate` | optional `enable-gpios` | high xor active-low, true if absent |
| `text,wav,live` | Buzzer settings | `DEVICE_CONFIG_BUZZER_FILE`, `DEVICE_CONFIG_BUZZER_WAV`, `DEVICE_CONFIG_BUZZER_SPEAKER`. Each off by default |
| events | machine, links, host | reset, tick, PWM or gate change, save, load, finish, destroy, file errors and live render calls |

EV3 uses EPWM0B (ehrpwm0 channel 2) and high on SOUNDEN (GPIO 111).
See `boards/lego-ev3/ev3.dts:12-16`, its README lines 37-38 and schematic sheets 2 and 3.
The PWM owns its wave and pending transfers. The runtime owns the line, last level told to the
watcher and pending ticks. A dependent later in the order gets a tick in the same pass, an earlier
one in the next pass. Use the sample at the call, including any transfers made by that call.

## 2. Hidden state X

| Name | Type | Range | Meaning |
|---|---|---|---|
| `enabled` | bool | 0, 1 | last gate accepted, true without a line |
| `tone` | pair of u64 | (0,0) or 0 < h < p | last pair after gating, including pitches outside audio range |
| `warned` | bool | 0, 1 | one warning for a fast carrier has gone out |
| `running` | bool | 0, 1 | reset done and finish still due. Fixed to 1 in a run between reset and finish |

### Conditions

| | |
|---|---|
| C01 | A nonzero pair implies enabled. Silence with enabled set can become sound on a PWM call alone |
| C02 | The pair can lag the PWM. A failed sample on a gate change leaves even enabled unchanged |
| C03 | Keep exact clocks even for equal printouts. A fast carrier in a running model implies warned |
| C04 | Use one time order. A late notification can give an earlier effective clock. In a new file clamp it to the start. With no file use the last change as a lower bound (O3) |
| C05 | Each file starts at its own clock with no part of a sample carried over. A held tone starts high there |

### Worked out, never saved

```text
R = 48000;  cap = floor((2^32-1-44)/2) = 2147483625
on = p != 0 for (p,h) = tone
fast = on and p <= floor((H-1)/24000)
audible = on and not fast and p <= H
pitch = on ? H/p : 0;  duty = on ? h/p : 0
ns(t) = floor(t*10^9/H)
line(t) = ns(t),0,0,0 if off, else ns(t),pitch,duty,1
          truncate pitch to 3 and duty to 6 decimal places, pad with zeros
command = audible ? (ns(p),ns(h)) : (0,0)
(a,d) = (h,p)/gcd(h,p) if audible
whole(t) = min(cap, floor((t-start)*R/H))
part(t) = ((t-start)*R) mod H
```

Here and below use exact ratios until a floor is named. A WAV sample spans H units of
1/R of a clock. A whole tone period spans pR units. A new file has its own grid.

| Output state | Meaning |
|---|---|
| `start,last` | clock of opening, clock up to which sound has been taken. Both start at T |
| `count,A,D` | samples written, signed area and its denominator for the unfinished sample. Start at 0,0,1 |
| files, speaker | open handles, last live command and host voice. Their life starts anew at load |
| `origin` | old change clock for a repeat save. At opening a restored WAV it is the saved change clock |

With a WAV, between changes the last effective change is `last`. Without one the code
still keeps the last change clock. It is only needed to clamp a time that goes back or to
repeat the saved bytes. For ordered inputs at or after the restore clock it adds no choice
to F. See O3 for the case where the PWM is behind the machine.

## 3. F

### Reset and calls

```text
Z01  reset : running := 0;  read gate and sample PWM;  failure : fail reset
Z02  enabled := gate;  open requested files afresh, truncating old ones;  open failure : fail reset
Z03  text : -> header(time_ns,frequency_hz,duty,on);  wav : W01
Z04  B at T with the sample, even if silent;  keep warned (zero at creation)
G01  gate call while running : sample first, including any PWM calls with old enabled
G02      success : enabled := gate;  B at time_now with that sample
G03  PWM call while running : B at the supplied clock with its sample
G04  tick : -> deadline, can skip, no event;  running and not watch : sample, on success B at T
G05  failed sample in G or call while stopped : no change
```

A watched tick does no sampling. A PWM call uses its argument without going back to the
provider. A gate call can give two changes, even at the same clock.

### B: take a sample at t

```text
B01  next := enabled and valid and 0 < h < p ? (p,h) : (0,0)
B02  running and next = tone : stop
B03  running : t := max(t,last);  wav : W through t with old tone
B04  running := 1;  last := t;  tone := next
B05  text : -> line(t), flush
B06  fast and not warned : -> warning above 24 kHz;  warned := 1
B07  live : -> command
```

### W: write to the WAV

```text
W01  open : start,last := T;  count,A,D := 0,0,1;  write header
W02  through t : offset := part(last);  phase := 0
W03  while count < whole(t) : take H-offset units by I
W04      -> signed little-endian sample sign(A)*floor(16384*abs(A)/(H*D) + 1/2)
W05      count += 1;  A,D := 0,1;  offset := 0
W06  count = cap : update header, warn and close;  stop
W07  part(t) > offset : take part(t)-offset units by I
W08  update header;  flush;  last := t
I01  take L units : if silent stop;  P := pR;  Q := hR;  e := phase+L
I02  u := max(0,min(e,Q)-phase) + min(Q,max(0,e-P));  phase := e mod P
I03  M := floor((2^63-1)/H);  f := d/gcd(D,d)
I04  D*f <= M : A := A*f;  D := D*f;  A += u*D - L*(D/d)*a
I05  else : A := trunc_toward_zero(A*M/D);  D := M;  A += u*M - floor(a*L*M/d)
```

The header is 44 bytes, mono PCM, 16 bits, 48000 Hz, 96000 bytes/s, sizes
36+2 count and 2 count. A change starts the wave high. Each part adds high time less
the mean high time. A sample spans at most half a period, so I02 includes at most one wrap.
Line W04 rounds ties away from zero. A silent part contributes zero, even in a mixed span.
A full span is due by its right end. The code writes it only on a change or finish.
A failed write closes that output and reports the error (`:67-72,87-89,110-113,209-213`).

### Live output, end and restore

```text
S01  render : take the last command once. If changed, phase := old_p ? floor(phase/old_p)*p : 0
S02      on change : previous := level;  ramp := 192;  keep new command
S03  each sample : v := p ? -floor(8192*h/p) + (phase < hR ? 8192 : 0) : 0
S04      p != 0 : phase := (phase+10^9) mod (pR)
S05      ramp > 0 : ramp -= 1;  v := trunc_toward_zero((previous*ramp+v*(192-ramp))/192)
S06      level := v;  -> v
E01  finish : running and wav and T >= last : W through T;  discard any unfinished span
E02  running := 0;  live : -> (0,0)
E03  destroy : finish, close files and speaker
L01  restore start : set up links and note output choices. No sample, file or sound
L02  load X;  loaded : work out audible;  open requested speaker;  running and live : B07
L03  running and text : open new file, header and line(T)
L04  running and wav : open new file, origin := saved change clock;  W01 at T
L05  save : change clock := wav and last = start ? origin : last
```

In S use ns for p,h. The voice starts at zero. Live sound can miss a short tone.
At load use the first free name, trying the path itself and then suffixes
`.restore-1` through `.restore-4294967295`. A failed open leaves that output off.
The machine gives T. The beeper drives no line and sends no value back to the PWM.

## 4. Test specifications

Use H = 48000000, reset at 0, all outputs on, valid PWM, gate off unless stated.
One sample takes 1000 clocks. Check commands and render calls apart from wall time.

### 1. As F says

| Test | Lines | Stimulus | Expected |
|---|---|---|---|
| F01 | Z01-Z04,B01-B07,W01 | reset, then reset at 48 | header, `0,0,0,0`, silent command, empty WAV. Second file starts with `1000,0,0,0` |
| F02 | G01-G04,B01-B05,B07 | p=48000,h=12000. Gate on at 48, tick 96, h=24000 at 144, off at 192 | after reset only `1000,1000.000,0.250000,1`, `3000,1000.000,0.500000,1`, `4000,0,0,0` |
| F03 | Z01-Z04,G04,B02 | no gate, p=96000,h=6000, tick again, finish at 7000 | `0,500.000,0.062500,1` once. Command (2000000,125000). Six samples 15360 then −1024 |
| F04 | B01-B07 | gate on, at 48,96,144,192,240 set p=48000000,2000,96000000,1000,800, half high | text 1.000,24000.000,0.500,48000.000,60000.000. Audio first two only. One warning at 192 |
| F05 | G04-G05,B02,E01-E03 | all outputs off, no watch, poll F02 at each change, finish, call again | same held pairs, no files or sound. No change after finish |
| F06 | W02-W05,W07-W08,E01-E03 | silence, ticks 250,1750, finish at 3500 | no samples at ticks. Three zeros, sizes 42 and 6. Last half dropped |
| F07 | G01-G03,B02-B05 | change PWM at 500 with gate off, enable at 1000 with p=24000,h=6000 | no line at 500. First sample 0. `20833,2000.000,0.250000,1` |
| F08 | W02-W05,W07-W08,I01-I04 | F03 until 250, gate off, finish at 1000 | area 250×15/16, one sample 3840 |
| F09 | L01-L05,W01-W05 | save at 750 in silence, restore, finish at 2750 | quiet start then `15625,0,0,0`, two zeros. First span ends at 1750 |
| F10 | B01-B02,G03 | gate on at 0 with h=0, then h=p, then valid=0, then valid p=2000,h=500, all at 0. End at 2000 | first three silent. Samples 4096,−4096 |
| F11 | L01-L05,B02-B07 | restore F03 at 48000, gate off at 49000, save before gate off | command (2000000,125000), then silence. First sample 15360. Repeat save keeps change clock 0 |
| F12 | G01-G03,G05,B03 | gate off at 100, sample delivers change at 90 to p=3000,h=1000 under old enabled. Repeat with change at 100. Try failed sample | from F03, `1875,16000.000,0.333333,1`, then `2083,0,0,0`. In repeat both at 2083. Failure keeps old gate |
| F13 | I01-I04,W03-W05 | p=2500,h=250, end at 5000 | high lengths 250,0,250,0,0. Samples 2458,−1638,2458,−1638,−1638 |
| F14 | I03-I05 | H=10^9, p=999999999,h=1 for 1 clock then p=999999998,h=1 for 1 clock, then silence | D first 999999999 then 9223372036. A first 47999999904000, then 885443714570557. The last subtraction is 442721 |
| F15 | W06 | put count at cap−1 with last at that boundary. End one span later | one more sample, data size 4294967250, warning and close |
| F16 | S01-S06 | from zero, command (1000000,500000), render 192 then silence for 192 | first 21, sample 24 is 512, sample 25 is −533, sample 192 is −4096. First silence step −4074, last 0 |
| F17 | G04,B02-B05,L03-L05 | no watch, p=3000000,h=1 then h=2 on next tick at 1. Restore twice with path taken | two lines with 16.000,0.000000,1 at ns 0 and 20. New names end in `.restore-1`, `.restore-2` |
| F18 | B03,L04,W02 | restore F03 at 48000 then receive change dated 47000 to silence | with WAV, line at 1000000 ns and no old sample. With text alone, code prints 979166 ns (O3) |
| F19 | S01-S06 | after 12 samples of F16 change to (2000000,1000000), render one more | phase before step 24000000000, old level 256, new sample 276, phase 25000000000 |
| F20 | I02-I04,W04 | p=2500,h=100. Finish at 3000 | third span crosses the wrap and includes 100 high clocks. Samples 983,−655,983 |

### 2. Goes on the same

At each step compare the next calls and changes. Use fresh outputs at S on both sides.
Compare the saved bytes again before further events. For the host compare commands.

| Test | Moment | What has to follow |
|---|---|---|
| S01 | F02 after first tone | no change at 96, one at 144 |
| S02 | F03 halfway through a period, F11 | new phase zero. Old file at 48000 would have −1024, new one 15360 |
| S03 | F08 at 500 | old part lost, first new sample at 1500 is zero |
| S04 | F07 at 500, and F10 while enabled but silent | latest pair on opening, or next valid PWM call alone |
| S05 | before a pending poll, or between calls of F12 | old tone until the next call. Save only outside a callback |
| S06 | F04 after 192 | same line on opening, no repeat warning at 240 |
| S07 | F12 after both changes | silence. No span spent at the middle pitch |
| S08 | F05 after finish | no further sampling. If a save is allowed here, no new file at load |

### 3. Nothing too much: leave one out

| Left out | At | What differs |
|---|---|---|
| `enabled` | S04, gate on with h=0 | next PWM call with h=500 stays silent |
| `tone.p`, `tone.h` | S01, each alone | wrong opening line or extra line at 96. A zero period hides h, a zero h gives zero duty |
| `warned` | S06 | second warning |
| `running` | S01, leave at restore reset value 0 | no opening line or later change. If only running saves exist, use 1 as a constant |

### 4. Survives broken values

| Change | Harm and check |
|---|---|
| any bool = 2 | refused by the bool bound, even though a nonzero value alone would act as true |
| p=0, h=1 | no division by zero. Record and command take the off path. No pair check |
| p=2000, h=0 or h=2001 | gcd is positive. The latter can give a bad duty and PCM, but the sample loop still advances. No pair check |
| change clock = 2^64−1 | without WAV a later line can have a false time. With WAV L04 replaces the clock. No time check |
| H=2^63, p=H/2+1, h=1 | End at H. M=0, I05 sets D=0, W04 divides by zero on the first full sample. This rate is outside the stated clock products. Creation checks only H != 0 |

For ordinary rates with H×10^9 fitting u64, an audible p is at most H. Thus pR is
positive and fits. W03 always adds at least one sample, even for a bad pair. The silent
block takes at most the free space in 4096 bytes. No saved value sets count, A or D.

## 5. Comparison with the code

`Beeper` at `:17-34`. For the host voice see `pwm_beeper_speaker.h:8-16`.

| Member | Class | Meaning |
|---|---|---|
| `target_ops,target,resources,context,rate.hz,pwm.ops,pwm.instance,pwm.channel,enable.value,has_enable,active_low` | P | links, H and gate choice (`:303-321,463-490`) |
| `watched` | worked out | watch by ABI, size and op (`:311-315`) |
| `enabled,running,warned,period,high` | X | gate, life, warning and exact pair (`:243-280,297-299,432-444`) |
| `audible` | worked out | pitch test above (`:267-268,529`) |
| `duty_num,duty_den` | worked out | a,d only for audible WAV (`:269-273,554-558`) |
| `restore_speaker,restore_record,restore_wav` | P | output choices at restore (`:403-405,491-493`) |
| `record,wav,speaker,start,samples,area,denominator` | not in the specification of X | host handles and one file's start, count, A,D (`:416-425,547-559`) |
| `since,first_tone` | not in the specification of X | last and origin for the output and repeat save. See O3 |
| `BeeperVoice.tone,phase,previous,level,ramp` | not in the specification of X | host render state only. The atomic command, voice and unit are shared on the host (`pwm_beeper_speaker.c:47-59,81-99`) |

### Checked by running

`tests/state/pwm_beeper.c`: the scripts of test 1 with their expected values, 32 random runs of 120 events and 23 scenes, with a stand-in for the speaker.
All 43 lines of F were used.

| Test | Result |
|---|---|
| 1. next X, outputs, values read | equal in all |
| 2. saved and put into a new model | equal in all. All 9 moments were met |
| 3. one member left out | each of the 6 saved values makes runs differ, the fewest: `since` and `warned`: 1 of 55 |
| conditions on what is saved | always hold |
| 4. broken values | 2000, 1991 of them accepted: no harm. There is no check that could go |

### Was missing in F

| Lines | Correction |
|---|---|
| G01-G05 | The gate calls the reader. A watch takes the place of polling. A sample can first deliver old transfers (`:283-299,311-336`, PWM API 105-110) |
| B01-B07 | Keep gate separate. No pulse gives silence. Keep a warning through reset. Truncate the printout (`:74-85,245-280,402-428`) |
| W01-W08,I01-I05 | Only a change or finish writes. Mix parts, drop the last short span, use a fresh phase at load (`:126-230,432-439,547-559`) |
| S01-S06,E01-E03 | Live uses its own clock. Finish stops, destroy closes (`pwm_beeper_speaker.c:9-39`, `:432-459`) |
| L01-L05 | The new text starts with the held pair at T. A second save can still give the old change time (`:513-550`) |

### Saved

Version 1, `:499-564`, `docs/spec/state-not-saved.txt:680-703,719-721`.
`ask` reports outside sound only for an open speaker. A restore reset only notes file choices.
Creation defers the speaker. Connect installs both watches as usual. The EV3 PWM watch
can advance its provider at connect (`am1808_pwm.c:343-353`), before its saved wave is
installed. The beeper is stopped then. Neither reset nor loaded samples the PWM or reads
the gate on restore. Loaded uses the target clock for new files and sends the held command
to the new speaker only. No tick is due from the beeper alone.

| Set | Values and proof |
|---|---|
| In both | enabled, running, warned, period, high. Bools have bound 1, period and high full u64 (`include/athrill_state.h:125-126,135-136`) |
| Only in X | None for the new output rules. F11 gives the same first sample after each fresh open. The old phase and the part in S03 belong to the old file |
| Only saved | `since` is useful for byte equality (`snapshot.md:184`). F11 saves 0 again although last is 48000. With text alone it can also clamp a late call. No narrow bound. If finish ends all saves, running is constant |

### Existing bugs

None found against the stated sources.

### Open

| | Code | Question |
|---|---|---|
| O1 | `:245-250,267-276`, `am1808_pwm.c:169-184` | A stopped or unselected channel gives no sample, a steady level gives silence. The text rule for a steady pin and the one warning are open |
| O2 | `:74-85,126-230,233-240,397-428,547-559` | Use the code's wave, truncation, cap, phase restart and new files. The Buzzer text gives no finer rule. Does a later reset need to keep the old files? |
| O3 | `:251-259,292-299,516-520,539-550` | Can a callback after load be dated before T? F18 gives different text with and without WAV. If times can go back even before the old change, keep its clock in X for the clamp. It is saved. A fresh WAV uses T instead |
| O4 | `:130-132,148-169,474-475`, `athrill_clock_rate.h:9-11,33-35` | What rates does the target allow? Use fitting products. A clock over 1 GHz can lose a short high time in ns. See test 4 for the much larger limit |
| O5 | `pwm_beeper_speaker.c:81-99` | One host unit. A second open fails while the first lives. A fresh process can open it. Which form of restore is used? |

### Simplifications

| | What | Source |
|---|---|---|
| D1 | Pitch and duty alone, no pin trace, PWM samples as music or speaker response. Audio silent outside 1..24000 Hz | Buzzer, `configuration.md:62-68` |
| D2 | Live takes only the newest command and eases over 4 ms. WAV uses a fixed fraction when the exact one gets too large | Buzzer and `pwm_beeper_speaker.c:9-10`, `:155-156` |
| D3 | With no watch, only polls and gate calls see changes. Short pulses can be missed | Tick skip 4 for polls. The loss is written nowhere until now |

## 6. Decisions

The open points are in hakoniwalab/athrill-device#307.

| | Considered | Decided, and why |
|---|---|---|
| O1, D1 | steady level or tone | silence, as there is no pulse train |
| O2, O3 | continue an old file or start anew | start anew at load, as in L. Keep the old date for repeat saves. Compare fresh grids |
| O4, O5 | rates and speaker life | use fitting clocks and one live unit. Check commands separately from the host |
| D2, D3 | timing | use calls in order, with effective clocks when the provider gives them |

### What a correction adds to X

No confirmed bug adds a value. A rule to continue one WAV through a save would need
the grid, count, partial area and denominator, last time and phase, as well as a way
to keep the file. That is a different output rule. A change to the saved fields needs
a new version and refusal of older files (snapshot rule 8).
