# EV3 input ports, motor detection and sensor script

Code: `src/models/ev3_ports.c`, `ev3_ports.h`, `ev3_config.c`, `ev3_config.h` and the lines in
`src/athrill_device.c`. Numbers below have the prefix `ADV-EV3PORTS-`.

Board: `boards/lego-ev3/ev3.dts:18-40,98-152`, `boards/ti-am1808/am1808.dtsi` and the EV3
README, *Motors and robot* and *Input ports*. Kit: Hardware Developer Kit, 3.1, 4, 4.3, 4.4,
11 and appendix 3. Schematics of the main board, sheets 2 to 6. GPIO: SPRUH82C 20.2.6, 20.2.7,
20.3.3 and 20.3.7. AM1808 data sheet, tables 3-14, 3-17 and 3-27.

The script gives a whole sample at any clock. The ports ask for it on a tick for the switch lines
and again at ADC select for a touch voltage. A change between SPI bytes leaves the first word intact.

## 1. Parameters P

| Name | From | Meaning |
|---|---|---|
| `H` | target | positive u64 clocks per second. EV3 uses 300000000 |
| `kind[p]` | `DEVICE_CONFIG_EV3_SENSOR_1` to `_4` | empty, touch, colour, gyro or ultrasonic, by port 1..4 |
| `motor[a]` | `DEVICE_CONFIG_EV3_MOTOR_A` to `_D` | empty, large or medium, by output A..D |
| `named` | `DEVICE_CONFIG_EV3_MANIFEST` | present means use names. The tree and plugin pick the source |
| `script` | `DEVICE_CONFIG_EV3_INPUT_EVENTS` | comma-separated `ms:name:value` entries |
| `source` | `value-source` | script or robot. Sample at T, optional next change and battery mV. The robot owns its state |
| `mv0` | `DEVICE_CONFIG_EV3_BATTERY_MV` | 0..8589934 mV, default 8000 |
| `L[g]` | runtime | last level on line g, 0 or 1. A read takes this bit |
| `dir, out, in` | GPIO | input choice, output bit and last input for each line |
| `I, detect` | board | load in amps and motor detect levels for the circuit rules. The model takes neither input |
| events | target and peers | start, reset, tick at T, sample or next change query, GPIO drive or publish, ADC call |

`T` is the clock passed in a call. For a touch ADC call use the target's `time_now`. Use u64
clocks below `∞ = 2^64−1`, the mark for no event. Use the same settings, links and tick mode
on restore. The order of calls at one clock matters.

### Wiring

Line `GPx[y]` is `16*x + y`. The numbers below are GPIO lines, except in the ADC columns.
The port letter on sheet 4 runs from A for 1 to D for 4.

| Port | Pin 2 | Pin 5 | Pin 6 | ADC pin 1 | ADC pin 6 | Controller TX, RX | TX enable, low on |
|---|---|---|---|---|---|---|---|
| 1 | 34 | 2 | 15 | 6 | 5 | UART1 | 139 |
| 2 | 143 | 14 | 13 | 8 | 7 | UART0 | 142 |
| 3 | 123 | 12 | 30 | 10 | 9 | AXR4, AXR2 | 121 |
| 4 | 120 | 1 | 31 | 12 | 11 | AXR3, AXR1 | 122 |

The last column is from sheets 2 and 4. The tree gives the three pin lines and uses the same
pin 6 for the child's `tx-gpios`. The ports do not take a link to the TX enable lines.
The two AXR pairs use McASP. On sheet 4, pin 1 has 10 kohm to 5 V. Pin 2 has a pull up,
pin 5 has 100 kohm to 3.3 V and pin 6 has 220 kohm to ground. Use the low voltage path
on pin 1. The 9 V switch is outside this model.

| Output | Direction GPIO | Detect GPIO | Tacho GPIO | ADC pin 5 |
|---|---|---|---|---|
| A | 4 | 84 | 91 | 1 |
| B | 41 | 37 | 88 | 0 |
| C | 62 | 56 | 93 | 13 |
| D | 40 | 95 | 105 | 14 |

`motor-direction-gpios` reads the inverted pin 6. The detect and tacho lines belong to
`inputs`. On sheet 5 a high detect line pulls the input of the tacho inverter low. The ADC
tap is on the pin side of the 4.7 kohm resistor. Use detect low for the ID tests.

## 2. Hidden state X

| Part | Type | Range | Meaning |
|---|---|---|---|
| `athrill,ev3-input` | empty | `()` | each query starts from the fixed list |
| `athrill,ev3-ports` | empty | `()` | the board holds links and settings only |

### Conditions

| | |
|---|---|
| C01 | The script has a base row at 0. Each row keeps all earlier fields except the one set. With clocks in order, a query at T takes the last row at or before T |
| C02 | The ports drive pin 6 only on reset for empty and touch, and on ticks for touch. The serial child drives its own break level |
| C03 | The runtime owns L. GPIO owns its input bits even under an output. L can differ from both the last input and the level read by the CPU |
| C04 | With tick skipping on, the runtime owns the contract, due time and request. The target supplies the clock. A save may come before the first tick |
| C05 | The ADC owns its word once taken. A later change of a switch or line cannot change that word |
| C06 | The source, runtime, GPIO, serial child and ADC must resume with their own state. Loading the ports makes no call to them |

### Worked out, never saved

Use µV unless marked. `u64(x)` and `u32(x)` keep the low bits. For EV3, `due(ms) = 300000*ms`
for all times admitted below.

```text
due(ms)   = u64(floor(ms/1000)*H + floor(u64((ms mod 1000)*H + 999)/1000))
row(T)    = last index i with due[i] <= T, including the base row
next(T)   = due[row(T)+1] if present, else ∞
rank(p)   = count of touch ports in 1..p
pressed   = sample.touch[rank(p)-1] for a touch port p
serial(p) = kind[p] in {colour, gyro, ultrasonic}
data[g]   = dir[g] = 1 ? in[g] : out[g]
adc1(p)   = 2*p + 4
adc6(p)   = 2*p + 3
adc5(a)   = [1,0,13,14][a in A..D order]
motor6(a) = 1 - L[direction[a]]
motor5(a) = large  : motor6(a) ? 2000000 : 1600000
            medium : motor6(a) ? 450000 : 250000
            empty  : detect low ? 2500000 (N1) : 0 (O4)
mv        = source.battery_mv() if present, else mv0
battery   = L[6] and mv > 100 ? u32(mv*500 - 50000) : 0
```

For other clocks use the search in V01 even if the list wraps (O1). The kit gives typical
motor values. The empty reading uses the two 100 kohm legs to 5 V and ground on sheet 5,
with no load and time to settle. The detect transistor is off.

## 3. F

### Start and links

```text
J01  require H > 0 and a frequency call. The board also needs time_now
J02  unset port : empty. Without named, also accept none, else use a bare kind
J03  named and set : require kind=name with one '=' and a nonempty name
J04  require kinds from P and at most two touches. Assign rank in port order
J05  mv0 unset : 8000. Else require decimal digits only and the range in P
J06  script : row 0 := all zero except distance := +∞. Absent text : stop here
J07  each entry in order : require decimal ms >= previous, floor(ms/1000) < floor(∞/H)
J08      require ms:name:value, valid name and value as below
J09      copy the last row, set its clock to due(ms) and replace that field
J10  script : offer sample and next. Board : get source, all lines and offer ADC
J11  bad setting, missing required call, failed link or allocation : fail start
```

Use the exact names below. Values are doubles. Use `strtod`, with no leading space character,
no empty tail, no NaN, no error and only a comma or end after the number. A comma right
after the second colon gives zero (O1). Empty text and a trailing comma fail. Times start
with a digit and fit u64. The script and board need resource ABI minor 35 or later and the
full resource table. The source needs minor 35 or later, size through `sample_at` and that call.

| Field | Allowed | In the sample |
|---|---|---|
| `touch_1, touch_2` | 0 or 1 | first and second switch, 1 pressed |
| `reflected, ambient` | 0..100 | percent |
| `red, green, blue` | 0..1 | share of full scale |
| `distance_mm` | nonnegative, also +∞ | metres, divide by 1000. +∞ means no echo |
| `angle, rate` | finite | degrees, degrees per second |

Units follow `include/athrill_device_if.h:245-264`. A robot supplies the same fields.
The script has one set of light, distance and gyro fields shared by all users.

### Source queries, reset and ticks

```text
V01  script : lo := 0, hi := count. While hi-lo > 1, m := lo + floor((hi-lo)/2)
         due[m] <= T : lo := m, else hi := m. Use lo for row(T)
V02  sample_at(T) : -> whole row(T). For a robot, take the source reply
V03  next_change(T) : -> next(T), strictly later or ∞ for a sorted script
Z01  reset : keep the script. For p in order 1..4:
Z02      -> drive pin 2 high, then pin 5 low for touch, high otherwise
Z03      empty or touch : -> drive pin 6 low. Serial : leave it to the child
T01  tick(T) : can_skip := true, contract := NONE, interval := ∞
T02  no touch : return these values. Else take one sample_at(T)
T03  for each touch in port order : -> drive pin 6 to pressed
T04  contract := DEADLINE. If next_change is present, ask it at T
T05      answer n != ∞ : interval := u64(n - T). If ∞ keep ∞
T06  no such call : interval := ceil(H/1000)
T07  failed sample or drive on reset or tick : stop at once, return -1
```

A source query at T can ask for a past clock. For a robot, V03 uses its own next_change
if present. Only the script uses the row search.

A call is present if the table reaches the end of that slot and the pointer is set.
For `battery_mv` require the whole source table. Reset does no lookup, even for a press
at zero. A late tick takes just the latest sample. A script change alone sends no signal.

### GPIO at the ports

```text
G01  drive(g,b) : if L[g] = b stop. Else L[g] := b, notify subscribers in order
G02  GPIO callback : in[g] := b. Use the change of data[g] for edge flags
G03  GPIO changes direction or changes data on an output : publish data[g]
G04  publish(g,b) : L[g] := b. Tell each output watcher if its last bit differs
G05  input : IN_DATA gives the synced input. Output : IN_DATA gives out[g]
G06  serial child starts break : drive pin 6 low. Ends break : drive high
```

G04 sends no input callback. On release GPIO publishes its held input. In the model G05
uses `in` at once. The chip uses the GPIO clock for inputs (SPRUH82C 20.2.7.2, 20.3.7).
Use the GPIO rules for register writes and edges. The ports read L, even when it differs
from IN_DATA. The serial child only changes the GPIO for break. See O3 and the omissions
below for pin 5 and the bits on pin 6.

### ADC request for c

```text
A01  set result to 0. c >= 16 : fail with -1
A02  c = adc1(p) : empty 5000000, touch 417000, serial 0
A03  c = adc6(p), touch : take sample_at(time_now), pressed ? 4950000 : 0
A04  c = adc6(p), serial or empty : L[pin6[p]] ? 3300000 : 0 (N2 for empty)
A05  c = adc5(a) : read direction[a], give motor5(a) (N1 for empty)
A06  c = 3 : 800000*I for load I in amps. The model omits load and gives 0
A07  c = 4 : read line 6, get mv even if off, give battery
A08  c = 2 or 15 : no port call, ADC gives 0. A direct port call gives 0
A09  failed sample or line read : return -1 with 0. Else return success and result
```

Sheet 4 has a ground path on 2 and 15. The tree leaves those slots empty. For A04 use
a released input or a sole GPIO drive on an empty port. The 3.3 V high is a nominal value
(O3). The ADC takes the result at select. A failed input also gives a zero code.

## 4. Test specifications

Use H = 300000000 unless stated. Use inputs, no clashes, detect low and settled levels.
A voltage in the tests is in µV. For ADS7957 use `code = min(1023, floor(1024*voltage/span))`
with spans 2500000 and 5000000, in that order. The word is `c << 12 | code << 2` with
channel tags. Compare the calls as well as changed levels. Test both tick modes.
F01-F20 give direct tick results. With skip on, check the runtime intervals too.
Use a test watcher for F06. Set the rising mask for 13 before F04. For F10 send
two full `1BC0` frames before the first select to set channel 7 and wide range.

### 1. As F says

| Test | Lines | Stimulus | Expected |
|---|---|---|---|
| F01 | J01-J06, J10, Z01-Z03, T01-T02, G01-G02, G05, A01-A02, A04 | no settings. Reset twice, tick, ask for 5..12 | per port drive 2,5,6 in order to 1,1,0. Second reset no changes. Tick gives true, NONE, ∞. Even channels 5000000, odd 0. Codes 1023 and 0 on both spans |
| F02 | J06-J09, V01-V03 | `0:red:0.3,2:blue:0.7,3:red:0.9,3:red:1`. Query at 899999, 900000, 600000, 0 | red 0.3,1,0.3,0.3. Blue 0.7,0.7,0.7,0. Next 900000,∞,900000,600000. Distance +∞, other fields 0 |
| F03 | J02, J04, T01-T05, G01-G02, G05, A02-A03 | touch on 2 and 4. `0:touch_2:1,1:touch_1:1`. Reset, tick at 0, 299999, 300000 | after reset 13,31 low. One sample per tick, drive 13 then 31 to 0,1 then 0,1 then 1,1. DEADLINE intervals 300000,1,∞. 8 and 12 give 417000, codes 170,85 |
| F04 | V02, T03, G05, A03 | F03, read 14,13 and channel 7 at 299999, then at 300000 before and after tick | 0,0,0 then 0,0,4950000 then 0,1,4950000. Pressed codes 1023,1013. A rising flag on 13 sets once on the tick |
| F05 | J03, V02, Z02-Z03, G06, A02, A04 | named gyro on 3, source rate −10. Break at 0, end at 150000000, then a byte | rate −10. Lines 123,12,30 give 1,1,0 then 1,1,1. Channel 10 gives 0. Channel 9 gives 0 then 3300000, codes 1023,675 when high. No bit drives |
| F06 | G03-G05 | empty 1, line 2 output low then input, output watcher initially low | IN_DATA bit 2 reads 0 then 1. L[2] follows. No input callback. Watcher gets 1 on release only |
| F07 | A05 | A,C large, B,D medium. All direction lines 0 then 1 | 1,13 give 2000000 then 1600000. Codes 819,409 then 655,327. 0,14 give 450000 then 250000. Codes 184,92 then 102,51 |
| F08 | G01, A05 | F07 from all low, change only line 41 to 1 | only channel 0 changes, wide word 0170 to 00CC |
| F09 | A06-A08 | load 1.5 A, default mV, line 6 low then high. Ask 2..4 and 15. Repeat with 9000 mV | 3 gives 1200000, codes 491,245 in F. Model gives 0. Channel 4 gives 0 then 3950000, codes 1023,808. At 9000 it gives 4450000, codes 1023,911. No port call for 2,15 |
| F10 | A03, T03, G01 | F04, select 7 at 299999, tick at 300000 between bytes, select 7 again | wide words 7000 then 7FD4. The second byte of the first word is 00 |
| F11 | J06-J09, V01-V03 | H = 1001. At 1 ms set reflected 100, ambient 25, green 1, distance_mm 1250, angle −9, rate 3. At 2 ms set distance_mm to inf | at 1 clock, base and next 2. At 2, all six changes, distance 1.25 m, next 3. At 3, +∞ and next ∞ |
| F12 | J01-J05, J07-J08, J10-J11 | try H = 0, missing clock, missing line or source, third touch, `touch_1` as kind, `touch=x` without manifest, bare `large` with it, `gyro=`, `gyro=x=y`, mV −1 or 8589935 | each fails. Without names `none` is empty. With names `touch=x`, `medium=y` pass. Unset ports stay empty. mV 0 and 8589934 pass |
| F13 | J06-J09, J11 | try empty text, trailing comma, 2 then 1 ms, 0.5 ms, 61489146912000 ms, unknown field, blank value at end, leading space, NaN, touch 2, ambient 101, red 3, distance −1, rate inf | each fails. `0:red:,1:blue:1` gives red 0, blue 1 at 300000 (O1) |
| F14 | T01-T07, A01, A03-A05, A07-A09 | source without next_change, touch on 1, gyro on 2. Fail sample, then pin 6 drive, then pin 5 drive on reset. Fail each read in turn. Ask 2,15,16 directly | good tick gives DEADLINE,300000. Each failure returns −1. No later calls in that event. Failed ADC inputs give 0. Direct calls give success 0, success 0, failure 0 |
| F15 | A07 | source mV call gives 9000 with mv0 = 8000. Read off, then on. Repeat on with 100 and 101 | call even when off. Results 0,4450000,0,500. At 101 both codes 0. Short table uses mv0 |
| F16 | T02-T05, V02, Z01-Z03 | touch on 1, press at 1 ms, release at 2. First tick at 900000. Reset at same clock, tick again | only low requested on each tick, interval ∞. No pulse. Lookup at 300000 still gives pressed |
| F17 | A05 | empty A, detect low, settled. Select 1 | 2500000, codes 1023,512, words 1FFC,1800. Code gives 0 and 1000 on both (N1) |
| F18 | G03-G05, A04 | empty 1, GPIO 15 output, set high, then release | high gives 3300000, codes 1023,675, words 5FFC,5A8C. Release gives 0 and 5000. Code gives 0 and 5000 throughout (N2) |
| F19 | G01-G05, T03, A03 | touch on 1, pressed at 0. Tick, make GPIO 15 output low. Tick again with skip off, then release | L[15] and IN_DATA bit 15 go 1,1 then 0,0 then 1,0 then 1,1. Only the first and third changes of L give input callbacks. Channel 5 stays at 4950000 by A03 |
| F20 | J02, J04, V02, A02, A04, G06 | colour on 1 and 2, ultrasonic on 4. Set red 0.5 and distance_mm 500 at 0. End all breaks | each source query gives red 0.5 and distance 0.5 m. Channels 6,8,12 give 0, and 5,7,11 give 3300000. No board drives of 15,13,31 |

### 2. Goes on the same

Save at each step. Use the same clock for both copies. Compare calls in order, replies,
line changes, edge flags and the next interval. For the code use N1, N2 and the omissions
below. For a whole board also compare what the other parts see after loading.

| Test | Moment | What has to follow |
|---|---|---|
| S01 | F02, before and at 900000 | the same reads in either order, including the earlier clock |
| S02 | F03 after reset and before tick 0, then just after tick 0 | 31 goes high once in the first case. In the second it stays high. Next change at 300000 |
| S03 | F05 in break, then just after break | 30 rises at 150000000 once. Channel 9 gives 0 before, 3300000 after |
| S04 | F07, channel 1 selected with direction low, change line 4 high before byte two | wide word 1664 ends in 64. Next select gives 151C |
| S05 | F10 after the tick, before byte two | 00 then 7F, D4 on the next select |
| S06 | F06 before release | bit 2 reads 0, then 1. One watcher call on release |
| S07 | F04 at 300000 before tick | channel 7 already gives 4950000. Bit 13 rises only when ticked |
| S08 | F19 after the second tick with GPIO still output low | L[15] is 1 and bit 15 is 0. Release gives bit 15 high |
| S09 | F14 with a good source, tick at 10, skip on, no other due work | no port tick at 300000, interval 10. One sample at 300010, next interval 300000 |
| S10 | F01, make line 34 output low. Save, then start a fresh board for restore | reset drives 34 high on the new board. Load gives L[34] = 0, input = 1 and output = 0 with no callback. Release gives 1 |

### 3. Nothing too much: leave one out

| Left out | At | What differs |
|---|---|---|
| none | S01-S10 | Both X are empty. Repeat with the same P and T |

For a check of the links, drop one value in its owner's state. In S03 after break, dropping
L[30] gives 0 on channel 9 instead of 3300000. In S06 dropping the held input bit gives 0
on release. In S05 dropping the reply loses the tag for the first word. To see the low byte
differ, also save between bytes of the second word, where D4 would become 00. In S09 dropping
the port due time gives an early call if the runtime is awake. These checks belong to the
other parts.

### 4. Survives broken values

Both parts save zero fields. There is no saved row index, channel, touch rank or divisor to
damage. Try a made-up part or field and a bad checksum at file level. The runtime never
uses file counts as loop bounds. See *Saved* below for its checks. For direct calls try
channel 16 and all ones (A01), a third touch (J04) and H = 0 (J01). These guards keep the
port and sample indices in range and exclude a zero clock rate. A direct call of
`ev3_sensor_kind` with port 0 or 5 would index outside the array. Its caller checks 1..4.
No file field supplies that argument. For the runtime try a line count of all ones,
a wrong handle, a contract of 3 and a line bit of 2. Expect refusal by the checks
below. A due time of all ones is valid. Test a further tick and an ADC read.

## 5. Comparison with the code

Bare line numbers are in `ev3_ports.c`. The two models have no mutable members between
calls. The table includes the links they use and the state of those links.

The time rules use `athrill_clock_rate.h:38-43,88-93`. For the ADC tests see
`ads7957.c:9-10,38-55,90-101,104-132`. The GPIO rules use
`am1808_gpio.c:34-37,48-71,96-114,126-127,161-198`.

| Member | Class | Reason |
|---|---|---|
| `Script.events, count` | worked out | J06-J09, one base row plus one per entry. The pointer leads to this list (`:96-137,172-193`) |
| `Event.clock, sample` | worked out | due and copy with one change. `touch, reflected, ambient, red, green, blue, distance, angle, rate` follow J06-J09 (`:67-94,109-134`, `athrill_device_if.h:245-253`) |
| `Board.target_ops, target, resources, context, source` and `Ev3Source.ops, instance` | P | calls and links at create and connect (`:54-65,229-246,318-339`, `ev3_ports.h:9-12`) |
| `Board.ports, motor, direction, battery_enable` | P | four ports and motors, line handles by tree order (`:31-42,215-226,325-339`) |
| `Port.kind` | worked out | kind with touch rank, `TOUCH_1` or `TOUCH_2` (`:26-29,249-252`, `ev3_config.c:43-58`) |
| `Port.pin2, pin5, pin6` and each line's `value` | P | handle from provider and pin, as below |
| `Board.battery_mv, hz` | P | mv0 and H (`:225,240`) |
| `Ev3Config.sensors, motors, sensor_names, motor_names, battery_mv` | worked out | J02-J05. Names are the suffix after '=' or null. Temporary at setup (`ev3_config.h:11-16`, `ev3_config.c:18-79`, `:44-51,215-226`) |
| `NodeRecord.ev3_input_ops, ev3_input_instance, analog_input_ops, analog_input_instance` | P | providers (`athrill_device.c:117-121,2278-2291,2348-2375`) |
| `RuntimeGpioLine.handle, RuntimeGpioSubscriber.handle, callback, instance` | P | registration (`athrill_device.c:150-159,1530-1581,1629-1647`) |
| `GpioWatch.line, callback, instance, owner` | P | registration in node order, owner is preorder (`athrill_device.c:138-144,1858-1879`) |
| `gpio_lines, gpio_subscribers, gpio_watches` and their counts | P | tables made at connect. Only the two sets of levels below change |
| `RuntimeGpioLine.level, GpioWatch.level` | X of runtime | L and last published bit per watcher. Both start low (`athrill_device.c:1570,1592-1600,1877,1892-1904`) |
| `gpio_line_cache[].handle, index` | worked out | empty on load. A hit needs the same handle at a valid index. A scan finds that index too (`athrill_device.c:184-190,1542-1558,4103`) |
| `tick_contract, tick_due, tick_requested, tick_quiet, tick_quiet_due` | X of runtime | tick plan, shared quiet flag and time. Only the runtime uses them (`athrill_device.c:53-60,206-209,3970-4013,4178-4200`) |
| motor load, pin 5 buffer, serial bits at GPIO | missing | no such inputs to the ports. See simplifications |

A handle is `(unit address << 16) xor pin`, or `(provider id << 32) xor pin` without an address.
Zero maps to 1. The cache slot is `(handle xor (handle >> 16) xor (handle >> 32)) & 63`.
The static call tables, ABI headers, allocation details and local samples inside a call are
outside X. The source and ADC links are set up once (`:168-170,196-203,314-316,318-339`).

### Checked by running

`tests/state/ev3_ports.c`: the scripts of test 1 with their expected values, 64 random runs and 33 scenes. Both models in one table, with stand-ins for the
lines, the converter and the robot. All 39 lines of F were used.

| Test | Result |
|---|---|
| 1. outputs, voltages, intervals | equal in all, with the code's way in N1 and N2. Each alone makes runs differ |
| 2. a new model at the same clock, with the lines of the old one | equal in all. All 13 moments were met |
| 3. one member left out | X is empty. The test fails if a model gets a version or a field |
| conditions | always hold |
| 4. broken values | nothing is saved, so nothing can be broken. The damaged line counts and tick contracts belong to the runtime and were not tried here |

### Was missing in F

| Line | Correction |
|---|---|
| J01-J11, V01-V03 | The README lines 67-78,99-107,163-172 and the sample API give names, units and order. The code fills the gaps in O1. A lookup returns the whole row. Red 3 or blue 7 fails |
| Z01-Z03, T01-T07 | Reset sets levels before any sample. A tick takes one sample for both switches. Even a light change can set the next time (`:342-388`) |
| G01-G06 | The two ways to set L have different listeners. The child owns the break, and a byte has no GPIO steps (`athrill_device.c:1584-1626,1882-1907`, `ev3_uart_sensor.c:315-320,331-348,367-372`) |
| A01-A09 | Include failed calls, the mV source, and the difference between the clock of a tick and that of a sample (`:254-311`). F10 uses 4950000, so the wide code is 1013 |
| A04-A05 | Sheets 4 and 5 give the ADC taps. Easily missed: an empty port driven high and the empty motor divider |

### Existing bugs

| | Code | F and source | Seen by the program |
|---|---|---|---|
| N1 | `:279,299-311` leaves an empty motor at zero | A05. Sheet 5, TACHOA0 to ADCMA through R208. R204 and R210 divide 5 V in half. With DETA0 low, Q10A is off. The same circuit serves B, C and D | F17. Leave A empty, hold detect low and read channel 1 after settling. Wide word 1000 for 1800, code 0 for 512 |
| N2 | `:256-273,279-284` skips the pin 6 read for an empty input | A04. Sheet 4, DIGIA1 to ADC_A1 via R190. R189 pulls down weakly. GPIO 15 can drive this node (sheet 2, SPRUH82C 20.2.6). The empty test in kit 4.3 assumes inputs | F18. With port 1 empty set GPIO 15 to output and set bit 15. IN_DATA shows 1. Wide channel 5 still gives 5000 for nominal 5A8C, code 0 for 675. Release gives 5000 in both |

### Open

F uses the code here. The issue numbers are open.

| | Code | Question |
|---|---|---|
| O1 | `:67-94,96-166`, `ev3_config.c:18-79` | The README gives names and order. It leaves ties, bad text, several sensors of one kind and the two-switch limit open. Use the last entry at a tie. A comma can stand for zero. For very large H the split products can wrap even with J07. Which clocks and spellings should pass? |
| O2 | `:258-265,347-349,366-374` | Kit 11 calls pin 4 ground. Appendix 3 shows R1 and SW1 from 4 to 6, with 3 and 5 grounded. Sheet 4 feeds pin 4 from the 5 V rail. Ground gives zero both ways. The 5 V path gives 0 or 5 × 220/222 V before clamps. Use 0 or 4.95 V and low or high. What levels hold under load? |
| O3 | `:266-271,331-335,347-349`, `athrill_device.c:1584-1626,1882-1907` | Use the last line bit for serial voltage, 3.3 V high. A touch sample wins for its ADC even under GPIO drive. Which drive wins a clash? What is the actual high voltage at the tap? |
| O4 | `:299-310` | With detect high the pull on the far side of the 4.7 kohm resistor can change the ID. Use the same motor pairs and zero for an empty motor then. What is the loaded value? |
| O5 | `:286-298`, `ev3_config.c:67-77` | Sheet 6 gives equal legs and a switch. Use 50000 µV loss after division, zero when off. How much is lost? Is the optional mV call bounded like the setting? The code wraps its u32 product above 8589934 mV |
| O6 | `:139-165,261-262,342-388` | The target sets the reset clock. Use call order at a tie. A tick may skip a pulse or come after a read at the same T. What order does the target promise? |

### Simplifications

| | What | Source |
|---|---|---|
| S1 | No load input. Channel 3 stays zero even with motors. No battery decay or wait for C135 | `:279-311`. Sheet 6 gives 0.8 V per amp. The README names a supply. The omissions are written nowhere until now |
| S2 | Fixed kinds and ID voltages. No hot plug, contact bounce, pin 1 high supply or analog settling. The script drives no motor lines | `:154-165,215-226,254-311`. `ev3.dts:18-40` and README lines 163-172 give fixed settings. The rest is written nowhere until now |
| S3 | No TX buffer control on pin 5. With port 1 free and GPIO 139 low, a low TX would pull pin 5 low on sheet 4. The model leaves 2 high. Pin 6 reports break only, even during a byte | `ev3.dts:31-40,102-138` links only pin 6 to the child. `ev3_uart_sensor.c:315-320,367-372` sends bytes apart from the break. The omissions are written nowhere until now |
| S4 | GPIO sees inputs at once. No extra sync or mux step in these port calls | `am1808_gpio.c:34-37,56-71,96-114,197-198`. The lack of sync time is written nowhere until now |

### Saved

`script_state` and `board_state` at `:205-213,391-399` both have version 0. No
`ATHRILL_STATE_` fields, ask, loaded or further parts. The runtime returns at version 0
(`athrill_device.c:4113-4148`, `athrill_device_if.h:922-936`). See
`docs/spec/state-versions.txt:8-9` and `docs/spec/state-not-saved.txt:142-167`.

| Set | Both models |
|---|---|
| In both | Empty. The script and all settings come from P |
| Only in X | None missing. In S07 two queries at the same T can straddle a tick. The sample comes from P and T. The change in the pin belongs to the runtime and GPIO |
| Only saved | None. No field or limit can refuse a good state here |

**Other owners.** The runtime saves L, watch levels and the tick plan
(`athrill_device.c:4056-4090`). The graph gives counts and handles. A mismatch is refused
even though the loops use live counts (`:4047-4054,4068-4089`). See
`docs/spec/state-not-saved.txt:18-30,105-108` for links and cache. The bool limit is 1,
the contract limit is 2 and the times take all u64 values, including ∞
(`athrill_state.h:123-126,135-136`, `athrill_device_if.h:904-908`). None is too narrow.
A bad time can hide a tick. No such value indexes a port or divides a clock.

Without skip, the plan is unused. With skip, reset gives EVERY. A tick with no touch gives
NONE. Otherwise DEADLINE holds the tick clock plus interval, capped at ∞. An earlier tick
is skipped unless requested. Quiet time can skip the whole round. The due field is spare
outside DEADLINE. See `athrill_device.c:3950-3958,3970-4009,4178-4208`. S09 needs the
actual due time since a fallback interval starts at the last tick. The target supplies T.

GPIO saves its own input, output, direction and edge state (`am1808_gpio.c:295-313`).
The child saves break and baud (`ev3_uart_sensor.c:607-617,649-651`). The ADC saves
reply and byte phase (`ads7957.c:186-207`). No wave or baud is set by the ports.

**Restore.** A fresh start calls reset even during restore (`athrill_device.c:3746-3765,3932-3948`).
The board checks no restore flag. On empty port 1, line 34 starts low and reset drives it
high. The GPIO callback sets the input before load (`:342-350`, `athrill_device.c:1569-1571,1584-1600`,
`am1808_gpio.c:255-260,272-283,56-71`). The child skips its restart with the flag
(`ev3_uart_sensor.c:577-588`). The board sends no host output and starts no physics.
Load replaces both copies of the bit without a drive. The runtime rebuilds the tick list
with skip built in and clears its cache (`athrill_device.c:4097-4103,4151-4168`).
Test the reset calls apart from loading. See `docs/design/snapshot.md:100-123`.

## 6. Decisions

The differences and open points are in hakoniwalab/athrill-device#306.

| | Considered | Decided, and why |
|---|---|---|
| N1 | zero or the divider | use the settled divider with detect low. Sheet 5 shows both legs |
| N2 | fixed zero or the driven pin | use the pin. The tap stays wired even with no sensor |
| O1, O6 | cursor or lookup, fixed order or call order | lookup by T, last row at a tie. Use call order. A catch-up read may go back in time |
| O2, O3 | ground or supply, full wire or level | use the supply case and the model's levels pending a pin test |
| O4, O5 | ideal values or a circuit with time | use the stated ID pairs and the code's switch rule. The load and timing need more data |

### What a correction adds to X

| | Added |
|---|---|
| N1 | None. The settled value follows from the empty setting and detect condition |
| N2 | None. The line already belongs to the runtime |

If a later model tracks settling, it needs the held voltage and its clock. That change
would need its own rule and a new state version.

