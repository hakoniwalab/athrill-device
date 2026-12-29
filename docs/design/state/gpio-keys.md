# GPIO keys

Code: `src/models/gpio_keys.c`. Numbers below have the prefix `ADV-KEYS-`.
Sources: `docs/configuration.md` (VNC screen), `docs/device-tree-design.md` (ABI 1.30 and GPIO properties),
`docs/adding-a-board.md` (GPIO buttons), the EV3 board README (Buttons) and `ev3.dts` (gpio-keys).
The Hardware Developer Kit, 5.2, gives six separate switches.

## 1. Parameters P

| Name | From | Meaning |
|---|---|---|
| `key` | `gpio-keys` children | label, GPIO line, sense and `linux,code` for each button |
| `list` | `DEVICE_CONFIG_BUTTON_EVENTS` | absent, or one or more `ms:label:down` or `ms:label:up` entries, in order |
| `hz` | machine | positive number of clocks per second |
| `T` | machine | clock passed to tick, counted from zero at start. A save reads the same clock |
| events | machine | reset and ticks |
| events | display via `athrill,screen-input` | viewer key down or up, pointer input, release of held keys on disconnect |

A present list is comma separated. Times are whole milliseconds from zero, in nondecreasing order.
A display can send key events during ticks. The list works on its own.

On a restore `list` can be another one: the program of the presses to come can change, that of the past cannot.

| Label | Viewer | Line | Code |
|---|---|---|---|
| left | Left | 102 | 105 |
| right | Right | 124 | 106 |
| up | Up | 127 | 103 |
| down | Down | 126 | 108 |
| centre | Enter | 29 | 28 |
| back | Esc | 106 | 1 |

HID page 7 usages in that order are 50, 4F, 52, 51, 28, 29 in hex. All six lines are high for down. The code is the board's key number. The output is a GPIO drive.

## 2. Hidden state X

| Name | Type | Range | Meaning |
|---|---|---|---|
| `view` | bits | one per used viewer code | last hold delivered to the keys, even under a script press |
| `n` | u64 | 0..list length | number taken since reset, when the last tick is unknown |
| `until` | u64 | any | clock of the save in microseconds. Only for comparing the lists |
| `past` | u64 | any | hash of the text of the entries with `ms <= until / 1000`. Only for comparing the lists |

### Conditions

| | |
|---|---|
| C01 | No save inside a tick. A reset sets `n = 0` even with a zero entry. A save takes the state as it stands |
| C02 | All buttons with the same nonzero usage share a hold. With no input link or no usage it is 0 |
| C03 | On normal input lines the last request gives `level` below. The connection keeps its own level. Use distinct input lines for this rule |
| C04 | With a known last tick `t` since reset, `n = count(due(i) <= t)` for the accepted list. Before the first tick use 0. Omit `n` where this is given |
| C05 | `until` is the clock of the save, not of the last tick: with ticks left out that one can be long ago |

### Worked out, never saved

```text
due(i) = ceil(list[i].ms * hz / 1000)
script(k,n) = last down or up for k in entries 1..n, else up
held(k,n) = view[usage(k)] or script(k,n) = down
level(k,n) = held(k,n) xor active_low[k]
next = n < |list| ? due(n+1) : none
```

Index from 1. The time formula uses exact products. The code splits ms into whole seconds and a remainder
(`parse_event` and `athrill_clock_rate.h`).
C04 uses the last **call**, which need not be the clock of the save. For a settled tick at T it is enough to use T.
With tick skipping on, DEADLINE gives the first entry with that due time, no event the end and EVERY after reset the empty prefix.
With tick skipping off, the saved contract alone gives no such proof. The keys take no time reading the clock on a key call.
Keep `n` for the part with just its own calls as inputs. For a list with a single group of equal dues, one bit suffices.

## 3. F

### Connect and reset

```text
J01  take children in order, skipping zephyr,code; require a unique label without comma or colon,
     one linux,code cell and three GPIO cells with a valid line; bit 0 of flags gives active_low
J02  match the six codes above; other codes give usage 0. Refuse a bad child or list
Z01  reset : n := 0; view := 0; in button order D for every button unless restoring
Z02  leave even time zero for the first tick
```

An absent list is empty. A present one needs decimal digits, a known label and the exact lower case action,
with no extra spaces or trailing comma. Refuse u64 overflow in ms, decreasing times, missing rate,
`hz > floor((2^64-1)/1000)` or `floor(ms/1000) >= floor((2^64-1)/hz)`.
A failed setup or failed reset drive returns an error. Use a fresh instance on retry.

### Tick at T

```text
L01  can_skip := true; contract := DEADLINE
L02  while n < |list| and due(n+1) <= T : k := list[n+1].label
L03      D with script(k,n+1); on error return -1; n := n+1
L04  -> interval next present ? next - T : no event. Never NONE: that ends the ticks for good,
     and a restore can bring later entries
```

On a failed tick drive the code has already written `scripted` and has yet to advance `n`. A retry takes that same
entry again. A resolved line stays valid in the runtime, so a failed call is outside the runs saved here.

### Restore with another list

```text
R01  the setting DEVICE_CONFIG_BUTTON_EVENTS is compared here, not by the machine
R02  hash of the entries with ms <= until / 1000 in the new list <> past : refuse, change nothing.
     So one that differs, one more, one less or no list at all until then is refused
R03  later entries are free: other ones, more, fewer, none
R04  after loading ask for one tick : L02-L04 with the new list give the new deadline
```

`ms <= until / 1000`, rounded down, is the same as `due <= clock of the save`. An entry that is over but has yet to
be taken, as before the tick of that clock, is compared too, and taken on the next tick.
The text is compared: `05` and `5` are different.

### Screen input

```text
V01  on key(u,down), u != 0 : in child order for each match set its view bit to down; D
V02  unknown or zero usage, pointer or wheel : no action
U01  disconnect : the screen queues ups for held usages in increasing order; deliver by V01 on its tick
D01  -> gpio_drive(line, level) even for the same level; key calls ignore errors
D02  the connection tells input subscribers only on a change of its level
```

A repeated key from the screen is filtered there. A direct callback still runs V01. A script and a key can each
hold a button. The screen owns the queue and its holds. At a tie use call order. On EV3 the keys precede the display
in the normal tick order by the screen input link.

## 4. Test specifications

Use the six lines above. Use `hz = 300000000` unless stated (`ev3.dts`, CPU).
One millisecond is 300000 clocks. List entries below use `+` for down and `-` for up.
Check requests at D and changed levels at the line. Unless stated, the script tick comes first.

### 1. As F says

| Test | Lines | Stimulus | Expected |
|---|---|---|---|
| F01 | Z01-Z02, L01-L04, D01-D02 | no viewer. 3500 centre+, 3650 centre-. Tick just before and at each due time | line 29 high at 1050000000, low at 1095000000. Next deadlines in that order, then none |
| F02 | L02-L04, D01 | 1 left+, 1 back+, 1 left-, 1 right+. Tick at 300000 | 102 high, 106 high, 102 low, 124 high. Back and right held |
| F03 | Z01-Z02, L01-L04 | 0 up+, 2 up-. Reset, tick 0, tick 600000, reset, tick 0 | 127 low on reset, high at tick 0, low at 600000, high again on tick 0 |
| F04 | V01, D01 | no list. Press and release each viewer key in table order | high then low on 102, 124, 127, 126, 29, 106 respectively |
| F05 | L02-L03, V01, D01 | 1 centre+, 3 centre-. Enter down at 2 ms, up at 4 ms | 29 high at 300000, low at 1200000. No edge at 600000 or 900000 |
| F06 | V01, L02-L03, U01, D01 | Esc down, Left down. 1 back+, 3 back-. Disconnect at 2 ms | 106 then 102 high. 102 low at 600000, 106 low at 900000 |
| F07 | V01, D01 | two Down presses, two releases | 126 high once, low once. Direct calls give four requests, the screen gives two |
| F08 | L01-L04 | hz 1501, 1 up+, 2 up-, 3 up+. Tick at 1, 2, 3, 4, 5 | 127 changes at 2, 4, 5. Remainders of the products mod 1000 are 501, 2, 503 |
| F09 | J01-J02, V01-V02, D01-D02 | two labels with code 28, second active low. Press Enter, send pointer and usage 0, release | requests 1,0 then 0,1. No pointer or zero request. A code outside the six still takes list entries |
| F10 | J01-J02, Z01-Z02, L01-L04 | skip a Zephyr child. Try duplicate label, unknown label, empty text, trailing comma, 2 then 1 ms, no clock, or 1:up:DOWN. With no property reset and tick | each bad setup fails. With no list, reset requests all released, tick gives no event |
| F11 | L02-L04, V01, U01, D01-D02 | hold Esc and Enter, then disconnect. Also try 1 left+, 2 left-, first tick at 900000 | 29 low before 106 low. Late tick gives 102 high then low at 900000, then no event |
| F12 | L03, V01, D01-D02 | hold Enter. At 1 ms script centre+ and viewer up. Repeat in reverse call order | script first gives two high requests, no edge. Viewer first gives low then high |
| F13 | J02, L01-L04 | hz 1000, list 1 up+, 2 up-. Tick 0,1,2 | DEADLINE intervals 1,1, then no event. At 0 and 1 the next clocks are 1 and 2 |
| F14 | Z01-Z02, V01, D01 | reset with Enter held, then reset during restore with no old keys | first reset requests low for all six, second sends nothing. Both clear the holds and rewind |
| F15 | R01, R03, R04 | hz 1000, 2 up+, 4 up-, 9 left+. Save at 5. Restore with 9 back+; 6 left+ and 9 left-; 12 left+; nothing after 4. Save at 7 with the last tick at 4, restore with 8 left+. Save with a used-up list or none, restore with later entries. Save with only later ones, restore without a list | taken, one tick asked for, and all levels up to 19 as if the new list had been there from the start |
| F16 | R02 | the same list saved at 5: one more at 5 or 1, 2 up+ gone, 4 up- gone, 3 for 2, left for up, down for up, no list. Save at 7 with the last tick at 4: one more at 6. No list, then one with 5 up+ | refused with the setting and the time |

F15 is also run on the whole EV3 board (`tests/test_ev3_screen.c`), with and without skipping of ticks. Without R04 it
fails there with skipping: the machine still waits for the time of the old list.

### 2. Goes on the same

| Test | Moment | What has to follow |
|---|---|---|
| S01 | F01 at 1049999999, then at 1050000000 | one press, one release, no repeat |
| S02 | F02 after the four entries | no second pulse on 102, even at the same T |
| S03 | F05 at 600000 with both sources down | still high on script up, low on viewer up |
| S04 | F06 before and after disconnect | only the viewer's own hold ends, no second release |
| S05 | F08 at 3 | low at 4, high at 5 |
| S06 | F03 at 0 before and after the first tick | first case takes up+ on tick 0. Second case waits for 600000 |
| S07 | F05 after script down, before viewer down | an Enter up callback still requests high. Script up then requests low |
| S08 | F11 after the late tick | repeat it, no further request |

For a part test send the same key calls to both copies. For a whole restore the display adds releases.
Compare with a run that loses its viewer at the same point. In S03 this can move the low edge to 900000.

### 3. Nothing too much

| Left out | At | What differs |
|---|---|---|
| `view` | S03 | line 29 falls at 900000 instead of 1200000 |
| each `view[u]` | F04 after each down, with a list up for that label before viewer up | the list up drives low for high. Without the list the hold already differs at the save, but the next up requests low in both |
| `until`, `past` | - | nothing with the same list. F16 is accepted without them |
| `n` | S02 with no last tick supplied | the four requests repeat, including the pulse on 102. S06 distinguishes two states at T = 0 |

### 4. Survives broken values

Set `next` to list length + 1 or all ones. Both are taken: the loop of the tick stops before access, as at exactly the
length. The entries of the list are never saved, so no broken value points into it. A bad hold can change a level but cannot index an array.
The bool fields have limit 1. No saved divisor, pointer or loop bound. Check C01-C04 and `scripted = script(k,n)`
even for values that pass the reader.

## 5. Comparison with the code

`gpio_keys.c`. Functions below are in that file unless named.

| Member | Class | Rule |
|---|---|---|
| `GpioKeys.node, target_ops, target, resources, context, buttons, events` | P | links and arrays from create and connect |
| `count, event_count` | P | lengths of accepted children and list |
| `text, rate` | P | the list as given, and `hz` |
| `Button.label, line.value, usage, active_low` | P | `add_button`. Usage is the map of the board code |
| `ButtonEvent.clock, button, down` | P | due, label link and action from `parse_event` |
| `GpioKeys.next` | X | `n`, subject to C04 |
| `Button.viewer` | X | `view[usage]`, zero for usage 0 |
| `Button.scripted` | worked out | `script(k,n)` at every successful boundary |
| `input_list.until, input_list.entries` | X | `until` and `past`, made for the file by `input_list_state` |

### Checked by running

`tests/state/gpio_keys.c`: the scripts of test 1 with their expected values, 52 random runs of 90 events, 21 scenes and 23 pairs of lists.
All 17 lines of F were used.

| Test | Result |
|---|---|
| 1. next X, outputs, values read | equal in all |
| 2. saved and put into a new model | equal in all. All 11 moments were met |
| 3. one member left out | each of the 13 values that are not only compared makes runs differ, the fewest: single entries of `viewer`: 1 of 73 |
| conditions on what is saved | always hold |
| 4. broken values | 800, 486 of them accepted: no harm. The comparison of the lists prevents no harm to the program, but an entry that would be missed or made too late |

### Existing bugs

None found for the documented list and viewer calls.

### Open

| | Code and question |
|---|---|
| O1 | `tick` uses absolute tick numbers. Does every target restart its clock at reset? If a reset at 900000 keeps that clock, a 1 ms press is taken on the next tick at once. With a new clock it waits for 300000. The keys have no reset time |
| O2 | `parse_events` rejects an empty string. No rule for an empty property, repeated codes, or a held viewer across reset. The display reset leaves its queue alone (`st7586s.c:338-344`). A held key can stay down at the screen while the keys clear it |
| O3 | `parse_event` gives a conservative bound. At 1000 Hz, 18446744073709551000 ms fits as a clock but fails the seconds test. The project gives no upper limit. Use the code's bound |
| O4 | `athrill_device.c:2835,2959-2990,4204-4209` orders the providers before the display here. The project gives no tie rule. Use F12. The screen queue can defer a new input to a later tick |

### Simplifications

| | Source |
|---|---|
| Only the six viewer usages, no pointer action, no switch bounce or delay after a due tick | `configuration.md:122-131` gives the six keys and the list. The rest is stated only here |
| Skip Zephyr keys | `add_button` |

### Saved

`fields` and `loaded`, version 2, no ask. `docs/spec/state-not-saved.txt` lists the setup. A file of version 1 is refused.
`athrill_device.c` saves the tick plan, lines and watches and rebuilds the tick list.

| Set | Result |
|---|---|
| In both | `view`, `n`, `until` and `past`. The same board and rate are needed, and the same list until the save. The machine gives T |
| Only in X | None |
| Only saved | `scripted` is the last list action per button. Repeated viewer bits, unused bits and `next` when C04 applies are also extra |

On restore `reset` suppresses reset drives with the restore flag and the required ABI. Normal reset drives
every line. Loading gives no drive. The screen saves its queue and later adds releases for the old viewer
(`st7586s.c:470-478`, `screen_input.c:207-229,248-269,311-318`). A new event or the first screen tick queues
them after old entries. A script hold still wins.

## 6. Decisions

The open points are in hakoniwalab/athrill-device#307.

| | Considered | Decided, and why |
|---|---|---|
| N1 | one hold or two sources | keep the viewer bit and work out the script. Either holds the line |
| N2 | merge entries or use list order | use each entry. F02 has a pulse even at one time |
| N3 | round each interval or the full time | full time. In F08 interval rounding would put the last press at 6 |
| N4 | which entries have to be the same on a restore | those until the clock of the save. Until the last tick is not enough: with ticks left out an entry between both would be made too late |
| N5 | save the entries or a hash of them | a hash of the text, shared with the other timed lists (`input_list.c`). The reason names the time, and the user has both lists |
| N6 | a new deadline from the new list or one more tick | one tick. It does nothing if nothing is due, and `loaded` need not know the deadline of the runtime |
| O1-O4 | time base, input and order | use the calls above. Check the target reset clock before using C04 across reset |

### What a correction adds to X

No bug needs a new value. If O1 needs a new origin on a running clock, add the clock of the last reset.
A change to the saved fields needs a new version.
