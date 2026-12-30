# Mailbox and firmware of the Raspberry Pi

Code: `src/models/bcm2835_mailbox.c`, `screen_input.c`. Documents: Raspberry Pi's public pages on the mailboxes, the property interface and the
framebuffer. They have fewer tags than the code, so F takes the rest from the code.
Tests: `tests/state/bcm2835_mailbox.c`, `tests/test_bcm2835_mailbox.c`.

The processor sends the address of a message, and the firmware answers it in place, at once. What the firmware remembers from one message to the
next is the state.

## 1. Parameters P

| Name | From | Meaning |
|---|---|---|
| `base` | `reg` | a window of 0x40 bytes |
| revisions, serial number, memory, DMA channels, MAC address | `athrill,...`, `local-mac-address` | what is answered |
| `clock[i]` | `athrill,clock-rates` | id, rate at reset, lowest and highest |
| `area`, `W`, `H` | `athrill,framebuffer-memory`, `-size` | a display, if there |
| `window` | configuration key | a viewer. It is outside: a save tells that there is one, and after a restore a viewer connects again |
| events | CPU | read, write, reset |

Without a window there is no time.

## 2. Hidden state X

| Name | Type | Meaning |
|---|---|---|
| `on` | bit | interrupt when a letter waits |
| `mail` | up to 8 u32 | the letters for the processor, oldest first |
| `rate[i]` | u32 | of each clock |
| `domains`, `power` | u32 | a bit for each that is on |
| `exp[p][k]` | u32, p = 0..7, k = 0..4 | the pins 128 to 135: direction, polarity, pull, up, level |
| `fb` | 14 u32, address, size, bit | the picture: width, height, virtual ones, depth, order, alpha, pitch, x, y, overscan; size 0 if there is none; blank |
| `unknown` | up to 16 u32 | tags that a note was made about |
| `told` | bit | the note about another channel |
| `keys` | | with `athrill,screen-input`: what the viewer pressed, see [ST7586S](st7586s.md) |

### Conditions

| | |
|---|---|
| C01 | the interrupt is high exactly if `on` and `mail` is not empty |
| C02 | at most 8 letters |
| C03 | the size of a picture is 0, or its pitch times its virtual height |
| C04 | a rate is not above the highest. The rate at reset can be below the lowest |
| C05 | no picture without a display |

### Worked out

`irq_level`. The code saves it, and `first`, where the letters begin in its ring: nobody sees that.

### What F needs in addition

Nothing. The colours of the palette are kept in the code, but nobody can ask for them, and pictures of 8 bits are refused.

## 3. F

`D = A - base`. `v` are the values of a tag, `bytes` their size, and what does not fit is not written.

```text
Z01  reset : on := 0, mail := empty, domains, power, exp := 0, rate := that at reset, fb := W x H, 32 bits, no memory.  Then I01
A01  z is not 4, D outside 0..0x3F or not a multiple of 4 : return -1
I01  -> irq by C01.  Only changes
Q01  read 0x00 : the oldest letter, which goes.  0 if there is none.  Then I01
Q02  read 0x10 : the same without taking it
Q03  read 0x18 : bit 30 if empty, else the count, bit 31 if full
Q04  read 0x1C : on
Q05  read 0x38 : bit 31 if mail is full, else bit 30
Q06  read the rest : 0
W01  write 0x20, a letter : its channel is bits 3:0.  In all cases then I01
W02  not channel 8 : a note, once.  Nobody answers
W03  mail is full : lost
W04  else M01, and the letter goes into mail
W05  write 0x1C : on := bit 0.  Then I01
M01  the message is at bits 29:4 of the letter.  Its size is its first word.  The answer is written there, with 0x80000000 in the second word
M02  it cannot be read, or its size is below 12 or above 8192 : 8 and 0x80000001 in the first two words
M03  for each tag : its number, bytes, and v.  The next one behind it.  G01 first, for all tags
M04  the end is a 0, or what cannot be a tag
M05  no tag at all, or tests and other tags of a picture in one : 0x80000001
M06  then again for each : T01 to T12, V01, G07 to G10.  Its third word := 0x80000000 | the size of the answer
T01  one word : the firmware's or board's revision, DMA channels, or 0
T02  the MAC address, 6 bytes
T03  the memory of the processor, and that of the GPU behind it with size 0
T04  all clocks : 0 and the id
T05  power of a device or domain v[0] : v[1] := on or off
T06  to set it : power or domains by bit 0 of v[1], first
T07  the state of a clock : 1, or 2 if it is not there
T08  its rate, to set : rate := v[1], within lowest and highest.  v[1] := rate, 0 if it is not there
T09  its highest and lowest rate
T10  voltages 1.2 V, temperature 45 degrees, at most 85
T11  a pin of the expander : exp set or read.  v[0] := 0.  Another pin : nothing
T12  a tag that nobody knows : no answer.  It goes into unknown, with a note
V01  a command as text : v[0] := 0 and the answer, cut to its room
V02  measure_clock : with rate
V03  the others : with P
V04  one that is not known, or without an end : v[0] := 1 and a text
G01  with a display, the tags of the picture make one wish, from fb and in their order
G02  allocate : at an address of the GPU, or at the start of area, if that is a multiple of v[0], a power of 2
G03  set or test : the field := v.  Too short : the wish is wrong
G04  a wish fits : sizes within W x H, 16, 24 or 32 bits, the view within the virtual picture and area.  It gives the pitch
G05  accepted : it fits, the memory of an allocated one is wholly in area or in that of the processor, it does not both allocate and release, and other settings leave the size of a picture that is there
G06  accepted and no test : fb := the wish.  Its size is set by allocate, and 0 by release
G07  the answer to a field : of the wish if accepted, else of fb
G08  allocate : the address for the GPU and the size
G09  a palette : v[0] := 0 if it was taken, 1 if not
G10  all settings in one tag
```

## 4. Test specifications

### As F says

| | What | Expected |
|---|---|---|
| F01 | registers, wrong accesses, another channel | one note |
| F02 | two letters, the interrupt | |
| F03 | eight letters and one more | the ninth is lost, the ring goes round |
| F04 | each tag without state | |
| F05 | rates | within their limits, also in the answers to commands |
| F06 | power | devices and domains are separate |
| F07 | a pin of the expander | |
| F08 | a picture from the start to its release | |
| F09 | wishes that do not fit, and addresses without memory | the old picture stays |
| F10 | each message of the list, with and without a display | |
| F11 | unknown tags | one note each |
| F12 | 18 of them | 16 are remembered |
| F13 | all pins of the expander | each value comes back |

### Goes on the same

| | |
|---|---|
| S01 | letters wait, and the ring has gone on |
| S02 | it is full |
| S03 | the interrupt is high |
| S04 | a picture of 16 bits |
| S05 | settings without a picture |
| S06 | another clock rate |
| S07 | all 16 notes made |

### Nothing too much, and broken values

Counts above their arrays are refused. A picture that does not fit is too: only the window would read its memory, and no test opens it.

## 5. Comparison with the code

`Bcm2835Mailbox`: X `config` (`on`), `letters`, `count` (`mail`), `fb`, `clocks[].rate`, `domains`, `power`, `expander` (`exp`),
`unknown`, `unknown_count`, `told_channel` (`told`), `input` (`keys`). Worked out `irq_level`. `first` and `palette` are not state.
`message` is used within a call only. The window (`screen`, `port`, `wait`, `restoring`, `screen_interval`) is outside. The rest is P.

### Existing bugs

None found.

### Open

| | Lines | Question and choice |
|---|---|---|
| O1 | T12 | After 16 notes a new unknown tag has none |

### Simplifications

The firmware takes no time. Sound, video and code for the GPU are not there. Clocks and power only have a value.

## 6. Decisions

A picture can be outside `area`: the driver of Linux gives one its own memory, and the window shows it. An address without memory is refused.

An answer that cannot be written, as over a ROM, is lost with a warning. The letter comes back and the settings stay, as the GPU does not hear of it.

The palette is not saved: it cannot be read back, and 8-bit pictures are refused, so nobody can tell. If they come, it has to be.
