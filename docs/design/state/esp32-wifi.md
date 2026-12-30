# Wi-Fi of the ESP32-C3 and the ESP32-S3, with an access point

Code: `src/models/esp32_wifi.c`, `wifi_ap.c`, `virtual_ap.c`. Behind the access point: [the echo host](echo-host.md), or a cable of the host,
`ethernet_link.c`. Tests: `tests/state/esp32_wifi.c`, `tests/test_esp32_wifi.c`.

**This Wi-Fi has no password, by design. A program that uses it leaves its password empty**, and the model says so to a program that does not: section 6.

**No manual describes these registers. This page has only what was seen in our own records, what public documents say, and guesses, and each
line about the chip says which.** Nothing else may be added. How to make such a record: section 7.

| Mark | Meaning |
|---|---|
| R | seen in a record: the program goes on with this answer, and does not with another one that was tried |
| P | from a public document: IEEE 802.11-2020, RFC 1042, headers of ESP-IDF v5.4.1 (Apache-2.0) |
| G | a guess, or made up. It works, but nobody compared it with a chip. All of them are in section 5 |

A line without a mark is a choice of this model and says nothing about the chip: what the access point does with time, a cable and a restore.

The records are of one program: the official images of AtomVM v0.6.6 for both chips, with ESP-IDF v5.4.1. Another version of ESP-IDF may use
registers that are not here. In the MAC both images use the same 169 registers. A line is for both chips, if it does not say otherwise. The
trials with other answers were made with the ESP32-C3.

Two parts. The *MAC* moves frames between memory and the air. The *access point* answers them, and changes them into Ethernet frames. Between them
is only an 802.11 frame and a channel.

## 1. Parameters P

| Name | From | Meaning |
|---|---|---|
| `chip` | `compatible` | `espressif,esp32c3-wifi` or `espressif,esp32s3-wifi` |
| `mac`, `analog` | `reg` | two windows, 0x3000 and 0x1000 bytes. The channel is set in the second one. On the ESP32-S3 the first one has 0x2000 bytes: its random numbers come after that |
| `irq` | `interrupts` | one line, source 0 |
| `ssid` | `athrill,ssid` | the name of the access point, 1 to 32 characters. Without it there is none, and nothing is found |
| `ch` | `athrill,channel` | its channel, 1 to 13. 6 |
| `behind` | the configuration, `athrill,echo-host` | a cable with `DEVICE_CONFIG_WIFI_TCP_PORT`; else the echo host; else nobody |
| `rate` | the target | clocks in a second |

The access point is 02:00:00:00:00:06, has no password, and offers the rates of 802.11g.

## 2. Hidden state X

### MAC

| Name | Type | Meaning |
|---|---|---|
| `registers`, `synthesizer` | 0x3000 and 0x1000 bytes | the words as written. On the ESP32-S3 the last 0x1000 bytes of `registers` are 0 |
| `cause` | bits 7, 24 | 0xC3C: a frame was sent, a frame came |
| `done` | bit 0 | 0xCB0: the queue that sent it |
| `current` | u32 | the descriptor for the next frame that comes, 0: none |
| `last` | u32 | the one of the last frame |
| `sent` | u64 | the clock at which the frame under way is sent, 0: none |
| `high` | bit | the line, as told last |
| `told` | bit | the note K1 was made |

### Access point, only with a name

| Name | Type | Meaning |
|---|---|---|
| `station` | 6 bytes | who spoke last |
| `known`, `joined` | bit | it is authenticated, it is associated |
| `asked` | u64 | the clock at which it first asked for the name and has not authenticated since, 0: not |
| `sequence` | u12 | of the next frame |
| `beacon` | u64 | the clock of the next beacon |
| `look` | u64 | with a cable: that of the next look at it |
| `frames` | up to 16, each up to 1536 bytes | on their way to the station, without their check sequence |
| `arrival` | u64 | the clock at which the first one arrives. No meaning without one |
| `noted` | 6 bits | the notes K2 to K7 that were made. Also without a name |
| `host` | | X of the echo host, if that is behind |

### Conditions

| | |
|---|---|
| C01 | `high` = (`cause` & 0xC34 <> 0) |
| C02 | `joined` : `known` |

### What F needs in addition

The descriptors and the frames of the program are in its memory. With a cable: the frames that wait in it.

## 3. F

`t` is the clock. `us(n)` is n microseconds in clocks, rounded up. Offsets without `a:` are in the MAC, those with it in the analog window.
A descriptor is three words [R]: word 0 = 31 owner, 30 end of the frame, 23:12 length, 11:0 size; word 1 = the buffer; word 2 = the next one or 0.

### Registers

```text
Z01  reset : cause, done, current, last, sent := 0. registers, synthesizer := 0. A01. I01                                        G
R01  an access that is not 4 bytes at a multiple of 4, or outside : return -1                                                    G
R02  read a word : as written, but for these                                                                                     R
R03  a:0x50 : all bits 1.  a:0x4C : bit 24 is 1.  0xD14 : bit 0 is 1. The driver waits for them                                  R, what they mean G
     On the ESP32-S3 a:0x40 : bit 24 is 1, as in esp32s3-registers.dtsi: ESP-IDF waits for it when it changes the clock            R
R04  0x90 : last, all 32 bits of it. The driver looks at 19:0.  0xC3C : cause.  0xCB0 : done                                      R, bits 31:20 G
R05  0xC40, 0xCAC, 0xCA4 : 0.  0xCA8, 0x1320 : 0, no failure                                                                     R
W01  write a word : it is kept. In the MAC it ends the batch                                                                     R
W02  0x84 : bit 0 is not kept, the driver waits until it is 0. If it was written as 1 and current = 0 and last <> 0 :
     current := word 2 of last, 0 if it cannot be read                                                                           R
W03  0x88 : current := v, last := 0. Also if there is a current one: a program that starts Wi-Fi again gives a new list          R
W04  0xC40 : cause := cause without the bits of v.  0xCAC : done := done without them                                            R
W05  0xD08 with bits 31 and 30 : sent := t + us(200)                                                                             R, the time G
I01  after a write, a tick, a reset : high := (cause & 0xC34 <> 0) -> irq, if it changed                                         G
```

### Frames

```text
T01  t >= sent <> 0 : sent := 0. cause bit 7 := 1, done bit 0 := 1                                                               R
T02  the frame is the bytes of the descriptors from 0x3FC00000 + 0xD08 19:0 on, up to the one with bit 30. Its last 4 bytes, the
     check sequence, are left out. The access point hears it on the channel : A02                                                R
T03  one of them cannot be read, there are more than 16, or more than 1542 bytes, or not more than 4 : nobody hears it          G
H01  the channel is ((a:0xC4 7:0) - 14) / 10, if that is exactly one of 1 to 13, else none                                       R
N01  a frame arrives : 0x84 bit 31 is 0, or the channel is another one than ch : it is lost                                      R
N02  current is 0, cannot be read, is not owned, or is smaller than 48 + the frame + 4 : it is lost, a note K1                   G
N03  the buffer := 48 bytes of N04, the frame, 4 bytes 0, and 0 up to a multiple of 4, but not more than size                    R
N04  byte 0 = -50 (signal), bit 28 = 1, byte 11 = channel, word at 12 = t in us, byte 20 = -95 (noise), word at 44 = the frame + 4
     bit 28 is reserved in P. Without it the driver drops the frame, also with bit 29 instead                                    P, bit 28 R
N05  word 0 := 30 set, 31 clear, length = 48 + the frame + 4, size as it was. last := current. current := word 2, as read before N03.
     cause bit 24 := 1                                                                                                           R, bit 31 G
N06  a write into memory fails : the frame is lost, and nothing after it is done                                                 G
E01  all that is due is done in the order of the clock. If the tick comes later, t is its clock, and nothing is made up for. At one clock : T01, a frame that arrives, a beacon, a look, the echo host.
     Then I01. The next tick : the next of them, or none. A write that changes it asks for a tick
```

### Access point

`send(type, to, body)` appends a frame: type, the addresses of the receiver, of the access point and of the source, `sequence`, then `sequence` + 1 [P].
If there are 16 already, the frame is lost, with a note K2 and without a number. The first one arrives at t + us(200), each other one us(200) after the one
before it [G].

```text
A01  reset : station, known, joined, asked, sequence, arrival := 0, no frames, the echo host's reset. beacon := t + us(102400).
     look := t + us(100) with a cable
A02  a frame of the station with less than 24 bytes : nothing.  A beacon or a probe response : a note K3, nothing.
     No access point, another channel, or not to its address, nor a probe request to all : nothing
A03  from another address than station : station := it, known, joined, asked := 0
P01  probe request 0x40 : its name is empty or ssid : send(probe response 0x50, station, B02)                                    P
P02  authentication 0xB0, number 1 : known := algorithm 0. joined, asked := 0. send(0xB0, station, algorithm, 2, status 0, or 13)       P
P03  association 0x00, reassociation 0x20. Not known : send(0xC0, station, 6), the end.  Too short : nothing.
     status := 1 if the name is not ssid; 40 with element 48, note K4; else 0. joined := status = 0
     send(type + 0x10, station, 1, status, joined ? 0xC001 : 0, the elements 1 and 50)                                           P
P04  disassociation 0xA0 : joined := 0.  Deauthentication 0xC0 : known, joined := 0                                              P
P05  action 0xD0 : a note K5
P06  P01 with the name ssid, not an empty one, and not known : asked = 0 : asked := t.  Else t >= asked + us(1000000) : a note K4
D01  a data frame. Not joined : send(0xC0, station, 7).  Protected : a note K6.  0x08, 0x88 to the access point with the header
     AA AA 03 00 00 00 : an Ethernet frame of address 3, address 2 and what follows -> behind. The others : nothing              P
D02  an Ethernet frame from behind, joined, to station or a group : send(0x08, its destination, that header, its type and data)  P
     It comes from station's own address : first a note K7. It goes to the station all the same
B01  t >= beacon : beacon := t + us(102400). send(beacon 0x80, all, B02)                                                         P
B02  the time in us, 100, 1, the elements 0, 1, 3, 5, 50. Element 5 (TIM) is only in a beacon, and says that nothing waits        P
C01  t >= look : look := t + us(100). While fewer than 8 frames wait, or not joined : the next frame of the cable : D02
C02  a restore with a cable, and known : known, joined := 0, no frames, send(0xC0, station, 3) as if at look
```

### Notes

Each one is made once, on stderr. The model goes on without what it names.

| | |
|---|---|
| K1 | a frame was lost for want of a buffer |
| K2 | a frame was lost, as too many wait |
| K3 | the station wants to be an access point |
| K4 | the station looks for the network and does not join, or it wants WPA2 or WPA3: take the password out of the program |
| K5 | it asks for something of 802.11n or later |
| K6 | it sends encrypted frames |
| K7 | the network has a second computer with the station's address |

## 4. Test specifications

### As F says

| | What | Expected |
|---|---|---|
| F01 | each register, wrong accesses, reset, on both chips | kept, answered, refused |
| F02 | a frame in one and three pieces, on each channel, and from broken lists | the access point hears it, or not; one interrupt |
| F03 | a frame that comes: the 48 bytes, the descriptor, one after the other, a full list, a longer one linked later | N03 to N05, W02 |
| F04 | probe, authentication, association, each with what is refused; data before them; the ways to leave | P01 to P04, D01 |
| F05 | data both ways, with and without priority, to a group; an ARP request answered by the echo host | D01, D02 |
| F06 | each note | once |
| F07 | beacons for a second, other channel, receiver off | B01, N01 |
| F08 | the interrupt masked, cleared, opened | I01 |

### Goes on the same

Each script and the random runs, restored after each step, and at these moments: a frame is being sent; frames wait for the station; the list is full; authenticated,
not associated; an interrupt is high. With a cable a restore does C02 instead.

### Nothing too much, and broken values

As in [the README](README.md).

### With a program

In athrill-target-riscv for the ESP32-C3, in athrill-target-xtensa for the ESP32-S3: AtomVM joins, gets an address, and gets back what it sends by UDP and TCP, the same in each run and after a restore. It does not
join with another name, nor if it asks for a password.

## 5. Comparison with the code

X as in section 2.

### Guesses, and how a real chip decides

An ESP32-C3 or ESP32-S3 with a program that reads and writes these addresses, or that prints them after each step of the driver, beside an open access point.

| | Lines | Guess | On a chip |
|---|---|---|---|
| G1 | I01 | 0xC34 is the mask of 0xC3C. The driver writes 0, then a value with all bits of cause that it handles | clear bit 24 in it while frames come |
| G2 | R03 | a:0x50, a:0x4C bit 24, 0xD14 bit 0, and 0x60006174 bit 16 say that something is finished | read them before, during and after the start |
| G3 | W05 | a frame needs 200 us in each direction, whatever its length and rate | the time from 0xD08 to the interrupt, for several lengths |
| G4 | N04 | bit 28 says that the frame may be used. The model always sets it | print word 0 of frames to others and of broken ones |
| G5 | N05 | bit 24 of cause is a frame that came. Bit 14 leads to the same | count both with one and with many frames |
| G6 | N02 | a frame without a buffer is lost, and nothing tells | give the driver one buffer |
| G7 | Z01 | all registers are 0 after a reset | read them before the driver starts |
| G8 | T02 | only the queue of 0xD08 is used. In the records the driver took it for all frames | a program that sends with priorities |
| G9 | T03, N06 | what broken lists do | write one |
| G10 | N05, R04 | bit 31 of word 0 is cleared, and 0x90 has the whole address. The driver goes on in the same way if bit 31 stays, and if 0x90 has other bits above 19 | print both after a frame |
| G11 | W03 | a list given while frames come replaces the old one at once. In the records that is only at a start, when the driver also writes elsewhere | write 0x88 while frames come, and see where the next one goes |

### Simplifications

- Every frame that is sent succeeds. The failures (0xCA8, 0x1320, bits 8 and 19 of cause) never come, and nothing is sent again.
- Nobody else is on the air. The filters of the MAC are only kept.
- The access point gives frames at once to a station that sleeps. The records show that the driver does not fetch what waits, even if the
  beacon says so: how the chip tells it is not known.
- The clocks of the MAC, its sleep and its measurements of the radio are only kept.
- The rates that are offered change nothing. No 802.11n, so no joined frames.
- An access point per machine, so two chips do not meet yet: section 6.
- The reset of the chip resets the access point too.

## 6. Decisions

- **Without `athrill,ssid` nothing is found**, as in an empty place. A name by default would be a network that nobody asked for.
- **No password, by design.** The model is there to run a program, not to protect a network. A program sets an empty password; nothing else in it changes.
  A program that keeps its password finds the network again and again and never joins, and its driver does not say why to the access point. So
  the model takes a second search after a second as the sign, and says once what to do (K4). It can be wrong for a program that only looks.
- **With a cable a restore ends the connection.** Who was at the other end is not there any more. The driver joins again by itself, as after an access point
  was switched off. Without a cable nothing is cut.
- **The answers stay in the Devicetree and here, not in the plain boards.** Without `esp32c3-wifi.dtsi` or `esp32s3-wifi.dtsi` the radio is as before.
- **One model for both chips.** The records differ in the values of seven registers of the MAC, two of them addresses, and nothing that the model does depends on the others.
  Outside the MAC the ESP32-S3 has one more wait: SAR_TSENS_READY of its temperature sensor, which is in `esp32s3-wifi.dtsi`. Without the bit the
  interrupt watchdog resets the chip.
- **What comes later has a place.** Two chips in one network: each keeps its own access point, and the bus for Ethernet between machines joins what
  is behind them. This is not there.

## 7. How the records were made

1. Take `boards/esp32c3` or `boards/esp32s3` without the Wi-Fi node, and put an `athrill,register-block` at each address that is not mapped.
2. Let the target write down each access to 0x60005000 to 0x60006FFF, 0x6000E000, 0x6001C000 to 0x6001DFFF and 0x60033000 to 0x60035FFF: clock, address,
   read or write, value. In athrill-target-riscv and athrill-target-xtensa that is one place, the functions that pass a load or a store on to the devices.
3. Run a program that joins a network. Where it reads one address again and again, it waits. Let it read other values, one bit after the other, until it goes on.
4. Change one thing, run again, compare. All in this page marked R was found so: a descriptor's bits, the distance of the frame from the start of the
   buffer, each byte of N04, the bits of cause, the channel's formula by scanning with an access point on another channel.
5. Repeat without a change: the record has to be the same.
