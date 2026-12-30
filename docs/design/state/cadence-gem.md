# Ethernet MAC Cadence GEM, with a PHY

Code: `src/models/cadence_gem.c`, `ethernet_phy.c`. The cable is `ethernet_link.c`, a bus [between machines](device-bus.md). Tests:
`tests/state/cadence_gem.c`, `tests/test_cadence_gem.c`.

A GEM is in many processor chips, among them the Raspberry Pi 5's RP1. This model knows nothing of the chip around it: it has one window of
registers, one interrupt line, and gives addresses of memory to its target as the driver wrote them.

Sources, read on the web on 2026-12-30:

| Short | What | For |
|---|---|---|
| UG1087 | AMD, *Zynq UltraScale+ Devices Register Reference*, module GEM | registers, their reset values, interrupts |
| UG585 | AMD, *Zynq 7000 SoC Technical Reference Manual*, chapter Gigabit Ethernet Controller | descriptors, filter, what the DMA does |
| cad | OpenBSD `sys/dev/fdt/if_cad.c` (ISC) | descriptors with 64-bit addresses, design configuration, queues |
| cgem | FreeBSD `sys/dev/cadence/if_cgem.c`, `if_cgem_hw.h` (BSD-2-Clause) | the same, counters |
| mii | OpenBSD `sys/dev/mii/mii.h`, `miidevs`, `brgphyreg.h` (BSD) | registers of the PHY |
| log | start-up messages of Raspberry Pi 5 and CM5 on a kernel mailing list and a user's page | revision 0x00070109, names of the PHY |

What none of them says is marked *assumed*, and listed in section 5.

## 1. Parameters P

| Name | From | Meaning |
|---|---|---|
| `way` | the configuration | a bus; else a cable, with `DEVICE_CONFIG_ETHERNET_TCP_PORT`; else none |
| `every` | the target's rate | clocks of 100 us, rounded down, at least 1 |
| `speed` | the bus | bits in a second |
| `phy`, `id` | `athrill,phy-address`, `athrill,phy-id` | the PHY's number on MDIO (1), and its registers 2 and 3 (0x600D84A2) |
| events | CPU, bus, runtime | read, write, a frame of the bus, tick, reset |

## 2. Hidden state X

| Name | Type | Meaning |
|---|---|---|
| `ctl`, `cfg`, `dma` | u32 | 0x00 without the bits that clear themselves, 0x04, 0x10 |
| `txs`, `rxs` | 9 and 4 bits | 0x14, 0x20 |
| `bits`, `mask` | 30 bits | 0x24, 0x30 |
| `man` | u32 | 0x34 |
| `rxbase`, `txbase` | u32, 2 each | 0x18 and 0x4D4, 0x1C and 0x4C8, as written |
| `rxn`, `txn` | u32 | the descriptor that is next, counted from the base |
| `hash` | 64 bits | 0x80, 0x84 |
| `mac` | 4 times 48 bits and a bit | 0x88 to 0xA4, and whether the address is in use |
| `kept` | 6 u32 | registers without an effect: 0x0C, 0x3C, 0x40, 0x44, 0x48, 0x54 |
| `sent`, `came` | u32, u64 each | frames and bytes, both ways |
| `short` | u32 | frames for which there was no buffer |
| `held` | 0..1518 bytes | a frame that waits for a buffer |
| `poll` | u64 | the next look at the cable. No meaning without one |
| `high` | bit | the interrupt line, as driven last |
| `noted` | bit | the note about something that is not there was made. It stays over a reset |
| `reg` | 32 u16 | the PHY's registers, as written |
| `aux`, `auxn` | 8 u16, 0..7 | behind its register 0x18, and which is read |
| `shadow`, `shadown` | 32 times 10 bits, 0..31 | behind 0x1C |
| `cable` | bit | there is somebody at the other end, as the PHY knows it |
| `broke` | bit | the link was lost, and register 1 was not read since |

### Conditions

| | |
|---|---|
| C01 | `high` is that `bits` is not 0 |
| C02 | `held` is empty, or from 60 to 1518 bytes and `ctl` receives |
| C03 | `poll` is not later than `every` from now |
| C04 | without a cable `cable` is that there is a bus, and `held` is empty |

### What F needs in addition

The descriptors and the frames are in the guest's memory. The frames in the cable are the host's, and whether somebody is at its other end.
A frame that the driver has written only half is only in the guest's memory: the first descriptor of it still belongs to the driver.

## 3. F

`t` is the clock, `w` a word written. A descriptor is 8 bytes, or 16 with `dma` bit 30: two words, and behind them the upper half of the
address. Number `n` is at base + n * its size. `up` is the PHY's link, line L01.

```text
Z01  reset : ctl, cfg, ... as UG1087 : cfg = 0x280000, dma = 0x20784, mask = 0x3FFFFFFF, kept = 0, 0xFFFF, 0xFFF, 0xFFF, 0x3FFF, 0x101. The others 0
Z02  the PHY : Y01. poll := 0, held is empty, cable as before. The line is told
A01  an access that is not 4 bytes at a multiple of 4, or outside the window : refused
A02  read a register of X : as kept. 0x18, 0x1C : the lower half of the address of number rxn, txn
A03  read 0x08 : 4, the PHY has answered
A04  read 0xFC : 0x00070109. 0x280 : 0x0450011D, 0x284 : 0x73013FFF, 0x290 : 0x402F2644, 0x294 : 0x00800000 : one queue, 64-bit addresses
A05  read another one : 0
A06  read a counter : it, then 0. 0x100 and 0x150 the lower 32 bits of the bytes, 0x104 and 0x154 the 16 above. 0x108, 0x158, 0x1A0
W01  write 0x00 : bits 5, 6, 9 to 12, 17, 18 are not kept. Bit 5 : the counters := 0
W02  without bit 3 : txn := 0. Without bit 2, or with bit 18 : held is empty
W03  on a bus : bit 2 changes -> the bus is told
W04  bits 9 and 3 : T01
W05  write 0x04, 0x10, 0x80, 0x84, 0x4C8, 0x4D4 or one of kept : it is kept
W06  write 0x14, 0x20, 0x24 : 0 where w has 1. I02
W07  write 0x28, 0x2C : mask 0, or 1, where w has 1. The mask alone changes nothing in bits
W08  write 0x1C : txbase := w without bits 1:0, txn := 0
W09  write 0x18 : the same for rx, but nothing while ctl bit 2 receives
W10  write 0x88 + 8 i : the lower half, and the address is out of use. 0x8C + 8 i : the upper half, and it is in use
W11  dma bits 11, 28, 29 are not there : a note, once
W12  write another one : nothing
M01  write 0x34 : man := w. The answer is there at once, I01 with bit 0
M02  ctl bit 4, a frame of clause 22 (bit 30) that reads (29:28 = 2) : man 15:0 := the register, line Y02 on. 0xFFFF without a PHY of that number
M03  the same, that writes (1) : the PHY's register
M04  any other frame, but for one that writes (clause 45 : 0 and 1) : man 15:0 := 0xFFFF. Without ctl bit 4 nobody hears a frame
T01  from number txn on, one frame after the other
T02  the first descriptor has bit 31 : txs bit 0, I01 with bit 3, and the end
T03  the frame is the bytes of all of them up to the one with bit 15. After one with bit 30 comes number 0
T04  another one has bit 31, or there are more than 128 : txs bit 4, I01 with bit 6, and the end. txn stays at the first
T05  memory that is not there : txs bit 8, I01 with bit 11, and the end. txn stays
T06  bit 16 of the first is clear : 0 up to 60 bytes. Else its last 4 bytes are the check sequence and go
T07  to the cable or the bus, if up, from 14 to 1518 bytes. The others go nowhere
T08  the first one's word 1 : bit 31 := 1, bits 29, 27, 26, 22:20 := 0. txn := the number behind the frame
T09  sent + 1, its bytes + the frame + 4. txs bit 5, I01 with bit 7
T10  on a bus from t on, for 24 + the frame's bytes at speed, rounded up
R01  a frame comes : 0 up to 60 bytes. Without up it is lost
R02  longer than 1514, or 1532 with cfg bit 8 : lost, but not with cfg bit 3
R03  to all : taken without cfg bit 5, its mark is bit 31
R04  to a mac in use : bit 27, and bits 26:25 its number, the highest if several fit
R05  to a group with cfg bit 6, else with bit 7, and hash has the bit : 30, or 29. The number has 6 bits, k is the XOR of the bits k + 6 j of the address, the first received is 0
R06  none of these : lost, but not with cfg bit 4
R07  4 bytes of check sequence follow without cfg bit 17
R08  it goes to numbers rxn on, each with dma 23:16 * 64 bytes (0 is 1), the first behind cfg 15:14 bytes. After one with bit 1 comes number 0
R09  one of these has bit 0 : nothing is written. rxs bit 0, I01 with bit 2, short + 1
R10  each one's word 1 : bit 14 in the first. In the last also bit 15, the mark, and in 12:0 the length. Then bit 0 of word 0
R11  came + 1, its bytes + the frame + 4. rxs bit 1, I01 with bit 1. rxn := the number behind it
R12  memory that is not there : rxs bit 3, I01 with bit 11. The frame is lost, rxn stays
P01  tick without a cable : no next one
P02  t >= poll : poll := t + every, then L02, P03 to P05. The next tick is at poll
P03  ctl does not receive : all frames of the cable are lost
P04  held first, then one frame of the cable after the other, R01 on
P05  R09 : held := the frame, and the others wait in the cable. It is told and counted once. With dma bit 24 it is lost instead
B01  a frame of the bus, ctl receives : R01 on. R09 : it is lost
B02  else : it is lost
I01  bits that mask does not have go into bits. I02
I02  high := bits is not 0. -> the line if it changed. If it did in a write, the processor's batch ends after it
Y01  the PHY's registers : reg 0 = 0x1140, 4 = 0x01E1, 9 = 0x0300. The others, aux and shadow 0. broke := 0
Y02  read 1 : 0x7949, with up 0x20, and 0x04 if not broke. Then broke := 0
Y03  read 2, 3 : id. 15 : 0x3000. With up 5 : 0x41E1, 6 : 1, 10 : 0x3800, 25 : 0xE014 and the way in 10:8. Else 0
Y04  read 24 : aux number auxn, and that number in 2:0. 28 : shadow number shadown, and that number in 14:10
Y05  read another one : reg
Y06  write 0 : bit 15 is Y01. Bits 15 and 9 are not kept. Bit 9 : broke, if up
Y07  write 24 : 2:0 = 7 without bit 15 : auxn := 14:12. Else aux number 2:0 := 14:3
Y08  write 28 : shadown := 14:10, with bit 15 shadow of it := 9:0
Y09  write 1, 2, 3, 5, 6, 10, 14, 15, 17 to 21, 25, 26 : nothing. Another : reg
L01  up : cable, reg 0 without 11 and 10, and a way. With reg 0 bit 12 the best of 7 (9.9), 5 (4.8), 3 (4.7), 2 (4.6), 1 (4.5), else as reg 0 6, 13 and 8 say
L02  cable := somebody is at the other end
L03  up was, and is no more : broke := 1
```

## 4. Test specifications

### As F says

| | What | Expected |
|---|---|---|
| F01 | after reset | the values of UG1087 |
| F02 | each kind of register, wrong accesses | kept, cleared, refused |
| F03 | the PHY is found, asked and set, with and without a cable | as mii |
| F04 | sent in one and three pieces, short, with its check sequence, over the end of the ring | the cable has the frame, one interrupt each |
| F05 | sent : a piece that is not ready, no end, memory that is not there | it stops at the first piece and goes on from it |
| F06 | received into one and into several buffers, behind 2 bytes, with check sequence | the marks of first and last, the length |
| F07 | each filter | the frames that pass, and their mark |
| F08 | no buffer | the frame waits, is told once, and comes with the next look after there is one |
| F09 | the interrupt is masked, cleared, opened | the line |
| F10 | a bus | the length on the line, a frame at once, one lost |
| F11, F12 | no cable, a slow clock | |
| F13 | 32-bit addresses | descriptors of 8 bytes |

### Goes on the same

Each script and the random runs, restored after each step and at these moments. The test keeps the guest's memory and the cable.

| | |
|---|---|
| S01 | a frame is held, and others wait in the cable |
| S02 | only the first pieces of a frame to send are written |
| S03 | sending stopped in the middle of a frame |
| S04 | frames to send are ready, the start did not come yet |
| S05 | a received frame, its interrupt not cleared |
| S06 | the rings have gone round |
| S07 | the cable has changed, the PHY does not know it yet |
| S08 | the link was lost and is back, register 1 was not read |
| S09 | a register behind 0x18 or 0x1C of the PHY is chosen, and not read yet |

### Nothing too much, and broken values

Without any one of the values of X but `noted`, some run goes on differently. 2000 states with broken values do no harm.

## 5. Comparison with the code

`CadenceGem`: X as in section 2, under the names of `cadence_gem_fields`. `frame` is only used within a call, `phy_address` and `phy.id` are P.

### Open

| | Lines | Question and choice |
|---|---|---|
| O1 | A04 | The design configuration of the RP1 is not known. F: that of UG1087 without what is not there (PCS, time stamps, packet buffers, a second queue), and with bit 23 of 0x294. The revision is from the logs |
| O2 | T04 | Whether the first descriptor is written back. UG585 says that a restart begins with it. F: it is not touched |
| O3 | T09, R11 | Whether the bytes counted include the check sequence. F: they do |
| O4 | R03, R04, R05 | Which marks come together. F: only that of all for a frame to all, else both of an address and of the hash |
| O5 | R12, T05 | What the real one does after a failed access. F: sending stops, receiving goes on with the next frame |
| O6 | Y01 | The values behind 0x18 and 0x1C after a reset, and the last digit of `id`. F: 0, and 2 |
| O7 | W02 | Whether switching off the receiver drops a frame that waits. UG1087 says that it clears the pipeline. F: yes |

### Simplifications

- Sending, receiving and MDIO take no time. `txs` bit 3 is always 0. On a bus a frame takes its time on the line.
- One queue. The driver sees that others are not there.
- No checksums by the device: the design configuration says that there are no packet buffers, and then a GEM has none. No time stamps, pause frames, wake-up, VLAN marks, jumbo frames over 1518 bytes, loopback, half duplex, frames of clause 45.
- A frame that waits for a buffer is looked at every 100 us. In UG585 the next frame causes that. Only one is held, the others wait in the cable, as if the packet buffer had room.
- The other end offers all speeds and full duplex, without pause. The speed set in `cfg` is not compared with it.
- The PHY's reset line and its interrupt are not connected. What is behind its registers 0x15 and 0x17 is not there: 0x15 is always 0.
- Of the counters only those of A06 count.

## 6. Decisions

The cable is outside, as that of the [virtio card](virtio-net.md). A restore opens the port again and waits for a new client. The driver learns that
when it asks the PHY. Frames that waited in the cable are lost, one that is held is not.
