# USB host of the BCM2835, with a keyboard and a pointer

Code: `src/models/bcm2835_usb.c`, `usb_input.c`. Documents: ST RM0410, sections 41.15 and 41.16, for the registers, which are those of the same
core; USB 2.0, chapters 8 and 9; HID 1.11, sections 6 and 7 and appendix B; HID Usage Tables. Tests: `tests/state/bcm2835_usb.c`,
`tests/test_bcm2835_usb.c`.

A transfer is done within the write that starts it. Only the number of the frame takes time. The keys come from a
[screen](st7586s.md) or a script, between two events of the CPU.

## 1. Parameters P

| Name | From | Meaning |
|---|---|---|
| `base` | `reg` | a window of 0x10000 bytes |
| `there` | `athrill,usb-input` | the device is at the port, at full speed |
| `rate` | the target | clocks in a second |
| events | CPU, input, runtime | read, write, key, pointer, tick, reset |

The descriptors of the device do not change: a keyboard at endpoint 1, 8 bytes, and an absolute pointer with three buttons and a wheel at
endpoint 2, 6 bytes, both looked at every 10 ms.

## 2. Hidden state X

### The host

| Name | Type | Meaning |
|---|---|---|
| `ahb`, `usb`, `fifo`, `mask` | bits | GAHBCFG 8:0, GUSBCFG, GRSTCTL 10:6, GINTMSK |
| `rx`, `np`, `periodic` | u16, u32, u32 | the sizes of the FIFOs, only kept |
| `cfg`, `interval`, `chmask`, `power` | u3, u16, u8, u2 | HCFG, HFIR, HAINTMSK, PCGCCTL |
| `sof` | bit | a frame began, and it was seen |
| `port` | bits | HPRT: 0 there, 1 plugged, 2 enabled, 3 enabled changed, 5 too much current, 7 suspended, 8 held in reset, 12 power, 17 full speed |
| `ch[i]` | i = 0..7 | HCCHAR, HCSPLT, HCINT, HCINTMSK, HCTSIZ, HCDMA |
| `start` | clock | when the frames began. Only while they run |
| `frame`, `first` | u64, u32 | the frames since then, as last seen, and the number of the first |
| `line` | bit | the interrupt line |
| `told` | 2 bits | the notes about slave mode and isochronous transfers were made |

### The device

| Name | Type | Meaning |
|---|---|---|
| `address`, `configured`, `protocol`, `leds` | u7, bit, bit, u5 | `protocol` is 0 for the one of a BIOS |
| `held[u]` | bit, u = 4..0xE7 | the keys that are pressed |
| `rq` | 6 bytes | type, request, value and index of the request under way |
| `gives`, `done`, `wants` | bit | it waits for the host to read data, to read the status, to send the byte of the LEDs |
| `sent`, `left` | number | of the data for the host. Only while it gives |
| `data` | 8 bytes | those of a small answer, or the byte of the LEDs |

For each of the two endpoints `h`:

| Name | Type | Meaning |
|---|---|---|
| `h.now` | 8 bytes | the last report |
| `h.queue` | up to 256 | reports that were not read, each with the bit `move` |
| `h.last`, `h.idle` | ms, u8 | when the last one was read, and after how many times 4 ms it is repeated |
| `h.halted` | bit | |

### Conditions

| | |
|---|---|
| C01 | `line` as A03 says |
| C02 | `interval` is not 0 |
| C03 | `start <= T` while the frames run |
| C04 | `port` bit 0 is `there` |
| C05 | at most one of `gives`, `done`, `wants` |
| C06 | `sent + left` is at most the size of what is given |
| C07 | `address` is below 128 |

### What F needs in addition

The guest's memory.

## 3. F

`at` is the offset, `v` the value, `T` the clock, `ms` the milliseconds of T, rounded down. The frames run if `port` has bit 2 without 7 and 8.
`phy` is 48 MHz if `cfg` 1:0 is 1, else 60 MHz.

```text
Z01  reset : Z02, D01, A03
Z02  the core : all 0, but rx := 1024, np := 1024 << 16 | 1024, periodic := 2048 << 16 | 2048, interval := 60000, port := 0x20003 if there. line and told stay
A01  not 4 bytes, or not at a multiple : return -1
A02  before each access, while the frames run : n := (T - start) phy / rate / interval, rounded down. If n is not frame : frame := n, sof := 1
A03  line := ahb bit 0 and any of R03 and mask. -> the line if it changed
R01  000 0x40000, 040 0x4F54280A, 048 0x228DDD50, 04C 0x100000E8, 050 0x1FF00020. What has no meaning 0. The others as kept
R02  010 bit 31 and fifo. 02C and 410 : 8 places, and the size of np or periodic
R03  014 0x04000021, sof as bit 3, bit 24 if port has any of bits 1, 3, 5, bit 25 if any of 414 and chmask. 414 : the channels with any of HCINT and HCINTMSK
R04  408 the clocks of phy left in this frame << 16, and first + frame modulo 0x4000. 0x3FFF if they do not run
R05  500 + 20 i : the registers of channel i
W01  the kept ones, only the bits above. mask without bit 0
W02  010 with bit 0 : Z02
W03  else fifo. With bit 2 the frames begin at T with 0
W04  014 : sof := 0 if v has bit 3
W05  another cfg : the frames begin at T with first + frame
W06  another interval, not 0 : the same
P01  440 : bits 1, 3, 5 := 0 where v has 1. Bits 7, 8, 12 := v
P02  bit 2 := 0 if v has bit 2 or 8, or not 12. Bit 7 := 0 if v has bit 6
P03  the reset ends, with power and a device : D01, bit 2 := 1
P04  bit 2 has changed : bit 3 := 1. The frames run again : they begin at T with 0
C01  a write to a channel. HCCHAR without bit 16, HCSPLT 31 and 16:0, HCINTMSK 10:0. HCINT := HCINT without v
C02  HCCHAR with bit 30 : T10 without a reason
C03  else with bit 31 : T01 to T09
T01  ahb without bit 5 : T10 with 0x80, and a note
T02  isochronous : the same
T03  the frames do not run, another address, a packet size of 0 or no packets : T10 with 0x80
T04  IN : D06, D07 or H05 with room for what is left, at most a packet. -> the memory at HCDMA 29:0
T05  the memory is not there : T10 with 4
T06  else the memory is read. SETUP of 8 bytes to endpoint 0 of a control channel : D02
T07  another PID : D12 or H02. HCINT gets 0x20 if it was taken, also with T06
T08  the device has nothing : T10 with 0x10. It cannot : T10 with 8
T09  HCDMA += bytes, HCTSIZ : bytes and one packet less, the next PID. The next packet if this one was full and both are not 0, else T10 with 1
T10  the channel stops : HCCHAR without 31 and 30, HCINT gets 2 and the reason
U01  tick while the frames run, mask has bit 3 and ahb bit 0 : A02, A03. The next one when a frame begins
U02  else no next one
D01  the device is reset : all 0, protocol := 1, the keyboard's idle := 125. What is held is forgotten
D02  SETUP : rq := the packet. gives, done, wants := 0. Always taken
D03  it cannot do it : nothing more. The next packet is refused
D04  GET_DESCRIPTOR : the device's 18 bytes, the configuration's 59, a report's description or its 9 bytes of HID
D05  GET_STATUS, GET_CONFIGURATION, GET_INTERFACE : 2 bytes or 1, all 0 but whether an endpoint is halted, or configured
D06  gives : -> the next bytes, at most left
D07  done : an empty packet. Only now the request has its effect
D08  SET_ADDRESS : address := value, configured := 0
D09  SET_CONFIGURATION : configured := value, no endpoint is halted
D10  SET_FEATURE, CLEAR_FEATURE, SET_INTERFACE : h.halted := 1, 0, 0
D11  nothing is asked, the endpoint is not there, is halted, not configured, or has less room than a report : it cannot
D12  gives, and an empty packet comes : gives := 0
H01  configured, the requests of HID : GET_REPORT, GET_IDLE, GET_PROTOCOL give h.now or leds, h.idle, protocol
H02  SET_REPORT of the keyboard : a byte comes, then leds := its bits 4:0
H03  SET_IDLE : h.idle := value 15:8, h.last := ms
H04  SET_PROTOCOL : protocol := value
H05  endpoint 1 or 2 : the first of h.queue leaves, h.last := ms
H06  none, but idle has passed since h.last, or the keyboard has the protocol of a BIOS : h.now, h.last := ms
H07  else it has nothing
K01  no key has this number : nothing
K02  a key : held, then a report : the bits of E0 to E7, 0, and up to 6 others by their numbers. More than 6 : six times 1
K03  a report other than h.now : h.now := it, and it is queued
K04  the queue is full : the newest one is replaced
K05  the pointer : buttons 2:0, x and y within 0..32767, the wheel within -127..127, which is 0 again in h.now
K06  only moved, and so was the newest in the queue : it replaces that one
```

## 4. Test specifications

### As F says

| | What | Expected |
|---|---|---|
| F01 | the registers, wrong accesses, the reset of the core | R01 to R03, W01 to W04 |
| F02 | the port is switched on, suspended and off, frames of two lengths | their numbers, an interrupt for each |
| F03 | a new device is asked for its descriptors, gets an address and is configured | at the old address until the end |
| F04 | keys, one after the other, and seven at once | each state is seen, then nothing |
| F05 | the pointer | only the last place, but each click and each step of the wheel |
| F06 | the LEDs, idle, protocol, a halted endpoint | H02 to H07, D10 |
| F07 | what it cannot do | refused at the next packet |
| F08 | no memory, no DMA, isochronous, wrong sizes | T01 to T05 |
| F09 | more reports than the queue holds | the last state arrives |
| F10 | no device | |

### Goes on the same

Each script and the random runs, restored after each step and at these moments. The test keeps the guest's memory.

| | |
|---|---|
| S01, S10 | within a frame, also with another first number |
| S02 | half of an answer was read |
| S03, S04, S05 | a new address waits for the status, a byte of the LEDs is expected, or waits for the status |
| S06, S07 | reports wait at both endpoints, and a key is held |
| S08, S12 | the port is suspended, or in reset |
| S09 | an endpoint is halted |
| S11 | a channel asks for the CPU |

### Nothing too much, and broken values

Without any one of the values of X but `told`, some run goes on differently. 2000 states with broken values do no harm.

## 5. Comparison with the code

`Core` is X of the host, `UsbInput` and `Hid` that of the device. `reply` follows from the request. `head` is only the place of the queue.

### Existing bugs

None was found.

### Open

| | Place | |
|---|---|---|
| O1 | T05 | A report that does not reach the memory is lost |
| O2 | D01 | A key that is held while the port is reset is seen as pressed only with its next change |
