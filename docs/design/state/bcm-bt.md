# Bluetooth chips of the Raspberry Pi Zero 2 W and Raspberry Pi 5

Code: `src/models/bcm_bt.c`, `bt_radio.c`, `bcm_bt_patch.c`, `h4.c`, `hci.c`, `hci_le.c`, `le_link.c`, `le_connection.c`. What the chip can do and the frames on the
air are in [bluetooth.md](../../bluetooth.md). Tests of the state: `tests/state/bcm_bt.c`, with F in `bcm_bt_formula.h`.

The layers, from the UART to the air: bytes; packets of the host; commands and events; advertising, scans and the way into a connection; one connection.
Nothing is outside of the machine: the radio is a bus between machines ([device-bus.md](device-bus.md)), or there is none.

## 1. Parameters P

| Name | From | Meaning |
|---|---|---|
| `chip` | `athrill,chip` | 43430 by default, or 43455. Other numbers prevent creation |
| `own` | `local-bd-address` | the address, 02:00:00:00:00:01 without it |
| `hz` | the target | clocks in a second. *usec(n)* are the clocks of n us, rounded up |
| `bus` | the board | there is a radio bus |
| events | UART, GPIO, bus, runtime | a byte and its speed, RTS, the power line, a frame and when it started, tick, reset |

The chip number selects the reset name and three answers. Read Local Version returns eight bytes in the order shown,
in hexadecimal. The rest of the answers to 0xfc79 and 0xfc6e is zero.

| Chip | Reset name | Read Local Version | First byte of 0xfc79 | First byte of 0xfc6e |
|---|---|---|---|---|
| 43430 | BCM43430A1 | 06 00 10 06 0f 00 09 22 | 42 | 00 |
| 43455 | BCM4345C0 | 07 00 00 07 0f 00 19 61 | 6b | 2f |

## 2. Hidden state X

### UART and packets

| Name | Type | Meaning |
|---|---|---|
| `on` | bit | the power line |
| `ready` | clock | when the chip takes bytes, 1 ms after the power. 0: it does |
| `byte_at` | clock | the end of the byte that is on its way to the host. 0: none |
| `air` | clock | the end of the last frame of this radio |
| `baud`, `next_baud` | u32 | the speed, and the one after the reply. 0: the same |
| `in`, `used`, `needed` | bytes, u32 | a packet of the host that is not complete. Bytes after the 259th are only counted |
| `out`, `count` | bytes, u32 | what waits for the host, the first one first |
| `loading`, `bytes`, `records`, `first`, `end` | | a patch that is not complete: how much was written and where |

### Settings of the host

| Name | Type | Meaning |
|---|---|---|
| `name`, `class`, `le_host`, `page`, `accept`, `iac`, `activity`, `scan_on`, `page_type` | bytes | given back |
| `mask`, `le_mask` | u64 | the events that the host wants |
| `random` | 6 bytes | the second address |
| `rand_state` | u32 | the next LE Rand starts here |

### The air

| Name | Type | Meaning |
|---|---|---|
| `adv` | | interval, type, kind of its address, channels, both data, on. While it is on: the clock of the next event, and the random number |
| `scan` | | interval, window, active, kind of its address, on. While it is on: since when, `once`. With `once`: the number of reports and the last 32 |
| `wish` | | the number of connections so far, cancelled, on. While it is on: interval, window, since when, kind of its address, the peer, the timing |

### The connection

| Name | Type | Meaning |
|---|---|---|
| `open`, `role`, `access` | bit, u8, u32 | central 0 or peripheral 1, and its number on the air |
| `timing` | u16 | interval and timeout |
| `base`, `base_event`, `event`, `anchor` | clocks, u16 | the next event and its clock, counted from another one |
| `heard`, `heard_at` | bit, clock | the peer, and when |
| `q`, `first`, `next`, `end` | packets, u8 | first to next were sent and not acknowledged, next to end wait |
| `silent`, `expected` | u8 | events without an acknowledgement, and the number of the peer's next packet |
| `ending`, `ended` | bit, u8 | the host asked for the end; the peer ended it, for this reason |
| `version`, `features` | | sent, asked by the host, known, and then the status and the value |
| `changing`, `instant`, `change` | bit, u16 | another timing, and the event at which it begins |

### Conditions

| | |
|---|---|
| C01 | a packet that is not complete has fewer bytes than it needs |
| C02 | without power nothing waits |
| C03 | a byte is on its way only if there is one |
| C04 | the window of a scan is not longer than its interval. The scan interval is nonzero, as is the search interval while looking for a peer |
| C05 | no connection, and no advertising for one, while the chip looks for a peer |
| C06 | no advertising for a connection while there is one |
| C07 | the host's wish for the end is not forgotten before the end |

### Worked out

CTS: what the chip says last. The UART keeps it, and so it keeps the speed and RTS. The place in the buffer: a restore begins at 0.

## 3. F

`T` is the clock. *Say* puts an event for the host into `out` (H09, H10), *send* puts a frame on the air: it starts at T or at `air`, whichever is later,
and `air` becomes its end.

```text
Z01  power, on or off, and reset (off) : X := 0, Z02, baud := 115200, CTS off, the radio listens only with power. On : ready := T + 1 ms
Z02  HCI_Reset : the name, the masks, the timeouts and the timing of the air as after power. No advertising, scan or connection
U01  tick, at ready : ready := 0, CTS on
U02  tick, at byte_at : the first byte of out -> UART. byte_at := 0
U03  something in out, RTS on, no byte_at : byte_at := T + 10 bits of baud, rounded up
U04  out is empty after U02 : baud := next_baud if there is one, CTS on
H01  a byte without power or before ready is lost
H02  a byte at another speed (more than 1/50 away) is lost, and so is the packet that it belongs to
H03  the first byte is 1 to 5. Others are lost
H04  a byte is added. With the header the size is known
H05  a whole command : C01 to C05, then Command Complete, or Command Status for those that end with an event. CTS off if out grew
H06  a command without room for a reply is lost
H07  data : L03
H08  other packets, and data of more than 259 bytes, are read and lost
H09  an event or data for the host : added to out if there is room. Two replies fit after it, and 1024 bytes more if it may be lost
H10  not an event that mask forbids. It cannot forbid 0E, 0F and 13
C01  the speed : 9600 to 3000000, after this reply
C02  a patch begins
C03  bytes of a patch, inside of 0x200000-0x23ffff, or of 0xd0000-0xdffff with chip 43455. They are not kept
C04  its end : the entry is inside of it, or FFFFFFFF. baud := 115200 after this reply
C05  the other commands : R01 to R05, E01 to E16
R01  write a setting of the right size and value
R02  read it
R03  HCI_Reset : Z02
R04  constants : the version, the commands, the features, the buffers, the address
R05  unknown : status 1
E01  a command of LE, of the right size
E02  random address : not while something is on
E03  advertising parameters : not while it is on
E04  the data of the advertising, and of its scan response
E05  scan parameters : not while it is on
E06  connect : wish on, since T. Not with a connection, or with advertising that may become one
E07  cancel : wish off, cancelled
E08  constants : buffers, LE features 08 followed by seven zeros, states
E09  advertising on or off. On : the next event is now, and the random number begins with the address
E10  scan on or off. On : since T, unless it was on, and nothing was told
E11  the commands for a connection : status 2 without it
E12  its end : ending. What was not sent is given up, then LL_TERMINATE_IND
E13  the version of the peer : L02 unless it is known or was sent
E14  the features of the peer : L02 unless known or sent. The central sends LL_FEATURE_REQ, the peripheral LL_PERIPHERAL_FEATURE_REQ, both with E08 features
E15  another timing : only the central. It begins 20 events later
E16  LE Rand : advance rand_state twice and give the two words, low byte first
A01  tick, an advertising event is due : a frame for each channel
A02  the next one : after the interval and 0 to 10 ms, from the random number
A03  a frame of an advertiser
A04  it is heard if it started within the window, and on the channel of this interval
A05  say a report
A06  not again with once, as long as it is one of the last 32
A07  an active scan : the scan response, as another report
A08  the peer that wish looks for : send the request, L01 as central, first event 6.25 ms after its end. The access address comes from
     both addresses and the number of the connection
A09  a request for this advertiser : no advertising, L01 as peripheral
A10  other frames are lost
L01  a connection opens : all of it 0 but role, access, timing, and base = anchor := the first event. Say it
L02  a packet is added to q, if there are fewer than 16
L03  data of the host : up to 27 bytes, up to 8 packets, not when ending
L04  tick, before anchor : nothing. The answers of L24 come at any tick
L05  after 6 events without the peer : the end, 3E
L06  the peer was not heard for the timeout : the end, 08, or 16 when ending
L07  at instant : timing := change, base := anchor. Say it
L08  send a frame : event, expected, and the packet at next, if there is one. next + 1
L09  after 4 events without an acknowledgement : next := first
L10  the peer ended it : after this frame, the end for its reason
L11  event + 1, anchor := base and the intervals since base_event. After 8000 events base moves on
L12  a frame of another connection : nothing
L13  a frame that acknowledges what was not sent is lost
L14  first goes to the number that the peer expects. Say how many packets of data
L15  if one was LL_TERMINATE_IND : the end, 16
L16  data with the number expected : to the host, if there is room, else the peer sends it again
L17  LL Control with this number : L18 to L23, if q has room
L18  a feature request from the right role : LL_FEATURE_RSP with the first byte AND 08 and seven zeros. A reply to our request makes the features known
L19  the version of the peer : known, and the answer unless it was sent
L20  a new timing, for a peripheral : changing, or the end with 28 if instant is over
L21  LL_TERMINATE_IND : ended
L22  LL_UNKNOWN_RSP or LL_REJECT_EXT_IND for the pending version or this role's feature request : known, with status 1A
L23  other requests, including a feature request from the wrong role : LL_UNKNOWN_RSP
L24  what the host asked for is known : say it
T01  the next tick : the earliest of byte_at (or ready), advertising, anchor
```

## 4. Test specifications

### As F says

| | What |
|---|---|
| F01 | power, bytes that are lost, the speed, RTS, reset |
| F02 | patches: complete, wrong ones, the speed afterwards |
| F03 | each setting, constants, packets that are not supported |
| F04 | advertising of all kinds |
| F05 | scans: window, channels, reports that were told, more than 32 of them |
| F06 | a peripheral: data, questions, another timing, the peer's end |
| F07 | a central: it finds the peer, asks, changes the timing, ends; cancelled |
| F08 | nobody there, a peer that goes away, packets again |
| F09 | no room in the connection, an instant that is over |
| F10 | the host does not read |
| F11 | unknown version and features for a central, rejected feature request for a peripheral |
| BCM4345C0 | reset, then read the local version, 0xfc79 and the local name, and a patch in both ranges. Restore during each answer |

### Goes on the same

Each script and the random runs, restored after each step and at these moments.

| | |
|---|---|
| S01 | before the chip is ready |
| S02 | a packet of the host has come in part |
| S03 | a patch in part |
| S04 | a byte on its way, and a new speed after the reply |
| S05 | a frame of the advertiser is on the air |
| S06, S07 | a scan that told some, and more than it remembers |
| S08, S09 | the chip looks for a peer, and that was cancelled |
| S10 | packets that were sent and others that wait |
| S11 | another timing was agreed |
| S12, S13 | the end was asked for by the host, and by the peer |
| S14 | the host waits for an answer of the peer |

Two machines with a radio bus: [device-bus.md](device-bus.md).

### Nothing too much, and broken values

Without any one of the values of X some run goes on differently. 2000 states with broken values do no harm.

## 5. Comparison with the code

`Chip`, `H4`, `BcmPatch`, `Hci`, `LeLink`, `LeConnection`: as in section 2, with longer names.
The board supplies `Hci.identity` at creation. The current name is saved because the host can change it.

Not saved, as nobody reads them: the RAM of the patch and that it was launched, the peer's address and the latency once a connection is open. The counters
of lost frames and the note about the speed are only for a person.

### Decisions

| | |
|---|---|
| E1 | A connection goes on. Both ends are machines that are saved together with the bus, so nobody missed anything |
| E2 | The UART saves the speed and RTS, that are its own |
| E3 | For BCM4345C0 the name, revision 0, the LMP subversion 0x6119 and the first bytes of 0xfc79 and 0xfc6e are those that Linux 6.18.65 read on a Raspberry Pi 5 Model B Rev 1.0 before it loaded the firmware. The HCI version 7 is assumed. After the firmware the real chip gives the name and the revision of that firmware; the model does not run it and stays with those of the ROM |
| E4 | State version 2 adds `rand_state`. Reset seeds it from the six bytes of the public address in HCI order, starting at 2166136261, XORing each byte and multiplying by 16777619, then setting bit 0. Each step XORs the word with itself shifted left 13, right 17 and left 5 in turn, modulo 2^32. Advertising uses its own word |

### Existing bugs

None was found.
