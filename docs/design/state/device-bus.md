# The buses between machines

Code: `src/bus/device_bus.cpp`. It carries what devices of different machines send to each other: serial lines, Ethernet, CAN and radio.

Sources: the rules DB-01 to DB-47 in [device-bus.md](../../device-bus.md). They are the specification. This page only gives them the form of the
other parts, and says what is state. Numbers below have the prefix `ADV-DEVICE-BUS-`.

One part has all buses of the run. There is one X for each bus, and in it one for each port.

## 1. Parameters P

| Name | From | Meaning |
|---|---|---|
| `kind`, `cycle`, `delay` | configuration | of the bus |
| ports | device trees, order of the machines | their numbers |
| events | devices, host | submit, cancel, state, reset, close, next, take; and work at a boundary, when all machines wait |

A run without a common time is not saved, so DB-30 and DB-31 are not here.

## 2. Hidden state X

| Name | In the code | Type | Meaning |
|---|---|---|---|
| `worked` | `worked` | time | up to where the bus has decided |
| `can_free` | `can_free` | time | CAN: the end of the last frame of all ports |
| `address` | `addresses` | list | Ethernet: a MAC address and the port that sent from it last, in the order of the addresses |

For each port:

| Name | In the code | Type | Meaning |
|---|---|---|---|
| `requests` | `requests` | list | booked and not started: number, from, length, frame |
| `notices` | `notices` | list | told and not applied yet: kind, time, value |
| `events` | `events` | list | for the device: kind, time, start, end, sender, request, and with a reception the frame |
| `next` | `next_request` | number | of the next request |
| `life` | `life_start` | number | the first request since the last reset |
| `reset_at` | `last_reset` | time | of the last reset |
| `state` | `state` | 2 bits | receives, acknowledges: as applied, not as told |
| `closed` | `closed` | bit | the machine has ended |
| `line_free` | `line_free` | time | the end of the port's last frame |
| `count` | `count` | 11 numbers | for the report at the end. Nothing else depends on them |

A frame on the line has no place of its own: its end is in `line_free` or `can_free`, and what follows from it is in `events` already (DB-14, DB-22).

### Conditions of X

| | |
|---|---|
| C01 | `worked` is a boundary of the cycle, and not over T |
| C02 | `can_free` is 0 on other buses |
| C03 | `address` is empty on other buses |
| C04 | `life` is not over `next` |
| C05 | the numbers in `requests` are below `next` |

## 3. Formula F

T is the time of the event in ns. The last boundary is `worked`, or later when the cycle is longer than the window of the conductor.

```text
A01  submit : requests += (next, from, length, frame), -> next.  next += 1                                 DB-02
A02  from is before worked or reset_at : it is the later of the two instead, and counted                   DB-27
A03  cancel, state, reset, close : notices += (kind, T, value).  For the last two value is next            DB-01
A04  reset, before A03 : life := next, reset_at := T, and events keeps only receptions                     DB-03
A05  next : -> the time of the first event, or never
A06  take, the first event is not after T : -> it, and it is gone.  Else nothing                           DB-22

W01  work at a boundary B of the cycle : while something is before B, the earliest goes first.  A notice before a frame at the same time,
     then the lower port.  Then worked := B                                                                DB-13 DB-20 DB-21
W02  cancel, and the request is there : it is gone, counted, and the sender hears "cancelled" at that time
W03  cancel, and it has started : nothing.  Its end is the answer
W04  state := value
W05  reset or close : state := 0, the requests below value are gone and counted, and so are the addresses of the port    DB-15
W06  close : closed := 1                                                                                   DB-16

L01  not CAN : the first request of a port starts at the later of its from and line_free                   DB-10
L02  CAN : at the later of the least from and can_free, each port offers of what may start then the one with the least arbitration field,
     the first told among equals.  The least of these goes, the lower port among equals                    DB-41 DB-42
L03  the others hear "arbitration lost" at the start, counted                                              DB-43
L04  one of them is a single shot : it is gone
L05  one of them has an equal field : counted, and a warning                                               DB-45

S01  a frame from s : e := s + length, line_free := e                                                      DB-11
S02  CAN : can_free := e, and the sender hears "started" at s
S03  the sender hears "sent" at e, counted
S04  CAN and no port that acknowledges : instead "not acknowledged"                                        DB-44

R01  to each other port that is not closed and receives : events += a reception at e + delay, counted      DB-14
R02  the port does not receive : counted
R03  there is no such port : counted
R04  what a sender would hear of a request before life : nothing                                           DB-03

E01  Ethernet, before R01 : the source, if it is no group, is in address with the sender
E02  the destination is in address, and is no group : only this port
E03  else all others
E04  a frame below 14 bytes : counted, only S03
E05  the destination is the sender itself : only S03
```

`events` is in the order of time, sender, request, kind (DB-23).

## 4. Test specifications

### As F says

| | What | Expected |
|---|---|---|
| F01 | a character over a boundary | seen at its arrival, not at the boundary |
| F02 | a second one waits, then a reset | the first arrives, the second is gone, and nobody hears of either |
| F03 | two CAN frames at once, and later nobody acknowledges | the lower ID first, then the other, with "not acknowledged" |
| F04 | equal fields, one a single shot | the lower port goes, the other is over |
| F05 | a cancel at the start, and one after it | "cancelled"; the frame goes |
| F06 | Ethernet: unknown, learned, forgotten, too short, to itself | as E01 to E05 |
| F07 | a machine ends; a time before the boundary | nobody is there; from the boundary on |

The numbered rules have tests of their own in `tests/test_device_bus.cpp`.

### Restored = not interrupted

Each script and the random runs, restored after each step and at these moments:

| | Moment |
|---|---|
| S01 to S04 | a frame on the line: serial, Ethernet, CAN, radio |
| S05 | the line is busy, and two more wait |
| S06 | a frame that lost waits |
| S07 | a boundary of the window but not of the cycle, with notices and requests |
| S08 | a reset was told but not applied, with an old request |
| S09 | addresses are known, and events wait |
| S10 | the other machine has ended |

### Damaged values

A list is as long as its number says, up to the first element that cannot be: no length, no kind. The port of an address and the kind of an event
are used as they are, so they are checked.

## 5. Open

Nothing. The bus did what the rules say in all runs.

## 6. Left out

Buses without a common time: they are not saved. What a device does with an event is in the specification of the device.
