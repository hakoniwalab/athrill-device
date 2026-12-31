# USB host controller xHCI, also inside a DWC3

Code: `src/models/xhci.c`, `src/models/dwc3.c`, and `usb_input.c` for the keyboard and pointer, whose values are in [the USB of the BCM2835](bcm2835-usb.md).
Tests: `tests/state/xhci.c`, `tests/test_xhci.c`.
Sources: FreeBSD `xhcireg.h`, `xhci.h` and `dwc3.h`, OpenBSD `xhcireg.h` (BSD-2-Clause), OpenBSD `xhci_fdt.c` (ISC), USB 2.0 chapter 9,
Intel's xHCI specification 1.2: "x4.6.9" is its section 4.6.9.

The program puts commands and transfers on rings in memory and rings a doorbell. The controller works on them within that write and puts events on
another ring. Only a packet that the device has nothing for, and the interval of an interrupt endpoint, take time.

## 1. Parameters P

| Name | From | Meaning |
|---|---|---|
| `generic` | `generic-xhci` | the xHCI registers from offset 0, a window of at least 0x1000 bytes |
| `dwc3` | `snps,dwc3` | the same below 0x8000, and the registers of G01 at 0xC100 to 0xCFFF. A window of at least 0xD000 bytes |
| `n2`, `n3` | `athrill,usb2-ports`, `athrill,usb3-ports` | ports for USB 2, then for USB 3. Without the property 1 and 0. `ports` = n2 + n3, 1 to 8, n2 not 0 |
| `there[p]` | the devices at the ports | at most one per USB 2 port, at full speed. `athrill,usb-input` puts a keyboard and pointer at port 1. A USB child gives its port in `reg` |
| `irq` | `interrupts` | one line, a level |
| `rate` | the target | clocks in a second. `mf(T)` = the units of 125 us in T, rounded down |
| events | CPU, input, runtime | read, write, key, pointer, tick, reset |

Constants: 8 slots, 1 interrupter, contexts of 64 bytes, at most 16 segments of the event ring, no scratchpad buffers, no streams.

## 2. Hidden state X

### The controller

| Name | Type | Meaning |
|---|---|---|
| `cmd` | bits | USBCMD: 0 run, 2 interrupts, 3 host system error, 10 and 11 only kept |
| `sts` | bits | USBSTS: 2 host system error, 3 event interrupt, 4 port change, 10 restore error, 12 controller error |
| `notify`, `config` | u16, u8 | DNCTRL, CONFIG (0 to 8) |
| `dcbaa` | u64 | table of the device contexts, bits 5:0 are 0 |
| `cr`, `cr_cycle` | u64, bit | the next command, bits 3:0 are 0 |
| `cr_runs`, `cr_rung` | bit | the command ring runs. Its doorbell was rung and its end not yet seen |
| `mf0`, `start` | u64, clock | MFINDEX = mf0 while stopped, mf0 + mf(T) - mf(start) while running |
| `line` | bit | the level given to the target |
| `told` | bits | notes given: 0 isochronous, 1 streams, 2 no memory, 3 a hub's route, 4 an unknown command, 5 a ring without an end |

### The interrupter and the event ring

| Name | Type | Meaning |
|---|---|---|
| `ip`, `ie`, `imod` | bit, bit, u32 | IMAN, IMOD (only kept) |
| `ersz`, `erst`, `erdp`, `ehb` | u16, u64, u64, bit | the registers. `ehb` is ERDP bit 3 |
| `seg`, `at`, `pcs` | u16, u16, bit | where the next event goes, and its cycle bit |

### Each port p = 1 to `ports`

For each device at a port, its own X. For the keyboard and pointer see [the USB of the BCM2835](bcm2835-usb.md).

| Name | Type | Meaning |
|---|---|---|
| `on` | bit | enabled |
| `link` | 0 to 15 | PLS: 0 works, 3 suspended, 5 nothing there, 7 waits for a reset, 15 resumes |
| `changes` | bits 17 to 23 | those of PORTSC |
| `wake` | 3 bits | PORTSC 27:25, only kept |
| `pm`, `hlpm` | u32 each | PORTPMSC, PORTHLPMC, only kept |
| `owed` | bit | an event of this port is still to be put on the ring |

### Each slot s = 1 to 8, and its endpoints d = 1 to 31

| Name | Type | Meaning |
|---|---|---|
| `s.state` | 0 to 4 | free, enabled, default, addressed, configured |
| `s.port`, `s.address` | u8 each | from the slot context, and the address given to the device at that port |
| `d.state` | 0 to 4 | none, running, halted, stopped, error, as in the endpoint context |
| `d.type`, `d.mps`, `d.interval` | 2 to 7, u16, 0 to 15 | from the endpoint context |
| `d.trb`, `d.cycle` | u64, bit | the TRB under way or next |
| `d.done` | u32 | bytes of this TRB already moved |
| `d.sum` | u32, 24 bits | bytes since the start of the TD, for an Event Data TRB |
| `d.dir` | 0 to 2 | of the data stage under way, for the normal TRBs after its first one : none, out, in |
| `d.skip`, `d.left` | 0 to 2, u32 | the rest of a short TD is skipped, 2 after its first Event Data TRB, and what the short packet had left |
| `d.rung` | bit | its doorbell was rung and the end of the ring not yet seen |
| `d.next` | mf | not before this |

### Conditions

| | |
|---|---|
| C01 | `line` as I03 says |
| C02 | `cr`, `erdp` have bits 3:0 at 0, `dcbaa`, `erst` bits 5:0 |
| C03 | `config` <= 8, `ersz` <= 16, `seg` < `ersz` or both 0 |
| C04 | `start` <= T while it runs |
| C05 | an enabled port has a device, `link` 0, 3 or 15 |
| C06 | a port without a device has `link` 5, with one not 5 |
| C07 | a free slot has only endpoints with state none, and port and address 0 |
| C08 | an address is that of the slot, and only from state 3 on |
| C09 | endpoint 1 is there from state 2 on, 2 to 31 only in state 4 |
| C10 | an endpoint that is there has a type of 2, 3, 4, 6 or 7, `mps` 1 to 1024, `d.trb` bits 3:0 at 0, only endpoint 1 has type 4 |
| C11 | an endpoint that is not running has `rung` 0 |
| C12 | `d.done`, `d.left` <= 0x1FFFF. `d.dir` not 0 only for type 4. Without `d.skip`, `d.left` is 0 |
| C13 | `owed` only with `changes` |

### What F needs in addition

The guest's memory: rings, contexts and buffers. The registers of `dwc3` in G01.

## 3. F

`v` is the value written, `T` the clock. A 64-bit register is two of 32 bits. "->" is what goes out.
`put(event)`, `work` and `ctx` are explained at their lines.

### Registers

```text
Z01  reset, or USBCMD bit 1 : all of the controller's X is 0 but told, line and G01. pcs, all cr_cycle as 0. imod := 4000. link := 7 with bit 17 of changes for a port with a device, else 5. I03
Z02  reset : also each device is reset, G01 as after a start
A01  a read of 1, 2, 4 or 8 bytes, a write of 4 or 8, at a multiple of its size, else -1. 8 bytes : the lower half first
A02  outside of what is named : reads 0, a write does nothing
R01  000 : 0x01100020. 004 : ports << 24 | 1 << 8 | 8. 008 : 4 << 4. 00C : 0. 010 : 0x02400605 (64-bit addresses, contexts of 64 bytes, code 28, more capabilities at 900). 014 : 0x600. 018 : 0x500. 01C : 0
R02  020 : cmd. 024 : sts, bit 0 while it does not run. 028 : 1. 034 : notify. 038 : cr_runs << 3, 03C : 0. 050, 054 : dcbaa. 058 : config
R03  420 + 16 (p - 1) : bit 0 there[p], 1 on, 8:5 link, 9 always 1, 13:10 the speed 1 if on, changes, wake. + 4 : pm. + 8 : 0. + C : hlpm
R04  900 : 0x02000402, "USB ", n2 << 8 | 1, 0. 910 : 0x03000002, "USB ", n3 << 8 | (n2 + 1), 0. Without USB 3 ports 900 is 0x02000002 and 910 reads 0
R05  500 : MFINDEX 13:0. 520 : ie << 1 | ip. 524 : imod. 528 : ersz. 530, 534 : erst. 538, 53C : erdp | ehb << 3
W01  020 : bit 1 : Z01. Else cmd := v and 0xC0D. Bit 8 does nothing, bit 9 while it does not run sets sts bit 10
W02  run goes 0 to 1 : start := T, owed := 1 for each port with changes, then work. 1 to 0 : mf0 := MFINDEX, not cut to 14 bits, cr_runs := 0
W03  024 : bits 2, 3, 4, 10 of sts := 0 where v has 1. 034 : notify. 050, 054 : dcbaa. 058 : config := the smaller of v 7:0 and 8
W04  038 while cr_runs : bit 1 or 2 : cr_runs := 0, cr_rung := 0, put(command completion, code 24, at cr)
W05  038, 03C while not cr_runs : cr, and with 038 cr_cycle := bit 0
W06  520 : ip := 0 if bit 0, ie := bit 1. 524 : imod
W07  528 : ersz := the smaller of v 15:0 and 16. 530 : the lower half of erst. 534 : its upper half. After 530 and 534 : seg, at := 0, pcs := 1
W08  538 : the lower half of erdp. ehb := 0 if bit 3. If ehb was 1 and the next event does not go to erdp : ip := 1, ehb := 1, sts bit 3 := 1. 53C : the upper half
W09  after 528 to 53C : work
W10  600 + 4 s : a doorbell with target v 7:0. Nothing while it does not run. s = 0, target 0 : cr_runs, cr_rung := 1, work. s : T01
```

### Ports

```text
P01  PORTSC : changes := 0 where v has 1. If v has no bit 16, link stays. wake := v
P02  bit 1 while on : on := 0, link := 7
P03  bit 4, or 31 for USB 3 : P05
P04  bit 16 while on : 8:5 is 3 : link := 3. 15 for USB 2, while link is 3 : link := 15. 0 : link := 0, and if it was 3 or 15 change bit 22
P05  the reset ends at once. A device at this port : it is reset, on := 1, link := 0, and change bit 21. The slots of this port stay as they are. Nothing there : change bit 21, with bit 31 also 19
P06  a change bit gets 1 : sts bit 4 := 1. If changes was 0 : owed := 1, work. So one event until all of them are cleared (x4.19.2)
P07  a port that is not enabled or suspended does not carry packets
```

### Events and the interrupt

```text
I01  put : the segment `seg` at erst + 16 seg gives an address and a size in TRBs, 15:0. The event goes to address + 16 at, with pcs, then at + 1. At the end of the segment
     seg + 1, after the last one seg := 0 and pcs changes
I02  after put : if not ehb : ip, ehb := 1, sts bit 3 := 1. Not so for the codes 1 and 13 of a normal or event data TRB with bit 9. In others, as K04 and K08, bit 9 means
     something else (x4.17.5)
I03  line := ip and ie and cmd bit 2. -> the line if it changed, after each access and each tick
I04  room : ersz is not 0, and neither the place after the next event nor the one after that is erdp. So two more events fit. The next event's own place is
     erdp when the ring is empty. Without room work does nothing until W09
I05  a segment smaller than 16 or no memory : E01
I06  put without a free place, which only W04 can meet : the event is lost
E01  no memory for a ring, a context or the table : sts bit 2 := 1, and bit 0 of cmd := 0 as W02 does. A note
```

### Work

```text
D01  work, while it runs and there is room, again from the start after each step : a port with owed, a command, an endpoint
D02  a port : put(port change, p << 24), owed := 0
D03  a command while cr_rung : read the TRB at cr. Another cycle bit : cr_rung := 0. A link : cr := its address, cr_cycle changes with bit 1, with
     its bit 5 put(command completion, 1, at the link, slot 0). 256 links after another, or 1024 commands in one work : E02
     Else cr := cr + 16, and put(command completion, the code, at this TRB, the slot)
D04  an endpoint, by slot and number, with rung and d.next <= mf(T) : T02
E02  a ring without an end : sts bit 12 := 1, it stops as W02 does. A note
```

### Commands

`ctx(s)` is the address at dcbaa + 8 s. The input context is at the TRB's address: which to drop, which to add, then at 0x40 the slot and at 0x40 (1 + d) endpoint d.
In the output the slot is at ctx(s), endpoint d at ctx(s) + 0x40 d. Only the first 32 bytes of each context are read and written. A slot out of range or free : code 11. Another state than named : 19.

```text
K01  no operation : 1. The types from 48 on are for vendors : also 1 (x4.11.6). Any other command, also one with an unknown type : 5, and a note
K02  enable slot : the lowest free one up to config, state 1, code 1. None : 9
K03  disable slot : K12 for all endpoints, the slot is free, in ctx(s) the state 0 if the slot had state 2 or more
K04  address device, state 1, or 2 without bit 9 : slot and endpoint 1 must be added, the port exist, endpoint 1 have type 4 and `mps` not 0, else 17. A route not 0 : a note and 17
K05  bit 9 : state 2, address 0
K06  else the device at this port has to have the address 0, and gets SET_ADDRESS s with its status packet : state 3, address s. No device, P07, another address or a refusal : 4 (x4.6.5), and nothing changes
K07  both : endpoint 1 as K11. The slot context goes to ctx(s) with the address and the state, 1 or 2
K08  configure endpoint, state 3 or 4. Bit 9 : K12 for 2 to 31, state 3, in ctx(s) one context and the state
K09  else the slot must be added, endpoint 1 and the drops 0 and 1 not, else 17. Isochronous, a type 0 or 4, mps 0 or above 1024 or streams in one that is added : 17, a note for the first and last, nothing changes
K10  K12 for the dropped, K11 for the added. State 4 if any of 2 to 31 is there, else 3. In ctx(s) the number of contexts, from the input, and the state
K11  an endpoint is there : running, type, mps, interval (at most 15), trb and cycle from the context, done, sum, dir, skip, left, rung, next := 0. The context goes to the output with state 1
K12  an endpoint is not there any more : all 0, in the output the state 0
K13  evaluate context, state 2 to 4 : endpoint 1, if added : mps. The slot, if added : the longest exit latency and the interrupter. Only these, there and in the output
K14  reset endpoint : halted -> stopped. Else 19. Where it was in the TRB stays (x4.6.8)
K15  stop endpoint : running -> stopped, rung := 0, and first an event, always (x4.6.9). A TRB under way, which is one with rung and its cycle bit : put(transfer, 26, that TRB, what
     is left). With skip : put(transfer, 28, that TRB, sum), and the rest of the TD is still skipped after the next doorbell. Else put(transfer, 27, trb, 0), also at a link, an event data TRB and a no operation. The next doorbell goes on where it was. Else 19
K16  set TR dequeue pointer : stopped or error, else 19. trb := bits 63:4, cycle := bit 0, done, sum, dir, skip, left := 0, stopped. A stream : 5
K17  K14 to K16 : an endpoint that is not there : 19, the number 0 : 5. The output gets the state and, but for K14, the pointer with the cycle bit
K18  reset device, state 3 or 4, else 19 (x4.6.11) : K12 for 2 to 31, state 2, address 0. Endpoint 1 : running, also in the output, rung, done, sum, dir, skip, left := 0.
     In ctx(s) one context, the address and the state
```

### Transfers

The types of a TRB on a transfer ring (x6.4.6): 1 normal, 2 setup, 3 data, 4 status, 6 link, 7 event data, 8 no operation. 5 is isochronous and does not fit.
A link has the number 6 on the command ring, too.

```text
T01  a doorbell for endpoint d : running, or stopped, which makes it running, also in the output. rung := 1, work. Else nothing
T02  read the TRB at d.trb. Another cycle bit : rung := 0. A link : trb := its address, cycle changes with bit 1, with its bit 5 put(transfer, 1, the link, 0).
     256 links after another : E02. A type from 48 on : passed over, the TD goes on as its bit 4 says
T03  a TRB that does not fit : the code 5 and T12, but the state is error, not halted (x4.8.3). Setup, data and status fit only type 4. Normal fits the others, and type 4 while dir
     is not 0. A setup that is SET_ADDRESS does not fit : only K06 sends it (x4.6.5)
T04  the device is at s.port, P07, and has the address s.address, else the code 4 and T12
T05  setup : 8 bytes from the TRB itself. Taken : T09
T06  data : dir := in if bit 16, else out. Data, normal : packets of up to mps bytes. A packet goes on in the next TRB of the TD if this one has bit 4.
     A step ends at the second event, so a packet ends there too. Bit 6 : up to 8 bytes out are in the TRB itself
T07  status : an empty packet, in if bit 16
T08  no operation : T09. Event data : put(transfer with bit 2, 1, its 64 bits, sum) if it has bit 5. Always sum := 0
T09  a TRB is done : put(transfer, 1, left 0) if bit 5. Then the next TRB. The TD ends if bit 4 was 0 : sum, dir := 0
T10  a packet in is shorter than mps and than what was asked for : put(transfer, 13, what is left of this TRB) if bit 2 or 5. Then, if it has bit 4, skip := 1 and
     left := that : each TRB up to the end of the TD, or to the end of the ring, is passed over, one TRB a step. With bit 5 it gives an event (x4.10.1.1) : setup to normal
     put(transfer, 13, left). An event data TRB as in T08 with 13, only the first one, skip := 2. A link as in T02. Before each of them there has to be room.
     At the end sum, dir, skip, left := 0
T11  the device has nothing : next := mf(T) + 2 ^ interval for an interrupt endpoint, else mf(T) + 8. The same TRB again
T12  the device cannot : the code 6. halted, rung := 0, also in the output with the pointer. put(transfer, the code, this TRB, what is left)
T13  after a TD of an interrupt endpoint : next := mf(T) + 2 ^ interval
T14  1024 steps of an endpoint in one work, and it could go on : next := mf(T) + 1, so that a ring without an end does not stop the machine
T15  a buffer that is not in memory : the code 2 and T12, without E01
U01  tick : work, I03. The next one when the first d.next of a rung, running endpoint comes, while it runs and there is room. None else
```

### DWC3

```text
G01  C110, C11C, C12C, C200, C2C0, C630, C704 and all others from C100 to CFFF keep what is written
G02  but C120 reads the version, C140 to C15C and C600 what the chip was built with. A write does nothing there
G03  C704 bit 30 reads 0 : this reset ends at once. It does not touch the xHCI
```

## 4. Test specifications

| | What | Expected |
|---|---|---|
| F01 | registers, wrong accesses, halves of 64-bit registers, reset | R01 to R05, W01 to W07 |
| F02 | ports: before the start, reset, disable, suspend, resume, an empty one | one event until the changes are cleared |
| F03 | commands over two segments with a link, abort, unknown ones, more than the slots | the codes |
| F04 | an event ring of two segments that is full, then read | nothing is lost and the order stays |
| F05 | the interrupt with `ehb` and without `ie`, and for events left on the ring | I02, W08 |
| F06 | enable, address, descriptors, configure, as an operating system does | the device's 18 and 59 bytes |
| F07 | keys and pointer through both interrupt endpoints | at their interval, each report once |
| F08 | short answers with 5 on none, one and several TRBs, buffers of several TRBs also in a data stage, one packet across two TRBs, event data, links with 5 | T06 to T10 |
| F09 | a request that the device refuses, reset endpoint, set the pointer, go on. A TRB that does not fit, SET_ADDRESS on the ring | halted or error, then works |
| F10 | stop while waiting for a key, go on, and stop, move the pointer | 26, without a TRB 27, and no report lost |
| F11 | wrong states, slots, contexts, types | the codes, nothing changes |
| F12 | memory that is not there, for each user of memory | E01, T15 |
| F13 | rings without an end | E02, T14 |
| F14 | the DWC3 registers | G01 to G03 |
| F15 | without a device | |

### Goes on the same

| | |
|---|---|
| S01 | endpoints wait for the device, at different times |
| S02 | half of a TRB was moved. `usb_input.c` never does this : the test has a device of its own |
| S03 | events wait for room : of a port, a command and a transfer |
| S04 | the line is high, and it is low with `ehb` |
| S05 | an endpoint halted, one stopped, one with an error |
| S06 | the slot in each of its states |
| S07 | the port suspended, and resuming |
| S08 | stopped with work left, then run again |
| S09 | in the second segment of the event ring, with the other cycle bit |
| S10 | a short TD is half skipped, before and after its event data TRB, because the ring is full |
| S11 | a data stage goes on in a normal TRB, in each direction |

Without any one of the values of X but `told`, some run goes on differently. 2000 states with broken values do no harm.

## 5. Comparison with the code

`Xhci` holds the controller's X and links to the devices in `devices[p - 1]`. It makes and saves only `input`, also `devices[0]` when present.
The runtime makes and saves each child separately.
`dwc3.c` has the window and the registers of G01, and passes the rest on.

## 6. Decisions and what is open

- Resets of a port, transfers and commands take no time. The interrupt is not held back by IMOD.
- Isochronous endpoints, streams, hubs, USB 3 devices, scratchpads and saving the controller's own state for a system sleep are not there.
- When the ring is full, the work waits and nothing is lost. x4.9.4 also has an event that says so, code 21, which is not there.
- There is no event when MFINDEX goes round (USBCMD bit 10).
- An event that was put with bit 9 (no interrupt) gives one when it is left on the ring at W08. A chip gives none (x4.17.5).
- An address that the device refuses leaves the slot as it was. x4.6.5 has both this and the state default. A driver frees the slot then.
- A write of 2, the sleep of USB 2 link power management, does nothing, and the capability at 900 does not announce it.
- The version 1.1, contexts of 64 bytes, code 28 and the place of the capabilities are as in a Raspberry Pi 5 Model B Rev 1.0, read with Linux 6.18.65 : there
  000 has the version 0x110 and 010 is 0x0240FE6D. What else that value announces (port power control, a light reset, latency messages, streams, isochronous frames) is not there,
  so its bits are 0. The number of slots and interrupters is chosen.

| | Place | To compare with a real chip |
|---|---|---|
| O1 | G02 | what the DWC3 was built with, C140 to C15C and C600. C120 is that of version 3.30b |
| O2 | R01 | the number of slots and interrupters |
