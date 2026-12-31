# USB serial adapter

Code: `src/models/usb_acm.c`. Tests: `tests/state/usb_acm.c`, `tests/test_usb_acm.c`.
Sources: USB 2.0 chapter 9, the CDC 1.2 and its PSTN subclass 1.2, FreeBSD `usb_cdc.h` (BSD-2-Clause) for names and numbers.
The bus: [between machines](../../device-bus.md) DB-15 and DB-40.

## 1. Parameters P

| Name | From | Meaning |
|---|---|---|
| port, bus | `reg`, `athrill,bus` | a full-speed child of the USB host, with or without a serial bus |
| rate, T | target | clocks per second and the clock now |
| events | host, machine, bus | USB reset, address, SETUP, IN, OUT, machine reset, a character with its line settings |

The host checks the address. IN and OUT give an endpoint number and a size. The host's milliseconds do not count.
There are no registers or ticks. Frames already submitted are the bus's.

## 2. Hidden state X

| Name | Type | Meaning |
|---|---|---|
| address, configured | u8, bit | the USB address and whether configuration 1 is set |
| halt | three bits | one each for 81, 02, 82 |
| line | u32, three u8 | baud, data bits, parity, stop half bits |
| DTR, RTS | bits | control lines |
| busy_until | u64 | end of the last booking, even if past |
| rx | up to 1024 bytes | oldest first |
| zero, notice, overrun | bits | an empty packet, a notification, a lost character |
| notes | three bits | told of no bus, a line mismatch, a full FIFO |
| rq | eight bytes | type, request, value, index and length of the last SETUP |
| stage | idle, gives, wants, done | no transfer, reading a reply, waiting for line data, waiting for IN status |
| data | seven bytes | a short reply or the new line |
| sent | 0 to 67 | bytes of the reply taken |

### Conditions

| | |
|---|---|
| C01 | address < 128 |
| C02 | baud > 0 |
| C03 | data bits 5 to 8 |
| C04 | parity 0 to 2 |
| C05 | stop half bits 2 to 4 |
| C06 | length of rx at most 1024 |
| C07 | control has only DTR and RTS, bits 0 and 1 |
| C08 | gives only for a read in the table |
| C09 | wants only for SET_LINE_CODING |
| C10 | done only for a write in the table |
| C11 | while giving, sent at most the reply size |
| C12 | otherwise sent is zero |
| C13 | zero only with rx empty |
| C14 | stage is one of the four above |
| C15 | without a bus, busy_until is zero and rx is empty |

### Worked out

The reply comes from the descriptor or data. Left is its size less sent. The bus listens with configured and DTR. The position in the FIFO
array is immaterial.

## 3. F

Numbers in packets and endpoint addresses are hex. Words are little endian. In the table, type and request
are hex, length is in bytes. `i` is interface 0 or 1, `e` is 81, 02 or 82. A star needs configuration 1.

| Type | Request | Value | Index | Length | Reply or effect |
|---|---|---|---|---|---|
| 80 | 00 | 0 | 0 | 2 | 00 00 |
| 81 | 00 | 0 | i | 2 | 00 00 * |
| 82 | 00 | 0 | 00 or 80 | 2 | 00 00 |
| 82 | 00 | 0 | e | 2 | halt of e, 00 * |
| 02 | 01 or 03 | 0 | e | 0 | clear or set halt of e * |
| 00 | 05 | 0 to 127 decimal | 0 | 0 | set address |
| 80 | 06 | 0100 or 0200 | 0 | positive | device or configuration |
| 80 | 08 | 0 | 0 | 1 | configured |
| 00 | 09 | 0 or 1 | 0 | 0 | set configuration |
| 81 | 0A | 0 | i | 1 | 00 * |
| 01 | 0B | 0 | i | 0 | set interface * |
| 21 | 20 | 0 | 0 | 7 | SET_LINE_CODING * |
| A1 | 21 | 0 | 0 | 7 | GET_LINE_CODING * |
| 21 | 22 | any | 0 | 0 | set control lines * |

Device and configuration, in order. The device is USB 2.00, class 2, with 8 bytes at endpoint 0,
version 1.00, no strings. Configuration 1 takes 100 mA from the bus. The first interface has the CDC 1.20
header, call management, abstract control and union, then the interrupt endpoint. The second has two bulk endpoints.

```text
12 01 00 02 02 00 00 08 00 00 02 00 00 01 00 00 00 01
09 02 43 00 02 01 00 80 32
09 04 00 00 01 02 02 00 00
05 24 00 20 01
05 24 01 00 01
04 24 02 02
05 24 06 00 01
07 05 81 03 10 00 10
09 04 01 00 02 0A 00 00 00
07 05 02 02 40 00 00
07 05 82 02 40 00 00
```

Line coding is four bytes of baud, stop (0, 1, 2 for 2, 3, 4 half bits), parity (0, 1, 2 for none, odd, even)
and data bits. A stall and a NAK return −2 and −1. Otherwise return the number of bytes taken or given.

```text
Z01  USB reset : all zero but notes, busy_until and line. Line := 115200 8N1. Apply B01
Z02  machine reset : busy_until := 0, then Z01. The bus cancels what has not started
D01  address : return address
D02  SETUP : take 8, keep rq, stage := idle, clear sent and data
D03  outside the table : the next stage stalls
D04  descriptor : stage := gives, reply size := min(length, size of descriptor)
D05  other read : put the reply in data, stage := gives
D06  SET_LINE_CODING : stage := wants
D07  other write : stage := done
D08  IN 0 with gives : give min(size, left) bytes from sent, advance sent by that count
D09  OUT 0 of size 0 with gives : stage := idle, sent := 0
D10  OUT 0 of size 7 with wants : take it into data, stage := done
D11  IN 0 with done : stage := idle, give 0 and apply the write
D12  otherwise at 0 : stall
W01  set address : address := value, configured := 0
W02  set configuration : configured := value, clear all halts, notice := configured
W03  set or clear halt : change only the named halt
W04  set interface : clear the halts of that interface
W05  new line outside C02 to C05 : stall the status, keep the old line
W06  else set line : line := the new line
W07  set control lines : DTR and RTS := bits 0 and 1 of value. On a rise of DTR empty rx and clear zero
B01  when listening changes, with a bus : -> bus, CAN_RECEIVE if configured and DTR, else 0
E01  other endpoint, wrong direction, unconfigured, halted or OUT 2 over 64 bytes : stall
T00  OUT 2 of size 0 : take 0
T01  OUT 2 without a bus : take all, drop them, tell once
T02  else n := 2 * (1 + data bits + (parity != 0)) + stop half bits. Length := floor(n * rate / (2 * baud))
T03  wait := max(0, busy_until - T). If wait >= 64 * length and wait >= 2 ms : NAK
T04  else take all. From := max(T, busy_until), busy_until := from + size * length
T05  -> bus, one frame per byte from there, length clocks apart, with line and the low data bits of the byte
R01  an empty frame or a character while not listening : drop it
R02  else if data bits or parity differ, or 100 * baud is outside 97 to 103 times the sender's baud : drop it, tell once
R03  else if rx full : drop it, tell once, overrun := 1
R04  else append it to rx, zero := 0
R05  IN 2 with data : give and remove the first min(size, |rx|, 64) bytes. zero := 1 exactly if 64 emptied rx
R06  empty with zero : give 0, zero := 0
R07  empty without zero : NAK
N01  IN 1 with size below 10 : stall
N02  else without notice or overrun : NAK
N03  else give A1 20 00 00 00 00 02 00 03 00, with bit 6 of byte 8 set if overrun. Clear notice and overrun
```

## 4. Test specifications

### As F says

| | Events and results |
|---|---|
| F01 | Read the device in pieces and the configuration in full. Address 7 takes effect at status. Read configuration before and after setting it |
| F02 | Halt all three, read status, clear one, set both interfaces and configure again. Check the notification and the stalls |
| F03 | Bad requests, wrong stages, a new SETUP in place of a pending write, and a short read ended by OUT |
| F04 | Set 9600 7E2, read it back, refuse each bad field at status. Check DTR and RTS and the bus |
| F05 | At 12 MHz, 115200 8N1 takes 1041 clocks. Book 64, refuse at 66624 left, take at 66623. USB reset keeps the wait, machine reset ends it |
| F06 | At 3000000 baud, 40 clocks per byte. Refuse at 24000 left, take at 23999. Check the mask and stop bits at 9600 7E2 and 5O1½ |
| F07 | Receive with DTR off and on, at and outside the speed limits and with the wrong format. Read the FIFO, including a packet of 64 and the empty one |
| F08 | Fill rx, lose two, read the overrun once and take the bytes in order |
| F09 | Without a bus, take two packets and tell once |

### Goes on the same

| | Moment |
|---|---|
| S01 | part of each descriptor read |
| S02 | a short reply with bytes left |
| S03 | address waiting for status |
| S04 | waiting for line data, then for its status |
| S05 | all three halts set |
| S06 | listening with a changed line and both control bits set |
| S07 | a booking still ahead after USB reset |
| S08 | a partly read FIFO with more bytes added |
| S09 | an empty packet due, then a byte ahead of it |
| S10 | full FIFO with an overrun waiting |
| S11 | each note already told |

### Nothing too much, and broken values

Omit each saved member in turn. Break each condition and try damaged saves with the sanitizers.

Without any one of the values of X but the notes, some run goes on differently.

## 5. Comparison with the code

`UsbAcm` is X. `control` is DTR and RTS, `notify` is notice, `empty_packet` is zero, `warned_line`, `warned_full` and `warned_missing` are the notes.

## 6. Decisions and what is open

- **Assumed:** characters are held back from 64 of them and 2 ms on, the FIFO has 1024 places, vendor 0000 and product 0002, one notification after the configuration.
- Characters arrive only while the guest has the port open (DTR). DTR and RTS do not reach the other end.
- Break, changing modem lines and the other CDC requests are not there. They stall.
- A packet of 64 bytes that empties the FIFO is followed by one of 0, so that the host's transfer ends.
