# Bluetooth LE

## Raspberry Pi Zero 2 W and 5

`bcm_bt` is the Bluetooth part of the board's radio chip, on the UART with four wires: a BCM43430A1, or with
`athrill,chip = <43455>` the BCM4345C0 of the Raspberry Pi 5. Linux loads its firmware into it
and drives it with HCI commands. Several machines hear each other over a bus of the kind `radio`
([device-bus.md](device-bus.md)): the node of the chip gets `athrill,bus = "air"`, and the bus file has

```json
{ "buses": [ { "name": "air", "type": "radio", "cycle_us": 1000 } ] }
```

## ESP32-C3 and ESP32-S3

The `esp32_vhci` device does not exist on either chip. Athrill supplies it at 0x600f0000. To enable it on a board, use

```dts
&bluetooth {
	status = "okay";
	local-bd-address = [02 00 00 00 00 01];
	athrill,bus = "air";
};
```

Give each machine its own address. The default is 02:00:00:00:00:01. Without a bus the controller hears nobody.
The host exchanges H4 packets through registers. See the [registers and saved state](design/state/esp32-vhci.md).

## What the controllers can do

Bluetooth LE with the commands of Bluetooth 4.0: advertising, scanning, and one connection at a time as central or as
peripheral. Two machines with Raspberry Pi OS find each other with `bluetoothctl`, connect, read and write values of GATT
and get notifications.

Both controllers support LE Rand (0x2018). It returns eight deterministic bytes. HCI_Reset starts the sequence again
from the public address. Advertising has its own sequence.

LE Read Local Supported Features (0x2003) returns `08 00 00 00 00 00 00 00`. Bit 3 enables Peripheral-initiated
Features Exchange (Bluetooth 4.1). Both sides can ask for the peer's features at the same time.

The models have these limits.

- It reports "BR/EDR not supported". The real chip has Classic Bluetooth too. The model only reports what works.
- On the Raspberry Pi the name and the revision stay those of the chip's ROM after the firmware is loaded, as the firmware is not run.
- No second connection, no encryption and so no pairing, no data length extension: a packet has up to 27 bytes.
- No directed advertising, no accept list, no resolvable private addresses made by the controller.
- The signal strength in the reports is always -50 dBm.
- One radio does several things at once: it can advertise and hear at the same moment.

## On the air

A frame here is **not** what a real radio sends. Two machines hear each other once per cycle of the bus, 1 ms, and not
within the 150 us in which a real radio answers. So the frame of an advertiser already has the answer to the scan request.
There is no scan request, and a connection carries one frame in each direction per connection event.

All numbers are little endian. Every frame begins with

| Byte | Content |
|---|---|
| 0 | version of this form, 1 |
| 1 | kind: 1 advertising, 2 request to connect, 3 connection |

Advertising:

| Byte | Content |
|---|---|
| 2 | channel: 37, 38 or 39 |
| 3 | type: 0 connectable, 2 scannable, 3 neither |
| 4 | type of the address: 0 public, 1 random |
| 5 to 10 | address of the advertiser |
| 11 | length of the data, 0 to 31 |
| 12 | length of the scan response, 0 to 31 |
| 13 on | the data, then the scan response |

Request to connect:

| Byte | Content |
|---|---|
| 2 | channel of the advertising that it answers |
| 3 to 9 | type and address of the central |
| 10 to 16 | type and address of the advertiser |
| 17 to 20 | access address of the connection |
| 21, 22 | offset of the first event, in 1.25 ms |
| 23, 24 | connection interval, in 1.25 ms |
| 25, 26 | latency |
| 27, 28 | supervision timeout, in 10 ms |

Connection:

| Byte | Content |
|---|---|
| 2 to 5 | access address |
| 6 | role of the sender: 0 central, 1 peripheral |
| 7, 8 | number of the connection event |
| 9 | acknowledgement: the number of the packet that the sender expects next |
| 10 | number of the packet in this frame |
| 11 | its kind: 0 no packet, 1 the rest of a packet of L2CAP, 2 its beginning, 3 LL Control |
| 12 | its length, 0 to 27 |
| 13 on | the packet. LL Control has the form of the specification. |

A receiver drops and counts a frame of another version, kind or length, or with a value that is not possible.

## Time

- An advertising event is one frame for each channel, one after the other. A frame is on the air as long as the real
  advertising at 1 Mbit/s, without the scan response.
- The next event comes after the interval and 0 to 10 ms more. The numbers for this come from the address of the
  advertiser, so every run is the same.
- A scanner listens on 37, 38 and 39 in turn, one in each scan interval, from its beginning and for the scan window. It
  hears a frame when it started in the window of its channel. This is calculated from the start of the frame. So the cycle
  of the bus decides when the host is told, and not what is heard.

- The first connection event is 6.25 ms after the end of the request. Both sides send at the beginning of an event, at the
  same clock. So a frame can only acknowledge what came before the event, and an answer takes one or two events more than
  on a real radio.
- **The data rate is lower than that of a real radio.** One packet with up to 27 bytes goes in each direction per event.
  With an interval of 30 ms this is 900 bytes a second. A real radio sends several packets in one event.
- A packet without an acknowledgement for four events is sent again, with all that came after it.
- The peripheral answers in every event, also when the latency allows it to be silent.
- A connection ends when the other side was not heard for the supervision timeout, or in none of the first six events.
- A new connection interval begins 20 events after the host asked for it.

## LL Control

| Packet | |
|---|---|
| `LL_TERMINATE_IND` | sent and obeyed. The side that asked for the end reports it after the acknowledgement. |
| `LL_VERSION_IND` | sent once, by either side |
| `LL_FEATURE_REQ` (0x08) | the central asks and sends its eight feature bytes |
| `LL_PERIPHERAL_FEATURE_REQ` (0x0e) | the peripheral asks and sends its eight feature bytes |
| `LL_FEATURE_RSP` | the first byte contains the bits shared with the request. The other seven are zero. |
| `LL_UNKNOWN_RSP`, `LL_REJECT_EXT_IND` | the host gets status 0x1a if the opcode matches its pending request |
| `LL_REJECT_IND` | ignored |
| `LL_CONNECTION_UPDATE_IND` | only from the central |
| other requests, wrong roles or lengths | answered with `LL_UNKNOWN_RSP` |

The rules are from the Bluetooth Core Specification, Vol 4 Part E (commands and events) and Vol 6 Part B (link layer).
