# Bluetooth of the Raspberry Pi Zero 2 W

`bcm_bt` is the Bluetooth part of the board's radio chip, on the UART with four wires. Linux loads its firmware into it
and drives it with HCI commands. Several machines hear each other over a bus of the kind `radio`
([device-bus.md](device-bus.md)): the node of the chip gets `athrill,bus = "air"`, and the bus file has

```json
{ "buses": [ { "name": "air", "type": "radio", "cycle_us": 1000 } ] }
```

## What it can do

Advertising and scanning of Bluetooth LE, with the commands of Bluetooth 4.0. There are no connections yet.

It is not the whole chip:

- It reports "BR/EDR not supported". The real chip has Classic Bluetooth too. The model only reports what works.
- No directed advertising, no accept list, no resolvable private addresses made by the controller.
- The signal strength in the reports is always -50 dBm.
- One radio does several things at once: it can advertise and hear at the same moment.

## On the air

A frame here is **not** what a real radio sends. Two machines hear each other once per cycle of the bus, 1 ms, and not
within the 150 us in which a real radio answers. So the frame of an advertiser already has the answer to the scan request.
There is no scan request.

All numbers are little endian. Every frame begins with

| Byte | Content |
|---|---|
| 0 | version of this form, 1 |
| 1 | kind: 1 advertising |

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

A receiver drops and counts a frame of another version, kind or length.

## Time

- An advertising event is one frame for each channel, one after the other. A frame is on the air as long as the real
  advertising at 1 Mbit/s, without the scan response.
- The next event comes after the interval and 0 to 10 ms more. The numbers for this come from the address of the
  advertiser, so every run is the same.
- A scanner listens on 37, 38 and 39 in turn, one in each scan interval, from its beginning and for the scan window. It
  hears a frame when it started in the window of its channel. This is calculated from the start of the frame. So the cycle
  of the bus decides when the host is told, and not what is heard.

The rules are from the Bluetooth Core Specification, Vol 4 Part E (commands and events) and Vol 6 Part B (link layer).
