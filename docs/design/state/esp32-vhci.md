# Bluetooth LE on the ESP32-C3 and ESP32-S3

The device `athrill,esp32-vhci` does not exist on either chip. See [Bluetooth](../../bluetooth.md) for the bus and the frames.

Code in `src/models` includes `esp32_vhci.c`, `bt_radio.c`, `h4.c`, `hci.c`, `hci_le.c`, `le_link.c` and `le_connection.c`.
Tests are in `tests/test_esp32_vhci.c`, `tests/test_bcm_bt_bus.cpp` and `tests/state/esp32_vhci.c`.

## 1. Parameters P

The base comes from `reg`. The address, clocks and optional radio bus are as for the [Bluetooth chip](bcm-bt.md).
The host reads and writes aligned 32-bit words. Other sizes, offsets and directions give an error.

| Offset | Register | Access | Value |
|---|---|---|---|
| 0x00 | STATUS | RW | 0 idle, 1 initialised, 2 enabled |
| 0x04 | TX | W | One byte in bits 0 to 7 |
| 0x08 | TX_READY | R | Room for a command reply |
| 0x0c | RX_LENGTH | R | Bytes left in the oldest packet, including its type until read |
| 0x10 | RX | R | Take one byte |
| 0x14 | SENT | RW1C | A complete packet arrived from the host |
| 0x18 to 0x24 | WORD0 to WORD3 | RW | Four words for the host |

## 2. Hidden state X

Version 1 saves `status`, `sent`, `remaining`, the four `words` and the radio state.
This includes `air`, the H4 input and output, the host settings, the air and the connection in
[section 2 of the Bluetooth chip](bcm-bt.md#2-hidden-state-x). The UART, power line and patch are absent.
The output starts at byte 0 on restore. `remaining` is zero at a packet boundary. Otherwise it counts the bytes
still to read in that packet, even after the header has gone.

C01 and C04 to C07 of the Bluetooth chip apply. C02 requires empty queues and SENT clear outside state 2.
C03 requires `remaining` to be at most the number of bytes waiting.

## 3. F

The [controller rules](bcm-bt.md#3-f) Z02, H01, H03 to H10, C05, R01 to R05, E01 to E16, A01 to A10 and L01 to L24 apply.
H01 drops bytes outside state 2. H05 adds the answer immediately. The vendor commands give status 1.
T01 gives the next advertising or connection deadline while enabled. Otherwise there is no deadline.

```text
V01  reset : idle, words zero, both directions empty, SENT clear, radio off, Z02
V02  STATUS : one step up or down within 0 to 2. On either edge of 2 clear both directions and SENT, do Z02 and set the radio on only in 2
V03  TX_READY : 1 in state 2 with at least 258 bytes free in the 4096 byte output
V04  SENT : set on the last byte of a host packet, cleared by a write with bit 0 set
V05  RX_LENGTH : remaining, or the first packet's size from its H4 header, or 0 when empty
V06  RX : take the first byte and set remaining to RX_LENGTH before the read minus one. Empty gives 0
V07  WORD0 to WORD3 : keep what was written until reset or the transition from 1 to 0, which clears all four
```

## 4. Tests

The state test uses the shared formula in `bcm_bt_formula.h` and the scenarios in `bt_scripts.h`.
It checks the registers, the queue limit, advertising, scanning and a connection in both roles.
It restores after each step, including a partial command and a partial reply at the same time.
Each word is left out separately. The bus test sends advertising data and a scan response between two machines.
