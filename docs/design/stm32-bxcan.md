# Design: the bxCAN of the STM32F7 (`stm32_bxcan`)

Status: the model is built and tested on the bus with a second bxCAN and the MCP2515 (steps 1 to 4). No committed board
uses it; `boards/pixhawk4/pixhawk4-can.overlay` does. Issue: hakoniwalab/athrill-device#246. The rules of the bus (DB-..) are in
[device-bus.md](../device-bus.md).

**Sources.** The register offsets, bits and reset values were compared with the pinned SVD.
They differ in one value: the SVD has 0 as the reset value of BTR, and the manual 0x01230000 [40.9.2]. The model follows
the manual. The behaviour is from RM0410 Rev 5, chapter 40;
section numbers are in brackets. The error counters follow ISO 11898-1, to which the manual refers [40.7.6]. The other
side is what PX4's driver for the bxCAN (libuavcan, MIT) does.

## What it replaces

CAN1 and CAN2 are register blocks today: the initialization is acknowledged, the three mailboxes always read as free,
and nothing is sent. The model takes the same Devicetree nodes (`st,stm32-bxcan`).

## Parts

| Part | Content |
|---|---|
| Mode | initialization, sleep, normal; silent and loopback |
| Transmitter | 3 mailboxes, priority by identifier or by order, abort, automatic retransmission or single shot |
| Receiver | 2 FIFOs of 3 frames, locked or overwriting, overrun |
| Filters | 28 banks for both controllers, 16 or 32 bits, mask or list, FIFO assignment, filter match index |
| Errors | transmit and receive error counters, warning, passive, last error code; only from a missing acknowledge |
| Interrupts | TX, RX0, RX1, SCE |

A CAN FD frame is dropped, and told once on stderr. The chip would destroy it for all. Here the sender can see it as
sent, because the acknowledge depends on the state of the ports, not on the kind of the frame.

Stored only: time-triggered mode, the debug freeze, the RAM test. Not modelled: bit errors, bus-off.

## Registers

| Register | Behaviour |
|---|---|
| MCR, MSR | The controller sleeps after reset: MCR 0x00010002, MSR 0x00000C02, so SLAK reads 1 [40.4, 40.9.2]. INAK and SLAK follow INRQ and SLEEP, not always at once, see below. RESET gives the reset state of MCR and FMP. SLAKI is set only with SLKIE |
| TSR | RQCP is set at the end of a request. Writing 1 to it clears it and TXOK, ALST, TERR; a new TXRQ clears it too. ABRQ does nothing for an empty mailbox. CODE is the next free mailbox, or the one with the lowest priority when all are pending. LOW is 0 with one pending [40.9.2] |
| RF0R, RF1R | FMP counts to 3. FULL is set by the third frame, FOVR by a fourth; software clears both. RFOM releases the oldest frame [40.7.3, 40.9.2] |
| IER, ESR | enables; EWGF from 96, EPVF over 127, LEC, TEC, REC. ERRI is set only when its enable is on. LEC is cleared by a frame without an error, and software may write 7 [40.9.2] |
| BTR | writable in initialization only [40.9.1]; gives the bit rate, SILM and LBKM |
| TIxR, TDTxR, TDLxR, TDHxR | writable while the mailbox is empty, also in sleep; TXRQ starts the request [40.4.3, 40.7.1] |
| RIxR, RDTxR, RDLxR, RDHxR | the oldest frame of the FIFO, with DLC and filter match index; read only |
| FMR, FM1R, FS1R, FFA1R, FA1R, FiRx | of CAN1 only; CAN2SB splits the banks. Mode, scale and FIFO are writable with FINIT only, a bank with FINIT or while it is not active. FINIT stops the reception [40.4.1, 40.9.1] |

The present test expects SLAK 0 after reset. It has to change for boards that use the model.

The number of a filter counts all banks of its FIFO, also those that are not active. A 32-bit filter goes before a
16-bit one, a list before a mask, then the lower number [40.7.4].

## Time

- Bit rate: `athrill_can_bits_per_second()` with the APB1 clock, BRP + 1 and 1 + (TS1 + 1) + (TS2 + 1) time quanta.
  `clock_frequency_hz` of the STM32 target gives the machine's clock for every node, not APB1. So the model needs the
  divider, as `stm32_uart` has one. A wrong clock would show as a wrong bit rate, so a test compares it with PX4's
  1 Mbit/s.
- Length of a frame: `athrill_can_frame_ns()`, turned into clocks.
- Everything is in clocks of the machine. No host time.
- Leaving initialization or sleep takes 11 recessive bits [40.4]. On a free line that is 11 bit times after the bit is
  cleared. The bus does not tell a port when the line is busy, so a frame of another port does not make it longer. But a
  frame that began before normal mode is not received, as on the chip: it would be received without an acknowledge, and
  then again. The model takes the length of the frame off its arrival, so a delay of the bus hides such a frame.
- Entering initialization or sleep waits for the end of a frame that is being sent or received [40.9.2]. The model
  knows this of its own frames only. It cancels what waits on the bus, and INAK or SLAK is set with the last answer. The
  requests stay pending in their mailboxes.

## With the bus

| Controller | Bus |
|---|---|
| in normal mode | state receive + acknowledge |
| in silent mode | state receive only; a request stays pending, as nothing can be sent [40.5.1] |
| in initialization | state 0 |
| in sleep | state receive only: a frame sets WKUI, and with AWUM ends the sleep; the frame itself is lost. The chip wakes at the start of the frame, the model at its arrival |
| TXRQ | `bus_submit` from this clock, `single_shot` = NART |
| ABRQ | `bus_cancel` |
| sent | RQCP, TXOK, TME; the transmit error counter goes down |
| not acknowledged | LEC = 3, the counter goes up by 8 until error passive. The request is over: the model submits it again, or with NART sets RQCP and TERR (DB-44) |
| arbitration lost | with NART: RQCP and ALST, the request is over. Otherwise nothing: it stays on the bus and competes again (DB-43) |
| cancelled | RQCP without TXOK |
| received | filters, then a FIFO, then the interrupt |

- **Priority by identifier (TXFP = 0).** Every pending mailbox is submitted, and the bus takes the best. With equal
  identifiers the lower mailbox goes first [40.7.1], but the bus takes the request that was submitted first. So of
  mailboxes with the same arbitration field only the lowest is submitted, and the next one after its end. When a lower
  mailbox comes later, the model cancels the other request and submits both in order. The answer to the cancel comes at
  a boundary, so the next start can be later than on the chip.
- **Priority by order (TXFP = 1).** Only the oldest pending mailbox is submitted.
- **Acknowledge.** A controller acknowledges also a frame that its filters reject.
- **Loopback.** The controller receives its own frame, needs no acknowledge, and does not hear the others. The frame is
  on the bus all the same. With SILM as well it is not [40.5.2, 40.5.3].
- **Retries over a long cycle.** "Nobody acknowledged" is known at a boundary. With a cycle longer than a frame the
  model tries again once a cycle, not once a frame.

## Without a bus

A node without `athrill,bus` is alone on its line, as agreed for #246. It sends, nobody acknowledges, and it becomes
error passive. The frame stays pending until the software aborts it.

A lone controller at 1 Mbit/s would try again about every 100 us. These tries change only the error counter and
LEC, and nothing at all once it is error passive. So after the counter has reached 128 the model makes an attempt only
if it would show: when the software has cleared LEC, or ERRI with LECIE. This keeps tick skipping useful.

This is only for a node without a bus. On a bus the model goes on trying: a machine that starts later can acknowledge,
and then the waiting frame has to go.

## The filters of CAN2

CAN2 has none of its own: it uses the banks of CAN1 from CAN2SB on. With CAN2SB 0 all banks go to one
controller, and the software keeps the other one quiet [40.9.4]; the model then applies all banks to both. A model has
no way to another model today. Choices:

1. **CAN2 reads the filter registers of CAN1 with `memory_read` when a frame arrives.** No change of the interface. The
   address comes from the property `master-can-reg` of the CAN2 node. Zephyr defines it, but its F745 file does not set it, so
   the board has to. In the source, `memory_read` of the STM32 target goes the way of a
   CPU access and so reaches device registers; it has not been tried from a bus reception.
2. A new operation in `AthrillDeviceResourceOps` that gives a model the instance of the node named by a phandle.
3. One model instance for both controllers, with one node. It changes the Devicetree away from the chip's.

Decision: 1. A test reads the filters of CAN1 from the tick of CAN2, and FINIT and the active banks are those that CAN1
has at that moment. If it does not work, 2 is discussed.

## Boards and reference records

PX4 on the Pixhawk 4 starts UAVCAN at boot, also in the bench and the flights. With the register block its mailboxes
always look free, and no transmit interrupt comes. With this model they stay full until the driver aborts them, and
the abort raises an interrupt. So the instruction count and the hashes that depend on it are likely to change, though
no other CAN device is there.

Therefore the present `pixhawk4` keeps its register blocks and its records. The model gets a board definition of its
own, `pixhawk4` with a CAN overlay. The two are compared, and only then it is decided whether the default changes and
the records are made again.

## Tests

Unit tests, with a bus made by the test:

| Group | Cases |
|---|---|
| Mode | reset state; initialization and sleep acknowledged at the right clock; BTR locked outside initialization |
| Send | one frame, its bits and its length; three mailboxes by identifier, by order, and with equal identifiers |
| End of a request | sent; aborted while waiting; aborted during the frame; single shot lost; single shot not acknowledged |
| Receive | standard, extended, remote; FIFO full; overrun locked and unlocked; release |
| Filters | both scales, both modes, FIFO assignment, match index, priority of the banks; CAN2 with CAN2SB; FINIT |
| Errors | alone on the line: 128, error passive, no more events; recovery when another port comes |
| Silent, loopback | does not acknowledge; receives its own frame |
| Interrupts | each enable of the four lines, and its clearing |
| Time | tick skipping on and off give the same record |

With the real bus:

1. Two bxCANs exchange frames in both directions, at two bit rates.
2. CAN1 and CAN2 of one machine on one bus.
3. A bxCAN and the MCP2515.
4. Ten runs with random traffic give the same record.
5. PX4 on the Pixhawk 4 sends NodeStatus once a second, and a second machine receives it.
6. The Linux machine receives it on `can0`.

The full ctest on Linux passes, and the records of all present boards are unchanged.

## Steps

1. This design, checked against RM0410 (done).
2. Registers, modes, filters, receive FIFOs and interrupts (done).
3. Transmitter, errors, silent and loopback (done).
4. The bus: two controllers, and the MCP2515 (done).
5. The board definition with CAN, PX4, and the comparison with the present Pixhawk 4 (done, below).

## PX4 on the board with CAN

PX4 v1.17.0, the firmware of the bench's reference:

- The bench of `athrill-target-stm32` passes all its checks of the drivers and the estimator, and two runs are equal. The
  instructions go from 2957603820 to 2966216272 (+0.29 %). The console differs from the reference; the F-RAM and the SD
  card do not.
- The present board still gives its reference exactly.
- Two Pixhawk 4 with CAN1 on one bus list each other as online nodes. In 32 s each sent 1079 frames and received those of
  the other. Each sent NodeStatus every 0.9996 to 1.0008 s. Ten runs of 20 s gave the same 1070 frames at the same times.
- CAN2 has no bus there, so PX4 counts errors on it, as on a board with nothing connected.

## Open

- Whether TERR is set when an aborted frame fails on the line. The model sets it, as the last attempt failed.
- Whether TERR and ALST can be seen after a failed attempt that is repeated (NART = 0). The manual describes them for the
  previous attempt [40.9.2], but RQCP stays 0 [Figure 494]. The model sets them only with RQCP until this is known.
- Where the filter numbers of CAN2 begin. The manual gives an example for one controller only [Figure 497]. The model
  counts from the first bank of CAN2.
- What happens to FULL when the software releases a frame. The manual says only that software clears it [40.9.2], and the
  model does so.
- CAN3 of the F765 has 14 banks of its own. It is not in the first version.
