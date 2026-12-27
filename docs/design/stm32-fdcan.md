# Design: the FDCAN of the STM32H7 (`stm32_fdcan`)

Status: built, with its tests and an overlay for the Pixhawk 6X. The present boards do not use it. Issue:
hakoniwalab/athrill-device#117. The rules of the bus (DB-..) are in [device-bus.md](../device-bus.md). The model follows
the bxCAN's ([stm32-bxcan.md](stm32-bxcan.md)) where nothing else is said.

**Sources.** RM0433 Rev 9, chapter 56; section numbers are in brackets. The error counters follow ISO 11898-1, to which
the manual refers [56.4.2]. The controller is the M_CAN of Bosch. Where RM0433 is not clear, the M_CAN User's Manual
Revision 3.3.1 was used [Bosch, section]; the chip has an older release, 3.2.1 [56.5.1]. The other side is PX4's driver for the H7 (`uc_stm32h7_can.cpp`, BSD-3-Clause), read only to
see which registers it uses. The SVD gives offsets and bits; it has 0 as the reset value of every register of the FDCAN,
so the reset values are from the manual.

## What it replaces

On the present boards FDCAN1 and FDCAN2 are register blocks that keep what is written. The message RAM of 10
KiB is the second `reg` of FDCAN1. The model takes the same nodes (`st,stm32h7-fdcan`).

## Parts

| Part | Content |
|---|---|
| Mode | initialization, configuration change, normal; bus monitoring, restricted, loopback; clock stop |
| Message RAM | shared by both controllers and the CPU; the elements of all sections |
| Transmitter | 32 buffers: dedicated ones, a FIFO or a queue; cancellation; single shot; event FIFO |
| Receiver | filter lists for 11 and 29 bits, 2 FIFOs of up to 64 frames, 64 receive buffers, high priority message |
| Errors | error counters, warning, passive, last error code; only from a missing acknowledge |
| Interrupts | 28 flags on two lines |

First version: classic CAN and CAN FD, both rates. Stored only: time-triggered operation (FDCAN1), clock calibration,
delay compensation, RAM watchdog, timeout counter, debug messages. Not modelled: bit errors, bus-off.

## What PX4 uses

This part comes first. PX4 v1.17 works in classic format with elements of 8 bytes. It uses a transmit FIFO of 32
buffers, receive FIFO 0 and the filter lists. It polls INIT, sends with TXBAR, reads TXBTO and TXBRP, and cancels with
TXBCR, although the manual says cancellation is not meant for the FIFO [56.4.3]. Its interrupts are TC on line 1, and
RF0N, RF0F, RF1N, RF1F and BO on line 0. The kernel clock is HSE.

## Registers

| Register | Behaviour |
|---|---|
| CREL, ENDN | constants; CREL 0x32141218 [56.5.1] |
| CCCR | 0x00000001 after reset: initialization. CCE only with INIT, and it goes away with INIT. TEST and MON can be set, and DAR, FDOE and BRSE changed, only with both. CSR ends in INIT and CSA [56.4.1, 56.5.6] |
| NBTP, DBTP, GFC, SIDFC, XIDFC, XIDAM, RXFnC, RXBC, RXESC, TXBC, TXESC, TXEFC, TSCC | writable with INIT and CCE only |
| TEST | writable with CCCR.TEST; back to its reset value without it [56.5.4] |
| HPMS, RXFnS, TXFQS, TXBRP, TXBTO, TXBCF, TXEFS | reset when CCE is set [56.4.1] |
| TXBAR, TXBCR | writable without CCE only; only bits of configured buffers |
| ECR | TEC, REC, RP; CEL counts errors, and reading it clears it [56.5.12] |
| PSR | LEC and DLEC become 7 when read, PXE, REDL, RBRS and RESI 0; EW from 96, EP over 127, ACT [56.5.13] |
| IR, IE, ILS, ILE | writing 1 clears a flag. A flag is set by an event, not by a state: after it is cleared it stays 0 although the FIFO still has frames [56.5.15] |
| NDAT1, NDAT2 | set by a frame in a receive buffer, which is locked until software clears the bit [56.4.3] |
| RXFnA, TXEFA | the get index becomes the written index + 1; no check for wrong values [56.4.4] |
| TSCV | counts bit times by TCP + 1 with TSS = 1; a write clears it |

PX4 reads CEL as a byte. A read of 8 or 16 bits has the effects of a read of the whole register; writes have 32 bits.
Reading ECR or PSR changes it. So a debugger that reads them changes what the software sees, as on the chip.

## Message RAM

Both controllers and the CPU use one RAM, and start addresses are words from its beginning. The model does not check
overlapping sections, as the chip does not [56.4.3].

Today FDCAN1 has the RAM as a `reg`, and FDCAN2 only its registers. Choices:

1. **A node of its own for the RAM, a register block. Both controllers use it through `memory_read` and `memory_write`.**
   The same for both, and the CPU's accesses do not go through the model. The address comes from a property of each node.
2. FDCAN1 keeps the RAM, and FDCAN2 reaches it through `memory_read` and `memory_write`. One node fewer, two ways in the
   model.

Decision: 1, in the overlay for CAN only; the present boards keep the RAM as the second `reg` of FDCAN1. PX4 on
the Pixhawk 6X uses it in both directions. The CPU can read and write the RAM with 8, 16 and 32 bits.

A frame is read from the RAM when software requests it with TXBAR, not when it starts. Software must not change a
buffer with a pending request, so there is no difference for a correct driver.

## Time

- Kernel clock: HSE, PLL1Q or PLL2Q by FDCANSEL in the RCC [RCC_D2CCIP1R], then divided by the calibration unit. It is
  not a divider of the CPU clock as on the F7. The board gives it as a fixed clock of the node, read with
  `get_fixed_clock`. PX4 on the Pixhawk 6X selects HSE. The model does not follow software that selects another clock in
  the RCC.
- Bit time: NTSEG1 + NTSEG2 + 3 quanta of NBRP + 1 kernel clocks [56.5.7]; in the data phase DBTP, with BRS only.
- Length of a frame: `athrill_can_frame_ns()` with both rates.
- Normal mode begins 11 recessive bits after INIT is cleared [56.4.1]. INIT reads back at once; on the chip that can
  take a moment [56.5.6].
- TXP adds a pause of 2 bits after a frame that was sent [56.4.3].

## With the bus

| Controller | Bus |
|---|---|
| in normal mode | state receive + acknowledge |
| in bus monitoring | state receive only. TXBRP is held at 0, so nothing is sent [56.4.1] |
| in restricted mode | state receive + acknowledge. Requests stay pending, as it sends no frames [56.4.1; Bosch, 3.1.5]; 56.5.6 says otherwise |
| in initialization, clock stop | state 0 |
| in loopback | as the bxCAN: external is LBCK, internal is LBCK with MON |
| TXBAR | `bus_submit` from this clock, `single_shot` = DAR |
| TXBCR | `bus_cancel`; if nothing is pending, TXBCF is set at once [56.5.41] |
| sent | TXBRP goes, TXBTO is set, TC; an event if EFC is set. After a cancellation TXBCF too |
| not acknowledged | LEC = 3, CEL and TEC go up. Submitted again, or with DAR: TXBCF without TXBTO (DB-44) |
| arbitration lost | with DAR: TXBCF without TXBTO. Otherwise it competes again (DB-43) |
| cancelled | TXBCF, TCF |
| received | the filter list, then a FIFO or buffer, then the flags |

- **More bytes than an element has.** Its size decides [56.5.33, 56.5.36]. Missing bytes are sent as 0xCC, and bytes that
  do not fit are not stored [Bosch, 2.3.34, 2.3.37]. RM0433 tells this for 8 bytes only [56.4.1].
- **Which buffers compete.** All dedicated buffers with a request, and of the FIFO only the oldest. Of a queue all.
  The lowest identifier wins, and with equal ones the lowest buffer number [56.4.3]. As the bus takes the older request
  first, buffers with the same arbitration field are submitted one after the other, as in the bxCAN.
- **FD frames.** With FDOE = 0 all is sent as classic. The bus has `fd` and `bit_rate_switch` for a frame, but no ESI.
- **An FD frame at a controller with FDOE = 0.** The chip answers with an error frame [56.4.1] and disturbs the frame for
  all. The model drops it and tells it once on stderr. See "Limits".

## Receiving

- The list of the frame's identifier length is searched from element 0, and the first match decides: FIFO 0, FIFO 1,
  reject, high priority, or a receive buffer. Without a match GFC decides. RRFS and RRFE reject remote frames [56.4.3].
- A filter element whose receive buffer still has new data does not match, and the search goes on [56.4.3].
- XIDAM masks the identifier before the comparison, except in the range filter of type 3 [56.4.3, 56.4.23]. The stored
  identifier is the received one.
- FIFO full: blocking mode drops the new frame and sets RFnL. Overwrite mode drops the oldest one and moves both indices.

## Tests

| Group | Cases |
|---|---|
| Reset | values of all registers; which ones CCE resets |
| Write protection | each protected register with INIT, with CCE, with neither |
| Mode | INIT, 11 bits, clock stop, bus monitoring, restricted, loopback inside and outside |
| Transmit | dedicated, FIFO, queue, and both mixtures with the orders of figures 741 and 742; equal identifiers; put and get index over the end |
| Cancel | before the start, during the frame, without a request; single shot lost, not acknowledged and sent |
| Events | written, full, lost, watermark, marker, type |
| Receive | all types and actions of both filter lists, non-matching, remote, XIDAM; FIFO blocking, overwrite, watermark, size 0; buffers and their lock |
| Elements | each size of 8 to 64 bytes, DLC 9 to 15 in classic and FD |
| Errors | alone on the line; CEL and LEC after reading |
| Interrupts | each flag on each line; a cleared flag stays 0 |
| RAM | both controllers in different parts of one RAM; the CPU writes, the controller reads, and the other way; 8, 16 and 32 bits |
| Time | bit rate from the kernel clock; tick skipping on and off give the same record |

With the bus: two FDCANs, an FDCAN and a bxCAN, FD frames with and without a rate switch, ten runs with one record, PX4
on the Pixhawk 6X sending NodeStatus. The records of all present boards are unchanged.

## Boards

As for the Pixhawk 4: the present boards keep their register blocks, and the model gets an overlay for the Pixhawk 6X.

## Limits

- **ESI.** The bus does not carry it, so a received frame shows 0.
- **An FD frame on a line with a controller that does not know the format.** On a chip it is destroyed for all. Here the
  sender can see it as sent: the acknowledge depends on the state of the ports, not on the kind of the frame.
- **The kernel clock** is the board's, whatever software selects in the RCC.
- **The timestamp** from TIM3 (TSS = 2) reads 0. The timeout counter does not run.
- **ACT** tells only synchronizing and idle, not receiver or transmitter.
- **Frames of one FIFO** are booked at the bus one after another, so there can be a gap of up to one bus cycle between
  them.
- **INIT during a frame.** The bus finishes the frame, and the late result still counts.
- **Classic frames with a DLC of 9 to 15** are stored with 8.
- **Debug messages** are stored as in a receive buffer, without the state machine for the DMA.

## Open

- **TC and TCF.** Whether TXBTIE and TXBCIE decide if the flag in IR is set, or only the interrupt. Both manuals only
  call them interrupt enables [56.5.42, 56.5.43; Bosch, 2.3.43, 2.3.44]. Proposal: the flag is set only for enabled
  buffers. PX4 enables all.
- **Cancellation in the FIFO.** Both manuals say it is not intended, but PX4 does it. When the oldest buffer is cancelled,
  the get index goes to the next one with a pending request [56.4.3; Bosch, 3.5.3]. That it also passes over a cancelled
  buffer after a normal transmission is an assumption.
- **The put index of a queue.** RM0433 says it goes on to the next free buffer in a circle [56.4.3], Bosch that it is the
  free buffer with the lowest number [3.5.4]. PX4 uses no queue.
