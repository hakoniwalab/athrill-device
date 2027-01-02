# NXP FlexCAN

The FlexCAN3 of the i.MX RT1064 (`nxp,imx-flexcan`), with mailboxes for classic CAN and CAN FD frames, on a CAN bus between machines or alone.
`src/models/nxp_flexcan.c` only has what this chip tells of itself: addresses, fields and values. What they do is in `src/models/athrill_can_mailbox_impl.h` (the mailboxes)
and `src/models/athrill_can_line_impl.h` (the line side, which knows no mailbox). Tests are in `tests/test_nxp_flexcan.c`, `tests/test_nxp_flexcan_bus.cpp` and `tests/can/`.

Sources are the NXP RT1064 register description (`MIMXRT1064.xml`, BSD-3-Clause), NXP's driver `fsl_flexcan.c` (BSD-3-Clause), NuttX's `imxrt_flexcan.c` and `imxrt_flexcan.h` (Apache-2.0),
and answers of NXP's support in its public community ([receiving](https://community.nxp.com/t5/MPC5xxx/Flexcan-Receiving-issue/m-p/1966316), [aborting](https://community.nxp.com/t5/S32K/How-to-use-the-transmission-abort-mechanism/m-p/688253)).
The reference manual was not used. What these leave open is in chapter 4. What is left out is in chapter 5.

The released PX4 v1.18.0 of the MR-Tropic turns CAN FD on (FDEN, mailboxes of 64 bytes, a data phase of its own). Its UAVCAN driver sends classic frames only.

## 1. Connections P

| Name | From | Meaning |
|---|---|---|
| P01 `base` | `reg` 0 | starts on a word boundary, at least 0xc08 bytes |
| P02 `irq` | `interrupts` | one line. Required |
| P03 clock | `clock-frequency` | the clock of the part in Hz. Required, at least 1 MHz |
| P04 bus | `athrill,bus` | a CAN bus between machines. Without it, or in a run without buses, the part is alone: nobody sends and nobody acknowledges |

The bus decides who sends, when, and whether somebody acknowledged ([device bus](../../device-bus.md)). "Now" is the clock of the target.

## 2. Hidden state X

| Name | Type | Meaning |
|---|---|---|
| `regs` | 15 x u32 | what the registers keep, in the order of their offsets: MCR, CTRL1, RXMGMASK, RX14MASK, RX15MASK, ESR1, IMASK2, IMASK1, IFLAG2, IFLAG1, CTRL2, RXFGMASK, CBT, FDCTRL and FDCBT. ESR1 keeps ERRINT 1, ACKERR 13 and TWRNINT 17, called `flags` below |
| `rximr` | 64 x u32 | the mask of each mailbox |
| `ram` | 256 x u32 | the words of the mailboxes, from 0x80 on |
| `timer`, `timer_from` | 16 bits, u64 | TIMER at the clock `timer_from`. While the part is stopped, TIMER stands at `timer` |
| `locked` | 0 to 64 | the locked mailbox; 64: none |
| `serviced` | u64 | a bit for each mailbox: its frame was read, and it was unlocked after that |
| `holds`, `held` | bool, 18 x u32 only if `holds` | a frame that waits until the locked mailbox is unlocked: CS with its time stamp and CODE 0, ID and 16 words of data, 0 where the frame has none |
| `tec` `rec` | 0 to 255 | the error counters |
| `synced`, `sync_at` | bool, u64 | the part takes part in the bus, and the clock from which it does |
| `sending` | 0 to 2 | the part has a frame to send: 0 none, 1 given to the bus, 2 on the line alone |
| `started` `cancelled` `request` | bool, bool, u64, only if `sending` is 1 | the frame is on the line, the part took it back, and its number at the bus |
| `end` | u64, only if `sending` is 2 | when the frame is over |
| `from`, `frame` | 0 to 63, 18 x u32, only if `sending` | the mailbox, and its words when S02 took them. In CS, EDL is 0 with FDEN 0, BRS and ESI are 0 with EDL 0, BRS is 0 with FDRATE 0, and RTR is 0 with EDL 1. Data that the frame does not have is 0 |
| `owner`, `aborting` | bool, only if `sending` | the mailbox still belongs to that frame, and ABORT was written to it |
| `stamp` | 16 bits, only if `sending` | TIMER where the frame began |

| Condition | |
|---|---|
| C01 | the part is stopped while MDIS is 1, or FRZ and HALT are, and `sending` is 0. Else it runs. A frame that is given to the bus or on the line keeps it running |
| C02 | refused in an image: a bit that a register does not keep, a frame that waits without a locked mailbox, `synced` while stopped, `sending` without `synced`, `sending` 1 without a bus or with LPB, `from` or `locked` that B05 does not have, and a `frame` with EDL while FDEN is 0, with BRS or ESI without EDL, or with RTR and EDL. Words of `frame` and `held` after the end of their frame have no effect |
| C03 | worked out after a restore: whether it runs, the state of M04 and the level of I01. Nobody is told |

## 3. Behaviour F

A mailbox has the words CS, ID and 2 to 16 of data, at the place that B05 tells. CS has EDL 31 (the frame is CAN FD), BRS 30, ESI 29, CODE 24 to 27, SRR 22, IDE 21, RTR 20, DLC 16 to 19 and the time stamp 0 to 15. ID has PRIO 29 to 31, and the identifier in 0 to 28, a standard one in 18 to 28. The first byte is the highest of the first word of data.
CODE for receiving: 0 INACTIVE, 4 EMPTY, 2 FULL, 6 OVERRUN. For sending: 8 INACTIVE, 9 ABORT, 12 DATA. Mailboxes above MAXMB take no part, but keep their words. If MAXMB is more than there are, all take part.

| Register | At | Keeps | Of these only while stopped |
|---|---|---|---|
| MCR | 0x00 | 0xd4ef3b7f | 0x00233b7f: WRNEN 21, SRXDIS 17, IRMQ 16, LPRIOEN 13, AEN 12, FDEN 11, IDAM 8 and 9, MAXMB 0 to 6 |
| CTRL1 | 0x04 | 0xffffdcff | 0xffff10ff: all but the interrupt enables 10, 11, 14 and 15 |
| TIMER | 0x08 | 0 to 15 | |
| RXMGMASK RX14MASK RX15MASK | 0x10 0x14 0x18 | all | all |
| ECR | 0x1c | TEC 0 to 7, REC 8 to 15 | all |
| ESR1 | 0x20 | see R03 | |
| IMASK2 IMASK1 IFLAG2 IFLAG1 | 0x24 0x28 0x2c 0x30 | all | |
| CTRL2 | 0x34 | 0xcfff5800 | all |
| RXFGMASK, CBT | 0x48, 0x50 | all | all |
| mailboxes | 0x80 to 0x47f | all | |
| RXIMR n | 0x880 + 4n | all | all |
| FDCTRL | 0xc00 | 0x801b9f00: FDRATE 31, MBDSR1 19 and 20, MBDSR0 16 and 17, TDCEN 15, TDCOFF 8 to 12 | all but FDRATE |
| FDCBT | 0xc04 | 0x3ff77ce7 | all |

After a reset MCR reads 0x5980000f, CTRL2 0x00800000 and FDCTRL 0x80000100; all others are 0.

```text
Z01  reset from outside : every register and mailbox := its value after a reset, and Z02 without the bus.  The port on the bus has forgotten the frame
Z02  a write to MCR with SOFTRST 1 : a frame that is given to the bus is cancelled, and nothing more is heard of it.  `sending` := 0.  One that was taken back already is not cancelled again
     MCR := its value after a reset with MDIS as it was, whatever else is written.  IMASK, IFLAG, `flags`, `tec`, `rec`, TIMER := 0.  Nothing is locked, serviced or waits.  The others stay.  SOFTRST reads 0
R01  aligned accesses of 1, 2 and 4 bytes at the addresses of the table.  Others return -1 and change nothing.  So does a write of less than 4 bytes outside the mailboxes
R02  before each access H01, after it H02
R03  a read gives what is kept, and
     MCR : while stopped also NOTRDY 27, and LPMACK 20 if MDIS is 1, else FRZACK 24
     TIMER : its value now, then L03
     ESR1 : `flags`; 4 if `tec` or `rec` is 128 or more; 8 if `rec` is 96 or more; 9 if `tec` is; 18 if `synced`; 6 while a frame of its own is on the line, else 7 if `synced`.  Then ACKERR := 0
     CS of a mailbox that B05 has, also one above MAXMB, any part of it : then L02
W01  a write keeps the bits of the table.  Other bits are ignored, as are those "only while stopped" when it runs
W02  a write to MCR with RFEN 29 or DMA 15, or to CTRL2 with bit 15, returns -1 and changes nothing, unless it is Z02
W03  TIMER : counts on from the value.  A frame that began before gets the value as its time stamp
W04  IFLAG1, IFLAG2 : a 1 clears the bit.  ESR1 : a 1 clears ERRINT and TWRNINT
W05  a mailbox : the bytes are kept.  CS, any part of it, is W06
W06  write CS, with CODE as it is after the write :
     if `from` is this mailbox, `sending` not 0 and `owner` : ABORT with AEN 1 sets `aborting`, and CS stays.  Else `owner` := 0, CS := the value
     if not : ABORT with AEN 1 on a mailbox with DATA sets its bit of IFLAG.  CS := the value
     where CS changed, the mailbox is not serviced.  If it was locked, it is not any more, and the frame that waits for it is lost
W07  a write that changes FDEN, MBDSR0 or MBDSR1 : nothing is locked, serviced or waits.  The words stay where they are
B01  a bit has (PRESDIV + 1) * (4 + PROPSEG + PSEG1 + PSEG2) clocks of P03, of CTRL1.  With BTF 31 of CBT the fields of CBT hold instead : EPRESDIV 21 to 30, EPROPSEG 10 to 15, EPSEG1 5 to 9, EPSEG2 0 to 4
B02  a frame takes as long as athrill_can_frame_ns() gives for its bits, at P03 divided by B01 in whole bits per second, in whole clocks, rounded up.
     With bit rate switching the data has a rate of its own : P03 divided by (FPRESDIV + 1) * (3 + FPROPSEG + FPSEG1 + FPSEG2) of FDCBT : FPRESDIV 20 to 29, FPROPSEG 10 to 14, FPSEG1 5 to 7, FPSEG2 0 to 2
B03  TIMER counts one for each bit from `timer_from`, modulo 65536, while the part runs
B04  the frame of a mailbox : IDE, RTR, the identifier, and DLC.  Classic : more than 8 is 8 bytes, and with RTR there is no data.
     With EDL and FDEN 1 it is CAN FD : DLC 9 to 15 are 12, 16, 20, 24, 32, 48 and 64 bytes, RTR has no meaning, and it switches the bit rate with BRS and FDRATE.  Bytes that the mailbox does not have are 0
     With FDEN 0, EDL, BRS and ESI have no meaning
B05  the mailboxes lie one after the other from 0x80 on, in two halves of 512 bytes, each as many as fit in.  One has 8 bytes of CS and ID, and 8 of data.
     With FDEN 1 it is 8, 16, 32 or 64 bytes of data for 0 to 3 in MBDSR0 (first half) and MBDSR1 (second half).  The words that are left over are only kept
M02  the part begins to run : `timer_from` := now, `sync_at` := 11 bits later, rounded up.  At `sync_at` `synced` := 1 and S02
M03  the part stops : `timer` := TIMER, `synced` := 0
M04  the bus is told RECEIVE while `synced` is 1 and LPB 0, and ACKNOWLEDGE with it while LOM is 0; each when it changes
S01  the next mailbox : of those with DATA, the lowest number with LBUF 1.  With LBUF 0 the one whose frame wins on the line (athrill_can_priority), the lowest number of equal ones.  With LPRIOEN 1 a lower PRIO comes before that
S02  if `sending` is 0, `synced` 1, MDIS and freeze not asked for, LOM 0, not E01, and S01 gives a mailbox : `from` and `frame` := it, `owner` := 1.
     With a bus and LPB 0 it is given to the bus, to begin from now on, also when `sync_at` is past.  Else it is on the line at once, with `stamp`, until `end`
S03  a frame that is given to the bus and not yet on the line is taken back, when S01 gives another mailbox, `owner` is 0, `aborting` is 1, or S02 would not send.  After the answer of the bus S02 begins anew
S04  the bus says : started : `stamp` := TIMER.  Lost the arbitration : nothing, the bus tries again.  Sent : S05.  Not acknowledged : S06 with E02.  Cancelled : S06
     Before it H01.  What it says of a frame that is not `request` has no other effect.  After the others but started and lost, H02
S05  the frame was sent : if `owner`, CS gets `stamp` and CODE 8, or 4 with RTR 1, and its bit of IFLAG := 1.  `tec` - 1, not below 0.
     With SRXDIS 0 the part receives it too, by A02 with `stamp`, also in the mailbox that is now EMPTY.  CS and the data are those of `frame`, so DLC is what the mailbox had
S06  it was not : if `owner` and `aborting`, CODE := 9 and its bit of IFLAG := 1.  Else the mailbox keeps DATA and S02 tries again
E01  nothing would change any more : no bus, LPB 0, `tec` 128 or more, ACKERR 1 and ERRINT 1.  Then nothing is sent until the program clears one of them
E02  ACKERR and ERRINT := 1.  `tec` + 8 if it is below 128.  TWRNINT := 1 when `tec` comes to 96 or more with WRNEN 1
A01  a frame from the bus counts, if it began when `synced` was 1 already, and LPB is 0.  With FDEN 0 a CAN FD frame is dropped, with one message on the console.
     Others : `rec` - 1, not below 0, and 127 if it was above 127.  Then A02 with TIMER where the frame began, which the bus tells, else now without its length by B02
A02  a remote frame with RRS 17 of CTRL2 0 is dropped.  Of the mailboxes with EMPTY, FULL or OVERRUN that match by A03 :
     IRMQ 0 : the lowest number.  IRMQ 1 : the lowest that is EMPTY or serviced, or the highest number if none is.  If it is locked the frame waits for it, in place of one that waited.  Else L01
A03  the mask is RXIMR n with IRMQ 1, else RX14MASK for 14, RX15MASK for 15 and RXMGMASK.  A bit of 1 compares the same bit of ID, for a standard frame only 18 to 28
     IDE is always compared with EACEN 16 of CTRL2 0, RTR never.  With EACEN 1 bit 30 of the mask compares IDE, and 31 RTR
L01  the frame goes in : CODE 2 if the mailbox was EMPTY or serviced, else 6.  CS := CODE, IDE, SRR as IDE, RTR, DLC, the time stamp, and EDL and BRS of a CAN FD frame, the rest 0.  ID := the identifier, the rest 0.  Of the data only the bytes of the frame change, none with RTR 1, and those that the mailbox does not have are lost.  Its bit of IFLAG := 1, not serviced
L02  a read of CS : if another mailbox is locked, L03.  Then this one is locked if it is FULL or OVERRUN, or EMPTY with IRMQ 0
L03  the locked mailbox is unlocked : serviced, unless it is EMPTY.  Then the frame that waits goes in by L01
H01  what is due up to now, in order : M02, and the end of a frame that is alone : with LPB 1 S05, else S06 with E02.  Then M03 or S02, at that time
H02  M02 or M03, S02 or S03, M04, I01
I01  the interrupt line is high exactly while IFLAG and IMASK have a bit in common, ERRINT and ERRMSK 14 of CTRL1 are 1, or TWRNINT and TWRNMSK 11 are
I02  a tick : H01, H02.  While the line is high, it is raised again when no handler is active, and the next tick is 1 clock later.
     Else the next tick is at `sync_at` or `end`, or there is none.  The contract is a deadline
```

## 4. What the sources leave open

| | Open point | Choice |
|---|---|---|
| U1 | Which registers SOFTRST resets | Z02. NuttX and NXP's driver write all they use after it |
| U2 | Freeze while a frame is on the line or waits | The one on the line ends first. The one that waits is taken back |
| U3 | A frame for a locked mailbox, and a second one | It waits, and the second takes its place |
| U4 | Which mailbox is overwritten with IRMQ 1 when none is free | The highest number that matches |
| U5 | A mailbox that is rewritten while its frame is on the line | The frame goes out as it was, and sets no flag |
| U6 | The time stamp is of the beginning of the identifier | That of the frame, one bit before |
| U7 | TIMER while stopped | It stands |
| U8 | Retries of a frame that nobody acknowledges on a machine without a bus | They end when they would change nothing more, E01. So a program that does not look costs no time |
| U9 | A CAN FD frame that is longer than its mailbox | Sent with bytes of 0, received without what does not fit in |
| U10 | CODE of other values, as 3 of NuttX for the erratum ERR005829 | Kept, no effect |

The part gives the bus one frame at a time (S02), and hears at the end of a cycle of the bus that it was sent or taken back. So the next one may begin up to one cycle later than on the chip.
With a cycle that is not longer than the shortest frame, 47 bits, this is less than one frame. With the default of 1 ms it is at most about one frame in each cycle. None is lost.

## 5. Left out

The receive FIFO and its DMA: a program that asks for one of them gets a bus fault at that access. So does one that reads ESR2, CRCR, RXFIR or FDCRC.
Bus off and other errors than a missing acknowledgement, as the bus has none. Automatic answers to remote frames, wake-up, TSYN, doze, and the compensation of the transceiver's delay: their bits are kept and have no effect.
