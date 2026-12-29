# STM32H7 FDCAN

Code: `src/models/stm32_fdcan.c`, `src/models/stm32_fdcan_filter.c`, `src/can_frame.c`. Manual: RM0433, 56. Section numbers without a manual are of
that chapter, so 5.15 is 56.5.15. Our rules: `docs/design/stm32-fdcan.md` and `docs/device-bus.md` (DB-01 and so on).
Tests: `tests/state/stm32_fdcan.c`, `tests/test_stm32_fdcan_state.c`, `tests/test_stm32_fdcan.c`, `tests/test_stm32_fdcan_bus.cpp`.

A CAN controller with 32 slots for sending, two receive FIFOs, 64 receive buffers and a FIFO of events. Frames and filters are in the message RAM.
It belongs to the memory, which saves it once for all controllers. A slot is read when it is requested. The part keeps that copy.

## 1. Parameters P

| Name | From | Meaning |
|---|---|---|
| `base` | `reg` | one window of 0x400 bytes |
| `ram` | `message-ram-reg` | the message RAM. All offsets are from here |
| `irq[0], irq[1]` | `interrupts` | two lines |
| `hz, rate` | `clocks`, board | the kernel clock, and the clocks of the machine in a second |
| `port` | `athrill,bus` | the bus, or none. Without it nobody acknowledges |
| events | CPU, bus, memory | read, write, reset, tick, a frame with its start if that is known, answers to what was booked, errors of the RAM |

## 2. Hidden state X

| Name | Type | Meaning |
|---|---|---|
| `r` | u32 | the words that keep something: the settings of V01 and V02, CCCR, TEST, IR, HPMS, NDAT1, NDAT2, TXBRP, TXBCR, TXBTO, TXBCF, and all from 100 on |
| `mode` | init, sync, ready | |
| `normal` | clock | when sync ends or has ended |
| `tec, cel` | u8 | the error counter, and errors since the last look |
| `lec, dlec, seen` | | the last results, and whether an FD frame came |
| `origin, wraps` | clock, count | the time stamp began here, and TSW told so many wraps |
| `ring[0], ring[1], ring[2]` | get, put, fill | the two FIFOs and the events. After a change of the size under CCE none of the three follows from the others |
| `g, p` | u8 | get and put of the sending FIFO, from its first slot |
| `slot[i]` | h, j, 64 bytes | what was read at the request. As long as it is pending, booked or `local` |
| `booked, tag, withdrawn, once` | | for a slot: the bus has it under this number, was told to cancel it, and DAR at the booking |
| `local, end` | slot or none, clock | the attempt without the bus. It can still be ahead (`pause`) |
| `pause` | clock | with TXP the next frame does not start before it |
| `told, raised` | bits | the last state told to the bus, and the last interrupts |
| `said` | 2 bits | a message to the user was printed once |

### Conditions

| | |
|---|---|
| C01 | CCE only with INIT. CSA can be there without it (N2) |
| C02 | `tec` is at most 135 |
| C03 | TEST is 0 without CCCR.TEST |
| C04 | `local` only in mode ready |
| C05 | TXBCR only for slots that are pending |

### Worked out, never saved

```text
CCCR  INIT,CCE,ASM,CSA,CSR,MON,DAR,TEST,FDOE,BRSE = bits 0 to 9   TXP = bit 14      loop = TEST bit 4
IR    RF0N,W,F,L = bits 0 to 3   RF1N,W,F,L = bits 4 to 7   HPM,TC,TCF,TFE = bits 8 to 11   TEFN,W,F,L = bits 12 to 15
      TSW,MRAF,DRX = bits 16,17,19   ELO,EP,EW = bits 22 to 24   PEA = bit 27   ARA = bit 29
d = TXBC bits 21:16, at most 32       q = TXBC bits 29:24, at most 32 - d       queue = TXBC bit 30
size  = bits 22:16 of RXF0C, RXF1C, at most 64, bits 21:16 of TXEFC, at most 32
room  = 8,12,16,20,24,32,48,64 bytes by RXESC, TXESC      an element is at start + i * (8 + room), an event at start + i * 8
id    = h bits 28:0 with h bit 30 (extended), else h bits 28:18      remote = h bit 29
fd    = FDOE, j bit 21, not remote        fast = fd, BRSE, j bit 20
length = j bits 19:16 : 0 to 8,12,16,20,24,32,48,64, without fd at most 8
N, D  = (prescaler + 1) * (both segments + 3), of NBTP and DBTP       bits(n) = n * N * rate / hz, rounded up
count(t) = 0 unless TSCC bits 1:0 are 1 and t >= origin.  Else (t - origin) * hz / rate / (N * (TSCC bits 19:16 + 1)), rounded down twice
rank  = the identifier as it goes over the line, then data before remote.  The lower one wins
direct = no bus, or MON
```

### What F needs in addition

| For | |
|---|---|
| N4 | for a slot on its way: the time stamp of its start. Without the bus also the clock of its start |

## 3. F

`T` is now. Every access, answer, frame and tick first does D01, M05, D02.

Reset and accesses:

```text
Z01  reset : X := 0, INIT := 1, the settings as in the manual, lec, dlec := 7, local := none.  Then Z02
Z02  CCE rises : TXBRP, TXBCR, TXBTO, TXBCF, HPMS := 0, nothing is booked, ring, g, p := 0.  IR, NDAT1 and NDAT2 stay
R01  outside 0..0x3FF, size not 1,2,4, not aligned, a write that is not 4 bytes, no place for the result : return -1
R02  read : 0 : 32141218   4 : 87654321   TEST : r, bit 7 is 1   TOCV : TOCC bits 31:16   TXBAR : 0
R03  TSCV : count(T), 16 bits
R04  ECR : tec, cel at 23:16.  cel := 0
R05  PSR : lec, bit 3 : ready, bit 5 : tec >= 128, bit 6 : tec >= 96, dlec at 10:8, seen at 13:12.  lec, dlec := 7, seen := 0.  Then T07, M06
R06  RXF0S, RXF1S, TXEFS : fill, get at 13:8, put at 21:16, bit 24 : full, bit 25 : the flag "lost" of IR
R07  TXFQS : 0 without q.  FIFO : free, d + g at 12:8, d + p at 20:16, bit 21 : free = 0.  free is (g - p) mod q, for g = p : q, or 0 if p is pending
     queue : the first from p on that is not pending at 20:16, bit 21 : there is none
R08  another word : r.  A short read has its bytes of the word, with the effect of all
R09  a reserved word (08, 30 to 3C, 4C, 60 to 7C, 8C, E8, EC, FC), read or written : ARA := 1.  Then M06
```

Writes:

```text
V01  DBTP, RWD, NBTP, TSCC, TOCC, TDCR, GFC, SIDFC, XIDFC, XIDAM, RXF0C, RXBC, RXF1C, RXESC, TXBC, TXESC, TXEFC : only with CCE.  r := its bits
V02  IE, ILS, ILE, TXBTIE, TXBCIE, RXF0A, RXF1A, TXEFA : r := its bits
V03  NBTP, TSCC, if it was taken : V06
V04  TEST : r := bits 6:4, only with CCCR.TEST
V05  IR, NDAT1, NDAT2 : the bits that are 1 go
V06  TSCV : origin := T, wraps := 0
V07  from 100 on : r := v, always
V08  after each write : T07, then M06
```

Modes, 4.1, 5.6:

```text
M01  CCCR : INIT, CSR from v.  CSA stays, and INIT with it.  Open (INIT and CCE were 1) : all others from v.  Else ASM, MON, TEST can only go
M02  CCE from v if INIT was and is 1, else 0.  Without CCCR.TEST : TEST := 0.  CCE rises : Z02.  INIT rises : M04
M03  INIT falls : mode := sync, normal := T + bits(11)
M04  stop : local := none.  If it was to be cancelled : B08 without success.  Each booked slot : T10.  What is pending stays
M05  T >= normal in mode sync : ready.  T07 from T, without a bus from normal
M06  settle : without CSR CSA := 0.  Else with INIT, or with nothing pending, booked or local : INIT, CSA := 1, with M04.  Then M07, I01
M07  what the bus may expect has changed : -> bus : 0 unless ready and not loop, 1 : receives, 3 : acknowledges too (not MON)
```

Time and interrupts, 4.1, 5.15 to 5.18:

```text
D01  count(T) / 65536 is not wraps : wraps := it, TSW := 1
D02  local, and T >= end : local := none.  The frame ended at end, unacknowledged : B04 or B05.  T07 from end.  Again
D03  tick : the above, M06.  Return the clocks to normal in sync, to end with local, and to the next wrap if TSW is enabled and 0
I01  line 0 : IR & IE & ~ILS, line 1 : IR & IE & ILS, each if ILE has its bit.
     A line that is up, and was not in raised or whose handler does not run : -> irq.  raised := the lines
```

Sending, 4.3, 5.34 to 5.43, DB-41 to DB-45:

```text
T01  TXBAR, not with CCE, with MON only in loop : each slot below d + q that is written 1 and not pending, the lowest first
T02  h, j and the data are read, up to room.  Bytes beyond are CC.  Now pending, TXBTO and TXBCF := 0
T03  the RAM fails : MRAF := 1, ASM := 1, and no further slot
T04  a slot from d on : p := (p + 1) mod q
T05  TXBCR, not with CCE : a slot that is booked or local : TXBCR := 1, T10
T06  another one below d + q, pending or not : B08 without success
T07  look what can go, from clock t on, not before pause : only when ready, without ASM, with MON only in loop.
     direct : not with local, and not if an attempt shows nothing : tec >= 128, lec = 3, PEA is 1, no DAR, no loop
T08  the slots that compete : pending, and below d, or in a queue, or d + g.  Of these each that is not booked, the lowest first :
T09  another one that competes has the same rank, or direct or TXP : the lower rank, then the lower slot, goes first.
     It is better : this slot waits.  It is worse and booked : T10 for it, and this slot waits
T10  -> bus : cancel, once
T11  -> bus : from the later of t and T, K04, the frame.  once := DAR, booked, tag := the number
T12  direct : local := this slot, end := t + K04.  No other one now
T13  g goes on to the next slot that is pending, at least one step and not beyond p.  None is : TFE := 1
```

Answers of the bus, and ends without it:

```text
B01  unknown, or it has started : the time stamp of the slot := count(T).  Nothing else, no M06
B02  it lost the arbitration : with once B08 without success.  Else it stays booked, nothing else, no M06
B03  cancelled : with TXBCR B08 without success.  Else it is only no longer booked.  After B02 to B05 : T07, M06
B04  no acknowledge, not loop : E02.  With once or TXBCR : B08 without success
B05  sent, or loop : E01.  Then B06, tec one less by E03, B07, B09, B08
B06  j bit 23 : an event by Q01, Q02 : h with bit 31 : tec >= 128, then the count of the start, length code at 19:16, fast, fd at 20,21,
     1 at 23:22, or 2 with once or TXBCR, and j bits 31:24
B07  loop : seen as in A02, then A03 to A12 with the own frame
B08  the end : TXBRP, TXBCR := 0.  Success : TXBTO := 1, TC if TXBTIE.  Without, or with TXBCR : TXBCF := 1, TCF if TXBCIE.
     It was pending and is d + g of a FIFO : T13
B09  TXP : pause := the end + bits(2)
```

Receiving, 4.3, 4.19 to 4.23, 5.19 to 5.33:

```text
A01  ready, not loop, and the start is not before normal.  Start not known : T + bits(1) >= normal + K04, and the start is T - K04
A02  fd without FDOE : gone.  Else E01, and with fd seen := 2 + fast
A03  remote, and GFC bit 1 (standard) or 0 (extended) : gone
A04  the elements from 0 on, at most 128 or 64.  The RAM fails : MRAF := 1, gone
A05  standard : type 31:30, action 29:27, a 26:16, b 10:0.  Extended : action 31:29, a 28:0, then type 31:30, b 28:0.
     x := id, extended id & XIDAM.  Action 0 : no.  Type 0 : a <= x <= b, 1 : x is a or b, 2 : (x xor a) & b = 0,
     3 : extended and a <= id <= b
A06  action 7 : x = a, and NDAT bit b mod 64 is 0
A07  none fits : to FIFO 0 or 1 by GFC 5:4, 3:2.  2 and 3 : gone
A08  action 3 : gone.  4 : only A11
A09  action 1, 5 : FIFO 0, 2, 6 : FIFO 1 : Q01, A12, Q02
A10  action 7 : A12 in buffer b mod 64.  Then, if b bits 10:9 are 0, its NDAT bit and DRX := 1
A11  action 4 to 6 : HPM := 1, HPMS := extended at 15, the element at 14:8, 7:6 : 0 no FIFO, 1 lost, 2 or 3 in FIFO 0 or 1, its place at 5:0
A12  -> RAM : id as in h, then count of the start, length code at 19:16, fast, fd at 20,21, the element at 30:24, bit 31 : none fitted.
     Then the data up to room, the last word with zeros.  The RAM fails : MRAF := 1, and for a FIFO it is lost, without Q02
```

Rings and errors, 4.4, 5.12 to 5.15:

```text
Q01  no size, or full without overwriting (RXF0C, RXF1C bit 31) : the flag "lost"
Q02  put := put + 1.  Full : get := put.  Else fill + 1, and "watermark" when it reaches the mark, "full" when it reaches size.  "new"
Q03  RXF0A, RXF1A, TXEFA, with a size : get := (r + 1) mod size, fill := (put - get) mod size
E01  a good frame : with fast dlec := 0, else lec := 0
E02  lec := 3, PEA := 1.  tec < 128 : 8 more by E03, and cel one more, at 255 instead ELO := 1
E03  tec >= 96 changes : EW := 1.  tec >= 128 changes : EP := 1
```

The length of a frame, ISO 11898-1, DB-42:

```text
K01  0, id (extended : its upper 11, 1, 1, its lower 18), remote, 0 if standard, fd, 0 if fd or extended, with fd : fast, 0.  The code, the bytes
K02  not fd : the CRC of these bits, 15 bits by 4599.  After five equal bits the line has one more, the other way, that counts too
K03  fd : as many more, and 27 bits up to 16 bytes, else 32
K04  13 bits for the end.  All at hz / N, but with fast from the bit after "fast" to the CRC at hz / D.  Each part up to ns, the sum up to clocks
```

## 4. Test specifications

### 1. As F says

16 clocks for a bit. A frame with ID 1 and no data has 800, and sync ends at 176.

| Test | Lines | Do | Then |
|---|---|---|---|
| F01 | R01, R02, R08, R09, V01, V02, V07, Z01 | all words with all ones, open. Then closed, and the reserved word 30 | the bits of the manual. ARA |
| F02 | M01 to M07 | wait 176 clocks. A clock stop when idle, and while a frame waits. One write of 0 | state 3 at 176. CCCR 19 at once, and after the frame. INIT stays at the first write |
| F03 | T01, T02, T11, K01, K02 | three slots. The RAM changes after the request | 800, 848 and 768 clocks. The old frame goes |
| F04 | A03 to A08, Q01 | mask, reject, dual, disabled, remote, none fits | FIFO 0, FIFO 1 or gone |
| F05 | A05, A06, A10 | an extended ID with XIDAM into buffer 33, twice. A standard one into 3 | NDAT stops the second |
| F06 | A09, A11, Q01 to Q03 | priority into a FIFO of two. Overwriting | HPMS 80, 81, 40. Full, then lost. The oldest goes |
| F07 | R07, T08 to T10, T13 | one slot and a FIFO of two. A queue with equal IDs | the FIFO in turn, TFE. The lower slot waits for the cancelled one |
| F08 | T05, T06, B03, B08 | cancel: free, booked, started with and without success. A hole in the FIFO | TXBCF, with success TXBTO too. g jumps the hole |
| F09 | B02, B04 to B06, E02 | a loss, a miss. With DAR and events | it stays booked. TXBCF, events, then lost |
| F10 | M07, T01, T12, B07 | MON, ASM, loop with and without the bus | nothing is taken, nothing is sent, the own frame comes back |
| F11 | K03, A02 | 12 bytes in a room of 8, without and with FDOE and BRSE | 8 bytes, 12 with CC |
| F12 | D02, K04 | 12 MHz to 8 MHz, three frames without the bus | 534 clocks each |
| F13 | D01, D03, V03, V06 | the time stamp at its end. NBTP closed, TSCV | TSW after 196608 clocks. Only TSCV starts it again |
| F14 | A01, B01, B06 | told 304 clocks late. TSCV written during a frame | the count of the start |
| F15 | M04, B01, Z02 | INIT with two booked slots, then CCE | both are cancelled, what was on the line counts. After CCE answers mean nothing |
| F16, F17 | E02, E03, R04, R05, T07 | misses without the bus, until nothing shows. On the bus above 128 | EW, EP. One more after PSR or IR. 135 is the most |
| F18 | I01 | both lines, with handlers that run and end | told again only when it does not run |
| F19 | T03, A04, A12 | each access of the RAM fails | MRAF, ASM. The FIFO is as before |
| F20 | B09, T09, M04 | TXP, and a better slot in the pause. INIT with a cancelled frame on the way | from 1008 on. It does not go out again |
| F21, F23 | A01, A02 | an FD frame without FDOE. Starts at 164 and 180, and unknown ones | gone. 176 is the limit |
| F22 | Q03, T04, B08 | an acknowledge of an empty FIFO. Slot 3 first in a queue. No enables | get 2, fill 1. No TC, no TCF |
| F25 | T07, T12, B01 | loop without the bus, then MON goes (O3) | the frame goes both ways and comes back twice |
| F26 | R06, Q03 | the sizes change after an acknowledge | get 5, put 0, fill 3 with a size of 3 |

### 2. Goes on the same

| Test | Moment | Then |
|---|---|---|
| S00 | all words are written | they read back |
| S01 | during sync | ready at the same clock |
| S02 | a FIFO is full | the same place, and lost |
| S03 | a slot is withdrawn | the answer, and no second cancel |
| S04 | a frame without the bus | its end |
| S05 | the time stamp began later than the machine | the same count |
| S06 | PSR was not read | the same result, once |
| S07 | a handler runs | no second interrupt |
| S08 | the pause after a frame | the next start |
| S09 | INIT, and slots are still booked | their answers count |
| S10 | get, put and fill do not follow from each other | the same status |
| S11 | the slot of a frame on its way is over (O3) | the frame ends with the same data |
| S12 | tec above 128 | 127 only after enough good frames |

### 3. Nothing too much

| Left out | Then |
|---|---|
| `regs`, each word | a wrong readback, filter, length or interrupt |
| `state`, `normal_at` | another begin, or a frame too early is taken |
| `errors`, `logged`, `lec`, `dlec`, `received_fd` | wrong ECR or PSR, and attempts that show or not |
| `timestamp_from`, `timestamp_wraps` | a wrong stamp, TSW too often |
| `get`, `put`, `count`, each ring | another place or status |
| `fifo_get`, `fifo_put` | another slot |
| `on_line`, `line_free_at`, `pause_until` | no end, or another clock |
| `bus_state`, `asserted` | a state or an interrupt too much |
| `transmit`, each member | another frame, or an answer that nobody knows |
| `ram_failed`, `fd_dropped` | only the message to the user is printed again |

## 5. Comparison with the code

| Member | Class | Meaning |
|---|---|---|
| `target_ops, target, resources, context, rate, kernel_hz, path, base, ram, irqs, on_bus` | P | |
| `regs` | X | `r`. The words that nothing writes are not saved |
| `state, normal_at` | X | `mode, normal` |
| `errors, logged, lec, dlec, received_fd` | X | `tec, cel, lec, dlec, seen` |
| `timestamp_from, timestamp_wraps` | X | `origin, wraps` |
| `receive, events` | X | `ring` |
| `fifo_get, fifo_put` | X | `g, p` |
| `transmit` | X | `slot, booked, tag, withdrawn, once`. Of a slot that is not pending, booked or `on_line` only that it is not booked |
| `on_line, line_free_at, pause_until` | X | `local, end, pause` |
| `bus_state, asserted` | X | `told, raised` |
| `ram_failed, fd_dropped` | X | `said` |

### Existing bugs

The toggles of the test. The formula with all of them set is the code. All are in #323.

| | Code | F and source | Seen by the program | X may change |
|---|---|---|---|---|
| N1 | a reserved word does not set ARA | R09, 5.15, table 513 | F01 | no |
| N2 | one write ends the clock stop and clears INIT | M01, 4.1 | F02: it runs at once | no |
| N3 | the start of a received frame is worked out from its end | A01, DB-14 | F14, F23: a late frame has a wrong stamp, one heard in part is taken | no |
| N4 | the same for a sent frame | B01, B06, table 506 | F14 | yes, the stamp of the start |
| N5 | a received frame that cannot be stored takes its place all the same | A12, 5.15 | F19: old data can be read as new | no |
| N6 | without the bus: a cancelled frame goes out again after INIT | M04, 5.37 | F20 | no |
| N7 | in loop an FD frame does not show in PSR | B07, 5.13 | F10 | no |
| N8 | NBTP and TSCC start the time stamp again, also when they are closed | V03, 5.7, 5.8 | F13 | no |

### Open

F does what the code does. X would not change, but for O1 and O3.

| | Question | Issue |
|---|---|---|
| O1 | The clock stops as soon as nothing waits. The manual wants an idle line, and the bus does not tell that | #323 |
| O2 | p counts requests, whichever slot of the FIFO or queue they are for. The manual wants the slot of put | #323 |
| O3 | INIT keeps what is pending, CCE does not wait for the bus. MON keeps what was requested before it. MON cleared in loop sends a slot twice | #323 |
| O4 | TXBTIE and TXBCIE stop the flag, not only the interrupt | #323 |
| O5 | an acknowledge of a wrong place is taken modulo the size. 5.21 has up to 128 extended filters, 4.23 64 | #323 |
| O6 | an event that cannot be written counts | #323 |
| O7 | the time stamp starts again with a new NBTP or TSCC. The manual does not say whether the prescaler does | #323 |
| O8 | 4.1 and 5.6 differ about ASM, and tables 489 and 493 about the room of an element | #323 |
| O9 | the event shows the error state, not the bit that was sent | #323 |
| O10 | which words of the time-triggered part are reserved, and on FDCAN2 all of them. All keep what is written | #323 |

### Simplifications

| | What | Written in |
|---|---|---|
| L1 | No time-triggered operation, timeout counter, watchdog, delay compensation or calibration. The time stamp of TIM3 is 0 | `docs/design/stm32-fdcan.md` |
| L2 | The only error is a missing acknowledge. No receive errors, no bus off, no error frame against an FD frame | the same, and `drop_fd` |
| L3 | A frame moves as a whole, and the filters take no time | the same |
| L4 | A frame is as long as with an active sender, also from a passive one | the comment in `athrill_can_frame_ns` |
| L5 | An attempt that shows nothing is left out | the comment of `attempt_shows` |

## 6. Decisions

A line changes only together with F.

| | Considered | Decided, and why |
|---|---|---|
| `put` | work it out from get and fill, or save it | saved. S10 shows a case where it does not follow |
| the data of a slot | while it is pending, or as long as somebody uses it | the second. After CCE or in O3 an answer still needs them |
| the message RAM | here, or with the memory | with the memory. Both controllers use one |

### Checked by running

`tests/state/stm32_fdcan.c` compares F with the code in 8 runs and 36 scripts, and a restored part with one that was not interrupted. Each of the
260 values is needed, and 2000 saves with broken values do no harm.
