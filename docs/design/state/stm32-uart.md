# STM32 USART and UART

Code: `src/models/stm32_uart.c`, for the F7 and the H7. Manuals: RM0410, 34 (F7) and RM0433, 48 (H7).
Board rules: `docs/spec/model-uart.md`, ADV-UART-B001 to B011, and `docs/spec/items-uart.md`, ADV-UART-001 to 008. A line between machines:
`docs/device-bus.md`.
Tests: `tests/state/stm32_uart.c`, `tests/test_stm32_uart_state.c`, `tests/test_stm32_uart.c` and, for the settings of a host link,
`tests/test_stm32_uart_link.c`.

## 1. Parameters P

| Name | From | Meaning |
|---|---|---|
| `base` | `reg` | one window of 0x400 bytes. It says which of the eight ports this is. 1, 2, 3 and 6 are USARTs, the others UARTs |
| `h7` | `athrill,stm32h7-uart` | the H7, else the F7 |
| `rate, d` | board, a table in the code | the clocks of a second, and those of one clock of the port: 2 for ports 1 and 6 of the F7, else 4 |
| `irq` | `interrupts` | one line |
| `chip` | child | at most one. It gets bytes and gives bytes |
| `peer` | `athrill,peer-line` | how the chip's line is set: baud, 7 or 8 data bits, parity (0 none, 1 odd, 2 even), 1 or 2 stop bits, inverted. Or nothing |
| `bus` | `athrill,bus` | the line goes to another machine. Then there is no chip and no link |
| `link` | host, `..._UART<n>_TCP_PORT` or `_UDP_PEER_<k>` | the line goes to a program on the host. The chip gets nothing then |
| `con` | host, `..._CONSOLE_UART` | the console, 3 if not set. Its settings are the next ones. Without `bus` the debugger's bytes come here too |
| `file, delay` | `..._UART_RX_FILE, _RX_DELAY_MS` | a file as input, and when input begins. Not with `bus` |
| `term` | host, ABI 1.25 | bytes typed at a terminal, each with its clock. Not with `bus` |
| `output` | `..._UART_TX_FILE` | a file for what is sent |
| `instant` | `..._UART_TX_INSTANT` | a character takes no time to send. Not with `bus` |
| `txdma` | `..._UART_TX_DMA` | without it nothing is asked of the DMA for sending |
| events | CPU, DMA, chip, host, bus | read, write, tick, reset, a byte. **The DMA answers a request within the call that tells it**, with accesses of its own |

## 2. Hidden state X

| Name | Type | Meaning |
|---|---|---|
| `c1, c2, c3, b, gt, rt` | u32 | CR1, CR2, CR3, BRR, GTPR, RTOR with all their bits |
| `last` | u8 | the last byte written to TDR |
| `tx` | 0 or 1 | a character waits behind the one that is sent. It is `last` |
| `end` | clock or none | when the character that is sent has left. The byte itself has gone out already (N5) |
| `TC, ORE` | bits | flags of ISR |
| `front` | u8 | what RDR reads, also after it has been read |
| `rx` | 0 or 1 | RDR is full |
| `q` | 0..1024 bytes | input that waits, the oldest first: from the debugger and, by N2, from the chip and the bus |
| `next` | clock | no input before it |
| `gate` | clock | nothing from the terminal before it. With `term` only |
| `since` | clock | since when the port listens. With `term`, while it listens |
| `poll` | clock or 0 | the file was at its end, and is looked at again then. With `file` only |
| `at` | u64 | how much of the file has been read. A hash of it goes with it, so that another file is refused |
| `seen` | bits | `cause` at the last tick with UE |
| `bad, lost` | bits | the warnings that have been given: another speed at the other end, an overrun. With `bus` only |

### Conditions

| | |
|---|---|
| C01 | `tx` = 1 only with `end`. With `end` TC is 0. `end` can be due, but not taken yet |
| C02 | without UE there is no `end`, `rx` = 0 and ORE = 0 |
| C03 | with `bus`, `q` and `rx` together are at most 16 |
| C04 | `since` is not later than now |
| C05 | the requests to the DMA and what the bus was told are what I01 and V05 give |

### Worked out, never saved

```text
CR1   UE,RE,TE = bits 0,2,3  IDLEIE,RXNEIE,TCIE,TXEIE = bits 4 to 7  PS,PCE,M0,OVER8,M1,FIFOEN,TXFEIE,RXFFIE = bits 9,10,12,15,28,29,30,31
CR2   STOP = bits 13:12, RXINV = bit 16
CR3   EIE,DMAR,DMAT,OVRDIS = bits 0,6,7,12     TXFTIE,TCBGTIE,RXFTCFG,RXFTIE,TXFTCFG = bits 23,24,27:25,28,31:29
sending = UE and TE      listening = UE and RE      fifo = h7 and FIFOEN
w = 7 with M1, 9 with M0, else 8     n = w - 1 with PCE, else w     par = 0, or with PCE 1 for PS, else 2     stop = 1, 0.5, 2, 1.5 for STOP
div = b & 0xFFFF, with OVER8 8 * (b >> 4 & 0xFFF) + (b & 7)          baud = rate / (d * pre * div), rounded down, 0 for div = 0
pre = 1, 2, 4, 6, 8, 10, 12, 16, 32, 64, 128 or 256 for p           span = (1 + w + stop) * d * pre * max(div, 1)
ISR   ORE,IDLE,RXNE,TC,TXE = bits 3 to 7     BUSY,TEACK,REACK,TXFE,RXFF,TCBGT,RXFT,TXFT = bits 16,21,22,23,24,25,26,27
      RXNE = rx not empty        TXE = length(tx) < troom      TEACK = sending      REACK = listening     BUSY = in is there
      TXFE = fifo, tx empty and not quiet      RXFF = fifo and length(rx) = 16      TCBGT = guard
      RXFT = fifo and length(rx) >= level(RXFTCFG)      TXFT = fifo, UE and 16 - length(tx) >= level(TXFTCFG)
      level = 2, 4, 8, 12, 14, 16 for 0 to 5, never for 6 and 7
troom = 16 with fifo, else 1       rroom = the same, but 1 with OVRDIS
cause = with UE, the flags whose enable is set.  ORE: RXNEIE or EIE
```

### What F needs in addition

| Name | Type | Meaning |
|---|---|---|
| `p` | 0..15 | PRESC of the H7 |
| `last, front` | u9 | instead of u8 |
| `tx, rx` | up to 16 of u9 | all that waits, not only one |
| `out` | idle or a character | what is on the line until `end` |
| `in` | a character, its end | what the chip sends now |
| `tail` | up to 1024 bytes | what the chip sends after it. `q` is for the debugger only |
| `gap` | clock or none | when the line has been quiet for a character |
| `IDLE, guard, quiet` | bits | IDLE and TCBGT of ISR. `quiet`: TXFE was cleared while empty |
| `since` | clock | also with `bus` |

## 3. F

For address `A`, size `z` and value `w`: `D = A - base`, `j = D & ~3`, `s = 8 * (D & 3)`, `mask = ((1 << 8z) - 1) << s`, cut to 32 bits,
`v = w << s & mask`. `T` is now. The words are at 00 to 2C: CR1, CR2, CR3, BRR, GTPR, RTOR, RQR, ISR, ICR, RDR, TDR, PRESC.

Reset and accesses, RM0410 34.8, RM0433 48.8:

```text
Z01  reset : X := 0, TC := 1, guard := USART of the F7.  next := the delay with con, else 0.  Nobody is told anything
Z02  the files begin anew.  What was sent into the output file is gone
M01  D outside 0..0x3FF, z not 1,2,4 or no place for the result : return -1;  stop here
M02  before each access : T01, I01, T02, C02 to C05, but not when the DMA makes it within them.  A read ends the CPU's batch
M03  write : V01 to V07, W01 to W05.  RDR, ISR and what is not there : nothing
M04  read : R01 to R03;  return it >> s
M05  after each access : I01, and ask for a tick
R01  read ISR : the flags
R02  read RDR : front.  rx not empty : its oldest one goes, and front := the next one if there is one
R03  read another word : as stored.  TDR : last.  RQR, ICR and what is not there : 0
```

Writes, RM0410 34.8.1, 34.8.8 to 34.8.11, RM0433 48.8.1, 48.8.8 to 48.8.14, ADV-UART-B001:

```text
V01  CR1, UE = 0 now : tx, rx, tail := empty.  out, in, gap := none.  TC := 1.  ORE, IDLE, quiet := 0.  guard as at reset.  With bus q := empty
V02  CR1, sending ends with UE left, and nothing is sent : TC := 1.  What is being sent, and what waits, still goes
V03  CR1, listening ends : in, tail, gap := none.  It begins : since := T
V04  CR1, sending begins, nothing is sent and not instant : out := idle, end := T + span
V05  with bus, listening has changed : -> the bus is told
V06  CR1, CR2, CR3, BRR, GTPR, RTOR : (word & ~mask) | v.  A change of the line counts for the characters that begin later
V07  PRESC, on the H7 without UE : p := its bits 3:0
W01  TDR : not sending : nothing, stop here.  Not TXE : the newest one of tx goes
W02      append v & 0x1FF to tx;  last := it;  TC, guard, quiet := 0
W03      nothing is sent : B01 at T.  end is due : B03.  Else with bus, if nothing went by W01 : the CPU's batch ends
W04  ICR : bits 3, 4, 6, 7 : ORE, IDLE, TC, guard := 0.  Bit 5 with fifo and tx empty : quiet := 1
W05  RQR : bit 3 : rx := empty, with bus q too.  Bit 4 with fifo : tx := empty, quiet := 0
```

Sending, RM0410 34.5.2, RM0433 48.5.5, ADV-UART-003, 004, B002, B003:

```text
B01  a character begins at s : out := the oldest of tx, its n low bits;  quiet := 0;  end := s, and + span if not instant
B02      con : -> the console, then the output file.  bus : -> s, span, out, baud, n, par, stop.  link : -> its low byte
B03  end is reached : out was idle : nothing.  Else B04, and TC := 1 if tx is empty.  tx not empty : B01 at end
B04  chip and no link : -> the low byte of out.  Its answer does not matter
```

Receiving, RM0410 34.5.3, 34.8.3, RM0433 48.5.6, 48.8.4, ADV-UART-007, B004 to B006, `device-bus.md`, DB-14:

```text
A01  the chip or the link gives a byte : the line does not match peer, or not listening : it is lost, return 0.  Neither chip nor link : return -1
     it matches : n, par, stop and RXINV are the same, and |rate / d - peer.baud * pre * div| <= 3 % of peer.baud * pre * div, div > 0
A02      1024 in tail : return -1.  Else append it.  in = none : A03 at T.  return 0
A03  a character begins at s : in := the oldest of tail, ending at s + span;  gap := none
     with parity, bit n of it is what makes the number of ones odd or even
A04  in ends at s : in := none;  E01 to E03 at s.  tail not empty : A03 at s
A05  a character comes from the bus : M02 first.  Not listening, or it began before since : it is lost
A06      its baud is not within 3 % of baud, or n or par is another one : it is lost.  bad = 0 : warn;  bad := 1
A07      else E01 to E03 at T, I01
E01  it goes to the end of rx if there is room (rroom), with OVRDIS else in place of rx
E02      no room : it is lost, ORE := 1.  bus and lost = 0 : warn;  lost := 1
E03      front := the oldest of rx.  gap := s + span
E04  gap is reached : gap := none, IDLE := 1
```

Input from the host, ADV-UART-008:

```text
C01  the debugger gives a byte : 1024 in q : return -1.  Else append it, return 0
C02  listening, rx empty and T >= next : take one byte, from q, else C03, else C04
C03      file and poll = 0 : the next byte.  At its end : poll := T + 1000000.  Without term next := poll too
C04      term and T >= gate : -> ask for the oldest byte typed at since or later
C05      there is one : E01 to E03 at T, I01, next := gate := T + span
```

Requests, interrupt and tick, RM0410 34.5.15, 34.7, RM0433 48.5.19, 48.7, B007, B008, ADV-DMA-B001, `docs/design/tick-skip.md`:

```text
I01  DMAR and RXNE, told as "rx", then txdma, UE, DMAT and TXE, told as "tx" : each if it has changed.  The second is worked out after the first call
I02  tick with UE before it : fresh := cause and not seen;  seen := cause.  cause not 0, and fresh or the handler is not active : -> irq high
T01  ends up to T in their order, at one clock sending, receiving, gap : B03, A04, E04
T02  poll not 0 and T >= poll : poll := 0
T03  tick with link : first its bytes, as A01, until one is refused.  Then what was sent may go.  UDP : after max(rate / 1000, 16 * span) of quiet
T04  tick : M02 without a read, I02.  Each clock needs one with link, seen or something being sent, else only the next event
T05  the next event, with UE : end, if it matters to an enable, to DMAT with txdma, to the chip or to what waits for the bus.  TCIE : the last end
         the end of in.  gap with IDLEIE.  Listening : poll, and with rx empty next, if q or the file has something, else gate with term
```

**For today's code:**

| | |
|---|---|
| N1 | A01 takes a byte also when the port does not listen |
| N2 | A02, A07: the byte goes to the end of `q`, with room if `q` and `rx` together have less than `rroom`. C02 takes it: one for each access or tick, a chip's at `next` and while listening, one from the bus always |
| N3 | `rroom` does not look at OVRDIS. E01: only the oldest one is replaced |
| N5 | B04 comes with B02 |
| N6, N7 | no V04, no V02 |
| N8 | all characters have 8 bits, and are not cut or given a parity |
| N9 | `troom` = 1, no TXFE, no TXFRQ |
| N10 | no RXFF, RXFT and TXFT, and TXFEIE does nothing |
| N11, N12 | no `gap` and IDLE. No BUSY and TCBGT |
| N13 | TEACK = TE, REACK = RE |
| N14 | PRESC is not there |
| N15 | A05 does not look at the beginning |
| N16 | A01: 97 % to 103 % of the peer's time for a bit, not of its speed |
| N17 | C05: `next := next + span`, for a typed byte or one that the DMA took at once `T + span`. R02: `next` is at least T |
| N19 | the request for sending needs TE too |

## 4. Test specifications

A chip, on the F7 and the H7, one with `peer`, a bus on both, a console with a terminal and a file, one with `instant`, one for an old
target without `term`, TCP and UDP. 40 MHz. A DMA that reads and writes so many items while the port asks. Compare the results, X, and
everything that the chip, the console, the bus, the link, the DMA and the CPU are told, in order.

### 1. As F says

BRR 100 with `d` = 4 is 100000 baud: 4000 clocks for a character of 8N1. UE, RE and TE are set, and the idle frame is over if it is not named.

| Test | Lines | Stimulus | Expected |
|---|---|---|---|
| F01 | Z01, Z02, R01, R03, W04 | read each word, clear TCBGT. Send, then reset | F7 020000C0, then C0. H7 C0. Nothing is sent after the reset |
| F02 | V01, V06, V07, B01 | H7: FIFOEN, PRESC 1 and BRR 50, then enable, write PRESC 2, clear UE | TXFE before UE. 4000 clocks. PRESC stays 1. No acknowledge without UE |
| F03 | V04, W03, B03 | enable and write 41 at once | TXE is low for a character. The chip gets it at 8000 |
| F04 | W02, B01–B04, T05 | 41 at 0, 42 at 2000. Then one that the chip refuses | the chip gets them at 4000 and 8000. TC only then. The refusal changes nothing |
| F05 | B01, A03, A07 | 7E2: send 81, receive 01. 6O1: receive 03. 9N1 on a bus | 01 and 81 after 4400, 43 after 3600. All nine bits |
| F06 | W02, B03, T01 | FIFO, OVER8, BRR C1, four at once | every 3880 clocks, also if two ends come in one tick |
| F07 | A02–A04, T01, R01 | send 41 while 22 and 33 come | BUSY to the end of 33. Both directions end at the same clock |
| F08 | E01, E02, R02 | two characters, none read | the first one, twice. ORE until it is cleared |
| F09 | A03, E03, E04, W04 | a character, 3600 later another one | IDLE only a character after the second, and once |
| F10 | I02 | ORE with EIE, then RXNEIE, with and without a handler | an interrupt as long as ORE is set |
| F11 | W05, R02 | three characters, RXFRQ after the second | RXNE goes, ORE stays, the third comes |
| F12 | W01, W04, W05 | FIFO: 17 characters, TXFRQ, TXFECF | full after 17. Only the first one goes. TXFE stays clear until the next one |
| F13 | A07, E02, W05 | a bus with FIFO: 17 characters, two reads, RXFRQ | RXFF after 16, ORE and one warning after 17 |
| F14 | R01, I02 | FIFO, both thresholds at 4, each enable alone | an interrupt at 4 free places, 4 received, 16 received, and empty |
| F15 | I01, B03 | the DMA sends two and takes one | the request falls with the second, and rises when the first has gone |
| F16 | V01, W01, A01 | clear UE in both directions, write and send then, enable again | nothing arrives. The flags are those of a reset |
| F17 | V02, V03 | clear TE at rest after TCCF. Clear RE, later TE, within a character | TC at once. The incoming one is lost, the outgoing one ends |
| F18 | A01 | peer 100000 8N1: BRR for 103093, 97087 and 96154 baud, parity, 2 stop bits, RXINV, BRR 0, SWAP | only 97087 baud and SWAP pass |
| F19 | V05, A05, A06, Z01 | a bus: a character that began before RE was set again. Two with other settings. The same after a reset | lost. One warning, and one more after the reset |
| F20 | C01–C05, T02 | the debugger, a file, then a terminal. The file grows | in this order, 4000 apart. A byte typed before RE is not taken. The file is looked at again after 1000000 |
| F21 | C04, W03, Z01 | instant, input after 2 ms. A byte typed before RE is set again | sent at once, also into the file. The old byte is gone |
| F22 | V06, B01 | change BRR within a character. BRR 0 | the next one has the new speed. 0 counts as 1 |
| F23 | M01–M04 | parts of a word, wrong sizes and places | the bytes at their places. RDR + 1 also takes the character. −1, nothing changed |
| F24 | E01 | OVRDIS with FIFO, three from the bus | the last one, no ORE |
| F25 | I01, W01 | the DMA answers a received character by a write | the write replaces what waits |
| F26 | C02, C03, C05 | two from the debugger after a long time. An old target with a file that has ended | 4000 apart, not at once. Without `term` it waits for the next look |
| F27 | I02 | TXEIE with an active handler, another flag, UE cleared, TCBGTIE | a new flag is told also to an active handler |
| F28 | T04, T05 | two characters: no enable, TCIE, TXEIE, DMAT | the next event is none, the last end, the first end, the first end |
| F29 | A02, C01 | 1030 bytes at once | 1025 from the chip, 1024 from the debugger |
| F30 | T03, B02 | TCP and UDP | sent when it begins. A quiet time of 40000, then 64000 |
| F31 | W01, W05 | three writes without FIFO, TXFRQ | the second one is lost. TXFRQ does nothing |
| F32 | B02, E02, C01 | the console on a bus | console, file and bus get it. The debugger does not reach it |
| F33 | I01, R02 | a bus with FIFO, four characters, then DMAR | the DMA takes them all at once |
| F34 | I01 | DMAT without TE, and without `txdma` | a request. None |
| F35 | A01 | a byte without chip and link | −1 |

### 2. Goes on the same

Put X into a fresh part at any moment. Nobody is told anything while X is put back. The test gives the new part the same file, and what waits
on the link. These moments have to come up in the random runs:

| Moment | |
|---|---|
| S01 | a character waits behind another one |
| S02 | ORE, and the character before is not read |
| S03 | more than two from the bus wait |
| S04 | `gate` is later than `next` |
| S05 | the file has grown and is at its end again |
| S06 | a byte was typed before `since`, and has not been asked for |
| S07 | an interrupt is high and its handler is active |
| S08 | `seen` is not `cause` |
| S09 | `end` is due and not taken yet |
| S10 | both warnings have been given |
| S11 | without UE, `last` and `front` are not 0 |
| S12 | TC is 0 and nothing is sent |
| S13 | `q` is full |
| S14 | both requests to the DMA are high |

### 3. Nothing too much

Each value of X is left out, one at a time, and each word on its own. The hash of the file is only compared.

### 4. Survives broken values

`q` longer than 1024 is refused, and a file whose beginning is another one. The rest only leads to other characters and times.

## 5. Comparison with the code

`uart_fields` saves X, `uart_loaded` works out the rest.

| Member | Class | How to get it |
|---|---|---|
| `Uart.regs[0..5]`, `regs[10]` | X | the six words, and `last` as `UartLatches.last` |
| `regs[6..9]` | not state | always 0 |
| `tdr_full, sending, shift_end, tc, overrun` | X | `tx`, `end` is there, `end`, TC, ORE. `shift_end` is 0 if nothing is sent |
| `tdr` | worked out | `last` if `tx` is 1 |
| `rxne, rdr` | X | `rx`, `front` |
| `input[], input_count` | X | `q`, from its oldest byte on |
| `input_head` | worked out | 0 |
| `rx_next, rx_terminal_next, rx_start, rx_file_poll` | X | `next, gate, since, poll`. 0 where P does not use it. With `bus` `next` is never later than now |
| `rx_file` | X | `at`, and the hash. A restore opens it and goes there |
| `asserted, bus_warned, overrun_warned` | X | `seen, bad, lost` |
| `rx_request, tx_request, bus_receiving` | worked out | I01 and V05, without telling |
| `tx_file` | P | opened empty when all has been loaded. See O11 |
| `tcp, udp` | P | opened when all has been loaded. **What waits in them is lost**, and the save says so ("UART over TCP"). #328 |
| `now, advancing` | not state | the next access or tick begins with them |
| `rx_file_start, udp_quiet_min` | worked out | by the reset, from P |
| `channel, protocol` | not state | they pass a byte on within the call. Nobody reads their times |
| `number, base, divider, h7, irq, target, resources, chip, links, link`, `peer_*`, `on_bus, console, console_read, tx_instant, tx_dma_enabled, tx_path` | P | |

### Existing bugs

N4 is corrected (#300).

| | Code | F and source | What a program sees | X may change |
|---|---|---|---|---|
| N1 | `chip_send` does not look at RE. #282 | A01. B001 | F16: bytes from the time without UE come later | no |
| N2 | `chip_send` and `bus_received` put a byte into `input`, and `advance_to` takes one for each call. #318 | A02–A04, A07. B004, B005 | F07, F08: no ORE from a chip, RXNE at once. F33: characters from a bus come one per tick | yes: `in, tail`, `rx` |
| N3 | `receive_capacity` does not look at OVRDIS. #282 | E01. RM0433 48.8.4, OVRDIS | F24: the first one is replaced, the others stay | no |
| N5 | `shift_out` gives the byte to the chip when it begins. #318 | B04. ADV-UART-003, 004.T1 | F04: an answer can come before TC | yes: `out` |
| N6 | No idle frame after TE. #318 | V04. RM0410 34.5.2, RM0433 48.5.5 | F03 | yes: `out` |
| N7 | TC stays when TE is cleared at rest. #318 | V02. RM0410 34.8.8, RM0433 48.8.9 | F17 | no |
| N8 | `write_tdr` and `bus_received` have 8 bits, no parity in RDR. #318 | W02, B01, A03. RM0410 34.5.9, 34.8.10 | F05 | yes: u9 |
| N9 | One place for sending also with FIFOEN. #318 | W01, W04, W05. B009, RM0433 48.5.4 | F06, F12: characters are lost | yes: `tx`, `quiet` |
| N10 | No RXFF, RXFT and TXFT, no interrupt from the four flags of the FIFOs. #318 | R01, I02. RM0433 48.8.9 | F13, F14 | no |
| N11 | No IDLE. #318 | E03, E04. B006 | F09: a driver that waits for the end of a packet waits forever | yes: `gap`, IDLE |
| N12 | No BUSY, no TCBGT. #318 | R01. RM0410 34.8.8 | F01, F07, F27 | yes: `in`, `guard` |
| N13 | TEACK and REACK without UE. #318 | R01. RM0410 34.8.1, UE | F02 | no |
| N14 | No PRESC. #318 | V07. RM0433 48.8.14 | F02 | yes: `p` |
| N15 | `bus_received` does not ask when the character began. #318 | A05. DB-14 | F19 | yes: `since` with `bus` |
| N16 | `peer_line_matches` compares times, not speeds. #318 | A01. ADV-UART-007 | F18: 103093 baud passes | no |
| N17 | The time of the next input depends on when RDR is read. #318 | C05. ADV-UART-008 | F26: two characters at once | no |
| N18 | `uart_create` takes a `peer-line` with six cells, and an empty one as none. #318 | P. ADV-UART-007 | not in F | no |
| N19 | No request for sending without TE. #318 | I01. B008 | F34 | no |
| N20 | Two children are accepted, only the first gets anything. #318 | P. ADV-UART-002 | not in F | no |

### Open

These are to be decided in #318.

| | Lines | Question and choice |
|---|---|---|
| O1 | M04, W01, R02 | A short read is not cut to its size, and a read of RDR + 1 takes the character. A write to a full TDR replaces the newest one |
| O2 | V02, V04 | TE cleared within a character: it still ends, and what waits goes too. The manual says that the character is lost |
| O3 | V06 | BRR, the format and FIFOEN can be written with UE, though the manual forbids it. M = 3 counts as 7 bits, BRR 0 as 1 |
| O4 | W05 | TXFRQ without FIFO does nothing. The manual has it for smartcards only |
| O5 | W04, R01 | TXFE after TXFECF stays clear until the next character. RXFF is at 16 (B009), the manual counts 17. TCBGT is set at the reset of an F7, though it belongs to smartcards |
| O6 | A02, E03 | 1024 places for a chip. A character that is lost by E02 begins `gap` anew. With `bus` nobody knows of a character before its arrival: no BUSY, and IDLE can come just before the next one |
| O7 | T01, I02 | Sending, receiving and `gap` at one clock. The tick looks at UE before it goes on |
| O8 | P | A link whose port is in use: the run goes on, and the chip gets the bytes instead |
| O11 | Z02 | A restore empties the output file. What the saved run had written is only in its own file |

### Simplifications

| | What | Source |
|---|---|---|
| L1 | No parity, noise and framing errors, no error marks for each character. Inversion changes nothing but A01 | `model-uart.md`, B010, ADV-UART-007 |
| L2 | No break, LIN, smartcard, IrDA, synchronous mode, wake-up, mute, timeout, auto baud, flow control and RS-485. Their bits are only stored | `model-uart.md`, Out of scope, for most of them |
| L3 | The clocks are those of PX4 and STM32Cube. RCC does not change them | a comment in the code |
| L4 | Console, file and link get a character when it begins | stated only here |
| L5 | The DMA is asked for sending only if a setting says so | a comment in the code. `docs/configuration.md` does not name the setting |

## 6. Decisions

| | Considered | Decided, and why |
|---|---|---|
| `tx_request` | save it, as before #301 | work it out. Since #301 it always follows the state |
| the link | save the bytes that wait in it | not now. The other end is a program that is not saved either. #328 decides |
| the file | refuse every other file | only what has been read has to be the same. The rest is input for the new run |
| N2 in F | one queue for all input | a chip's characters take their time on the line whether they are read or not. The console's wait, by ADV-UART-008 |
