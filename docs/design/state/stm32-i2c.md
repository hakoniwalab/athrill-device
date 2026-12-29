# STM32 I2C

Code: `src/models/stm32_i2c.c`, with `src/protocol_i2c.c` and `src/channel.c`. Manuals: RM0410, 33 (F7) and RM0433, 47 (H7). What is quoted
as 33.x here is 47.x there.
Board rules: `docs/spec/model-i2c-controller.md`, ADV-I2C-B001 to B008, and `docs/spec/items-i2c.md`, ADV-I2C-001 to 006.
Tests: `tests/state/stm32_i2c.c` and `tests/test_stm32_i2c_state.c`.

The part is a master with 7-bit addresses. **No step takes time on the bus.** Each one happens in the register access that allows it. The
board rule B008 asks for the time (N1). F below is without it too, as the state of a bus with time cannot be compared with this code.

## 1. Parameters P

| Name | From | Meaning |
|---|---|---|
| `base` | `reg` | one window of 0x400 bytes |
| `chip[k]` | the children | up to eight, each at its own 7-bit address. A chip takes single bytes, or only whole messages |
| `event` | `interrupts` | the line for events. A line for errors has to be there, but there are no bus errors |
| events | CPU, machine | read, write, reset, tick |
| replies | chips | an address is answered or not, the byte that is read, whether a message is taken |
| `handler` | CPU | the event interrupt is being handled |

## 2. Hidden state X

| Name | Type | Meaning |
|---|---|---|
| `c1, c2` | u32 | CR1 and CR2 |
| `o1, o2, tim, to, pec` | u32 | OAR1, OAR2, TIMINGR, TIMEOUTR, PECR. They keep what is written and do nothing |
| `flags` | bits | NACKF and STOPF |
| `rx, ready` | byte, bit | RXDR and RXNE. The byte stays when it has been read, and when PE is cleared |
| `link` | none, or a chip | the chip that has answered its address and has not had a STOP |
| `read` | bit | while there is a link: the direction. CR2 can say something else by now |
| `left` | 0..255 | while there is a link: the bytes left of NBYTES |
| `reload_end` | bit | TCR |
| `q[k]` | 0..256 bytes | for each chip that takes whole messages: what was written to it and is not delivered yet. A reset leaves it |

### Conditions

| | |
|---|---|
| C01 | with PE = 0 there is no link, no flag and no RXNE |
| C02 | TCR only with a link and `left` = 0. `left` is at most 255 |
| C03 | a read with bytes left has RXNE set |
| C04 | `q[k]` has at most 256 bytes |

### Worked out, never saved

```text
CR1  PE, TXIE, RXIE, NACKIE, STOPIE, TCIE, TXDMAEN, RXDMAEN = bits 0,1,2,4,5,6,14,15
CR2  a, RD, START, STOP, NACK, n, RELOAD, AUTOEND, PECBYTE = bits 7:1,10,13,14,15,23:16,24,25,26
ISR  TXE, TXIS, RXNE, NACKF, STOPF, TC, TCR, BUSY = bits 0,1,2,4,5,6,7,15
     TXIS = link and not read and left > 0      TC = link and left = 0 and not reload_end      BUSY = link
     TXE = no byte waits in TXDR                every other bit is 0
enabled = TXIE: TXIS, RXIE: RXNE, NACKIE: NACKF, STOPIE: STOPF, TCIE: TC and TCR
high    = (ISR & enabled) != 0
out     = TXDMAEN and TXIS                      in = RXDMAEN and RXNE
```

### What F needs in addition

| Name | Type | Meaning |
|---|---|---|
| `full, tx` | bit, byte | a byte waits in TXDR (N6) |
| `end` | two bits | while a START waits: RELOAD and AUTOEND of the transfer before it (N8) |

`q[k]` has no limit in F (N4).

## 3. F

For address `A`, size `z` and value `w`: `d = A - base`, `j = d & ~3`, `s = 8 * (d & 3)`, `mask = ((1 << 8z) - 1) << s`, cut to 32 bits,
`b = (w << s) & mask`. `old` is the word before a write, `v = (old & ~mask) | b`.
`hw` = START, STOP, NACK and PECBYTE: a program sets them, only the part clears them.

Reset and accesses, RM0410 33.4.6 and 33.9:

```text
Z01  reset : c1, c2, o1, o2, tim, to, pec, rx := 0;  Z02
Z02  PE = 0 : link := none;  left, reload_end, flags, ready, full := 0;  c2 := c2 & ~hw.  Nobody is told
M01  d outside 0..0x3FF, z not 1,2,4 or no place for the result : return -1;  stop here
M02  before the effect : a read -> end the batch;  a read or a write -> ask for a tick
M03  read j : 00 c1, 04 c2, 08 o1, 0C o2, 10 tim, 14 to, 18 ISR, 20 pec, 28 tx if full, else 0;  return it >> s
M04  write 24 or past 28 : nothing
V01  write 00 CR1 : c1 := v;  PE : tell(ISR);  not PE : Z02
V02  write 04 CR2 : c2 := v | (old & hw);  PE = 0 : c2 := c2 & ~hw, stop here
V03      STOP : clear STOP;  P01.  A START beside it stays for the next write
V04      no START, and reload_end, mask touches n, n != 0 : left := n;  reload_end := 0;  B01
V05  write 08, 0C, 10, 14, 20 : the word := v
V06  write 1C ICR : flags := flags & ~b;  b bit 3 : clear START.  write 18 ISR : b bit 0 : full := 0
V07  write 28 TXDR : TXIS : W01 with the low byte of b.  Else if PE and not full : tx := that byte, full := 1
V08  read 24 RXDR : take rx for the reply;  ready := 0;  link, read and left > 0 : D01.  Return the old rx >> s
```

The value of a read is not cut to its size. That is left to the CPU.

The transfer, RM0410 33.4.7, 33.4.9 and 33.9.2, ADV-I2C-B001 to B005, 003 to 006:

```text
S01  START in V02, no STOP : link and left > 0 : it waits, end := RELOAD, AUTOEND of old, unless one waited before.  Else S02
S02  link to another chip than a : flush(link, 0).  Clear START, link, reload_end
S03  a chip at a : start(a, RD).  It does not answer, or there is none : N01
S04      link := a;  read := RD;  left := n;  B01
B01  next : left > 0 and read : D01, but with RXNE set only after V08
B02      left > 0 and write : full : full := 0, W01 with tx.  Else tell(TXIS)
B03  left = 0, with end if a START waits, else c2.  RELOAD : reload_end := 1;  tell(TCR)
B04      else AUTOEND or a START waits : AUTOEND : P01.  START : S02
B05      else tell(TC)
W01  send : write(link, byte);  left := left - 1;  B01
D01  receive : rx := read(link);  ready := 1;  left := left - 1
D02      left = 0 : B01.  Then tell(RXNE)
N01  no answer : set NACKF;  tell(NACKF);  P01 without a link
P01  end : link : stop(link)
P02      link := none;  left, reload_end := 0;  clear NACK, PECBYTE;  set STOPF;  tell(STOPF)
```

The chips. One that takes bytes is told each step. For one that takes whole messages:

```text
H01  start(k, rd) : bytes : -> address, rd.  messages : flush(k, 0);  not taken : no answer
H02  write(k, byte) : bytes : -> byte.  messages : append to q[k]
H03  read(k) : bytes : -> read.  messages : -> a message to read one byte.  Not taken : FF
H04  stop(k) : bytes : -> stop.  messages : read : -> an empty message to read, the last one.  write : flush(k, 1)
H05  flush(k, last) : q[k] not empty : empty it;  -> one message with all its bytes
```

The interrupt and DMA requests, RM0410 33.6 and 33.7, ADV-I2C-B006 and B007:

```text
I01  tell(bits) : (bits & enabled) != 0 : -> event line high, also if it is high
I02  after each step : high was 1 and is 0 : -> event line low.  Then -> out, -> in, each if changed
I03  tick : not high : no further tick is needed until an access.  Else I04
I04      -> is the handler active?  No : -> event line high.  Ask for every tick
```

**For today's code** (N2 to N11): Z02 and V02 leave c2 as v. V06 clears flags only, and V07 takes a byte only with TXIS. S01 never waits. S02
does not flush. D01 comes even with RXNE set. H02 drops the bytes after the 256th. I02 is left out. ISR bit 16 is set in a read.

## 4. Test specifications

Four chips: 0Eh and 72h take bytes, 50h and 51h messages. A second set has eight chips, from 00h to 7Fh. A chip at a answers a, a + 1, ...
Compare the results, X, and everything that the chips, the CPU and the DMA are told, in order.

### 1. As F says

| Test | Lines | Stimulus | Expected |
|---|---|---|---|
| F01 | Z01, M02–M04, V05 | write each register, read it, reset, read again | what was written. ISR 1, ICR, RXDR, TXDR and what lies behind 0. After the reset 0, ISR 1 |
| F02 | M01, M03, V05 | a word, then a byte and a halfword in it. Over the end of the word, wrong sizes, no place for the result | 1122AB78. Reading a byte at 09 gives 1122AB. −1, nothing changed |
| F03 | S02–S04, B02, W01, B04, P01 | two bytes to 0Eh with AUTOEND, the second at TXDR + 1 | TXIS before each. 11h, then 00. Then STOP, ISR 21 |
| F04 | V06, V07, B02 | TXDR before START, once more, then START, a byte, one more at TC, a flush | only the first waits: TXE 0. It is sent with the address. The flush empties TXDR |
| F05 | N01, P02, I01–I04, V06 | START to 41h, where nobody is, and to 72h, which does not answer | NACKF and STOPF, both told. No STOP to a chip. The line falls when both are cleared |
| F06 | D01, D02, V08 | two bytes from 0Eh with AUTOEND. Read RXDR, then its second byte, then again | the first comes with the START, the second and the STOP with the first read. The empty RXDR gives the last byte |
| F07 | S02, B05 | write to 0Eh, at TC read from 72h, at TC write to 72h | no STOP between |
| F08 | B03, V04 | write with RELOAD. At TCR write another address with n = 0, then only the low halfword, then n = 2 | TCR stays until n is written and not 0. The bytes go to the first chip |
| F09 | B03, V04, V08 | read with RELOAD, leave RXDR full, write n = 1 | the next byte comes when RXDR is read. Also after a new START |
| F10 | V03, P01, V06 | STOP with nothing going on, in a write, in a read with a byte left. START and STOP together | STOPF each time. The byte stays. START stays set until the next write to CR2, or ADDRCF |
| F11 | S01, B03, B04, V06 | START to 72h in the middle of a write to 0Eh, without and with AUTOEND, with RELOAD, and cleared by ADDRCF | the bytes are sent first, then the START, after a STOP with AUTOEND. With RELOAD TCR comes first |
| F12 | I02 | TXDMAEN and RXDMAEN, two bytes each way, then the enable during TXIS, then PE = 0 | each request rises with TXIS or RXNE and falls with it |
| F13 | I01–I04, V01 | one byte is read with all interrupts. Ticks with the handler active and not. Mask, unmask, STOP, clear | high for TC, then for RXNE. The tick says it again only outside the handler. Low when nothing is left |
| F14 | Z01, Z02, V02 | clear PE in a read. Write START, STOP, NACK and PECBYTE with PE = 0. Set PE, write CR2 | ISR 1, RXDR stays. No START and STOP later. The reset clears RXDR |
| F15 | H01–H05 | 50h: two bytes, then read two, STOP. Nothing written, nothing read | one message of two bytes at the restart. One message for each byte read, an empty one at the STOP. An empty write is no message |
| F16 | H01, H03, H04, N01 | 50h refuses messages: at a restart, at a read, at a STOP | NACKF only at the restart. FFh from the read |
| F17 | H02, V04 | 257 bytes to 50h, 255 with RELOAD, then 2 | one message with all of them |
| F18 | S02, H05, Z01 | 50h, then 51h, then 0Eh without a STOP. Again, with PE = 0 and a reset | each is delivered when the bus turns to another chip. After a reset it comes with the next START |
| F19 | S04, B03–B05 | n = 0 in each mode | TC, STOP or TCR at once |
| F20 | V02, P02, Z02 | NACK and PECBYTE, then 0 | they stay until a STOP or PE = 0 |
| F21 | S02, S03 | eight chips, the first and the last | each hears only its own bytes |

### 2. Goes on the same

Put X into a fresh part at any moment. Nobody is told anything while X is put back. These moments have to come up in the random runs:

| Moment | |
|---|---|
| S01 | a write waits for a byte, and CR2 has another address by now |
| S02 | a read with a byte left |
| S03 | TC, and CR2 has RELOAD |
| S04 | TCR, and CR2 has no RELOAD |
| S05 | NACKF without STOPF |
| S06 | an unread byte after the STOP |
| S07 | bytes wait for a chip while the bus has another |
| S08 | bytes wait with PE = 0 |
| S09 | RXDR has been read and is not 0 |
| S10 | a write with an unread byte |
| S11 | the eighth chip |
| S12 | the interrupt is high and its handler is active |

### 3. Nothing too much

Each value of X is left out, one at a time, and each register on its own.

### 4. Survives broken values

A chip that is not there and more than 256 bytes for a chip are refused. `left` is not: a larger number only makes the transfer longer.

## 5. Comparison with the code

`i2c_fields` saves X, `i2c_loaded` works out the rest of ISR and opens the protocol of the linked chip.

| Member | Class | How to get it |
|---|---|---|
| `Stm32I2c.regs[0..5]`, `regs[8]` | X | `c1, c2, o1, o2, tim, to, pec` |
| `regs[6]` | X and worked out | ISR. Only NACKF, STOPF, RXNE and TCR are saved |
| `regs[7]`, `regs[10]` | worked out | ICR and TXDR are always 0 |
| `regs[9]` | X | `rx` |
| `chip`, `reading`, `remaining` | X | `link, read, left`. Without a link the other two are never looked at |
| `active` | worked out | there is a link |
| `chips[k].pending`, `pending_count` | X | `q[k]` |
| `chips[k].reading` | worked out | for the linked chip `read`. Elsewhere the next START sets it before it is used |
| `chips[k].failed` | not state | nobody reads it |
| `AthrillI2cProtocol.bus_open, addressed, reading` | worked out | open, addressed and `read` for the linked chip. An old one may stay open, but this only makes `repeated` true, which no chip is told |
| `AthrillChannel` | worked out | its queues are empty between calls. Nobody reads its count and clock of completion here |
| the other members | P | `i2c_create`, `i2c_connect`, `attach` |

The interrupt controller saves whether the event interrupt is pending or active, and each chip saves its own state.

### Existing bugs

| | Code | F and source | What a program sees | X may change |
|---|---|---|---|---|
| N1 | No step takes time. #320 | ADV-I2C-B008; RM0410 33.4.9 | TXIS, RXNE and the STOP at once. A bus with 400 kHz needs 22 µs for a byte | yes: the phase of the bus, the clock of its next step, the byte on the wire |
| N2 | No DMA request. #283 | I02. ADV-I2C-B007 | F12: a driver with DMA waits for ever | no |
| N3 | `next_bytes` takes the next byte after TCR or START though RXNE is set. #283 | B01. RM0410 33.4.7: the second byte waits | F09: the first byte is lost | no without time, else with N1 |
| N4 | `channel_write` drops the bytes after the 256th. #283 | H02. ADV-I2C-B002 | F17: the message ends there, without a sign | yes, a longer `q[k]` |
| N5 | `start` sets DIR in a read. #320 | ISR. RM0410 33.9.7: DIR belongs to the slave | F06: 18005 | no |
| N6 | TXE is always 1, and TXDR takes a byte only with TXIS. #320 | V06, V07, B02. RM0410 33.9.7 and 33.4.7 | F04: the first byte is lost | yes: `full, tx` |
| N7 | PE = 0 leaves the four bits of `hw`. #320 | Z02, V02. RM0410 33.4.6 | F14: an old STOP or START acts later | no |
| N8 | `start` takes over in the middle of a transfer. #320 | S01, B03, B04. RM0410 33.9.2, START | F11: a byte is lost, the other chip answers early | yes: `end` |
| N9 | The event line never goes low. #320 | I02. ADV-I2C-B006 | F05, F13: a target that holds the level enters the handler for ever | no |
| N10 | `start` does not flush the chip that the bus leaves. #320 | S02. ADV-I2C-B002, B005 | F18: the message comes late, or never | no |
| N11 | A write of 0 clears NACK and PECBYTE. #326 | V02. RM0410 33.9.2 | F20: 0 | no |

### Open

These are to be decided in #320, and O6 in #283.

| | Lines | Question and choice |
|---|---|---|
| O1 | N1 | Which times the bus has: the delays of the board, rounding, and what comes first at one clock |
| O2 | V01, V02, V05 | Reserved bits, and PECR, which a program can only read, keep what is written |
| O3 | V07, V08, Z02 | An empty RXDR gives the last byte, an empty TXDR 0. A byte that nobody has read survives a STOP |
| O4 | V03, S01 | STOP and START in one write: STOP acts, START stays for the next write. A START at TCR acts at once |
| O5 | D01 | The last byte of each block of a long read is answered with NACK, also with RELOAD. No chip is told so far (O8) |
| O6 | H01–H05 | A chip that has `start` but neither `write_byte` nor `transfer` can be connected. Its first message would be a call of NULL |
| O7 | H01, H03, H04 | A message that a chip refuses: at a restart it looks like an address without an answer, at a read or a STOP nobody hears of it |
| O8 | S03, D01 | A chip is not told that a START is a repeated one, nor whether the master answers a byte with ACK or NACK (ADV-I2C-005, 006) |
| O9 | P | A ninth chip is refused. No rule has a limit |

### Simplifications

| | What | Source |
|---|---|---|
| L1 | Master only, 7-bit addresses. No SMBus, no stretching of the clock, no other master, no bus errors | board rules, Out of scope |
| L2 | The filters and the timing registers are only stored | board rules, Out of scope, and N1 |
| L3 | A chip can refuse its address, but not a single byte | `AthrillDeviceI2cPeripheralOps` |

## 6. Decisions

| | Considered | Decided, and why |
|---|---|---|
| time | F with the time of the bus | F without it. The code has none, so nothing could be compared. N1 stays open, and brings a new version |
| ISR | Save the word | Save four flags. The others follow, and cannot disagree with the link |
| `q[k]` after a reset | Clear it | Keep it. The code does, and the next START delivers it (F18). Whether it should is part of N10 |
