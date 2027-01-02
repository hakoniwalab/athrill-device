# NXP LPUART

Code: `src/models/nxp_lpuart.c`. Tests: `tests/uart/gen/nxp_lpuart_snapshot.h`, `tests/uart/gen/nxp_lpuart_glue.h`.

Sources: the register description of the i.MX RT1064 (`MIMXRT1064.xml`, NXP, BSD-3-Clause) NXP's driver (`fsl_lpuart.c`, BSD-3-Clause), and for DMA NuttX's driver (`imxrt_serial.c`, Apache-2.0).
The reference manual was not used. What these two leave open is in chapter 4.

Two queues of four characters, one interrupt line for everything, and a flag for a line that has become quiet.

## 1. Parameters P

| Name | From | Meaning |
|---|---|---|
| `base` | `reg` | a window of 0x4000 bytes, at least 0x30 |
| `hz` | `clock-frequency` or `clocks` | of the UART |
| `rate` | the target | clocks in a second |
| `console` | `athrill,console` | the terminal |
| `chip` | a child | a chip on the board |
| `tx`, `rx` | `dmas` | requests to a DMA controller. Optional |
| events | CPU, others | read, write, reset, tick, a character from the chip or a debugger, CTS, a key |

## 2. Hidden state X

| Name | Type | Meaning |
|---|---|---|
| `global` `pincfg` `baud` `stat` `ctrl` `match` `modir` `fifo_setup` `water` | u32 | what the registers keep |
| `rx` | up to 4 | characters that wait for the software |
| `lost` | bit | OR: a character was lost |
| `quiet_end` | u64 | when the line counts as idle. 0: it does not wait for that |
| `tx` | up to 4 | characters that wait for the line |
| `shift`, `tx_end` | u16, u64 | the one on the line, and when it ends. 0: none |
| `coming`, `coming_end` | u8, u64 | the character of the chip on the line, and when it ends. 0: none |
| `behind` | up to 1024 | what the chip sends after it |
| `cts`, `rts` | bits | what the chip says, and what it was told |
| `since`, `next_key` | u64 | the terminal |

### Conditions

| | |
|---|---|
| C01 | the interrupt is asked for as long as one of I01 holds |
| C02 | `rx` and `tx` are not longer than their depth: 4 with RXFE or TXFE, else 1 |
| C03 | `rts` is by S01 |
| C04 | with `coming_end` 0, `coming` is 0 and `behind` is empty. An image that breaks this is refused |

## 3. F

`T` is the clock. The receiver is on if RE is 1, the transmitter if TE is, both only with a divisor.

```text
Z01  reset : each register := its value in the register description.  the queues, the line, CTS and RTS := empty or 0
Z02  write GLOBAL with RST 1 : the same for all but GLOBAL and CTS
A01  the size is not 4, the address is not that of a word, or it is outside the window : return -1.  But DATA itself takes 1, 2 and 4 bytes
A03  DATA with 1 or 2 bytes : a read takes the whole character and gives its low part.  In a write the other bits are 0
A02  a word without a register reads as 0
V01  divisor = SBR * (OSR + 1), with OSR 0 : SBR * 16.  0 : nothing is sent and nothing is received
V02  a character has 7 bits with M7, else 9 with M, else 8.  With PE one of them is the parity : even with PT 0, odd with PT 1
V03  it takes 1 + these bits + 1 stop bit, 2 with SBNS
V04  its time : V03 * divisor * rate / hz, rounded up.  baud = hz / divisor, rounded down.  A change counts from the next character on
Q01  read STAT : TDRE if tx is not longer than TXWATER, or empty without TXFE.  TC if tx is empty and nothing is on the line.
     RDRF if rx is longer than RXWATER, or not empty without RXFE.  OR is lost.  IDLE and the settings are kept
Q02  read FIFO : RXEMPT and TXEMPT by rx and tx, the sizes are 1 (4 words)
Q03  read WATER : RXCOUNT and TXCOUNT by rx and tx
R01  a character comes, the receiver is off or OR is 1 : it is lost
R02  rx is full : it is lost, OR := 1
R03  else it is the last of rx, its data bits only.  S01, I01
R04  any character while the receiver is on : quiet_end := T + the time of 1, 2, 4 ... 128 characters by IDLECFG
R05  T >= quiet_end : IDLE := 1, quiet_end := 0.  So once after each character.  I01
R06  read DATA : the first of rx, taken out.  S01, I01
R08  the chip sends a character : if the receiver is off, or the chip's settings are not those of the line, it is lost.  Else it is the last of behind,
     or if nothing is coming it begins now.  T >= coming_end : it has come, R01 at that time.  The next one begins at coming_end, with V04 as it is then.
     With behind full the chip is told so.  When the receiver goes off or on a reset, coming and behind are lost
R07  read DATA, rx is empty : RXEMPT, and RXUF := 1.  I01
T01  write DATA, tx is full : TXOF := 1, the character is lost
T02  else its data bits are the last of tx
T03  a character begins if the line is free, tx is not empty, the transmitter is on, and CTS is there or TXCTSE is 0.  The terminal gets it
T04  T >= tx_end : it has ended.  The chip gets it.  The next one begins at tx_end
T05  with LOOPS 1 and RSRC 0 nobody outside gets it.  It comes back at tx_end as R01, and nothing else is received : what the chip sends ends in its time and is lost
S01  RTS = the receiver is on, RXRTSE is 1, and rx is not full
S02  CTS changes : T03
W01  write BAUD : V01 to V04, listen anew
W02  write STAT : a 1 clears IDLE or OR
W03  write CTRL : V02 to V04.  With RE 0 quiet_end := 0.  Both queues stay, and a character on the line goes on without TE
W04  write FIFO : RXFLUSH or another RXFE : rx := empty.  TXFLUSH or another TXFE : tx := empty, the one on the line goes on.  A 1 clears RXUF or TXOF
W05  after each write : T03, S01, I01
I01  the interrupt = TIE and TDRE, TCIE and TC, RIE and RDRF, ILIE and IDLE, ORIE and OR, RXUFE and RXUF, or TXOFE and TXOF.
     -> irq high when it begins, and again on each tick while it holds and no handler is active
M01  with TDMAE the request `tx` is high while TDRE is 1, with RDMAE `rx` while RDRF is 1, else low.  It is told when it changes, where I01 is worked out, after it.
     If a tick has made one of them high, its next event is 1 clock later : then the controller has its turn
K01  a key comes at most once in a character's time, if the receiver is on, rx has room and it is not T05.  What a debugger sends is R01 at once
D01  the next event : tx_end, coming_end, quiet_end, the next key.  While I01 holds, the next clock : nobody says when a handler has ended
B01  after a restore : V04 is worked out again, the line gets its format.  M01 is known and not told : the DMA controller has its own memory of it
```

## 4. What the sources leave open

| | What | Here | Why |
|---|---|---|---|
| U1 | RDRF is set when the queue "is equal or greater" than the watermark. With RXWATER 0 this would hold for an empty queue | longer than RXWATER | One rule for 0 to 3, and 0 is the value after a reset. Then all four places can be used |
| U2 | How long a line has to be idle with ILT 0, where the count begins after the start bit | as with ILT 1, from the end of the character | The other way it depends on the last bits of the character |
| U3 | Whether IDLE can be set before the first character | no | |
| U4 | What comes while OR is 1 | it is lost | The driver says that the receiver does not work until OR is cleared |
| U5 | The queue when RXFE or TXFE changes | it is emptied | The driver changes them only with TE and RE 0, and flushes too |
| U6 | The character on the line when TE becomes 0 | it goes on to its end | |
| U7 | M7 together with M | 7 bits | |
| U8 | Writes while GLOBAL.RST is 1 | as without it | The driver clears it at once |
| U9 | Accesses of 1 and 2 bytes | refused, but for DATA | NuttX's driver lets the DMA controller move DATA by bytes. Nothing uses the others. Refused is seen, a wrong value is not |
| U10 | What RTSWATER counts | not used | |

Left out: 10 bits (M10), RXIDEN, the break and idle characters (SBK, FRETSC), the wake-up (RWU), address match, LIN, single wire (RSRC), the RS-485 use of RTS,
IrDA, inversion, bit order (MSBF), IDLINE, and the errors of a line (FE, NF, PF). Their settings are kept and do nothing. Their flags are 0.

## 5. What T has to do

The registers, both queues with words of up to 9 bits, `shift`, `coming` with `behind`, and the four times. The rest follows from the registers.
