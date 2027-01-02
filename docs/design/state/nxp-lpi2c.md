# NXP LPI2C

The I2C controller of the i.MX RT1064 (`nxp,lpi2c`), as a master: a transmit FIFO of 4 words, where commands and data wait in line, and a receive FIFO of 4 bytes.
Code in `src/models/nxp_lpi2c.c`.

Sources are the NXP RT1064 register description (`MIMXRT1064.xml`, BSD-3-Clause) and NuttX's driver (`imxrt_lpi2c.c`, `imxrt_lpi2c.h`, `imxrt_dmamux.h`, Apache-2.0).
The reference manual was not used. What these leave open is in chapter 4. What is left out is in chapter 5.

## 1. Connections P

| Name | From | Meaning |
|---|---|---|
| P01 `base` | `reg` 0 | starts on a word boundary, at least 0x74 bytes. The window is 0x4000 bytes from there |
| P02 `irq` | `interrupts` | one line. Required |
| P03 request | `dmas`, `dma-names` | `rx-tx`, one request for both directions. Without it the registers work the same |
| P04 clock | `clock-frequency` | the clock of the part in Hz. Required, not 0 |
| P05 chips | the children | a chip is found by its address of 7 bits and takes single bytes. Its four calls are start with read or write, which answers whether it gives an ACK, write a byte, read a byte, and stop |

## 2. Hidden state X

| Name | Type | Meaning |
|---|---|---|
| `regs` | 12 x u32 | what the registers keep, in the order of their addresses: CR, SR, IER, DER, CFGR0, CFGR1, CFGR2, CFGR3, DMR, CCR0, CCR1, FCR |
| `tx` | 0 to 4 words of 16 bits | what waits to go out, the oldest first. Bits 0 to 7 are data, bits 8 to 10 the command, 0 to 5 |
| `rx` | 0 to 4 bytes | what came and was not read, the oldest first |
| `step` | 0 to 4 | what is on the wires: 0 nothing, 1 an address, 2 a byte to a chip, 3 a byte from a chip, 4 a STOP |
| `due` | u64, only if `step` is not 0 | when it is over, in clocks of the target |
| `word` | 16 bits, only with `step` 1 and 2 | the command that is on the wires |
| `left` | 0 to 256 | bytes of a receive command that have not come yet, the one on the wires too |
| `discard` | bool, only if `left` is not 0 | these bytes do not join `rx` |
| `started` | bool | an address was called and no STOP came yet |
| `reading` | bool, only if `started` | the last address asked for a read |
| `answered` | bool, only if `started` | its chip gave an ACK |
| `address` | 7 bits, only if `answered` | which chip that is |

| Condition | |
|---|---|
| C01 | it runs while MEN is 1 and RST is 0 |
| C02 | TDF is 1 while `tx` has at most TXWATER words. RDF is 1 while `rx` has more than RXWATER bytes. MBF and BBF are 1 while `started` is 1 or `step` is not 0 |
| C03 | the request is high exactly while TDDE and TDF are 1 or RDDE and RDF are 1. The interrupt line is high exactly while SR and IER have a bit in common |
| C04 | it is stuck while FEF is 1, or NDF is 1 and IGNACK is 0 |
| C05 | refused in an image: a bit that the table of chapter 3 does not keep, a command above 5, `step` 2 to 4 or `left` above 0 without `started`, `step` 3 with `left` 0, `step` 3 with a full `rx` and no `discard`, `step` 1, 2 or 4 with `left` above 0, `step` 1 with a `word` that is not command 4 or 5, `step` 2 with one that is not 0 |

## 3. Behaviour F

| Register | At | Reset | Keeps | Cannot be set (U9) |
|---|---|---|---|---|
| VERID, PARAM | 0x00, 0x04 | 0x01000003, 0x00000202 | nothing, read only | |
| CR | 0x10 | 0 | MEN 0, RST 1, DOZEN 2, DBGEN 3. Written only: RTF 8, RRF 9 | |
| SR | 0x14 | 0 | EPF 8, SDF 9, NDF 10, FEF 12. By C02: TDF 0, RDF 1, MBF 24, BBF 25. ALF 11, PLTF 13 and DMF 14 stay 0 | |
| IER | 0x18 | 0 | 0, 1, and 8 to 14, in the order of SR | |
| DER | 0x1c | 0 | TDDE 0, RDDE 1 | |
| CFGR0 | 0x20 | 0 | HRPOL 1, HRSEL 2 | HREN 0, CIRFIFO 8, RDMO 9 |
| CFGR1 | 0x24 | 0 | PRESCALE 0 to 2, AUTOSTOP 8, IGNACK 9, TIMECFG 10 | MATCFG 16 to 18, PINCFG 24 to 26 |
| CFGR2 | 0x28 | 0 | BUSIDLE 0 to 11, FILTSCL 16 to 19, FILTSDA 24 to 27 | |
| CFGR3 | 0x2c | 0 | PINLOW 8 to 19 | |
| DMR | 0x40 | 0 | 0 to 7, 16 to 23 | |
| CCR0, CCR1 | 0x48, 0x50 | 0 | CLKLO 0 to 5, CLKHI 8 to 13, SETHOLD 16 to 21, DATAVD 24 to 29 | |
| FCR | 0x58 | 0 | TXWATER 0 and 1, RXWATER 16 and 17 | |
| FSR | 0x5c | | TXCOUNT 0 to 2, RXCOUNT 16 to 18, as they are now, read only | |
| TDR | 0x60 | | write only, reads as 0 | a command above 5 |
| RDR | 0x70 | | RXEMPTY 14, read only | |

The number after a name is its bit.

| Command | Takes | |
|---|---|---|
| 0 | 9 periods | send the data |
| 1, 3 | 9 periods for each byte | receive data + 1 bytes. 3 throws them away |
| 2 | 1 period | STOP |
| 4, 5 | 10 periods | START and the data as address (bits 1 to 7) and direction (bit 0, 1 is read). 5 expects that no chip gives an ACK |

```text
Z01  reset : every register := its reset value, `tx` and `rx` := empty, `step`, `left` and `started` := 0.  A chip that had answered gets stop.  After a reset from outside : T01
A01  aligned accesses of 4 bytes inside the window, and of 1 and 2 bytes at the addresses of DER, TDR and RDR.  Others return -1 and change nothing
A02  an address without a register reads as 0.  A write there, or to what is read only, has no effect of its own.  Bits that the table does not name are ignored and read as 0
A03  before each access that A01 takes, H01 up to now.  After each write that is accepted, and each read of RDR that took a byte : N01, then T01
W01  write CR : keep the bits.  With RST 1 : Z01, and CR keeps what was written.  RTF 1 : `tx` := empty.  RRF 1 : `rx` := empty.  RTF and RRF read as 0.  Nobody is told before all of this is done
W02  while RST is 1, writes to all registers except CR have no effect and do not return -1
W03  write SR : a 1 clears EPF, SDF, NDF, FEF
W04  a write with a bit, or a command, that cannot be set returns -1 and changes nothing
W05  write TDR : the value joins `tx`, or is lost if `tx` has 4 words.  An access of 1 byte is command 0
W06  a write of 1 or 2 bytes to DER sets the whole register, the other bits := 0
R01  read RDR : the oldest byte leaves `rx`, the bits above are 0.  If `rx` is empty : RXEMPTY alone.  A short read gives the low bits
N01  while `step` is 0 and it runs, the first of these that is true, and then again:
     stuck (C04) : `left` := 0.  If `started` : a STOP goes on the wires.  End
     `left` above 0 : if `discard` or `rx` has room, a byte from the chip goes on the wires.  End
     `tx` has a word : it leaves.
         4, 5 : EPF := 1 if `started`.  The address goes on the wires
         without `started` : 2 does nothing, 0, 1 and 3 set FEF
         0 : the byte goes on the wires.   2 : a STOP goes on the wires.   1, 3 : `left` := data + 1, `discard` := (3)
     AUTOSTOP and `started` : a STOP goes on the wires
     else : End
N02  what goes on the wires is over after its periods.  One period is CLKLO + CLKHI + 2 + ((2 + FILTSCL) >> PRESCALE), times 2^PRESCALE, in clocks of P04.
     `due` := now + the whole number of clocks of the target that is at least as long
H01  while `step` is not 0 and `due` is not later than now : `step` := 0, then O01, T01, N01, T01, all of them at the time `due`
O01  an address : if the last one was answered and had another address, its chip gets stop.  `started` := 1, `reading` := bit 0.  The chip at the address gets start and may give an ACK.
         NDF := 1 for command 4 without an ACK and for command 5 with one
     a byte to a chip : if it answered and `reading` is 0, it gets the byte.  Else NDF := 1
     a byte from a chip : what the chip gives if it answered and `reading` is 1, else 0xff.  It joins `rx`, or is thrown away.  `left` := `left` - 1
     a STOP : a chip that answered gets stop.  `started` := 0, EPF := 1, SDF := 1
T01  who sees a level of C03 that changed is told.  First the DMA, then the interrupt.  Who is told may come back and read or write here, so C03 is looked at again after each one.
     While H01 works, time stands at `due` for them, and H01 does not begin anew
I01  a tick : H01.  While the interrupt line is high, it is raised again when no handler is active, and the next tick is 1 clock later.
     So it is after a tick in which the request became high.  Else the next tick is at `due`, or there is none.  The contract is a deadline, and the CPU may sleep till then
B01  restore : X.  Nobody is told at the restore.  Levels that were told are C03.  The chip at `address` goes on without a new start.  If there is none now, it is as without an ACK
```

NuttX's transfer with DMA sets AUTOSTOP and IGNACK, lets the DMA fill `tx`, and has the DMA itself set RDDE in place of TDDE before the bytes of a read come.
A DMA that fills `tx` only while the CPU is awake is too late: `tx` runs empty, and AUTOSTOP ends the transfer early. I01 is there for that.

## 4. What the sources leave open

| | Open point | Choice |
|---|---|---|
| U1 | The length of an address, a byte and a STOP | 10 periods with the START, 9 with the ACK, 1. SETHOLD, DATAVD and BUSIDLE add nothing |
| U2 | NDF when IGNACK is 1 | It is set. NuttX waits for it with IGNACK 1, or a chip that is not there would look like one that is |
| U3 | What goes on after NDF and FEF | Nothing until the flag is cleared. What was started gets a STOP. `tx` stays as it is |
| U4 | STOP without a START | Nothing. NuttX writes one after the automatic one |
| U5 | MEN 0 while something is on the wires | It ends. Nothing new begins, no STOP comes by itself |
| U6 | RST or a reset in the middle | The wires are free at once, and the chip gets stop |
| U7 | Writing to a full `tx` | The write is lost. No flag |
| U8 | EPF | At each STOP and each START after another one |
| U9 | Settings that are not supported (chapter 5) | The write returns -1 and changes nothing, so the program stops there instead of going on with another result |
| U10 | Bytes that a write expects after an address for a read, and the other way | NDF for what is sent, 0xff for what is received |

A line without a chip gives no ACK. So a driver that looks for a chip that is not there ends with an error and does not hang.

## 5. Left out

| | |
|---|---|
| slave mode, the host request, the data match, the circular FIFO, other wirings than two open drain lines | no driver here uses them. U9 |
| commands 6 and 7, the fast start, and CCR1 | no driver here uses them. U9. CCR1 is kept |
| several masters, a clock that a chip holds, a line that stays low | there are none here. ALF and PLTF stay 0 |
| ABI calls for whole messages | a chip that cannot take single bytes gives no ACK |
