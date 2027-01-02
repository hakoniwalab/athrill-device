# NXP LPSPI

The SPI controller of the i.MX RT1064 (`nxp,lpspi`), as a master: two FIFOs of 16 words, where the commands of the transmitter wait in line with its data.
Code in `src/models/nxp_lpspi.c`.

Sources are the NXP RT1064 register description (`MIMXRT1064.xml`, BSD-3-Clause) and NuttX's driver (`imxrt_lpspi.c`, `imxrt_lpspi.h`, `imxrt_dmamux.h`, Apache-2.0).
The reference manual was not used. What these leave open is in chapter 4. What is left out is in chapter 5.

## 1. Connections P

| Name | From | Meaning |
|---|---|---|
| P01 `base` | `reg` 0 | starts on a word boundary, at least 0x78 bytes. The window is 0x4000 bytes from there |
| P02 `irq` | `interrupts` | one line. Required |
| P03 requests | `dmas`, `dma-names` | `rx` and `tx`. Without them the registers work the same and no other part hears of a request |
| P04 chips | the children, `cs-gpios` | chip n is selected when line n of `cs-gpios` goes low, until it goes high or the part is reset. Each child needs its line. With two lines low the chip with the lower number gets the bytes. The PCS lines of the controller itself are not connected |
| P05 exchange | the chip | one byte goes out and one comes back, at the same time. Without a selected chip 0xff comes back |

## 2. Hidden state X

| Name | Type | Meaning |
|---|---|---|
| `regs` | 11 x u32 | what the registers keep, in the order of their addresses: CR, SR, IER, DER, CFGR0, CFGR1, DMR0, DMR1, CCR, FCR, TCR |
| `tx` | 0 to 16 words, each with a mark | what waits to go out, the oldest first. Mark 1: a command for TCR. Mark 0: data |
| `rx` | 0 to 16 words | what came back and was not read, the oldest first |
| chips | for each child | what every SPI controller here saves: selected or not, the bytes since the last select, and the state of its channel |

| Condition | |
|---|---|
| C01 | it runs while MEN is 1 and RST is 0 |
| C02 | TDF is 1 while `tx` has at most TXWATER entries, commands too. RDF is 1 while `rx` has more than RXWATER words. MBF is 1 while it runs and `tx` is not empty |
| C03 | the `rx` request is high exactly while RDDE and RDF are 1, the `tx` request while TDDE and TDF are 1, the interrupt line while SR and IER have a bit in common |
| C04 | TCR has a frame of 8, 16, 24 or 32 bits (FRAMESZ + 1). While it runs MASTER is 1. An image that breaks either, or has a bit that the table of chapter 3 does not keep, is refused. Both also hold for commands that wait in `tx` |

## 3. Behaviour F

| Register | At | Reset | Keeps | Cannot be set (U6) |
|---|---|---|---|---|
| VERID, PARAM | 0x00, 0x04 | 0x01020004, 0x00040404 | nothing, read only | |
| CR | 0x10 | 0 | MEN 0, RST 1, DOZEN 2, DBGEN 3. Written only: RTF 8, RRF 9 | |
| SR | 0x14 | 0 | WCF 8, FCF 9, TCF 10. By C02: TDF 0, RDF 1, MBF 24 | |
| IER | 0x18 | 0 | TDIE 0, RDIE 1, WCIE 8, FCIE 9, TCIE 10, TEIE 11, REIE 12, DMIE 13 | |
| DER | 0x1c | 0 | TDDE 0, RDDE 1 | |
| CFGR0 | 0x20 | 0 | HRPOL 1, HRSEL 2 | HREN 0, CIRFIFO 8, RDMO 9 |
| CFGR1 | 0x24 | 0 | MASTER 0, SAMPLE 1, AUTOPCS 2, PCSPOL 8 to 11, OUTCFG 26 | NOSTALL 3, MATCFG 16 to 18, PINCFG 24 and 25, PCSCFG 27 |
| DMR0, DMR1, CCR | 0x30, 0x34, 0x40 | 0 | all bits | |
| FCR | 0x58 | 0 | TXWATER 0 to 3, RXWATER 16 to 19 | |
| FSR | 0x5c | | TXCOUNT 0 to 4, RXCOUNT 16 to 20, as they are now, read only | |
| TCR | 0x60 | 0x1f | FRAMESZ 0 to 11, PCS 24 and 25, PRESCALE 27 to 29, CPHA 30, CPOL 31 | WIDTH 16 and 17, TXMSK 18, RXMSK 19, CONTC 20, CONT 21, BYSW 22, LSBF 23, and a frame that C04 does not allow |
| TDR | 0x64 | | write only, reads as 0 | |
| RSR | 0x70 | | SOF 0 is 1 while `rx` has a word, RXEMPTY 1 is 1 while it has none, read only | |
| RDR | 0x74 | | read only | |

The number after a name is its bit.

```text
Z01  reset : every register := its reset value, `tx` and `rx` := empty, no chip selected.  Then T01
A01  aligned accesses of 4 bytes inside the window, and of 1 and 2 bytes at the address of TDR and of RDR.  Others return -1 and change nothing
A02  an address without a register reads as 0.  A write there, or to what is read only, has no effect of its own.  Bits that the table does not name are ignored and read as 0
W01  write CR : with MEN 1, RST 0 and MASTER 0 it returns -1 and changes nothing.  Else keep the bits.  With RST 1 every register except CR := its reset value,
     and both FIFOs := empty.  RTF 1 : `tx` := empty.  RRF 1 : `rx` := empty.  RTF and RRF read as 0.  Then S01
W02  while RST is 1, writes to all registers except CR have no effect.  Those that A01 allows do not return -1, whatever the value
W03  write SR : a 1 clears WCF, FCF, TCF.  The others follow C02, or stay 0
W04  a write with a bit that cannot be set returns -1 and changes nothing.  So does CFGR1 with MASTER 0 while it runs
W05  write TCR : if `tx` is empty, TCR := the bits that it keeps at once, also while it does not run.  Else these bits join `tx` as a command, or is lost if `tx` has 16 entries
W06  write TDR : the 8, 16 or 32 bits of the access join `tx`, with 0 above them, or are lost if `tx` has 16 entries.  Then S01
S01  while it runs and `tx` is not empty, its oldest entry leaves.  A command : TCR := the word.  Data : if `rx` has 16 words, it stays and S01 ends.  Else E01
     When `tx` is empty and S01 has exchanged a word, TCF := 1
E01  one word is one frame : its low FRAMESZ + 1 bits go to the selected chip, the highest byte first, and what comes back joins `rx`, the first byte highest, with 0 above.
     WCF := 1, FCF := 1
R01  read RDR : the oldest word of `rx` leaves.  A short read gives its low bits, the word leaves all the same.  Then S01, as there is room again.  If `rx` is empty : 0
T01  after each write that is accepted (S01 first, whatever the register), each read of RDR that took a word, and a reset : who sees a level of C03 that changed is told.  First `rx`, then `tx`, then the interrupt.
     Who is told may come back and read or write here, so C03 is looked at again after each one
I01  while the interrupt line is high, it is raised again on each tick when no handler is active, and the next tick is 1 clock later.  Else there is no next event.
     The contract is a deadline, and the CPU may sleep till then.  When the line becomes high, a tick is asked for, then the line is raised
B01  restore : the words of X.  Nobody is told at the restore.  Levels that were told are C03
```

With FIFO levels at 0, a request for the next byte and the byte that came back are both there as soon as TDR is written. So NuttX's loops on TDF and RDF end at their first look.
A DMA controller that moves `tx` first fills `rx`. Then the exchange waits and nothing is lost.

## 4. What the sources leave open

| | Open point | Choice |
|---|---|---|
| U1 | How long a word takes | No time. It is exchanged when it is written, or when `rx` has room. So nothing of this part happens later by itself, and a CPU that sleeps cannot miss it |
| U2 | TCR written with an empty FIFO while MEN is 0 | At once. NuttX changes TCR three times in a row with MEN 0 and reads back what it wrote |
| U3 | What a read of TCR gives while commands wait | The command in use, not the one that waits |
| U4 | RST while MEN is 1 | Allowed. Nothing runs until RST is 0. Then MASTER has to be set before MEN |
| U5 | Reading an empty RDR, writing to a full `tx` | 0, and the write is lost. No flag: TEF and REF cannot be 1 here, as the transfer waits instead (NOSTALL is 0) |
| U6 | Settings that are not supported (chapter 5) | The write returns -1 and changes nothing, so the program stops there instead of going on with another result |
| U7 | What the data line gives without a chip | 1, so 0xff. Drivers that look for a chip that is not there read that |
| U8 | FCF, with the select line on a GPIO | After each word, as CONT is 0 |

## 5. Left out

| | |
|---|---|
| slave mode, the host request, the data match, the circular FIFO, masks of one direction | no driver here uses them. U6 |
| lines of 2 and 4 bits, half duplex, a changed order of bits or bytes, frames longer than 32 bits | no driver here uses them. U6 |
| CONT, CONTC and the controller's own PCS lines | the chips are selected by GPIO lines. PCS and PCSPOL are kept and change nothing |
| SCKDIV, PRESCALE, the delays, CPHA, CPOL, SAMPLE | kept. Time and the clock's edges are not modelled |
| DOZEN, DBGEN | kept. The part works also while the CPU sleeps |
