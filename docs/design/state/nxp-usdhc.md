# NXP USDHC

The SD host of the i.MX RT1064 (`nxp,imx-usdhc`): commands to a card, and blocks of data through a port, by simple DMA or by ADMA2.
Code in `src/models/nxp_usdhc.c`. The card is a part of its own: [SD memory card](sd-card.md).

Sources are the NXP RT1064 register description (`MIMXRT1064.xml`, BSD-3-Clause), NuttX's driver (`imxrt_usdhc.c`, `imxrt_usdhc.h`, Apache-2.0)
and Zephyr's driver and binding (`imx_usdhc.c`, `nxp,imx-usdhc.yaml`, Apache-2.0).
The reference manual and the specifications of the SD Association were not used. What these leave open is in chapter 4. What is left out is in chapter 5.

## 1. Connections P

| Name | From | Meaning |
|---|---|---|
| P01 `base` | `reg` 0 | starts on a word boundary, at least 0xd0 bytes. The window is 0x4000 bytes from there |
| P02 `irq` | `interrupts` | one line. Required |
| P03 `detect` | `detect-cd` | there: the detect pin is wired and CINST shows the card. Not there: CINST is 0, with a card too |
| P04 card | the child with `zephyr,sdmmc-disk` | none: every command stays without an answer |
| P05 memory | the processor's addresses | DMA reads and writes them. An address without memory is an error of the transfer |

## 2. Hidden state X

| Name | Type | Meaning |
|---|---|---|
| `regs` | 24 x u32 | what the registers keep, in the order of their addresses |
| `active` | bool | a transfer waits: for the processor at the port, or for CMD12 |
| `mode`, `index`, `argument`, `size` | u32 | only while `active`: what the transfer began with. MIX_CTRL (bits DMAEN to MSBSEL), the command, its argument (one more after each block), the bytes of a block |
| `remaining` | u32 | blocks still to come, with this one. 1 for one block and for a transfer without an end |
| `position` | u32 | bytes of this block that have passed |
| `paused` | bool | always 0 here. Parts of this family whose simple DMA stops at a boundary use it |
| `buffer` | bytes | reading: what is left of this block. Writing: what has come of it. Nothing while DMA waits between two blocks |

| Condition | |
|---|---|
| C01 | a register has only the bits that the table of chapter 3 keeps, and EMODE is 2 |
| C02 | while `active`: `position` < `size` <= 4096, `remaining` is 1 to 65535, and 1 if BCEN is 0. `index` is at most 63, `mode` has no other bits, `paused` is 0. There is a card |
| C03 | with DMA only a transfer without an end waits (MSBSEL 1, BCEN 0), because the others are complete within the write that starts them |
| C04 | the interrupt line is high while INT_STATUS, with its bit 15, and INT_SIGNAL_EN have a bit in common |

An image that breaks C01 to C03 is refused.

## 3. Behaviour F

| Register | At | Reset | Keeps | Cannot be set (U9) |
|---|---|---|---|---|
| DS_ADDR, CMD_ARG | 0x00, 0x08 | 0 | all bits | |
| BLK_ATT | 0x04 | 0x00010000 | BLKSIZE 0 to 12, BLKCNT 16 to 31 | |
| CMD_XFR_TYP | 0x0c | 0 | RSPTYP 16 and 17, CCCEN 19, CICEN 20, DPSEL 21, CMDTYP 22 and 23, CMDINX 24 to 29 | |
| CMD_RSP0 to 3 | 0x10 to 0x1c | 0 | all bits, read only | |
| DATA_BUFF_ACC_PORT | 0x20 | | the port | |
| PRES_STATE | 0x24 | | read only, line P01 below | |
| PROT_CTRL | 0x28 | 0x08800020 | DTW 1 and 2, D3CD 3, EMODE 5, DMASEL 9, RWCTL to RD_DONE_NO_8CLK 18 to 20, bit 23, wake-ups 24 to 26, bursts 27 to 30 | EMODE 4, DMASEL 8, SABGREQ 16, CREQ 17, and EMODE 5 being 0 |
| SYS_CTRL | 0x2c | 0x0080800f | bits 0 to 3, DVS 4 to 7, SDCLKFS 8 to 15, DTOCV 16 to 19, IPP_RST_N 23. Written only: RSTA 24, RSTC 25, RSTD 26, INITA 27 | |
| INT_STATUS | 0x30 | 0 | CC 0, TC 1, DINT 3, BWR 4, BRR 5, CTOE 16, CIE 19, DTOE 20, AC12E 24, DMAE 28. Bit 15 is 1 while one of 16 to 28 is | |
| INT_STATUS_EN, INT_SIGNAL_EN | 0x34, 0x38 | 0 | 0 to 8, 12, 14, 16 to 22, 24, 26, 28 | |
| AUTOCMD12_ERR_STATUS | 0x3c | 0 | AC12TOE 1, read only | 22, 23 (tuning) |
| HOST_CTRL_CAP | 0x40 | 0x07f3b407 | nothing, read only | |
| WTMK_LVL | 0x44 | 0x08100810 | all bits | |
| MIX_CTRL | 0x48 | 0x80000000 | DMAEN 0, BCEN 1, AC12EN 2, DTDSEL 4, MSBSEL 5, 25, 31 | DDR_EN 3, NIBBLE_POS 6, AC23EN 7, tuning 22 to 24 |
| FORCE_EVENT | 0x50 | | reads as 0 | all bits |
| ADMA_ERR_STATUS | 0x54 | 0 | 0 to 3, read only | |
| ADMA_SYS_ADDR | 0x58 | 0 | 2 to 31 | |
| DLL_CTRL, CLK_TUNE_CTRL_STATUS, MMC_BOOT | 0x60, 0x68, 0xc4 | 0 | all bits | |
| DLL_STATUS | 0x64 | 0x200 | nothing, read only | |
| VEND_SPEC, VEND_SPEC2, TUNING_CTRL | 0xc0, 0xc8, 0xcc | 0x30007809, 0x00019006, 0x00212800 | all bits | |

The number after a name is its bit. **event** E := the bit of INT_STATUS becomes 1 if its bit in INT_STATUS_EN is 1. Else it is lost.

```text
Z01  reset : every register := its reset value, no transfer.  The card stays as it is, and is looked for again
A01  aligned accesses of 4 bytes inside the window.  Others return -1 and change nothing
A02  an address without a register reads as 0, and a write there does nothing.  Bits that the table does not name are ignored and read as 0
A03  a write with a bit that cannot be set returns -1 and changes nothing
P01  PRES_STATE = 0xff808088 | CINST 16 (P03, P04) ; while `active` also CIHB 0x6 (CDIHB, DLA), WTA 8 or RTA 9, and without DMA BWEN 10 or BREN 11
W01  INT_STATUS : a 1 clears the bit
W02  SYS_CTRL : keep the bits.  RSTA : like Z01 without the card.  RSTC : CC := 0.  RSTD : no transfer; TC, DINT, BWR, BRR := 0.  All read as 0 at once
W03  CMD_XFR_TYP : keep the bits, then K01.  With DPSEL, DMAEN, MSBSEL 1 and BCEN 0 while DMASEL is not ADMA2 it returns -1 and changes nothing
W04  every other register : keep the bits
K01  the index is 12 and CMDTYP is 3 : no transfer from here on
K02  `active` : event CIE, and nothing goes to the card.  End
K03  no card, the card fails, or it gives no answer although RSPTYP is not 0 : event CTOE.  End
K04  RSPTYP 1 and the answer is not long, RSPTYP 2 or 3 and it is not short, or CICEN (with any RSPTYP) and the answer has no index : event CIE.  End
K05  RSPTYP not 0 : a short answer -> RSP0.  A long one (the card gives its highest word first), without its lowest 8 bits -> RSP0 (lowest) to RSP3
K06  event CC.  DPSEL : B01.  Else RSPTYP 3 : event TC
B01  the transfer begins : mode, index, argument, size from the registers;  remaining := BLKCNT with BCEN, else 1;  position := 0;  ADMA_ERR_STATUS := 0
     remaining 0 : event TC, end.  size 0 or above 4096, or a direction of the card other than DTDSEL : event DTOE, end
B02  without DMA : D01.  DMASEL 2 : M01.  Else simple DMA : size * remaining bytes at DS_ADDR;  DS_ADDR := behind them, unless it fails;  E01
D01  port ready : the next block is opened (O01), then event BRR (DTDSEL 1) or BWR
D02  access to the port in the direction of the transfer : up to 4 bytes of the block, the lowest first;  missing ones are 0.
     The block goes on : event BRR or BWR.  It is complete : O02, then E01 or D01
D03  any other access to the port : 0, no effect
O01  first block : the card already has the command.  Later : the command again with the next argument.  With DMA this happens when the first byte of the block moves
     The card does not play along : no transfer, event DTOE
O02  the block goes to the card (writing), the card is told the end;  argument + 1;  with BCEN remaining - 1, and BLKCNT shows it.  The card fails : as O01, and nothing is counted
E01  no transfer.  AC12EN : CMD12 with argument 0 to the card;  its short answer -> RSP3;  any other or none : AC12TOE := 1 (until RSTA), event AC12E, and no TC.  Else event TC
M01  ADMA2, at most 65536 descriptors : 8 bytes at ADMA_SYS_ADDR.  Bits: valid 0, end 1, interrupt 2, action 4 and 5, length 16 to 31;  then the address
     no memory there, or not valid : ADMA_ERR_STATUS := 9, M03.  After 65536 too
     first, action 3 : ADMA_SYS_ADDR := the bits of the address that it keeps.  Else + 8.  Action 2 : that many bytes (0 is 65536) from or to the address.  Others move nothing
     more bytes than the transfer has left : none of them moves, ADMA_ERR_STATUS := 7, M03
M02  interrupt : event DINT.  end : all blocks done -> E01.  Without an end -> the transfer waits for CMD12.  Else ADMA_ERR_STATUS := 4, M03
M03  no transfer, event DMAE.  Also when DMA meets an address without memory, with ADMA_ERR_STATUS := 3.  Bytes of one descriptor or of simple DMA that would pass 2^32 : none of them moves
T01  after a reset, each write that is accepted and each read of the port : if the level of C04 changed, the line is told
I01  while the line is high, it is raised again on each tick when no handler is active, and the next tick is 1 clock later.  Else there is no next event.
     The contract is a deadline, and the CPU may sleep till then.  When the line becomes high, a tick is asked for, then the line is raised
B03  restore : the words of X.  Nobody is told at the restore.  Levels that were told are C04
```

## 4. What the sources leave open

| | Open point | Choice |
|---|---|---|
| U1 | How long a command and a transfer take | No time. All is done when the write returns. Nothing happens later by itself, and a CPU that sleeps cannot miss it |
| U2 | TC after CMD12 with busy (R1b) | At once after CC, as the other parts of this family do. NuttX's handler takes it without harm |
| U3 | DINT with simple DMA | Not raised: there is no boundary where it stops. NuttX and Zephyr wait for TC |
| U4 | A command while a transfer waits | CIE, as the other parts of this family do. CMD12 of type 3 ends the transfer |
| U5 | DS_ADDR after a transfer | Behind the last byte |
| U6 | What RSTA resets | All registers. NuttX and Zephyr write what they need after it |
| U7 | The lines that PRES_STATE shows | High: DATA 7 to 0, CMD. SDSTB 3 and SDOFF 7 are 1 at all times |
| U8 | When BRR and BWR come again | After each word while the block goes on. WTMK_LVL changes nothing |
| U9 | Settings that are not supported (chapter 5) | The write returns -1 and changes nothing, so the program stops there instead of going on with another result |
| U10 | The card comes or goes | It does not. CINS and CRM never come |
| U11 | Errors of the line: CRC, end bit | They do not come |

## 5. Left out

| | |
|---|---|
| DDR, half bytes, tuning, CMD23 by itself, ADMA1, other byte orders, forced events, stopping at a block | no driver here uses them. U9 |
| SDIO: the card's interrupt, read wait, wake-ups | there is no such card here. CINT never comes. The bits are kept |
| clock dividers, timeouts, bus width, DLL, strobe, bursts, watermarks | kept. Time and the lines are not modelled |
| other voltages, boot from eMMC | kept, without effect |
