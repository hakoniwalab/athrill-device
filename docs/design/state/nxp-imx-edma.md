# NXP i.MX eDMA and DMAMUX

The DMA controller of the i.MX RT1064 (`nxp,imx-edma`): 32 channels, each with a transfer descriptor (TCD) of 32 bytes, and a multiplexer that gives each channel one of 128 requests.
Code in `src/models/nxp_imx_edma.c`.

Sources are the NXP RT1064 register description (`MIMXRT1064.xml`, BSD-3-Clause) and NuttX's driver (`imxrt_edma.c`, `imxrt_edma.h`, `imxrt_dmamux.h`, and its LPUART, LPSPI and LPI2C users, Apache-2.0).
The reference manual was not used. What HALT does after an error (E03) comes from a record of a real board, see chapter 4.
What the sources leave open is in chapter 4 too. What is left out is in chapter 5.

## 1. Connections P

| Name | From | Meaning |
|---|---|---|
| P01 `dma` | `reg` 0 | starts on a word boundary, a window of 0x4000 bytes, at least 0x1400 |
| P02 `mux` | `reg` 1 | starts on a word boundary, a window of 0x4000 bytes, at least 0x80 |
| P03 `irq` | `interrupts` | 17: index n from 0 to 15 for the channels n and n + 16, index 16 for errors. All required |
| P04 requests | `#dma-cells` | 1 cell: the source. 2 cells: a channel, which is not used, and the source. A source is 0 to 127 |
| P05 memory | the target | reads and writes of 1, 2 and 4 bytes, each once, as the CPU would do them. So a register of another part can be the source or the destination |

## 2. Hidden state X

| Name | Type | Meaning |
|---|---|---|
| `cr` `es` `erq` `eei` `int` `err` `ears` | u32 | what the registers keep |
| `dchpri` | 32 x u8 | CHPRI, DPA and ECP of each channel |
| `tcd` | 32 x 8 x u32 | the descriptors, as they lie in the window. START, ACTIVE and DONE are in CSR |
| `chcfg` | 32 x u32 | the multiplexer |
| `requested` | 128 bits | the level of each source, as it was told last |
| `channel` | 0 to 32 | the one that is being served. 32 : none |
| `left` `from` `to` | u32 | of its minor loop: the bytes that are missing, and the next addresses |

| Condition | |
|---|---|
| C01 | line n, 0 to 15, is asked for exactly while INT has bit n or n + 16. Line 16 while ERR and EEI have a bit in common |
| C02 | ACTIVE is 1 in the CSR of `channel` only. An image that breaks it is refused, and so is one with a channel and `left` 0 |
| C03 | channel n has a request if CHCFG n has ENBL 1 and `requested` has its SOURCE |
| C04 | channel n waits for service if HALT is 0 and either START is 1, or ERQ has bit n, ERR has not, and C03 holds |
| C05 | the priority of a channel : GRP1PRI for 16 to 31, else GRP0PRI. Then CHPRI. The higher one is served first. Equal ones, which E01 refuses: the lower channel |

## 3. Behaviour F

```text
Z01  reset : every register := its value in the register description, CHPRI n := n modulo 16.  The descriptors and CHCFG := 0.  channel := 32.
     `requested` stays : it belongs to the other parts.  I01
A01  eDMA : aligned accesses of 1, 2 and 4 bytes inside the window.  DMAMUX : aligned accesses of 4 bytes.  Others return -1 and change nothing
A02  an address without a register reads as 0.  A write there has no effect
A03  a write of 1 or 2 bytes to CR, ERQ, EEI, EARS, DCHPRI or a descriptor leaves the other bytes as they are.
     In INT and ERR the other bytes count as 0.  0x18 to 0x1f are eight registers of one byte : a longer write is one write to each, lowest address first
W01  write CR : keep EDBG, HOE, HALT, GRP0PRI, GRP1PRI.  ACTIVE reads as 1 while channel < 32.  U10 for the others that chapter 5 names, the rest is ignored
W02  write ERQ, EEI, EARS : keep the word.  Write INT, ERR : a 1 clears its bit.  ES and HRS cannot be written
W03  write CEEI, SEEI, CERQ, SERQ, CDNE, SSRT, CERR, CINT : with bit 7 nothing.  With bit 6 for all channels, else for the one in bits 0 to 4 :
     EEI := 0, EEI := 1, ERQ := 0, ERQ := 1, DONE := 0, START := 1, ERR := 0, INT := 0.  They read as 0
W04  write DCHPRI : keep CHPRI, DPA, ECP.  The byte of channel n is at 0x100 + (n xor 3).  Its bits 4 and 5 read as the priority of its group
W05  write a descriptor : keep the bytes.  CSR : ACTIVE cannot be written, DONE stays 1 only if the word has a 1 there, bit 13 reads as 0.
     A write that reaches CSR while DONE is 1 makes ESG and MAJORELINK 0
W06  write CHCFG : keep SOURCE and ENBL.  U10 for the others
W07  read ES : VLD is 1 while ERR is not 0.  Read HRS : bit n is C03
W08  after each write that is accepted, also to an address without a register : I01, a tick is asked for, and the CPU's batch ends.  So what a write starts does not happen inside it, but before the next instruction
R01  a request is told : `requested` changes.  A source above 127 returns -1.  If the level is 1, also when it was 1 before, a tick is asked for and the CPU's batch ends.  Nothing is moved inside the call
I01  each line follows C01 at once.  While it is high, it is raised again on each tick when no handler is active
S01  a tick : while there is work and the tick has moved less than its share, M01 if channel < 32, else S02.
     HALT keeps channels from beginning.  The one that is being served goes on
S02  the waiting channel with the highest priority by C05 begins.  START := 0.  E01.  If nothing is wrong : DONE := 0, ACTIVE := 1, channel := n,
     left := NBYTES, from := SADDR, to := DADDR
E01  what is wrong, all that applies : GPE  both groups have the same priority.  CPE  another channel of its group has its CHPRI.
     SAE, DAE  the address is not a multiple of its size.  SOE, DOE  the offset is not.
     NCE  NBYTES is 0 or not a multiple of both sizes, CITER counts 0, or ELINK differs between CITER and BITER
E02  an error : ES := what is wrong and ERRCHN, ERR := 1 for the channel, ACTIVE := 0, channel := 32.  With HOE also HALT := 1.  I01
E03  a write to CERR or ERR that clears the last bit of ERR : with HOE also HALT := 0.  While a bit of ERR is left, HALT stays. If ERR was 0 already, HALT stays.  U16
M01  one unit, as long as the larger of both sizes : it is read in pieces of SSIZE, `from` moves by SOFF after each.
     Then it is written in pieces of DSIZE, `to` moves by DOFF after each.  left := left - the unit, but not below 0.  When it is 0 : M03
M02  a read fails : E02 with SBE.  A write fails : E02 with DBE.  The descriptor stays as it was at S02, what has been written stays
M03  the minor loop is over : ACTIVE := 0, channel := 32, SADDR := from, DADDR := to, CITER := CITER - 1.  If it counts 0 : J01
     Else : with INTHALF, if CITER counts BITER / 2, rounded down, INT := 1 (each of them read with its own ELINK).  With ELINK START := 1 for LINKCH.  I01
J01  the major loop is over : SADDR := SADDR + SLAST, CITER := BITER, DONE := 1.  With INTMAJOR INT := 1.  With DREQ ERQ := 0 for it.
     With MAJORELINK START := 1 for MAJORLINKCH.  Without ESG DADDR := DADDR + DLASTSGA.  With ESG G01.  I01
G01  the 32 bytes at DLASTSGA, read as 8 words from the lowest address, become the descriptor, with ACTIVE, DONE and bit 13 of CSR 0.  If DLASTSGA is not a multiple of 32, or ATTR there is not
     supported (U10) : E02 with SGE.  If they cannot be read : E02 with SBE.  Then the old descriptor stays, with DONE 1
D01  the next event of a tick : 1 if the tick has moved something, while a channel is being served or waits by C04, or while a line is high.  Else none.
     The contract is a deadline.  The first one is for the other parts : what was written to them may have changed when their next event is
D02  the share of a tick : 4096 units.  A channel that begins, or fails to by E01, and a descriptor that is read, or could not be read, count as one unit each. These units are what D01 calls moved
B01  restore : the words of X.  Nothing happens at the restore itself
```

An interrupt handler of NuttX reads DONE after it has cleared INT. DONE 1 ends the transfer. DONE 0 is a half, or a descriptor that was followed by another one: G01 has cleared it.
A receiver that goes round has no DREQ and DONE 1 after each round. DONE goes when the next character is served.

## 4. What the sources leave open

| | Open point | Choice |
|---|---|---|
| U1 | How long a transfer takes | No time. What is ready is moved in the next tick, at most the share of D02, and the rest one clock later |
| U14 | How late a request is served | At most one clock. A part that raises a request in its own tick reports its next event 1 clock later, because the controller may have had its turn at this clock already, and a sleeping CPU would jump to the next event that is known |
| U2 | When SADDR and DADDR of the channel being served change | At the end of the minor loop |
| U3 | What a hardware request does while the channel has an error | It waits until ERR is cleared. Else the same error would come back for ever |
| U4 | What START does on an error | It is cleared |
| U5 | Which errors are reported together, and ES after the next one | All that are found at the same time. The next error replaces ES |
| U6 | NBYTES 0 | An error, as no driver uses it |
| U7 | INTHALF with an odd count, or a count of 1 | Rounded down. With 1 it does not come |
| U8 | DONE when a descriptor is followed by another one | 0. NuttX's handler depends on it |
| U9 | ESG and MAJORELINK while DONE is 1 | Cannot be set. NuttX writes 0 first and says so |
| U10 | Settings that are not supported (chapter 5) | The write returns -1 and changes nothing, so the program stops there instead of going on with another result |
| U11 | The descriptors after a reset | 0. The register description gives no value |
| U12 | CERQ or CSR 0 during a minor loop that takes more than one tick | The loop goes to its end, with the descriptor as it is then. CITER 0 counts as 1 at M03. With other sizes the last unit may be longer than what is left |
| U13 | The order of channels with the same request | By priority, each time anew |
| U15 | Two parts with the same source | The level that was told last counts |
| U16 | What takes HALT back after an error | E03. **Inferred from a record of a real board, not from a manual**, see below |
| U17 | HALT that the program has set itself | It stays until the program clears it, also when CERR is written while ERR is 0. If there is an error as well, E03 clears it with the last error when HOE is 1, as there is only one bit. With HOE 0 an error never touches HALT. Inferred, no record shows it |

### HALT after an error

NuttX sets HOE and never writes CR again. [apache/nuttx#20881](https://github.com/apache/nuttx/issues/20881) has the record of 888 errors on a real i.MX RT1176 that runs PX4:
a UART sends a descriptor with CITER 0 (NCE), and after each error the controller goes on without a write to CR. E03 is the rule that explains what was seen there:

| Seen on the RT1176 | With E03 |
|---|---|
| The errors come in pairs on one channel | The handler writes CERR, CEEI, CERQ and CSR 0, in this order. CERR ends the halt while ERQ is still set and CITER is still 0, so the channel fails again at once |
| CR is 0x432 in each error interrupt and 0x412 later | HALT is set by each error, and cleared with the last bit of ERR |
| 425 of 444 pairs within the same millisecond, the second with CSR 0 | The second error comes before CEEI. Its interrupt is taken after the first handler, which has cleared CSR |
| 19 pairs 1 to 269 ms apart, the second sometimes with another CITER, and the IMU stands still for that time | The second error comes between CEEI and CERQ, so nobody is told. ERR and HALT stay until the driver uses the channel again and writes SEEI |

The reference manual of the RT1170, as it is quoted there, says something else: the requests are ignored until the program writes 0 to HALT. The record does not agree with that, and its author has asked NXP.
It is not known whether the RT1064 does the same as the RT1176. CITER 0 is an error in any case: the register description of the RT1064 names it under ES.NCE.

Here the second error always comes before CEEI, because a tick follows each write (W08). So the long halts of the record do not come up by themselves.

## 5. Left out

| | |
|---|---|
| round robin (ERCA, ERGA), CLM, minor loop mapping (EMLM), cancelling (CX, ECX) | no driver here sets them. U10 |
| sizes of 8 and 32 bytes, address modulo (SMOD, DMOD) | no driver here uses them. U10 |
| A_ON and TRIG of the multiplexer | no driver here uses them. U10 |
| bandwidth control (BWC), preemption (ECP, DPA), EARS, EDBG | kept. They only change the time |
| the data cache | the CPU has none, so cleaning and invalidating it changes nothing |
