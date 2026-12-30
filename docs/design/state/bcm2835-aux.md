# Mini UART of the BCM2835

Code: `src/models/bcm2835_aux.c`. Manual: Broadcom "BCM2835 ARM Peripherals", chapter 2, and its known errata: the enable bits of IER are the other
way round, and LCR bit 0 alone means 8 bits. Tests: `tests/state/bcm2835_aux.c`, `tests/test_bcm2835_aux.c`.

The only part of the AUX block that is there: two queues of 8 characters between the CPU and the terminal. SPI 1 and SPI 2 are not modelled.

## 1. Parameters P

| Name | From | Meaning |
|---|---|---|
| `base` | `reg` | a window of 0x80 bytes |
| `hz` | `clock-frequency` | of the UART |
| `rate` | the target | clocks in a second |
| `terminal` | the target | it can be asked for a key. An old target only calls with each character |
| events | CPU, terminal | read, write, reset, tick, a character |

## 2. Hidden state X

| Name | Type | Meaning |
|---|---|---|
| `enables` | u3 | the UART is bit 0. The two for SPI are only kept |
| `ier`, `lcr`, `mcr`, `cntl`, `baud` | bits in 3, 0xC3, 2, 0xFF, u16 | as written |
| `scratch` | u8 | as written (N2) |
| `rx`, `tx` | 0..8 characters each | the oldest first |
| `lost` | bit | a character was lost, until LSR is read |
| `irq` | bit | the interrupt, as told last |
| `since` | u64 | keys typed before it are not taken |
| `rx_free` | u64 | the next key not before it. Past: no meaning |
| `tx_end` | u64 | when the first character of `tx` has left. No meaning without one |

### Conditions

| | |
|---|---|
| C01 | `irq` is as I01 says |
| C02 | `rx` and `tx` are not longer than 8 |
| C03 | `since` is not in the future |

### What F needs in addition

The keys that were typed and not taken are the runtime's.

## 3. F

`D` is the offset, `z` the size, `w` the value, with `z` = 1 only its bits 7:0, as for a value read. `t` is the clock. `on` = `enables` bit 0.

```text
Z01  reset : cntl := 3, since, rx_free := t, all else := 0 or empty. I02
A01  z is not 1 or 4, D outside or not a multiple of 4 : return -1
A02  not on, D from 8 on : reads 0, a write does nothing
Q01  read 0x00 : 1 if I01 gives a cause. 0x04 : enables
Q02  read IO : with DLAB (lcr bit 7) baud 7:0, else the oldest of rx, taken out, or 0 without one. In any case I02
Q03  read IER : with DLAB baud 15:8, else ier
Q04  read IIR : 0xC0 and the cause of I01
Q05  read LSR : 0 rx not empty, 1 lost, 5 tx not full, 6 tx empty. Then lost := 0
Q06  read STAT : 0 rx not empty, 1 tx not full, 2 and 3 receiver and transmitter idle, 4 lost, 5 tx full, 8 and 9 tx empty, 19:16 and 27:24 the lengths (N1)
Q07  read LCR, MCR, CNTL, BAUD, SCRATCH : as kept (N2). Any other place : 0
W01  write 0x04 : enables := its bits
W02  write IO with DLAB : baud 7:0 := w
W03  write IO else : tx takes w, or it is lost if tx is full. If it was empty, tx_end := t + C01
W04  write IER : with DLAB baud 15:8 := w, else ier := its bits
W05  write IIR : bit 1 rx := empty, bit 2 tx := empty
W06  write LCR, MCR, CNTL, BAUD, SCRATCH : its bits are kept. Any other place : nothing
W07  after each write I02
R01  a character comes, not on or cntl bit 0 = 0 : it is not taken
R02  rx is full : it is not taken, lost := 1
R03  else rx takes it. I02
T01  tick, not on : nothing, no next one
T02  cntl bit 1 = 1, tx not empty, t >= tx_end : -> the oldest of tx to the terminal. tx_end := t + C01. I02
T03  cntl bit 0 = 1, rx not full, terminal, t >= rx_free, a key typed from since on is there : R03 with it, rx_free := t + C01
T04  the next tick : at tx_end or rx_free, whichever comes first and is waited for
I01  the cause, only while on : 4 with ier bit 0 and rx not empty, else 2 with ier bit 1 and tx empty, else 1 for none
I02  irq := there is a cause. -> the line if it changed. -> the end of the batch
C01  a character : (10 with lcr bit 0, else 9) * 8 * (baud + 1) counts of hz, in clocks, rounded up
```

## 4. Test specifications

### As F says

| | What | Expected |
|---|---|---|
| F01 | switched off, reset, sizes, places outside | 0, the values of Z01, -1 |
| F02 | all bits into each register, DLAB, single bytes | those that are there |
| F03 | two characters out | each after its time, one after the other. 9 bits |
| F04 | nine characters out | the last one is lost. The interrupt at the end |
| F05 | nine characters in | the last one is lost, LSR says so once |
| F06 | keys | one for each time of a character |
| F07 | a key typed before the reset | it is not taken |
| F08 | the transmitter off, `tx` cleared, the UART off | nothing is sent. What stayed is sent later |
| F09 | keys with a full `rx` | not before one was read |
| F10 | another rate, no terminal to ask | the time, and only what comes in |
| F11 | both interrupts | that of the receiver first |

### Goes on the same

Each script and the random runs, restored after each step and at these moments:

| | |
|---|---|
| S01 | in the middle of a character that is sent |
| S02 | characters in both queues |
| S03 | `rx` is full and one was lost |
| S04 | a key waits for its time |
| S05, S07 | with the interrupt, with DLAB |
| S06 | the transmitter is off with characters in `tx` |
| S08 | a key typed before the reset was not looked at yet |

### Nothing too much, and broken values

Without any one of the values of X, some run goes on differently. 2000 states with broken values do no harm.

## 5. Comparison with the code

`Aux`: X `asserted`, `enables`, `ier`, `lcr`, `mcr`, `cntl`, `baud`, `overrun`, `rx` and `tx` (count and bytes), `since`, `next_rx`, `next_tx`. The heads
of the queues start at 0 again.

### Existing bugs

| | Code | F | What a program sees | X may change |
|---|---|---|---|---|
| N1 | `read_register`, STAT | Q06 | The bits 2, 3 and 5 always read as 0. Who waits for an idle transmitter waits for ever | no |
| N2 | `read_register`, `write_register` | Q07, W06 | SCRATCH reads as 0 | yes, `scratch` |

### Open

| | Lines | Question and choice |
|---|---|---|
| O1 | T02 | A character that waited for the transmitter to be switched on leaves at once, as its time began with the write. F: as the code |

### Simplifications

RTS, CTS and the automatic flow control are only kept. 7 bits only change the time. A character that arrives takes no time but for a key.

## 6. Decisions

`irq` follows from the rest. It is saved as it is what the interrupt controller was told, and is compared.
