# DesignWare I2C master

Code is in `src/models/dw_i2c.c`. Sources are Raspberry Pi pico-sdk `regs/i2c.h` (2.01),
RP1 Peripherals 3.5 (2.02), OpenBSD `sys/dev/ic/dwiic.c` and Zephyr
`i2c_dw.c`. Tests are in `tests/state/dw_i2c.c`, `tests/test_dw_i2c.c`
and `tests/test_device_tree.c` with the `dw-i2c.dtb` fixture.

## 1. Parameters P

| Name | From | Meaning |
|---|---|---|
| base, size | first `reg` | a window of at least 0x100 bytes |
| irq | first `interrupts` entry | one level line |
| chips | children | at each 7-bit `reg`, a chip with start, write_byte, read_byte and stop, or nobody |
| events | CPU and runtime | read, write, reset, tick |

A chip may refuse an address. The chip interface gives no reply to write_byte, so every data byte
counts as acknowledged and TX_ABRT_SOURCE bit 3 stays clear. The chip gets no master ACK or NACK
after read_byte. Chips keep their own state, including the next byte and whether they answer.

## 2. Hidden state X

The table gives the kept registers. D is the byte offset in hex. A dash in the last column means
that firmware may write the register at any time.

| D | Register | Reset | Kept value | Write restriction |
|---|---|---|---|---|
| 00 | CON | 0x65 | bits 9:0, speed 2:1 with 0 taken as 2 | disabled |
| 04 | TAR | 0x55 | bits 11:0 | disabled |
| 08 | SAR | 0x55 | bits 9:0 | disabled |
| 14, 18 | SS_HCNT, SS_LCNT | 0x28, 0x2F | u16, at least 6 and 8 respectively | disabled |
| 1C, 20 | FS_HCNT, FS_LCNT | 6, 13 | as for SS | disabled |
| 30 | INTR_MASK | 0x8FF | bits 12:0 | - |
| 38, 3C | RX_TL, TX_TL | 0, 0 | u8 capped at 32 | - |
| 6C | ENABLE | 0 | bits 0 and 2 | - |
| 7C | SDA_HOLD | 1 | bits 23:0 | disabled |
| 80 | TX_ABRT_SOURCE | 0 | one cause and a count in bits 31:23, or 0 | read only |
| 84 | SLV_DATA_NACK_ONLY | 0 | bit 0 | disabled |
| 88 | DMA_CR | 0 | bits 1:0 | - |
| 8C, 90 | DMA_TDLR, DMA_RDLR | 0, 0 | bits 4:0 | - |
| 94 | SDA_SETUP | 0x64 | u8 | disabled |
| 98 | ACK_GENERAL_CALL | 1 | bit 0 | - |
| A0 | FS_SPKLEN | 7 | u8, at least 1 | disabled |

| Name | Type | Meaning |
|---|---|---|
| flags | bits 0, 1, 3, 6, 8, 9, 10 | RX_UNDER, RX_OVER, TX_OVER, TX_ABRT, ACTIVITY, STOP_DET, START_DET |
| tx | 0..32 commands | oldest first, data in bits 7:0, read 8, STOP 9, RESTART 10 |
| rx | 0..32 entries | oldest first, byte in bits 7:0 and bit 11 set on the first byte after an address |
| bus | idle, writing, reading | direction of the open transfer |
| chip | address or nobody | chip that answered |
| flushed | bit | discard commands until cleared or disabled |
| irq | bit | last level sent |
| warnings | bits 0..3 | slave, DMA, SPECIAL and 10-bit warnings already given |

### Worked out

Enabled is ENABLE bit 0. Blocked is bit 2. RAW is flags with bit 2 when the length of rx exceeds
RX_TL and bit 4 when enabled and the length of tx is at most TX_TL. INTR_STAT is RAW AND INTR_MASK.
STATUS bits 0 and 5 mean the bus is open. Bits 1 and 2 mean tx has room and tx is empty. Bits 3
and 4 mean rx has data and rx is full.

### Conditions

| | After each event |
|---|---|
| C01 | speed, counts and spike length meet the minima above |
| C02 | idle means no chip. Otherwise the chip is at TAR bits 6:0 |
| C03 | an open bus requires enabled, CON bit 0 and ACTIVITY, with CON bit 4 and TAR bit 11 clear |
| C04 | disabled means empty queues and no ACTIVITY, RX_OVER or TX_OVER |
| C05 | a queued command requires blocked, or a read at the head with CON bit 9 set and rx full |
| C06 | flushed requires enabled, TX_ABRT, idle and empty queues |
| C07 | TX_ABRT and a nonzero source go together. The count is zero outside the flushed state |
| C08 | irq is high exactly when INTR_STAT is nonzero |
| C09 | each received entry has only the byte and first mark |

## 3. F

D is the offset, z the size and w the value. Go applies B03 through B11 to each command in order.
Each warning is given only the first time its bit is set. The test observes the change of the warning latch after the write.

```text
Z01  reset. End an open transfer. Set registers to reset values, empty both queues, clear flags and flushed. Keep warnings. I01
A01  z differs from 4, address is unaligned or outside the window. Return -1. All valid accesses end with I01
Q01  read DATA_CMD at 10 with rx empty. Set RX_UNDER and return 0
Q02  read DATA_CMD with data. Remove the oldest rx entry, go, return that entry
Q03  read 2C or 34. Return INTR_STAT or RAW respectively
Q04  read 40. Clear all flags. Read 44 through 68 in steps of 4, or A8. Clear the corresponding bit listed below
Q05  read 70. Return STATUS
Q06  read 74, 78 or 9C. Return the lengths of tx, rx or the enabled bit respectively
Q07  read a kept register. Return its value. F4, F8 and FC return 0x1F1FEA, 0x3230322A and 0x44570140. Other reads return 0
W01  write ENABLE with bit 0 clear. End an open transfer. Empty queues, clear RX_UNDER, RX_OVER, TX_OVER, ACTIVITY, flushed and the count. Keep bit 2
W02  write ENABLE with bits 0 and 1 set while enabled, with an open transfer or queued commands. Keep bits 0 and 2, abort with cause 0x10000
W03  other write enabling the controller. Keep bits 0 and 2. Warn on enabling with CON bit 6 clear. Go
W04  write DATA_CMD while disabled or flushed. Discard the command
W05  write DATA_CMD with tx full. Set TX_OVER and discard the command
W06  other write DATA_CMD. Append w bits 10:0 to tx and go
W07  write RX_TL or TX_TL. Take the lesser of 32 and w bits 7:0
W08  write INTR_MASK, DMA_CR, DMA_TDLR, DMA_RDLR or ACK_GENERAL_CALL. Keep the bits above. Warn on nonzero DMA_CR
W09  write a register restricted to disabled. Keep its value as in the table only when disabled. Ignore all other writes
B01  end. Send STOP to the addressed chip if any. Set STOP_DET, bus := idle, chip := nobody
B02  abort. End, set source to cause plus the length of tx shifted left by 23. Empty both queues, set TX_ABRT and flushed
B03  go only when unblocked. If the next command reads with rx full and CON bit 9 set, wait for room before taking it
B04  take the command out of tx. With CON bit 0 clear abort with cause 0x800
B05  a new address is needed when idle, when direction changes or when RESTART is set. If open with CON bit 5 clear, end first
B06  new address. Set ACTIVITY and START_DET. With TAR bit 11 set warn and abort with 16. Else with CON bit 4 set warn and abort with 2
B07  otherwise send START with the direction to the chip at TAR bits 6:0. If nobody answers abort with 1. On success set bus and chip
B08  write. Send the low byte to the chip
B09  read with room. Append the chip's byte with bit 11 set if this command needed a new address
B10  read without room. Take the byte from the chip, discard it and set RX_OVER
B11  with STOP set, end. Go again if tx has more
I01  irq := INTR_STAT differs from 0. Send the level if changed
D01  tick. Nothing to do, no next one
```

Q04 returns zero. The individual clears at 44, 48, 4C, 50, 54, 58, 5C, 60, 64 and 68
correspond to bits 0, 1, 3, 5, 6, 7, 8, 9, 10 and 11. The clear at A8 corresponds to
bit 12. ACTIVITY can clear only while idle. Clearing TX_ABRT also clears source and flushed.
Bits 5, 7, 11 and 12 stay zero.

## 4. Test specifications

| | Events | Expected |
|---|---|---|
| F01 | reset, bad accesses, register writes, empty read | defaults, -1 for bad accesses, masks and minima, RX_UNDER |
| F02 | writes and reads with explicit and implicit RESTART | successive STARTs, first marks, one STOP, ACTIVITY held until idle |
| F03 | RESTART disabled, refusal, then disable during a read | STOP before each new START, address failure and empty queues |
| F04 | refusal at a repeated START with two more commands queued, then ABORT | STOP to the addressed chip, count 2, clears and recovery |
| F05 | whole-message chip, SPECIAL, 10-bit address and master off | four causes, no byte transferred, warnings recorded |
| F06 | 34 reads with hold and a RESTART at byte 33 | two commands wait, each freed slot runs one, first marks at 1 and 33 |
| F07 | 33 reads without hold | the last byte is lost, RX_OVER clears separately |
| F08 | 33 blocked writes, then ABORT | TX_OVER, 32 commands flushed |
| F09 | 32 blocked writes, then unblock | all 32 different bytes reach the chip in order |

The runtime test writes a 32-byte page at 0x120, waits 5 ms, then reads 40 bytes with a
repeated START. It checks the page, the next eight erased bytes, and an interrupt at an empty address.

### Goes on the same

Restore at each step of the scripts and random runs, including these moments.

| | Moment |
|---|---|
| S01, S02 | open write and open read |
| S03 | flushed |
| S04 | read waiting for room |
| S05 | received entries after STOP |
| S06 | full transmit queue |
| S07 | interrupt high |
| S08 | all four warnings given |

Omit each saved value in turn, including each queue entry. A run must differ or the restore must
be refused. The broken-value test checks 2000 damaged states for safe continuation or refusal.

## 5. Comparison with the code

`DwI2c` saves the table registers by their lower-case names, with `mask` for INTR_MASK and
`abort_source` for TX_ABRT_SOURCE. It saves `flags`, `irq_level`, the counts and live entries
of `tx` and `rx`, `bus`, `chip_at` (address plus one, zero when idle), `flushed` and
`warnings`. The heads start at zero on load. The model looks up `chip` and `chip_instance`
from `chip_at` after loading. It sends no bus operation or interrupt. The window, node, target,
resources and line come from create and connect.

### Simplifications

The master acts at register access time. SCL counts, DMA settings, slave settings and TX_EMPTY_CTRL
are kept for readback. There is no DMA request, slave operation or clock stretching. Chips use the
byte interface described in P.

## 6. Decisions

No source has these for version 2.02, so they are assumed: the component parameter and version values above, a STOP on abort and a flush count
excluding the failed command. A blocked queue aborted by firmware counts every waiting command.
With 7-bit addressing the low seven TAR bits select the chip. SPECIAL takes precedence over 10-bit
addressing. A disabled controller discards DATA_CMD writes so enabling starts with empty queues.
