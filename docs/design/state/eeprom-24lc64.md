# 24LC64 EEPROM

Code: `src/models/eeprom_24lc64.c`. Rules: `docs/spec/model-chips-eeprom.md` (EEPROM) and `docs/spec/items-chips.md`,
ADV-CHIP-24LC64-001 to 007. Snapshots: `docs/design/snapshot.md`, Disks.
Tests: `tests/state/eeprom_24lc64.c`, `tests/test_eeprom_24lc64_state.c` (with a file) and `tests/test_eeprom_24lc64.c`
(a file without snapshots, and what a creation refuses).
Numbers below have the prefix `ADV-EEPROM-24LC64-`.

What is written waits in a page of 32 bytes. A stop puts it into the memory, and for 5 ms the chip answers nobody. A new start
throws the page away.

## 1. Parameters P

| Name | From | Meaning |
|---|---|---|
| `image` | file of `DEVICE_CONFIG_EEPROM_<name>`, with the name from `athrill,eeprom` | the first contents, 8192 bytes. Without it, and for an empty file: FF |
| `hz` | `time_frequency_hz` at create | machine clocks for each second, positive |
| events | bus and machine | start, stop, byte or whole messages, reset, in the order given at T |

`reg` is 50 to 57 (hexadecimal, ADV-CHIP-24LC64-001). The controller looks at it, not the chip.

### The file

| | What happens |
|---|---|
| with snapshots | the file is only read, once at the start. Every byte of the chip is in the snapshot, so the file is not needed for a restore, and what the program writes does **not** get into it |
| without | the stop that ends a write puts the page into the file too (EEPROM-B005, B006). A failure is told once (O1) |

## 2. Hidden state X

| Name | Type | Range | Meaning |
|---|---|---|---|
| `mem` | 8192 bytes | | the contents |
| `ptr` | u13 | 0..8191 | the next byte. It outlives a stop |
| `phase` | idle, read, high, low, data, pending | | what the next byte is. pending: data have come |
| `high` | u8 | only in low | the first half of the address. Its upper three bits count for nothing |
| `page` | 32 bytes | only in pending | the page as the stop will write it |
| `begin` | u64 or none | | when the last write began. Kept until the first start after its end |

### Conditions

| | |
|---|---|
| C01 | with `begin` the phase is idle |
| C02 | `ptr` is below 8192 and `phase` is one of the six |

Not a condition: with `begin` the 5 ms can be over. The chip notices it only at a start.

### Worked out, never saved

```text
span = floor((hz - 1) / 200) + 1         5 ms, rounded up
base = ptr - ptr mod 32                  the page of ptr. It does not change while a page waits
```

## 3. F

Bytes are hexadecimal.

```text
Z01  create : mem := the image, or FF                                                   EEPROM-B005
Z02  reset : ptr := 0;  phase := idle;  begin := none;  mem stays;  return 0            EEPROM-B007

S01  start : begin and T - begin < span : not acknowledged.  End.  Else begin := none   EEPROM-B001, Timing
S02      phase := read, or high for a write;  acknowledge.  A waiting page is lost      EEPROM-B003

W01  write in high : high := byte;  phase := low                                        EEPROM-B002
W02  write in low : ptr := (256 * high + byte) mod 8192;  phase := data                 EEPROM-B002
W03  write in data : page := mem[base .. base+31];  phase := pending;  then W04
W04  write in pending : page[ptr mod 32] := byte;  ptr := base + (ptr + 1) mod 32       EEPROM-B002
W05  write in others : nothing                                                          O2

R01  read in read : -> mem[ptr];  ptr := ptr + 1 (mod 8192)                             EEPROM-B004
R02  read in others : -> FF                                                             O2

E01  stop in pending : mem[base .. base+31] := page;  begin := T                        EEPROM-B003
E02  any stop : phase := idle

M01  messages, no list : -1, or 0 if the count is 0
M02      each in order, no data but a size : -1.  What came before stays done
M03          S01.  Not acknowledged : -1                                                EEPROM-B001
M04          the bytes, then E01, E02 if it asks for a stop.  After the last : return 0
```

`T - begin` is taken in 64 bits, so a clock that starts again at 0 does no harm. S01 looks at the clock only with `begin`, E01 always.
There is no tick: nobody is told that the 5 ms are over.

## 4. Test specifications

1 MHz, so `span` = 5000, and all contents are FF unless stated. W(a, b...) writes from address a on.

### 1. As F says

| Test | Lines | Stimulus | Expected |
|---|---|---|---|
| F01 | Z01, Z02, R01, E02 | read two bytes | FF FF |
| F02 | W01–W04, E01, S01, S02 | W(E23F, 12, 34), stop. 5000 clocks later read on. Read at 023E and 0220 | FF at 0221. FF 12 FF FF, and 34 FF: the page wraps |
| F03 | W04, R01 | W(001F, 0 to 20) | 1 to 1F, 20 at 001F, then FF of the next page. `ptr` = 0 after the write |
| F04 | S01, M03 | 1000001 Hz: `span` = 5001. W(0000, FF), stop at 10. Starts at 5010 both ways, and messages. Then at 5011 | not acknowledged, −1. A write of what is there already takes its time too. Then `ptr` = 1 |
| F05 | S02, E02 | W(0005, A1), a read start at once. One address byte and a stop. A read each | the byte is lost, `ptr` = 6, then 7. One address byte leaves `ptr` alone |
| F06 | W02, R01 | 55 at 0000. Set 1FFF, read three | FF 55 FF: the memory wraps |
| F07 | Z02 | a reset in the 5 ms, and one before the stop | at once ready, `ptr` = 0. The first byte is there, the second lost |
| F08 | W05, R02, M01–M04 | bytes with no start. No list. A write and a message without data. A write and a read in one call. Messages of size 0 | nothing, FF. −1, 0. −1, but `ptr` = 9 |
| F09 | E01 | a stop at the last clocks | `begin` near 2^64 |

### 2. Goes on the same

Restore at every step and at these moments. A restore writes no page and does not ask for the clock.

| Test | Moment | What follows |
|---|---|---|
| S01 | half of an address | the other half |
| S02 | a page waits | the stop writes it all |
| S03 | the last clock of the 5 ms, and a start has been refused | the next one is acknowledged |
| S04 | a read has begun in the middle | it goes on from `ptr` |
| S05 | after a reset, with contents | they are still there |
| S06 | the address is complete | the first data byte begins the page |
| S07 | the 5 ms are over, and nobody has asked | as with none |

### 3. Nothing too much

Each value of X is left out alone, and each shows. `high` and `page` are saved only in their phase, the clock only with `begin`.

### 4. Survives broken values

Only `ptr` is refused, from 8192 on: a read or a page would be outside of `mem`. An unknown phase takes no byte and gives FF.

## 5. Comparison with the code

| Member of `Eeprom24lc64` | Class | How to get it |
|---|---|---|
| `target_ops`, `target` | P | the clock |
| `write_clocks` | worked out | `span` |
| `data`, `pointer`, `phase`, `high`, `page` | X | `mem`, `ptr`, `phase`, `high`, `page` |
| `busy`, `write_started` | X | `begin`: whether there is one, and the clock |
| `fd` | P | the file. With snapshots it is closed after reading |

### Existing bugs

None.

### Open

O1 is in #283 already, O2 is to be added there.

| | Lines | Question and choice |
|---|---|---|
| O1 | the file | A write to the file that fails is told and not tried again (EEPROM-B006 asks for the message only). The next write to the page repairs it. Not with snapshots |
| O2 | W05, R02 | Bytes with no start before them. It cannot happen on a real bus. The code ignores them and gives FF. X no |

### Simplifications

| | What | Source |
|---|---|---|
| L1 | No pin for write protection, and no loss of power during a write | EEPROM, Out of scope |

## 6. Decisions

| | Considered | Decided, and why |
|---|---|---|
| `mem` | only what differs from the file, as for the SD card, or all | all: 8 KB are little, and the file need not be kept for a restore |
| `page` | the page, or only the bytes that came | the page, as the code has it. While it waits nothing else changes `mem`, so both say the same |
| the file | write it with snapshots too | no. After a restore from an earlier moment it would have the bytes of a future that has not happened |
