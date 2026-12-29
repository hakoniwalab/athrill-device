# SPI bus: chip selects and the byte to the selected chip

Code: `src/models/spi_bus.c`. Every SPI controller owns one bus. The frame and the byte of one chip are in
[channel.md](channel.md) (S01 to S04), the times and registers in the controller, as in [am1808-spi.md](am1808-spi.md).

Sources: ADV-SPI-001 to 006, ADV-GPIO-002, `docs/device-tree-design.md` (SPI children). Numbers below have the prefix
`ADV-SPIBUS-`.

## 1. Parameters P

| Name | From | Meaning |
|---|---|---|
| `chip[i]` | enabled children of the controller | at most 16, by rising `reg` |
| `number[i]` | `reg` | its chip select |
| `gpio[i]` | `cs-gpios` | the entry `number[i]` exists: a GPIO selects this chip. Otherwise a line of the controller, low selects |
| `active[i]` | the same entry | the pin level that selects |
| events | controller | new levels of its lines, a byte at a clock T, reset of a controller without lines |
| events | GPIO | a pin level that changed |

## 2. Hidden state X

| Name | Type | Meaning |
|---|---|---|
| `selected[i]` | bit | the chip is in a frame |
| `items[i]` | u64 | bytes of its last frame, also after its end |
| `done_at[i]` | clock | of the last of them, 0 for none |

At the start all are 0, whatever the pins are: a pin that never moves selects nothing.

### Conditions

| | |
|---|---|
| C01 | the number of chips is that of the board |
| C02 | the protocol's `selected` and the channel's `open` are `selected[i]` (channel.md, C02) |
| C03 | the channel's `completed` is `items[i]` |
| C04 | between two calls nothing else of the channel is in use: no count, no items, no error |

### Worked out, never saved

For a line of the controller `selected[i] = not level(number[i])`: the controller has these levels. It is still saved here, as that of
a GPIO chip cannot be worked out.

## 3. F

```text
G01  levels(l) : for each chip without GPIO, by rising number : want(i, bit number[i] of l = 0)
G02  pin(i, p) : a chip with GPIO : want(i, p = active[i])
G03  want(i, 1) and not selected[i] : selected[i] := 1;  items[i], done_at[i] := 0;  -> select(i)
G04  want(i, 0) and selected[i] : -> deselect(i);  selected[i] := 0

G05  byte(b) at T : the first chip that is selected, by rising number : -> byte(i, b);  items[i] + 1;  done_at[i] := T;  -> its answer
G06      none is selected : -> FFh
G07  reset : want(i, 0) for each chip, by rising number
```

A `want` that is already so does nothing. The clock of G05 is that of the controller's edge, also on a late tick.

## 4. Test specifications

The chips answer `b xor A5h` (0), `b xor 5Ah` (1) and so on. One event at each clock, from 1.

### 1. As F says

| Test | Lines | Stimulus | Expected |
|---|---|---|---|
| F01 | G01, G03-G06 | lines 0 and 2: all high, a byte, 2 low, two bytes with the same levels again between, high, low | FFh, one frame of 2 bytes, the count stays after it, 0 in the new one |
| F02 | G01, G05, G07 | 0 low, then only 2, then only 0, then both, a byte, reset | frames may overlap for a moment by the rising number, 0 answers, both end |
| F03 | G02 | two GPIO: lines low, pin 1 high, low, lines high, a byte, pin high | only the pin counts, one frame |
| F04 | G01, G02, G05 | a GPIO chip 0 and a line chip 1 together | 0 answers until its pin is high, then 1 |
| F05 | G02 | a pin that is active high | selected while high |
| F06 | G02 | a GPIO chip with number 8 | it gets its byte |
| F07 | G02, G07 | controller without lines, numbers 0, 3 and 15 | 15 gets its byte, reset ends it |

### 2. Goes on the same

| Test | Moment | What has to follow |
|---|---|---|
| S01 | after the first byte of a frame | the frame goes on, no new select |
| S02 | two chips selected | 0 answers |
| S03 | after a frame | its count and clock are still read |

### 3. Nothing too much

`selected` is needed by F02, `items` and `done_at` by S03. The values of C04 are saved with the channel for other owners.

### 4. Survives broken values

The number of chips has to be refused when it differs. A chip's values can be anything else.

## 5. Comparison with the code

| Member | Class | |
|---|---|---|
| `SpiBus.target_ops`, `target`, `chip_count` | P | the count is saved to be compared |
| `SpiBusChip.bus`, `chip_select`, `ops`, `instance`, `channel`, `protocol`, `gpio_select`, `line` | P | |
| `SpiBusChip.selected` | X | `selected` |
| `AthrillSpiProtocol`, `AthrillChannel` | X | `items`, `done_at` and C02 to C04, see channel.md |

### Checked by running

`tests/state/spi_bus.c`: F01 to F07, and 12 random runs over 6 boards.

| Test | Result |
|---|---|
| 1. next X, selects, bytes, counts | equal in all, with N1 and N2 as the code has them |
| 2. saved and put into a new bus | equal in all. S01 to S03 were all met |
| 3. one value left out | each of `selected` (three copies), `items` (two) and `done_at` makes at least 17 of 19 runs differ. Those of C04 do not, as expected |
| 4. broken values | 2000, 1748 of them accepted: no harm. The limit of a queue's `fill` is needed, else loading does not end |

### Existing bugs

| | Code | F and source | What is seen | X may change |
|---|---|---|---|---|
| N1 | the flags of a `cs-gpios` entry are dropped, low always selects (`spi_bus.c`, `select_chip`, and `athrill_device.c`, `resource_get_gpio`) | G02, ADV-GPIO-002: the declared level | F05: a chip with active high is selected at the wrong level. No board has one | no |
| N2 | with lines of its own the controller asks for numbers 0 to 7 only (`connect_chips`) | G02, ADV-SPI-001 and 002: a GPIO entry can have any index | F06: the child is accepted at the start, but never gets a byte | no |

### Open

| | Question |
|---|---|
| O1 | A pin that is already low at the start selects nothing. The hardware would. F does what the code does: a driver sets its pins first |
| O2 | Two chips selected at once: the lower number answers. On the wire both drive the line. FFh for an open line is a choice too |
| O3 | From one line to another in one write, the order by number can select one before the other is released. On the wire it is at once |

### Simplifications

| | What | Source |
|---|---|---|
| S1 | The bus works in whole bytes, not in edges | ADV-SPI-003, `docs/sources-of-truth.md` (SPI format) |
| S2 | A chip is not told the clock of its byte | `include/athrill_device_if.h`, `exchange_byte` |

## 6. Decisions

A line changes only together with F. All points are in hakoniwalab/athrill-device#294.

| | Considered | Decided, and why |
|---|---|---|
| level | a bus in each controller's specification, or one | one: the STM32 and BCM2835 controllers use the same code |
| native selects | save them, or work them out from the controller's levels | save them: one function for all controllers |
| start | read the pins at the start (O1), or not | not, as the code. To be decided with the issue |
