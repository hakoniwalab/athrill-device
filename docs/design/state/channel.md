# Channel and SPI frame

Code: `src/channel.c`, `src/protocol_spi.c`. Shared by the parts that move bytes: level 1 of the [README](README.md). A part that owns one
saves it among its own values.

Sources: `docs/spec` ADV-SPI-001 to 006, ADV-I2C-001 to 006 and `include/athrill_channel.h`. Numbers below have the prefix `ADV-CHANNEL-`.

The I2C, UART, SD and DMA protocols are written with the parts that use them: no part of the EV3 does.

## 1. Parameters P

| Name | Meaning |
|---|---|
| `width_in`, `width_out` | bytes of an item towards the child, towards the owner |
| `capacity`, `threshold`, `burst` | items of each queue, 1 <= threshold, burst <= capacity |
| `select` | the chip select, address or request it answers, or none |
| `directions`, `notifications` | which queues and which notices there are |
| events | open, close, push, pop, clear, item completed, new count, at a clock T given by the owner |

## 2. Hidden state X

For each direction d: 0 to the child, 1 to the owner.

| Name | Type | Range | Meaning |
|---|---|---|---|
| `open` | bit | | a frame or transfer has begun |
| `counted` | bit | | a fixed number of items |
| `count`, `circular` | u64, bit | | that number, and whether it begins again |
| `remaining` | u64 | | items to go |
| `completed`, `cycles` | u64 | | since `open` |
| `done_at` | clock | | of the last item completed |
| `half` | bit | | the notice of the half was given |
| `queue[d]` | items | at most `capacity` | |
| `overflow[d]`, `underflow[d]` | bit | | until cleared |

SPI adds:

| Name | Type | Meaning |
|---|---|---|
| `selected` | bit | the child has its chip select |
| `items` | u64 | bytes in this frame |

### Conditions

| | |
|---|---|
| C01 | `\|queue[d]\| <= capacity` |
| C02 | SPI: `selected = open`, and both queues are empty between two calls |

### Worked out, never saved

```text
ready(d) = |queue[d]| >= threshold
```

The place of a queue's first item in its ring is not state.

## 3. F

```text
O01  open(s) : already open : refused.  s is not `select` : 0
O02      open := 1;  remaining := count;  completed, cycles, done_at, half := 0;  -> 1.  The queues stay
O03  close : not open : refused.  open := 0;  -> END

Q01  push(d, item) : not open, or no such direction : refused
Q02      full : overflow[d] := 1;  refused
Q03      the item is cut to the width of its side and put at the end;  ready(d) changed : -> READY(d, level)
Q04  pop(d) : not open, or no such direction : refused
Q05      empty : underflow[d] := 1;  refused
Q06      -> the oldest item;  ready(d) changed : -> READY(d, level)
Q07  clear(d) : queue[d] := [].  No notice.  clear errors : the four bits := 0

N01  new count n > 0 : counted := 1;  count, remaining := n;  circular := c;  completed, cycles, half := 0.  n = 0 : refused
N02  completed at T : not open, or counted and remaining = 0 : refused
N03      done_at := T;  completed + 1;  not counted : stop
N04      remaining - 1;  not half and remaining <= count / 2 : half := 1;  -> HALF
N05      remaining = 0 : -> COMPLETE;  circular : remaining := count;  half := 0;  cycles + 1

SPI
S01  select(cs) : selected : refused.  O01-O02;  opened : selected := 1;  items := 0;  -> child selected
S02  exchange(b) : not selected : refused.  Q01-Q06 with b to the child;  -> child (b);  the same with its answer to the owner;  N02
S03      items + 1;  -> answer.  The child fails : refused, items stays
S04  deselect : not selected : refused.  -> child deselected;  selected := 0;  O03
```

`count / 2` is rounded down.

## 4. Test specifications

### 1. As F says

| Test | Lines | Stimulus | Expected |
|---|---|---|---|
| F01 | O01-O03 | other select, open, open, close, close | 0, 1, refused, END, refused |
| F02 | Q01-Q07 | capacity 4, threshold 2. Six pushes, six pops, clear | READY at the 2nd push and the 3rd pop, 5th push refused, 5th pop refused, both bits until cleared |
| F03 | Q03 | widths 1 and 2 | 1FFh becomes FFh in one direction only |
| F04 | N01-N05 | count 5, circular | HALF at the 3rd, COMPLETE at the 5th, HALF again at the 8th |
| F05 | N02 | count 1, two items | the 2nd is refused |
| F06 | O02, Q03 | close with items in a queue, open | they are still there |
| F07 | S01-S04 | a frame of three bytes, one that the child refuses, calls outside of a frame | answers in order, 3 items, refused |

### 2. Goes on the same

| Test | Moment | What has to follow |
|---|---|---|
| X01 | the queue has gone round the end of its ring | the items in order |
| X02 | one item below `threshold` | READY at the next push |
| X03 | after HALF | no second HALF |
| X04 | between two bytes of an SPI frame | the frame goes on, no select |
| X05 | after a new count | that count at the next cycle |
| X06 | closed with items | X01 after open |

### 3. Nothing too much

Each value of section 2 is read by the owner (`status`, `items`) or changes a notice.

### 4. Survives broken values

`|queue[d]|` above `capacity` has to be refused. Everything else does no harm: no loop depends on it.

## 5. Comparison with the code

| Member | Class | |
|---|---|---|
| `AthrillChannel.open`, `remaining`, `completed`, `cycles`, `completion_time`, `half_reported` | X | |
| `config.count_kind`, `count`, `circular` | X | N01 changes them |
| other members of `config` | P | |
| `ChannelFifo.items`, `fill` | X | `queue`, oldest first |
| `ChannelFifo.head` | not state | 0 after a restore |
| `ChannelFifo.overflow`, `underflow` | X | |
| `ChannelFifo.ready` | worked out | |
| `AthrillSpiProtocol.selected`, `frame_items` | X | |
| `AthrillSpiProtocol.channel`, `child_ops`, `child_context` | P | |

### Checked by running

`tests/state/channel.c`: F01 to F07 and two other scripts with their expected values, and 24 random runs.

| Test | Result |
|---|---|
| 1. next X, notices, results | equal in all |
| 2. saved and put into a new channel | equal in all. X01 to X06 were all met |
| 3. one value left out | each of the 25 makes runs differ, the last places of a queue in the fewest: 1 of 33 |
| 4. broken values | 2000, 1994 of them accepted: no harm. The limit of `fill` is needed, else loading does not end. That of `count_kind` could go |

## 6. Decisions

| | Considered | Decided, and why |
|---|---|---|
| SPI | save `selected` alone, as the rest is at rest between two calls, or the whole channel | the whole: one function for all users, and the counters are visible to an owner |
