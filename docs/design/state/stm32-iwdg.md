# STM32 independent watchdog (IWDG)

Code: `src/models/stm32_iwdg.c`. Manuals: RM0410, 30 (F7) and RM0433, 45 (H7).
Board: `docs/design/tick-skip.md`, sections 2 and 5. Target: `include/athrill_device_if.h`,
ABI 1.19 and 1.23. Tests: `tests/state/stm32_iwdg.c`, `tests/test_stm32_iwdg_state.c` and `tests/test_iwdg.c`.
Numbers below have the prefix `ADV-WDG7-`.

CCCC starts the watchdog. AAAA feeds it. The model asks for a reset at most
once per start. Even with resets off, a tick at or past the end of the count marks it spent.

## 1. Parameters P

| Name | From | Meaning |
|---|---|---|
| `base, size` | first `reg` of `st,stm32-watchdog` | F765/F767: 0x40003000, H743 IWDG1: 0x58004800, each 0x400 bytes (RM0410 table 1, RM0433 table 8). The model takes any base and a size of at least 0x10 |
| `hz` | node's `clock-frequency`, first u32 | LSI clocks per second. 32000 if missing, unreadable or zero |
| `rate` | `time_frequency_hz` at reset | machine clocks per second, positive. A start or feed uses `time_now` for T. A tick uses its own argument |
| `ask` | resources at connect | a tick hook is present, and the table reaches through its pointer. See `tick_request.h`, `athrill_model_request_tick` |
| `can_reset` | host and target at create | `host_value` succeeds with a string for `DEVICE_CONFIG_IWDG_RESET`, its `atoi` is nonzero, ABI minor is at least 23 and `request_system_reset` is present. Else false |
| events | CPU or bus | read or write: address, size in bytes, u64 write value or read result slot |
| events | machine | reset, tick at T. Calls at the same T run in the order given |

The model needs a node with a full node table, `get_reg` and a callable `get_u32`.
It checks the table size and `get_reg` but calls `get_u32` without a null check.
It needs target ops with both time calls. A failed check, failed first `get_reg`, short
window or failed allocation gives −1 at create. A failed `get_reg` or short window
also gives a note on stderr. Connect stores the two resource pointers and returns 0. Use a normal start
through reset before the first access. Destroy frees the one block.

## 2. Hidden state X

| Name | Type | Range | Meaning |
|---|---|---|---|
| `p` | u32 | 0..7 | PR |
| `r, w` | u32 each | 0..4095 | RLR and WINR |
| `open` | bit | 0, 1 | writes to those three can pass |
| `enabled` | bit | 0, 1 | a start since reset |
| `fired` | bit | 0, 1 | the last start has run out, even with no reset request |
| `due` | u64 | any, only while live | absolute clock of the end of the count |

### Conditions

| | |
|---|---|
| C01 | `fired` implies `enabled`. The two bits give three cases: off (0,0), live (1,0), spent (1,1) |
| C02 | the three fields fit their masks |

Not conditions: `due` can be at or before T until the tick, and can differ from a new span of `p, r`. `open` is free in all
three cases: a tick does not lock the registers.

### Worked out, never saved

```text
live       = enabled and not fired
div(p)     = 4 << min(p, 6)
span(n, d) = max(1, floor(u64((n + 1) * d * rate) / hz))
left(d)    = min(4096, ceil((due - T) * hz / (d * rate)))   only for V03, live and T < due
offset     = address - base
none       = 0xFFFFFFFFFFFFFFFF                            ATHRILL_DEVICE_NO_EVENT
```

`u64` takes the low 64 bits. The clock helper calls for a product that fits
(`athrill_clock_rate.h`, `athrill_clocks_of_counts`). Use exact products in `left`.
The count is in steps of the divided LSI clock. No register gives that count.
`left` is used only for the fix in V03.

## 3. F

Offsets in bytes from base: KR 0, PR 4, RLR 8, SR 12, WINR 16. Keys are hex.
Tables 199 and 376 give the maps. RM0410 30.4 and RM0433 45.4 give halfword and
word access. The extra cases are in O4. The lines below give the result of each call.
Use the three changes under the block to get the code's result.

```text
Z01  reset : take rate from the target.  Zero : return -1 before changing X
Z02      p, open, enabled, fired := 0;  r, w := 4095;  discard due;  return 0

A01  read or write : size not in {1,2,4}, or read with no result slot : return -1
A02      address < base or u64(address + size) > u64(base + size) : return -1
A03      else return 0 with the effects below.  Use the exact offset, no lane shift

Q01  read PR, RLR, WINR : put p, r, w respectively in the result slot
Q02  any other read, including KR and SR : put 0 in the slot

W01  write : if ask, -> request_tick(resource_context) first, even for a write ignored below
W02      KR : K01 to K04.  Other offsets : V01 to V06

K01  key := value & 0xFFFF;  open := (key = 5555)
K02  CCCC while off : enabled := 1;  H01(4095)                              N1
K03  CCCC while enabled : fired := 0;  H01(r)                               O2
K04  AAAA : take T from time_now.  If live, H01(r) with this T.  Else no count starts
H01  load(n) : due := u64(T + span(n, div(p)))                              O1

V01  locked, or offset other than PR, RLR, WINR : nothing more
V02  PR : save d := div(p) for this call;  p := value & 7
V03      live, T < due and div(p) != d : due := u64(T + span(left(d) - 1, div(p)))    N2, O3
V04  RLR : r := value & 0xFFF
V05  WINR : changed := (w != (value & 0xFFF));  w := value & 0xFFF
V06      changed and live : H01(r)                                         N3, O3

D01  tick : contract := DEADLINE;  leave can_skip as given
D02      not live : interval := none
D03      live and T < due : interval := due - T
D04      live and T >= due : fired := 1;  discard due
D05          if can_reset : -> stderr "IWDG_RESET: underflow cpu_clock=<T>\n", T in decimal
D06                         -> request_system_reset(target, 0)
D07          interval := none
D08      return 0
```

K02 and K03 also take T from `time_now`. Off means `enabled = 0`. In K01 to K04
use the old start state to pick at most one of K02 to K04 after K01. Failed accesses
leave X and the read slot alone and make no call. Reads and writes never run D01.
The target reboots at the next clock (ABI 1.23). Only a reset call runs Z02.

**For today's code** use `r` in K02 (N1), omit V03 (N2) and omit V06 (N3).
The code calls `reload` even for AAAA off or spent. The clock it writes then is dead.
The next CCCC sets a new one before any tick can use it. With these three changes
only a start or a live feed sets a due time. See L1 and L2 for the two parts left out.

## 4. Test specifications

Use both bases. Each row starts at Z02 unless it names a setup. Use size 0x400,
`rate = hz`, `ask = can_reset = 1`, and T = 0 unless stated. A key is a write
to KR. Use words unless stated. Each good write asks once before the change if `ask` is set.
Every tick gives DEADLINE, keeps `can_skip` and returns 0. A hit means the note
with the tick's T, then one call with reason 0, then interval none. Compare X too.

### 1. As F says

| Test | Lines | Stimulus | Expected |
|---|---|---|---|
| F01 | Z01, Z02, Q01, Q02, D01, D02, D08 | reset, read all in map order, tick at 9 with `can_skip = 0` | 0, 0, 4095, 0, 4095. Off, locked, none, `can_skip = 0` |
| F02 | Z01, Z02 | start, unlock, set all three fields, reset with rate zero, then a good reset | −1, X still as before. Then 0, F01 values, off. A new start gives 16384 |
| F03 | A01–A03, Q02, W01, W02, V01 | read with null slot, sizes 0, 3, 8, below base, word at last byte. Try the same bad sizes and bounds on writes. Read and write the last byte | −1 for each bad call, no ask or change. Last byte gives 0 on both calls, reads 0, one ask |
| F04 | W01, W02, K01, V01–V05, Q01, Q02 | write all three locked. Unlock with halfword 5555. Write 0xFFFE, 0xF123, 0xF456 to PR, RLR, WINR. Write 7 to SR, key 0 and try PR 1 | first three ignored. Then 6, 0x123, 0x456. SR and KR 0. Locked, PR stays 6. One ask for each write |
| F05 | K01, K02, H01, D01–D08 | CCCC, ticks at 3, 16383, 16384, 16385 | 16381, 1, hit at 16384, none. Spent, `enabled = fired = 1` |
| F06 | K01, K04, V01, D02 | unlock, AAAA before start, try RLR 1, tick at 50000 | locked, RLR 4095, off, none. No hit |
| F07 | K02, K04, H01, V04, D03 | unlock, RLR 7, CCCC, tick at 0. AAAA at 5, tick at 6 | 16384 (N1: 32), then due 37 and interval 31. Both keys lock |
| F08 | K02, K04, V02, V04, H01 | CCCC, unlock, PR 0 through 7 in separate runs, RLR 1, AAAA at 5, tick at 5 | intervals 8, 16, 32, 64, 128, 256, 512, 512. PR reads 6 and 7 as written |
| F09 | V02, V03, V04, K04, D03 | CCCC, unlock, RLR 7, AAAA at 0. Unlock, RLR 1 at 4, PR 1 at 8, tick after each. AAAA at 10 | interval 28, then 48 (N2: 24). Six steps left at 8, due 56 (N2: 32). Feed sets due 26 |
| F10 | V05, V06, K04, D03 | as F09 through AAAA at 0. Unlock, WINR 3 at 8, again at 9. Tick at 9, AAAA at 10 | due 40 (N3: 32), still open, interval 31 (N3: 23). Early feed passes (L2), locks and sets due 42 |
| F11 | K03, K04, D02, D04–D07 | as F05 through the hit. AAAA at 16385, tick at 16386. CCCC at 16387, again at 16388. Tick at 32772 | AAAA leaves spent, none. Starts give due 32771 then 32772. Second hit at 32772 |
| F12 | D04–D08, K04, K03 | as F09 through AAAA at 0. Tick at 35 with resets off, AAAA at 36, tick at 37, CCCC at 38, tick at 39 | spent at 35, silent, none twice. Live again, interval 31. Repeat with missing hook, ABI 1.22 or host value 0 |
| F13 | K04, D03–D07 | as F09 through AAAA at 0. At 32 give AAAA then tick, or tick then AAAA | first order: 32, no hit. Second: hit at 32, spent. A tick at 33 gives 31 or none |
| F14 | H01, D03, D04 | CCCC, unlock, RLR 0, AAAA at 4. Use rate/hz 2/3, then 1/100. Tick at 4 then at due | intervals 2 and 1, hits at 6 and 5. With RLR 1 and 2/3 the span is 5 |
| F15 | A03, Q01, Q02, W01, W02, V01, V04 | unlock, RLR 0xABC. Read one byte at 8 and 9. Write halfword 0xAAAA at 2. Write byte 5 at 8. Repeat without a tick hook | raw slots 0xABC and 0. High halfword does nothing. Still open, RLR 5. One ask for each write, or none |
| F16 | A02, A03, Q01, W01 | size 0x10, read and write WINR. Then use size 0x14. Try create with 0x0F | −1, no ask. At 0x14 WINR reads 4095 and writes can pass after unlock. Short create fails |
| F17 | H01, D04–D07 | CCCC at `2^64 - 10`, tick there. Separately start at 0 with rate `2^50`, hz 1 | due 16374, hit on that tick. In the second run the product wraps to 0, due 1 |
| F18 | K02, K04, H01, D03–D07 | 216 MHz, default LSI. Unlock, RLR 7, CCCC, tick at 215999, AAAA there, tick at 216000, then 431999 | first interval 110376001 (N1: 1). Then 215999, hit at 431999. With PR 3 set before start, initial span 884736000 (N1: 1728000) |

For F09 and F10 run the same steps once more up to a tick at the
old deadline, leaving out the last AAAA. At 32 the code gives a hit in both.
F gives 24 and 8 clocks left. Ticks at 56 and 40 give the hits. With the
last AAAA still in place, both runs give the same new due time as the code.

### 2. Goes on the same

Put X into a fresh, reset part after each call. Keep P, T and the board's own state.
Give both parts the same calls. Compare the results, calls out and X after each.
Against the code F takes the ways of N1 to N3.

| Test | Moment | What follows |
|---|---|---|
| S01 | F04 after 5555 | the fields can be set, then key 0 locks |
| S02 | F08 with PR 3 and RLR 1, before AAAA | feed at 5, due 69 |
| S03 | F10 after WINR 3 at 8 | read WINR, repeat the write, tick at 9 and feed |
| S04 | F09 after PR 1 at 8, before the tick | interval 48 (N2: 24), feed at 10 gives due 26 |
| S05 | F05 after tick at 16383 | hit once, then none |
| S06 | F12 after tick at 35 | the feed cannot start it. Only CCCC starts it again |
| S07 | F13, the clock is at the end of the count and the tick has not come | each order gives its own result on both sides |
| S08, S09 | F06 after AAAA while off, F11 after AAAA while spent | no clock needed. Try CCCC next |

### 3. Nothing too much

Leave one member at its reset value. Check the named difference even if X already
differs. For a dropped live clock use the reset member value 0.

| Left out | At | What differs |
|---|---|---|
| `open` | S01 | PR write ignored, reads 0 instead of 6 |
| `p` | S02 | feed gives due 13 instead of 69 |
| `r` | S02 | feed gives due 131077 instead of 69 |
| `w` | S03 | read 4095 instead of 3 |
| `enabled` | S05 | no hit at 16384 |
| `fired` | S06 | AAAA at 36 now gives due 68, tick at 37 gives 31 instead of none |
| `due` | S04 | hit at 8 instead of an interval. Rebuilding from the new fields would give due 24, also wrong |

### 4. Survives broken values

Nothing is refused. No value of X sizes an array, divides or drives a loop: the divider and the masks are applied where a value
is used, and a wrong clock only gives a hit or a long wait. The conditions find a mistake when saving.

## 5. Comparison with the code

The state function saves the seven values of X as they stand, also a dead clock: it is no more code and does no harm.
It never calls `reload` or `iwdg_tick`.

| Member of `Iwdg` | Class | How to get it |
|---|---|---|
| `target_ops, target` | P | `iwdg_create`, target calls and their context |
| `resources, resource_context` | P | `iwdg_connect`, tick hook and its context |
| `reg_base, reg_size` | P | `base, size`, `iwdg_create` |
| `rate` | P | its only field `hz` is `rate` above, from `iwdg_reset` |
| `lsi_hz` | P | `hz`, `iwdg_create` |
| `can_reset` | worked out | the test in section 1, once at create. Keep those inputs fixed on restore |
| `pr, rlr, winr` | X | `p, r, w`. Even the unused window limit reads back |
| `access` | X | `open` |
| `enabled, fired` | X | the two bits above, or one of three states. `iwdg_tick` sets `fired` even if it makes no call |
| `deadline` | X | `due` when live. Otherwise saved, but not state. With N2 it can still be based on an old PR |
| `iwdg_mmio, iwdg_state, athrill_device_stm32_iwdg_model` | P | fixed tables outside the struct |

The part makes no channel, protocol or other object while running. The board keeps
its own tick request and last promise (see [runtime](runtime.md), K01 and T07).
A request for a system reset goes to the target. Any pending reboot belongs there.

### Existing bugs

All three, and the open points O1 to O6, are in #322. The switches N1 to N3 give the code's way for comparison.

| | Code | F and source | What a program sees | X may change |
|---|---|---|---|---|
| N1 | `iwdg_write` calls `reload` with RLR even at the first CCCC | K02. RM0410 30.3.1 and RM0433 45.3.1 give 0xFFF at start. AAAA loads RLR | F07, F18. With RLR 7 set before start and no feed, a reset can come at 216000 instead of 110592000 | no |
| N2 | `iwdg_write` stores PR. Only `reload` uses it. A live count keeps the old rate up to the next key or timeout | V03. RM0410 30.4.2 and RM0433 45.4.2 put this divider on the counter clock. See figures 341 and 535. O3 covers the changeover | F09. PR reads 1 but the watchdog still runs at /4. It can reset at 32 instead of 56. Even a few edges of lag cannot account for the old rate for the whole count | no for V03. A model of the exact phase may need more |
| N3 | `iwdg_write` only stores WINR | V06. RM0410 30.3.2 and RM0433 45.3.3 give a feed on a change, with SR clear. This feed is part of setup | F10. Without a later key the count ends at 32 instead of 40. With a short RLR and a long first count, it can also run much too long | no |

### Open

| | Lines | Question and choice |
|---|---|---|
| O1 | H01 | Sections 30.2 and 45.2 give underflow. Both block and key rules say zero. F counts the zero step, even for RLR 0. The code rounds down, at least one clock. Which LSI edge starts a span? See `reload` and `test_clock_rate.c`, `check_counts` |
| O2 | K02–K04 | What if a key comes before start, during a run or after a timeout with no reboot? F uses the code. AAAA cannot start or revive it. A second CCCC reloads and clears `fired`. N1 concerns a first start with just a write to RLR |
| O3 | V03, V06 | When does a new divider take hold? Does it keep a part of a step? F keeps the number of steps rounded up and starts a fresh step. The exact phase and the instant of a window feed need a chip. A write of the same WIN leaves the clock alone |
| O4 | A01–A03, Q01–Q02, V01 | What does the bus do with a byte, a high halfword, a misaligned access or a hole? F uses `iwdg_read` and `iwdg_write`. A byte read can return more than eight bits to the caller. A byte write uses the supplied value, with the same mask as a word |
| O5 | D01–D07 | A key at the deadline can win if the tick comes later. A late tick tells its own time. F follows call order. The manuals give no order for a tie with a CPU write. The board gives the underflow as the deadline |
| O6 | D06 | How does the target give the reset cause to RCC? ABI 1.23 keeps reason 0 for diagnostics and a future register. The IWDG has no link to RCC. `register_block.c` uses the node's rules. See L5 |

### Simplifications

| | What | Source |
|---|---|---|
| L1 | Instant writes. SR always reads 0. No wait for PVU, RVU or WVU, no blocked second write and no stale read. The manuals allow up to five RC cycles and refer to 40 kHz here, about 32 kHz in the clock chapters | `stm32_iwdg.c` opening comment, `iwdg_read`. RM0410 30.4.2–5, 5.2.5 and RM0433 45.4.2–5, 8.5.2 |
| L2 | WINR is stored but the limit is never checked. A key too early passes. The manuals give a reset above WIN, but the WINR rules require a count below it and above zero. Equality is open if this check is added | `stm32_iwdg.c` opening comment and `Iwdg.winr`. RM0410 30.3.2, 30.4.5 and RM0433 45.3.3, 45.4.5. N3 is the separate load on a change |
| L3 | Reset off by default. A timeout still spends the run, with no note or call. Old targets lack the reset hook | `stm32_iwdg.c` opening comment, `iwdg_create`, `iwdg_tick` and ABI 1.23 |
| L4 | Software start only. LSI is always ready at a fixed rate. No force-on signal to RCC or wait for LSIRDY. The clock here advances with machine time | Fixed rate in the opening comment. The rest is stated only here. RM0410 5.2.5, 5.2.9, 30.3.3 and RM0433 8.5.2, 8.5.8, 45.3.4 |
| L5 | No NRST pin or pulse time. No reset flags in this part. On the chip RCC keeps the old flags and sets CSR.IWDGRSTF (29) on F7, RSR.IWDG1RSTF, PINRSTF and CPURSTF (26, 22, 17) on H7. RMVF clears them | ABI 1.23, `register_block.c` opening comment. RM0410 figure 12, 5.3.21 and RM0433 figure 43, table 56 row 8, 8.7.39 |
| L6 | No Stop or Standby freeze or wake. No debug freeze on DBGMCU_APB1_FZ bit 12 or DBGMCU_APB4FZ1 bit 18 | stated only here. RM0410 30.3.4, 30.3.6, 44.16.5 and RM0433 45.3.5, 45.3.7, 60.5.8 |

## 6. Decisions

| | Considered | Decided, and why |
|---|---|---|
| N1 | Load the programmed value at start or at the feed | Start with 4095. Both manuals give the first count. The example in `tests/test_iwdg.c` expects the code's way. For a short span, start, set the fields and feed |
| N2 | Keep the old clock until the next feed or change the rate of the live count | Change it. PR feeds the counter. Only the phase at the change is open. The code needs the absolute clock even if PR changes |
| N3, L2 | Leave out the whole window or only the limit test | Leave out the test as stated in the comment. The load is a distinct action in both manuals, even with no early key. No comment says to skip that load |
| O1–O6 | Guess the missing details or use the code | Use the code where it has a rule. V03 needs the fresh step choice only when N2 is fixed |
| X | Save every member, or only what a later call can use | The three fields, the lock, the two bits and the clock. A dead clock is overwritten before use and is saved with the others, which keeps the function a plain list. No member is needed only for a bug |

### What a correction adds to X

N1, V03 as written and N3 can use the same X. If the model tracks LSI edges,
a live count and the part of a divider step may replace `due`. An update
delay would need a value and time for each write still on its way. The window
test would need the count at a key. Change the state version if the fields
change, and refuse the old form (`docs/design/snapshot.md`, rule 8).

### Other tests

`tests/test_iwdg.c` takes 216000 and 1728000 clocks for a first start with RLR already set, which is N1: its numbers change with
that correction. `tests/test_tick_skip_board.c`, `watchdog`, compares two tick schedules. The note of D05 goes to stderr and is not
compared by the state test.
