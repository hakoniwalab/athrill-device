# RP1 PWM

The four channels in `src/models/rp1_pwm.c` use `src/models/mark_space.c`.
The registers follow Raspberry Pi Ltd's *RP1 Peripherals*, chapters 2.4
and 3.4. Tests are in `tests/test_rp1_pwm.c`, `tests/state/rp1_pwm.c` and
`tests/test_device_tree.c`.

## 1. Parameters P

`raspberrypi,rp1-pwm` takes one `reg` window of at least 0x64 bytes.
`clock-frequency` gives the positive frequency h in Hz. The target supplies
the rate r in clocks per second and time T in clocks. With `#gpio-cells`
equal to 2, lines 0 through 3 carry the four outputs to [RP1 GPIO](rp1-gpio.md).

## 2. Hidden state X

The saved type is `raspberrypi,rp1-pwm` version 1.

| Name | Meaning |
|---|---|
| `enables`, `active_enables` | written and working GLOBAL_CTRL bits 3:0 |
| `fifo_ctrl` | FIFO_CTRL bits 31, 20:11 and 5 |
| `common_range`, `common_duty` | COMMON_RANGE and COMMON_DUTY, 32 bits each |
| `inte`, `intf` | INTE and INTF bits 8:0 |
| `warnings` | bits 2 to 7 for MODE 2 to 7, then BIND, USEFIFO, SDM, PHASE, DUTY_FIFO, INTE and INTF in bits 8 to 14 |
| `ctrl[i]`, `active[i]` | written and working CTRL bits 31:12 and 8:0 |
| `phase[i]`, `wave.rng[i]`, `wave.dat[i]` | PHASE, RANGE and DUTY as written |
| `wave.period[i]`, `wave.mark[i]` | RANGE and DUTY of the current period |
| `wave.high[i]` | level before inversion |
| `wave.start[i]`, `wave.start_fraction[i]` | period start in clocks and fractions of 1/h of a clock |

C01. Each register and warning mask has only its listed bits.
C02. A high level requires a nonzero period and mark. With both nonzero
and mark at least period the level must be high.
C03. The fraction is less than h.
C04. The whole start is at most T.

The model checks C01 through C03 on incoming values. Loading leaves the
published levels to the runtime. On the first advance after loading,
a moving channel with a start in the future or more than one period
plus one second in the past takes T as its whole start. This bounds
the number of edges to replay from a damaged snapshot.

## 3. F

Channel i runs when its working enable is set and its working CTRL has
MODE 1 with BIND, USEFIFO and SDM clear. It moves when it runs and
0 < mark < period. The exact start S is `start + start_fraction / h`.
An edge after k PWM clocks falls at the first target clock at or above
`S + k r / h`. Advance each moving channel in order through all edges due at T.

```text
Z01  reset: clear registers and periods, set FIFO_CTRL to 0x20000 and both CTRL copies to 0x100.
     Keep warnings. Show all channels.
A01  outside the window, unaligned or size other than 4: return -1
Q01  read a kept register: the written value, with SET_UPDATE clear
Q02  other reads, including DUTY_FIFO, INTR and INTS: zero
W01  advance before a register write. GLOBAL_CTRL: keep enables. Bit 31 set: W02
W02  copy enables and CTRL to their working values. For each channel newly running, begin at T.
     Show all channels. Warn once per unsupported choice on enabled channels.
W03  FIFO_CTRL, COMMON_RANGE and COMMON_DUTY: keep the listed bits
W04  DUTY_FIFO: warn once
W05  at 0x14 + 16i, CTRL, RANGE, PHASE and DUTY in order: keep the listed bits.
     A RANGE or DUTY write to a running steady channel begins at T and shows it.
     Nonzero PHASE on an enabled channel warns once.
W06  INTE and INTF: keep the listed bits. Warn once per register on a nonzero result.
W07  other writes: ignore
E01  show: use high if running, zero otherwise. XOR with working INVERT and publish.
E02  begin: take the new start, period := RANGE, mark := DUTY, high := period and mark both nonzero
E03  moving and high: at the mark edge clear high and show
E04  moving and low: at the period edge begin at S + period r / h and show
D01  tick: advance and return the interval to the earliest next edge, or no event
```

## 4. Tests

F01 stages new controls and a duty change, crosses fractional edges,
inverts a running output and disables it. F02 checks register masks,
warnings, steady output and invalid accesses. Random events compare
the model with a reference that keeps starts in units of 1/h of a clock.
The test saves and restores across events and checks the continuation.

The unit tests check reset, all register offsets, the four output lines,
unsupported controls, and every edge across 1000 periods at 216000001 Hz
with a 50 MHz PWM clock. The runtime test uses channel 2 on pin 18,
function 3, with RANGE 50000 and DUTY 12500. At 216 MHz the falling
edge is at clock 54000 and the next period starts at 216000. It restores
during both levels, switches to RIO and back, then inverts the output.

## 5. Comparison with the code

`Rp1Pwm` holds the register values and the four channels. `MarkSpace`
holds the written and current timing values. The node, window, clock,
target, resources and GPIO handles are P. `restored` marks the first
advance after loading. The FIFO stays empty. Common registers are stored
only. MODE 2 to 7, BIND, USEFIFO and SDM give the MODE 0 output. PHASE
has no timing effect.

## 6. Decisions

A period lasts RANGE clocks. The wording also admits RANGE + 1.
INVERT applies to disabled channels and MODE 0 as well as to running
channels. Interrupts are unmodelled, so INTR and INTS read zero.
