# RP1 GPIO

Code in `src/models/rp1_gpio.c` for `raspberrypi,rp1-gpio` under [RP1](rp1.md).
Tests in `tests/test_rp1_gpio.c`, `tests/test_device_tree.c` and `tests/state/rp1_gpio.c`.
The registers follow Raspberry Pi Ltd's *RP1 Peripherals*, chapters 2.4, 3.1 and 3.3.
The bank sizes and RIO offsets also follow OpenBSD `sys/arch/arm64/dev/rpigpio.c` (ISC).

## 1. Parameters P

Three 0xC000-byte windows in `reg` give IO_BANK, SYS_RIO and PADS, in order.
Their chip addresses are 0xC0400D0000, 0xC0400E0000 and 0xC0400F0000.
Bank b starts at 0x4000 b in each window. The three banks cover pins 0–27,
28–33 and 34–53. Local pin n starts at zero in each bank. A GPIO specifier
has two cells. The first is the global pin p. Each bank has a level interrupt
in `interrupts`. The controller has no timed events.

Optional `athrill,alternate-gpios` lists the lines of other models.
Each line has a pair in `athrill,alternate-pins` giving the global pin and
FUNCSEL, 0 through 8 except 5. Up to 16 pairs may select different functions
on one pin or route the same line to several pins. Each pin and function
combination occurs once.

## 2. Hidden state X

| Name | Meaning |
|---|---|
| `signals[i].level` | the last level of each alternate line in property order |
| `out[b]`, `oe[b]` | RIO output and output enable, one bit per local pin |
| `voltage[b]` | VOLTAGE_SELECT bit 0 |
| `inte[b,d]`, `intf[b,d]` | interrupt enables and forces for proc0, proc1 and PCIe |
| `ctrl[p]` | CTRL with the command and reserved bits clear |
| `pad[p]` | OD, IE, DRIVE, PUE, PDE, SCHMITT and SLEWFAST in bits 7 to 0 |
| `edges[p]` | falling and rising latches in bits 0 and 1, shared with the filtered events |
| `outside[p]` | 0 floating, 1 driven low, 2 driven high |
| `level[p]` | physical level, held when both pulls are on and the pin is floating |

C01. A bank word has bits only for its pins. Voltage is one bit.
C02. CTRL has only bits in 0xCFF3FFFF.
C03. The pad is a byte, the latches fit two bits, and the external drive is 0 to 2.
C04. The level is a bit and agrees with the active driver or pull. A floating
pin with both pulls can hold either level.

The saved type is `raspberrypi,rp1-gpio` version 2. The runtime keeps the published
levels and the [RP1](rp1.md) keeps the interrupt lines and IACK waits.
The controller works out STATUS, INTR, INTS and the RIO inputs from X.
Checking uses the incoming values together. Loading assigns them without
sampling a pin, publishing a level or setting an interrupt.

## 3. F

An override with mode 0 passes its input, 1 inverts it, 2 gives zero and 3 gives one.
When FUNCSEL (CTRL bits 4:0) is 5, OUTFROMPERI and OEFROMPERI are the RIO bits.
A matching alternate function supplies its saved level and an enable of one.
Other functions supply two zeros. OUTOVER and OEOVER at bits 13:12 and 15:14 give
OUTTOPAD and OETOPAD. INFROMPAD is the pin level gated by IE. INFILTERED
equals INFROMPAD. INOVER at bits 17:16 gives INTOPERI.

STATUS bits 8, 9, 12 and 13 give the four output signals above. Bit 16 is zero.
Bits 17, 18 and 19 give INFROMPAD, INFILTERED and INTOPERI. Bits 20 to 23
give falling, rising, low and high events. Bits 24 to 27 repeat them.
IRQCOMBINED at bit 28 is true if any event has its matching CTRL mask set.
IRQOVER at bits 31:30 gives IRQTOPROC in STATUS bit 29.

For a word in a bank, r is the low 12 bits of the offset. The alias at 0,
0x1000, 0x2000 or 0x3000 replaces, XORs, sets or clears written bits.
All aliases read the same. The following rules give the level in priority order.

```text
Z01  reset: clear alternate levels, bank words and edges. CTRL := 0x9F. PADS := 0x9A for 0..8, 0x96 otherwise.
     Keep outside, resolve levels without latching edges, lower active IRQs and publish each bank.
A01  outside the windows, unaligned or size other than 4: return -1
H01  OETOPAD and OD clear: OUTTOPAD
H02  outside is driven: its level
H03  both pulls: previous level
H04  otherwise: high for PUE alone, low for PDE alone or neither
Q01  IO_BANK at 8n and 8n + 4: STATUS and CTRL
Q02  IO_BANK at 0x100: INTR, the IRQTOPROC bits. At 0x104 + 12d: INTE, INTF, (INTR & INTE) | INTF
Q03  SYS_RIO at 0, 4, 8 and 12: OUT, OE, INTOPERI bits, INTOPERI bits
Q04  PADS at 0 and 4n + 4: VOLTAGE_SELECT and the pin's pad byte
Q05  other reads: zero
W01  CTRL: clear edges on a one in IRQRESET except through CLEAR. Apply alias and mask. Then E02, E03
W02  INTE or INTF: apply alias to the bank's bits. Then E03
W03  OUT or OE: apply alias to the bank's bits. Then E02, E03
W04  PADS: apply alias to the voltage bit or pad byte. Then E02, E03
W05  other writes: ignore
E01  external drive: set outside, then E02, E03
     Alternate signal: remember the level. If selected, apply E02 and E03 to the pin and its bank.
E02  resolve levels. A change of INFILTERED sets the corresponding edge even when masked.
     Publish changed levels in pin order. On an external drive also restore the resolved level on the line.
E03  PCIe INTS nonzero: bank IRQ high. Otherwise low. Tell the target on changes only.
```

## 4. Tests

F01 drives a pin through RIO, reads its status with both edges latched and
clears them while the pad still drives. F02 switches pulls and tests the
keeper at both levels. F03 writes and reads every bank and pin, then exposes
an external low under a high output. Random events cover aliases, holes,
external drives, resets and bad sizes. The test omits each saved element
separately and compares the continuation or checks for refusal.

S01 saves a latched edge with an asserted bank interrupt. S02 saves an
output hiding a low drive. S03 saves a pin held high by its pull alone.
The runtime test saves a driven pin, a pull-up and a latched edge with
MSI-X waiting for IACK together. After restoring, IACK sends again.
IRQRESET followed by IACK ends delivery.

The alternate tests switch functions on a pin, route a line to two banks,
check overrides, OD, STATUS and interrupts, and reject invalid mappings.
The [RP1 PWM](rp1-pwm.md) runtime test restores an alternate signal on pin 18.

## 5. Comparison and assumptions

`Rp1Gpio` holds the bank words with destination index 3b + d and the pin
state in `pins`. Its bases, node, target, resources, context and line handles
are P, as are each pin's controller link, number, bank and bit. The signal
count, pin, function and controller link are P.

Banks 1 and 2 use bank 0's layout. The filter and debouncer have zero delay.
The model assumes the reset pulls
above, low without a drive or pull, and zero input with IE clear. F_M, voltage,
drive strength, Schmitt trigger and slew rate are stored only. Proc0 and proc1
have readable status without an interrupt destination.

## 6. Decisions

A selected alternate signal always supplies a peripheral enable of one.
OEOVER and the pad's OD determine whether it drives the pin.
