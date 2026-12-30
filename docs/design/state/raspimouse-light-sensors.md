# Light sensors of the Raspberry Pi Mouse

Code: `src/models/raspimouse_light_sensors.c`. **There is no manual: the source is the comment at the top of the code.** Tests:
`tests/state/raspimouse_light_sensors.c`, `tests/test_raspimouse_sensors.c`.

Four infrared LEDs, and the voltage that each one's light gives to the [A/D converter](mcp3204.md). No time appears.

## 1. Parameters P

| Name | From | Meaning |
|---|---|---|
| `amb(c)` | `athrill,ambient-microvolt` | the voltage with the LED off |
| `refl(c)` | `athrill,reflection-microvolt`, or the node of `value-source` when it is asked | what the LED adds. The node can fail |
| events | GPIO, A/D converter, runtime | a level of an LED, a voltage is asked for, tick, reset |

## 2. Hidden state X

| Name | Type | Meaning |
|---|---|---|
| `led[4]` | bit each | the LED is on, as the GPIO last told |

Every combination is possible. The GPIO tells only changes, so the levels have to be saved. F needs nothing in addition.

## 3. F

```text
Z01  reset : led := 0
L01  LED c changes : led[c] := the level
V01  the voltage of c > 3 : return -1
V02  of c, the LED off : amb(c)
V03  the LED on : amb(c) + refl(c). The node fails : return -1
U01  tick : nothing, no next one
```

## 4. Test specifications

1. **As F says.** F01 each LED on and off with fixed voltages. F02 with a node, whose voltage changes, and that fails. F03 a reset.
2. **Goes on the same.** S01 one LED on, the others off.
3. **Leave one out.** Each LED.
4. **Broken values.** Any value is harmless.

## 5. Comparison with the code

| | |
|---|---|
| P | `node`, `ambient`, `reflection`, `has_source`, `source`, `source_instance` |
| X | `led` of each sensor |

### Existing bugs

| | Today | Should be | Effect |
|---|---|---|---|
| N1 | A failure of the node leaves the voltage without the LED in the answer, with -1 | as the code | none: the A/D converter takes 0 then |

## 6. Decisions

| | Considered | Decided, and why | Issue |
|---|---|---|---|
| D1 | save the levels, or ask the GPIO again after a restore | save: the part needs nothing of another one then | none |
