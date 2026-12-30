# MSI controller of the BCM2712

Code: `src/models/bcm2712_mip.c` for `brcm,bcm2712-mip`. The header gives the register description from
OpenBSD `sys/arch/arm64/dev/bcm2712_mip.c` (ISC). There is no public BCM2712 manual.
Tests: `tests/state/bcm2712_mip.c`, `tests/test_bcm2712_mip.c`.

A PCIe device writes a message number to RAISE. The controller signals the corresponding GIC line.

## 1. Parameters P

| Name | From | Meaning |
|---|---|---|
| `base` | `reg` 0 | a word-aligned window of 0xC0 bytes |
| `first`, `count` | `msi-ranges = <&gic 0 first 1 count>` | SPI base and number of messages, 1 to 64 |
| `n` | `brcm,msi-offset` | first message, default 0. The node must have n + count ≤ 64 |
| `line[m]` | target | the line resolved through the GIC phandle and `<0, first + m, 1>` for n ≤ m < n + count |
| events | CPU, PCIe | read, write, reset |

There is no time. The PCIe address in a second `reg` tuple is outside the model. Give the runtime one tuple.

## 2. Hidden state X

| Name | Type | Meaning |
|---|---|---|
| `cfg` | u64 | one for an edge, zero for a level |
| `mask_host`, `mask_vpu` | u64 | one to mask a message on the corresponding side |
| `pending` | u64 | messages waiting for a pulse or holding a level |
| `told_invalid` | bit | the warning of W01 was given |

### Conditions

| | |
|---|---|
| C01 | every set bit of `pending` is in the message range |
| C02 | `pending & cfg & ~mask_host` is zero |

### Worked out

The last level of each line is the corresponding bit of `pending & ~mask_host & ~cfg`. The GIC saves its own
inputs. On load the controller remembers the levels without driving the lines.

## 3. F

`D = A - base`. The written word is w. Each pair has the low word at the first offset for messages 0 to 31
and the high word at the second for messages 32 to 63. Updates of several lines go in increasing message order.

```text
Z01  reset : cfg, pending := 0.  mask_host, mask_vpu := all ones.  Update every line.  told_invalid stays
A01  z is not 4, A is unaligned or D outside 0..0xBF : return -1
Q01  read CFG_HOST (0x20, 0x30), MASK_HOST (0x40, 0x50) or MASK_VPU (0x60, 0x70) : the word there
Q02  read STATUS_HOST (0x80, 0x90) : the word of pending
Q03  read STATUS_VPU (0xA0, 0xB0) : the word of pending & ~mask_vpu
Q04  read RAISE, CLEAR or a word between registers : 0
W01  write RAISE or CLEAR with w outside the range : if told_invalid = 0, set it and warn on stderr
W02  write RAISE at 0x00 with w in range : pending[w] := 1.  Update line[w]
W03  write CLEAR at 0x10 with w in range : pending[w] := 0.  Update line[w]
W04  write CFG_HOST or MASK_HOST : set the word to w.  Update the lines of the word
W05  write MASK_VPU : set the word to w
W06  write a status word or a word between registers : nothing
H01  update line[m] : if high and either inactive or an edge, -> low
H02  active edge : pending[m] := 0, -> high then low
H03  active level with line low : -> high
```

Active means pending and unmasked on the host. An edge has `cfg[m] = 1`. A level has `cfg[m] = 0`.

## 4. Test specifications

The state test uses n = 30, count = 34 and first = 100. The unit test also uses all 64 messages with
the default offset and a range ending at message 32. It checks the resolved cells and failed configurations.

| | What | Expected |
|---|---|---|
| F01 | reset, bad accesses, tick, gaps and status writes | both masks full, other words zero, −1 for bad accesses, no tick due |
| F02 | raise 31 twice while masked, unmask the VPU then the host | VPU sees pending. Host gets one pulse. Another unmasked raise gives one more |
| F03 | hold 32, mask and unmask, clear, then reset with 63 high | one change per transition. Pending survives masking. Reset lowers 63 |
| F04 | raise 32 and 63, clear 32 before unmasking, then change a held level to an edge | only 63 pulses on unmasking. The change lowers 32 and pulses it |
| F05 | out-of-range numbers on both commands and across reset | one warning and no pending messages |
| S01 | save with a masked edge pending | unmasking after restore gives exactly one pulse |
| S02 | save with 32 high | another raise leaves the line high. Masking or clearing lowers it once |
| S03 | save after a warning | a later invalid message gives no further warning |

The test leaves out each saved value separately and checks C01 and C02. The state function refuses impossible
pending bits. Even with this check disabled, the node bounds the walk over the lines.

## 5. Comparison with the code

`Mip` holds X. Its `base`, `offset` and `count` come from P. The node, target and operations are links made at
creation. `lines` comes from connect, and `levels` is worked out on load. No existing bugs are known.

### Simplifications

Assumed: a masked edge stays pending until unmasked. Repeated raises of a pending message keep one bit.
With CFG zero, pending holds the unmasked line high until CLEAR takes the message number. CLEAR also
cancels a masked edge. STATUS_VPU shows pending messages allowed by MASK_VPU. There is no VPU output.
Reset clears CFG and pending, masks every message on both sides and lowers all lines.

## 6. Decisions

The message includes the offset both in RAISE and in the SPI number, as in OpenBSD. A change to CFG or
MASK_HOST applies to pending messages immediately. When a held level becomes an edge, lowering the line
first lets the GIC see a fresh rising edge.
