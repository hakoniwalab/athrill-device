# RP1

Code in `src/models/rp1.c` for `pci1de4,1`, a child of the [root port](bcm2712-pcie.md).
The [configuration and MSI-X helpers](pci-config.md) implement its registers.
Tests in `tests/test_bcm2712_pcie.c` and `tests/state/bcm2712_pcie.c`.

## Configuration and memory

The type 0 header gives 1de4:0001, revision zero, class 0x020000 (Ethernet in lspci).
The three 32-bit memory BARs are non-prefetchable. The sizes and chip ID come from
board boot logs. The capability list is PM at 0x40, PCI Express version 2 endpoint
at 0x70 with 5 GT/s and four lanes, and MSI-X at 0xB0.

| BAR | Length | Contents |
|---|---|---|
| 0 | 16 KiB | 61 MSI-X entries at zero and two pending words at 0x2000. Gaps read zero and ignore writes. |
| 1 | 4 MiB | Peripherals starting at chip address 0x40000000. The first word gives 0x20001927. Other offsets read zero and warn once with the offset. Writes have no effect. |
| 2 | 64 KiB | Little-endian RAM for aligned byte, halfword and word transfers. |

## State and tests

The saved type `pci1de4,1` version 1 holds configuration words, table, pending bits,
RAM and the peripheral warning flag. Reset and PERST# restore the configuration, mask
all vectors, clear pending bits and zero RAM. The warning flag lasts for the instance.

The tests check the three size masks, moved BAR1, partial RAM transfers and MSI-X with
both masks, disabled delivery, missing bus master bits and a missing inbound window.
With a message pending, restoring the link produces no write. Unmasking twice gives
one CPU write of the original data. The tests also restore the sizing mask and an
asserted reset.

## Simplifications

Assumed subsystem zero, capability offsets, table and pending offsets and RAM cleared
on reset. Only the chip ID is implemented in the peripheral space. Tests request
messages directly because the peripherals that raise them come in later steps.
