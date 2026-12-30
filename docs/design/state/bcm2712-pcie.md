# PCIe of the BCM2712

Code in `src/models/bcm2712_pcie.c` for `brcm,bcm2712-pcie`. Tests in
`tests/test_bcm2712_pcie.c`, `tests/state/bcm2712_pcie.c` and `tests/test_device_tree.c`.

The register description follows the step 9 brief, based on OpenBSD `bcm2711_pcie.c` and
`rpone.c` (ISC), FreeBSD `bcm2838_pci.c` and `pcireg.h` (BSD), Zephyr
`pcie_brcmstb.c` (Apache-2.0) and board logs. The revision is from lspci.

## Parameters and state

The board gives a 0x9310-byte register space, an outbound CPU aperture and `num-lanes`.
The child offers its operations at connect. At reset the root attaches it and resets it.
The saved type `brcm,bcm2712-pcie` version 1 contains the [configuration](pci-config.md)
words, register words and one warning flag for each direction. The link follows PCIE_CTRL
and the presence of the child. A restore uses the new connection and assigns the saved words.

## Registers

Aligned words throughout. Aligned bytes and halfwords also work in both configuration spaces
and in the aperture. Invalid transfers return −1.

| Offset | Effect |
|---|---|
| 0x0000 | Type 1 header, 14e4:2712, revision 0x21. COMMAND, bus numbers, memory and 64-bit prefetchable limits and bases are writable. BARs read zero. |
| 0x48, 0xAC | PM and PCI Express version 2 root port without a slot. Device control, link controls and root control are writable. Retrain reads zero. |
| 0xB8, 0xBC | Link capability from 0x4DC. The link status halfword shows 5 GT/s, the lane count and data link active when up, zero when down. |
| 0x188, 0x43C, 0x4DC, 0x4F8 | Retain writes. The low 24 bits of 0x43C supply the class. Bits 11:4 of 0x4DC can change. Other extended configuration words read zero. |
| 0x1100, 0x1104, 0x1108 | MDIO address, write data with bit 31 cleared, read data with bit 31 set and 0xC00 for register 1. |
| 0x4064, 0x4068 | Bit 2 releases PERST#. Asserting it resets the child. Status reads 0xB0 with the link up and 0x80 otherwise. |
| 0x4500 | Interrupt status always zero. |
| 0x8000–0x8FFF | Child configuration when the link is up and the index selects the secondary bus, device and function zero. Missing devices ignore writes. Reads give 0x4170 or all ones with bit 13 of 0x4008 set. |
| 0x9000 | Bus, device and function starting at bits 20, 15 and 12. |

Other words from 0x1000 through 0x7FFF and 0x9000 through 0x930F retain writes.
Reset clears them except for 0x4170, which starts at 0xDEADDEAD.

## Address translation

For outbound window n from 0 through 3, the PCI base is the pair at 0x400C + 8n.
The word at 0x4070 + 4n gives CPU bits 31:20 of the base in bits 15:4 and of the
inclusive limit in bits 31:20. The low bytes at 0x4080 + 8n and 0x4084 + 8n give
the respective high bits. Add the distance from the CPU base to the PCI base.
The entire access must fit the window and a bridge memory or prefetchable range.
The link and COMMAND.memory must be on. A miss or unclaimed transfer gives the
addressed bytes of 0x4170 on reading and ignores writes.

Inbound windows 1–3 use pairs starting at 0x402C and 0x40AC. Windows 4–10 start
at 0x40D4 and 0x410C. Each pair advances by eight bytes. The first pair gives
the PCI base with a size code in bits 4:0. Codes 1–21 give 2^(15 + code) bytes,
0x1C–0x1F give 2^(12 + code − 0x1C) bytes. Other codes disable the window.
The second pair gives the CPU base above bit 11 and enable in bit 0.
With the link up and COMMAND.bus master set, the first enabled window containing the
transfer gives the target address. A miss returns −1. Both directions reject wraparound.
The first miss in each direction warns with the address.

## Test cases

The driver starts with PERST# asserted, sets windows, releases reset, reads the IDs
and sizes and assigns BARs. It moves BAR1, changes the bridge windows and disables
memory decoding. The state test checks both sides after sizing, with a pending MSI-X
and under reset. It compares saved bytes and continues the original and restored links.

## Simplifications

Assumed initial class 0x060400, PM at 0x48, immediate link and MDIO completion,
and the spread spectrum and PLL status. Bit 7 of PCIE_STATUS for root mode is
assumed and needs confirmation on hardware. There is one function, with no I/O
space, INTx, ASPM, hot plug or root interrupts.
