# RP1

Code in `src/models/rp1.c` and `src/models/rp1_bus.c` for `pci1de4,1`, a child of the [root port](bcm2712-pcie.md).
The [configuration and MSI-X helpers](pci-config.md) implement its registers.
Tests in `tests/test_bcm2712_pcie.c`, `tests/test_rp1.c`, `tests/test_device_tree.c`
and `tests/state/bcm2712_pcie.c`.

## Configuration and memory

The type 0 header gives 1de4:0001, revision zero, class 0x020000 (Ethernet in lspci).
The three 32-bit memory BARs are non-prefetchable. The sizes and chip ID come from
board boot logs. The capability list is PM at 0x40, PCI Express version 2 endpoint
at 0x70 with 5 GT/s and four lanes, and MSI-X at 0xB0. Device capabilities
at 0x74 give 0x8000 for role-based error reporting, as at 0xB0 on the root.

| BAR | Length | Contents |
|---|---|---|
| 0 | 16 KiB | 61 MSI-X entries at zero and two pending words at 0x2000. Gaps read zero and ignore writes. |
| 1 | 4 MiB | Chip bus starting at 0xC040000000. The first word gives 0x20001927, the second 2: a chip, not an FPGA (assumed to be as in the RP2040). |
| 2 | 64 KiB | Little-endian RAM for aligned byte, halfword and word transfers. |

## Chip bus

The RP1 supplies the target for its descendants. Up to 32 windows fit in BAR 1.
Each must be nonempty and disjoint from other windows, the two words of the chip ID, MSIX_CFG
and its aliases, and INTSTATL and INTSTATH. The root and endpoint must enable memory decoding
and the root must forward the access. Moving the BAR changes the PCI address
while the peripherals keep their chip addresses.

Aligned byte, halfword and word transfers reach the peripheral with its chip
address. The result propagates to the root. A transfer crossing a window
boundary returns −1. Other offsets read zero and ignore writes. The first
such access warns with the offset. The parent target supplies time, clock
frequencies and the required host hooks.

## DMA

A peripheral can read and write the chip bus directly at 0xC0_40000000 through
0xC0_403FFFFF. The whole access must fit and be an aligned byte, halfword or word.
The chip bus uses little-endian byte order and the same register and window rules
as BAR 1. Local transfers need no PCIe link, memory decoding or bus master bit.
Invalid accesses return −1. The PCIe root rejects an eight-byte access before it
reaches RP1. A driver can use two word accesses for a 64-bit DMA register.

For host memory the RP1 translates a peripheral's reads and writes according to the
two `dma-ranges` in the Raspberry Pi 5 Devicetree. Both reach the same
64 GiB PCI window.

| RP1 bus address, inclusive | PCI address |
|---|---|
| 0x0 through 0xF_FFFFFFFF | Add 0x10_00000000 |
| 0x10_00000000 through 0x1F_FFFFFFFF | Use the address as given |

The RP1 requires an attached root and bit 2 (bus master) in its PCI command
register. A transfer must have a nonzero size and fit entirely in one range.
The first refusal of a host transfer
by the RP1 warns with the bus address and size. Each refusal returns −1.

The RP1 passes the entire transfer to the [root port](bcm2712-pcie.md) in
one call, including unaligned buffers. The root checks the link, its own
bus master bit and the inbound window, then translates the PCI address to
the target address. The RP1 returns the root's result unchanged.

## Interrupts

The layout follows OpenBSD `sys/arch/arm64/dev/rpone.c` (ISC) and Raspberry Pi
Ltd's *RP1 Peripherals*, section 6.1. The provider is this RP1 node with two interrupt cells.
In `<n type>`, n selects vector 0 through 60. The model ignores type.

| BAR 1 offset | Word write |
|---|---|
| 0x108008 + 4n | Replace ENABLE, TEST and IACK_EN. A one in IACK acknowledges. |
| 0x108808 + 4n | Set the written bits. A one in IACK acknowledges. |
| 0x108C08 + 4n | Clear the written bits. IACK has no effect. |

Only 32-bit accesses work. All three addresses read the same bits.
ENABLE is bit 0, TEST is bit 1 and IACK_EN is bit 3. IACK is bit 2 and
always reads zero. Reserved bits read zero.

Section 6.1 specifies TEST, IACK and IACK_EN. TEST is ORed with the source.
IACK clears the interrupt mask that was automatically set when the interrupt
was generated. IACK clears itself.

INTSTATL at 0x108108 gives the raw lines for vectors 0 to 31. INTSTATH at
0x10810C gives vectors 32 to 60 in bits 0 to 28. Both are read-only words.
The model assumes these bits show the peripheral lines before TEST.

With IACK_EN clear, a rising edge sends a message if ENABLE is set. An edge
while disabled is lost. Enabling an already high input sends nothing.

With IACK_EN set, an enabled high input sends a message and waits for IACK.
The input can fall and rise again while waiting. IACK ends the wait and
sends another message immediately if the input is still high. Clearing
ENABLE or IACK_EN also ends the wait. The target reports a high input
as active. Each send uses the MSI-X table, masks and pending bits.

## State and tests

The saved type `pci1de4,1` version 3 holds configuration words, table, pending
bits, RAM, the peripheral and DMA warning flags and each vector's line,
configuration and waiting flag. The default for the DMA warning flag in
version 2 is false. A wait requires ENABLE and IACK_EN. The runtime rebuilds
the windows at registration. Loading assigns the saved state without sending.

Reset and PERST# restore configuration, mask all vectors, clear pending bits,
zero RAM and clear the interrupt registers and waits. The warning flags last
for the instance. PERST# leaves the peripherals and their input levels alone.

Tests cover BAR sizing and relocation, memory decoding, window bounds and
overlap, register aliases, edge and level delivery, masking and reset.
The DMA tests exercise local register access with the link down, alignment,
width and window boundaries, both host ranges and their limits, bus mastering, a
down link and unaligned 1,600-byte transfers in both directions.
The runtime tests drive PL011 transmit on vector 25 and an edge on
[RP1 GPIO](rp1-gpio.md) and count writes at the root. State tests resume with a pending message, a high or low input
awaiting IACK, a high edge input, a sizing mask and an asserted reset.

The [Cadence GEM](cadence-gem.md) runtime test sends a frame through the
low alias and receives one through the high range. Each completion sends
vector 6. The test saves the next frame waiting for a receive buffer while
the previous interrupt awaits IACK. After restore, IACK repeats the message
and returning the descriptor to the GEM lets it deliver the waiting frame.

The `rp1-ssi-dma` runtime test connects [DesignWare SPI](dw-ssi.md) to the
[AXI DMA controller](dw-axi-dmac.md) and an [MCP3204](mcp3204.md). Two lists
of two 50-byte items move 100 one-byte frames between host memory and DR.
The test checks every reply, the FIFO flags and the vector 17 message at the
root. A second run saves with SER zero and 32 frames waiting in TX. It restores
the devices and memory, sets SER and checks the same result.

## Simplifications

Assumed subsystem zero, capability offsets, table and pending offsets and RAM
cleared on reset. Alias reads, raw status before TEST, lost disabled
edges, clearing waits when disabling and the scope of PERST# are assumptions.
