# PCI configuration and MSI-X

Code in `src/models/pci_config.c` and `pci_config.h`. The link uses `include/athrill_protocol_pci.h`.
Tests in `tests/test_pci_config.c` and the [root port](bcm2712-pcie.md) and [RP1](rp1.md) tests.

## Configuration

Each function has 64 words. A constant description gives a reset value, writable bits and
write-one-to-clear bits for each. Reset copies the values. For a word write, bit n of the byte
mask selects byte n, starting at the least significant byte. Within those bytes the writable bits
take the new value and a written one clears each corresponding clear bit. Reads from 0x100
through 0xFFF give zero and writes there have no effect. The root handles its own exceptions.

A 32-bit memory BAR claims an access only with COMMAND.memory set. Its writable address bits
give the base. The unsigned 32-bit negation of the address mask gives the length. A zero mask
claims nothing. The entire access must fit. The result is the distance from the base.

## MSI-X

A function has up to 64 entries, each with the low and high halves of an address, data and
a control word. Reset sets control to one and clears the other words and the pending bits.
Only bit zero of control is writable. The pending array is read-only, with vector n in bit
n modulo 32 of word n divided by 32.

A request while disabled is lost. With MSI-X enabled, either mask sets the corresponding pending
bit. Repeated requests set the same bit. When enabled and unmasked, delivery clears that bit
and, with COMMAND.bus master set, calls the root's memory write with four little-endian bytes.
Changing the function control checks pending vectors in increasing order. Clearing a vector mask
checks that vector. A failed write or a missing bus master bit ends the attempt.

The function saves the configuration words, entries and pending bits. Loading assigns these
values without attempting delivery.

## Simplifications

There is one function per link. Transfers have no delay, retries or error reporting.
The model supports memory BARs only. The root supplies the address translation.
