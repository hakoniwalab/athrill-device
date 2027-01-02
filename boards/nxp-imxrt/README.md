# NXP i.MX RT1064

`imxrt1064.dtsi` describes the chip once; a board includes it. `rom/rom.c` stands in for the ROM of the chip.

GPT, QTimer, eDMA, LPUART, LPSPI, LPI2C, FlexIO1, ADC and GPIO have models. **The other parts only keep what software writes to them**: they do no
work and raise no interrupt. This page lists every answer that such a part gives without doing the work, and what it
lacks.

The values after reset are those of NXP's SVD file (BSD-3-Clause), except where the table below says otherwise.

## Answers without the work behind them

| Part | Register, bits | Read | Who waits for it |
|---|---|---|---|
| DCDC | `0x40080000` bit 31, the voltage is there | 1 | start of Zephyr |
| CCM | `0x400fc048` CDHIPR, all bits, a clock is changing | 0 | each change of a clock |
| CCM_ANALOG | bit 31 of all seven PLLs (`0x400d8000` + 0x00, 0x10, 0x20, 0x30, 0x70, 0xa0, 0xe0), stable | 1 | each start of a PLL, without limit |
| USB PHY 1 | `0x400d90a0` bit 31, PLL stable | 1 | start of the USB device, without limit |
| USB 1 | `0x402e0140` bit 1, reset running | 0 | start of the USB device, without limit |
| USB 1 | `0x402e01b0`, `0x402e01b4`, endpoints being prepared or emptied | 0 | USB device, without limit |
| USDHC1 | `0x402c002c` bits 24 to 27, reset running | 0 | start of the SD card, without limit |
| USDHC1 | `0x402c0024` bit 3, clock stable | 1 | change of the card's clock |

Values that differ from the SVD file:

| Register | Value | Why |
|---|---|---|
| CCM_ANALOG `0x400d8010` | `0x00003040`, read with bit 31 | the USB PLL runs, as the ROM leaves it |
| OCOTP `0x401f4410`, `0x401f4420` | `0x00000001`, `0x10640000` | a number of this chip, which PX4 shows as its GUID. It is our own |
| IOMUXC `0x401f867c` | `0x00000010` | a pin of the flash inside, as the ROM leaves it. PX4 tells an RT1064 from an RT1062 by it. The other pins of IOMUXC start at 0 |

What follows from this:

- **SPI**: LPSPI1 to 4 work, also with DMA. A line without a chip reads 1, so each byte is `0xff`.
- **I2C**: LPI2C1 to 4 work, also with DMA. A chip that is not there gives no ACK, so its driver gets an error at once.
- **ADC**: software starts each conversion, and the board gives the voltages. Other uses are refused.
- **SD card**: there is no card.
- **FlexIO1**: eight transmitters, as PX4 sends DShot. Other uses are refused.
- **FlexCAN3**: CAN frames from and to mailboxes, on a bus between machines or alone.
- **Ethernet, FlexCAN1 and 2, FlexPWM, FlexIO2, USB**: nothing goes in or out.
- **Watchdogs**: they never reset the chip.
- The addresses that set, clear or toggle bits of another register (CCM_ANALOG, USB PHY, OCOTP) do not change it.
- The layout of FlexRAM (GPR16, GPR17) changes nothing. The memory map of the board gives the sizes that its software
  chooses.

## The ROM

Software finds a table of functions through the word at `0x0020001c`. Ours has the same form and **nothing of the ROM of
the chip**. Word 4 of the table points to the functions for the flash:

| Word | Function | Ours |
|---|---|---|
| 0 | version | `0x56010400` |
| 1 | prepare the flash | returns 0 (success), does nothing |
| 2 | program a page | 256 bytes: each bit of the flash stays 1 only if the data has 1. Returns 1 and changes nothing if the flash is not number 1, the address is not a multiple of 256 or is past the end (4 MB) |
| 3 | erase all | returns 1 (failure) |
| 4 | erase | each 4 KB sector that the range touches becomes all ones. Returns 1 and changes nothing if the flash is not number 1, the start is not inside the flash, or the end is past the end of the flash. A length of 0 inside the flash is a success |
| 5, 7, 8, 9 | read, transfer, change a command, find the settings | return 1 (failure) |
| 6 | empty the cache | does nothing |

Word 2 of the first table, the boot loader, never returns. Addresses count from the start of the flash. Programming and
erasing take the time of their instructions, much less than in real flash.

The ROM does not start the software either: give the address of its vectors, as in the example of the board.
