# Flash of the ESP32-C3 and ESP32-S3: chip, SPI1, cache and its address table

Code: `src/models/spi_nor.[ch]` (the chip), `src/models/esp32c3_flash.c` (the controllers). Registers: Espressif's `esp32c3.svd`; the "ESP32-C3 Technical
Reference Manual" 1.4 (TRM) has only chapter 3.3.3 on the windows, and no chapter on SPI0, SPI1 and the cache. What a command of the chip does is
common to 25-series SPI flash chips (JEDEC JESD216 names them). Tests: `tests/state/esp32c3_flash.c`, `tests/test_esp32c3_flash.c`.
For the ESP32-S3: its TRM 1.8, chapter 4.3, `esp32s3.svd`, and the header `ext_mem_defs.h` of ESP-IDF (Apache-2.0) for the entries of the table;
`tests/state/esp32s3_flash.c` and `tests/test_esp32s3_parts.c`. The text describes the ESP32-C3; [section 6](#6-the-esp32-s3) has what is different.

The CPU sends commands to the flash chip through SPI1. SPI0 belongs to the cache, which shows blocks of 64 KiB of the flash in a window of 8 MiB:
entry `i` of a table says what is at `window + i * 64 KiB`. The window has two addresses on the chip, one for instructions and one for data; the target
shares its memory between them, so this part writes one.

There is no copy that can be out of date: a write to the table or to the flash changes the window at once.

## 1. Parameters P

| Name | From | Meaning |
|---|---|---|
| `spi1`, `spi0`, `cache`, `table` | `reg`, four windows in this order | registers: 0x400, 0x400, 0x400 bytes, and 4 bytes for each of 128 entries, or more |
| `window` | `athrill,window` | the CPU address of the window, in the target's memory |
| `size` | `size` | bytes of the chip: a power of 2 from 64 KiB to 16 MiB |
| `id` | `jedec-id` | three cells, a byte each: maker, kind, size |
| `image` | file of `DEVICE_CONFIG_FLASH_<name>`, with the name from `athrill,flash` | the first contents. Not longer than `size`; the rest is FF. Without it: FF |
| events | CPU | read, write, reset |

The file is only read, once at the start. What the program writes does not get into it.

## 2. Hidden state X

| Name | Type | Meaning |
|---|---|---|
| `mem` | `size` bytes | the contents of the chip |
| `sr` | 3 bytes | its status registers. Bit 0 of the first, busy, is always 0; bit 1 is the write latch |
| `addr` | u32 | SPI1 ADDR |
| `status` | u32 | SPI1 RD_STATUS |
| `w` | 16 u32 | SPI1 W0 to W15, the data of a command. Byte 0 is W0 7:0 |
| `k1`, `k0`, `kc` | the bits of the tables | registers of SPI1, SPI0 and the cache that only keep what is written |
| `autoload` | bits 0x77 | cache ICACHE_AUTOLOAD_CTRL |
| `freeze` | bits 0x3 | cache ICACHE_FREEZE |
| `map` | 128 u9 | the table. Bit 8: nothing is there. Bits 7:0: which 64 KiB of the flash |

Table K1, SPI1:

| | Offset | Bits | Reset | | Offset | Bits | Reset |
|---|---|---|---|---|---|---|---|
| CTRL | 0x8 | 0x1fced88 | 0x2ca000 | CACHE_FCTRL | 0x3c | 0x1fa | 0x0 |
| CTRL1 | 0xc | 0xfff | 0xffc | FLASH_WAITI_CTRL | 0x98 | 0xfffe | 0x14 |
| CLOCK | 0x14 | 0x80ffffff | 0x30103 | FLASH_SUS_CTRL | 0x9c | 0xffffffff | 0x8002000 |
| USER | 0x18 | 0xff00f200 | 0x80000000 | FLASH_SUS_CMD | 0xa0 | 0xffffffff | 0x5757a |
| USER1 | 0x1c | 0xfc00003f | 0x5c000007 | SUS_STATUS | 0xa4 | 0xff | 0x0 |
| USER2 | 0x20 | 0xf000ffff | 0x70000000 | TIMING_CALI | 0xa8 | 0x1e | 0x0 |
| MOSI_DLEN | 0x24 | 0x3ff | 0x0 | INT_ENA | 0xc0 | 0x1f | 0x0 |
| MISO_DLEN | 0x28 | 0x3ff | 0x0 | CLOCK_GATE | 0xdc | 0x1 | 0x1 |
| MISC | 0x34 | 0x603 | 0x2 | DATE | 0x3fc | 0xfffffff | 0x2007170 |

Table K0, SPI0:

| | Offset | Bits | Reset | | Offset | Bits | Reset |
|---|---|---|---|---|---|---|---|
| CTRL | 0x8 | 0x1bc6188 | 0x2c2000 | CACHE_FCTRL | 0x3c | 0x1ff | 0x0 |
| CTRL1 | 0xc | 0x3 | 0x0 | FSM | 0x54 | 0xf80 | 0x200 |
| CTRL2 | 0x10 | 0x7e0003ff | 0x21 | TIMING_CALI | 0xa8 | 0x1f | 0x1 |
| CLOCK | 0x14 | 0x80ffffff | 0x30103 | DIN_MODE | 0xac | 0xff | 0x0 |
| USER | 0x18 | 0x240002c0 | 0x0 | DIN_NUM | 0xb0 | 0xff | 0x0 |
| USER1 | 0x1c | 0xfc00003f | 0x5c000007 | DOUT_MODE | 0xb4 | 0xf | 0x0 |
| USER2 | 0x20 | 0xf000ffff | 0x70000000 | CLOCK_GATE | 0xdc | 0x1 | 0x1 |
| RD_STATUS | 0x2c | 0xff0000 | 0x0 | CORE_CLK_SEL | 0xe0 | 0x3 | 0x0 |
| MISC | 0x34 | 0x678 | 0x0 | DATE | 0x3fc | 0xfffffff | 0x2007130 |

Table KC, cache:

| | Offset | Bits | Reset | | Offset | Bits | Reset |
|---|---|---|---|---|---|---|---|
| ICACHE_CTRL | 0x0 | 0x1 | 0x0 | CACHE_WRAP_AROUND_CTRL | 0xa8 | 0x1 | 0x0 |
| ICACHE_CTRL1 | 0x4 | 0x3 | 0x3 | CACHE_MMU_POWER_CTRL | 0xac | 0x7 | 0x5 |
| ICACHE_TAG_POWER_CTRL | 0x8 | 0x7 | 0x5 | CACHE_ENCRYPT_DECRYPT_RECORD_DISABLE | 0xb4 | 0x3 | 0x0 |
| ICACHE_PRELOCK_CTRL | 0xc | 0x3 | 0x0 | CACHE_ENCRYPT_DECRYPT_CLK_FORCE_ON | 0xb8 | 0x7 | 0x7 |
| ICACHE_PRELOCK_SCT0_ADDR | 0x10 | 0xffffffff | 0x0 | CACHE_PRELOAD_INT_CTRL | 0xbc | 0x2 | 0x0 |
| ICACHE_PRELOCK_SCT1_ADDR | 0x14 | 0xffffffff | 0x0 | CACHE_SYNC_INT_CTRL | 0xc0 | 0x2 | 0x0 |
| ICACHE_PRELOCK_SCT_SIZE | 0x18 | 0xffffffff | 0x0 | CACHE_MMU_OWNER | 0xc4 | 0xf | 0x0 |
| ICACHE_LOCK_ADDR | 0x20 | 0xffffffff | 0x0 | CACHE_CONF_MISC | 0xc8 | 0x7 | 0x7 |
| ICACHE_LOCK_SIZE | 0x24 | 0xffff | 0x0 | ICACHE_ATOMIC_OPERATE_ENA | 0xd0 | 0x1 | 0x1 |
| ICACHE_SYNC_ADDR | 0x2c | 0xffffffff | 0x0 | CACHE_REQUEST | 0xd4 | 0x1 | 0x0 |
| ICACHE_SYNC_SIZE | 0x30 | 0x7fffff | 0x0 | IBUS_PMS_TBL_LOCK | 0xd8 | 0x1 | 0x0 |
| ICACHE_PRELOAD_ADDR | 0x38 | 0xffffffff | 0x0 | IBUS_PMS_TBL_BOUNDARY0 | 0xdc | 0xfff | 0x0 |
| ICACHE_PRELOAD_SIZE | 0x3c | 0xffff | 0x0 | IBUS_PMS_TBL_BOUNDARY1 | 0xe0 | 0xfff | 0x800 |
| ICACHE_AUTOLOAD_SCT0_ADDR | 0x44 | 0xffffffff | 0x0 | IBUS_PMS_TBL_BOUNDARY2 | 0xe4 | 0xfff | 0x800 |
| ICACHE_AUTOLOAD_SCT0_SIZE | 0x48 | 0x7ffffff | 0x0 | IBUS_PMS_TBL_ATTR | 0xe8 | 0xff | 0xff |
| ICACHE_AUTOLOAD_SCT1_ADDR | 0x4c | 0xffffffff | 0x0 | DBUS_PMS_TBL_LOCK | 0xec | 0x1 | 0x0 |
| ICACHE_AUTOLOAD_SCT1_SIZE | 0x50 | 0x7ffffff | 0x0 | DBUS_PMS_TBL_BOUNDARY0 | 0xf0 | 0xfff | 0x0 |
| IBUS_TO_FLASH_START_VADDR | 0x54 | 0xffffffff | 0x42000000 | DBUS_PMS_TBL_BOUNDARY1 | 0xf4 | 0xfff | 0x800 |
| IBUS_TO_FLASH_END_VADDR | 0x58 | 0xffffffff | 0x427fffff | DBUS_PMS_TBL_BOUNDARY2 | 0xf8 | 0xfff | 0x800 |
| DBUS_TO_FLASH_START_VADDR | 0x5c | 0xffffffff | 0x3c000000 | DBUS_PMS_TBL_ATTR | 0xfc | 0xf | 0xf |
| DBUS_TO_FLASH_END_VADDR | 0x60 | 0xffffffff | 0x3c7fffff | CLOCK_GATE | 0x100 | 0x1 | 0x1 |
| CACHE_ILG_INT_ENA | 0x78 | 0x1a3 | 0x0 | REG_DATE | 0x3fc | 0xfffffff | 0x2007160 |
| CORE0_ACS_CACHE_INT_ENA | 0x84 | 0x3f | 0x0 |  | | | |

### Worked out

```text
block(i) = 64 KiB of zeros, if map[i] bit 8 is 1 or map[i] 7:0 * 64 KiB >= size
           else mem[map[i] 7:0 * 64 KiB ...]
opcode   = USER2 7:0
A        = the low (USER1 31:26 + 1) bits of addr, at most 32, if USER bit 30 is 1, else 0
at       = the first 24 bits of A that go out, mod size: with more than 24 bits the last ones are mode bits, which count for nothing
out      = MOSI_DLEN 9:0 + 1 bits as bytes, rounded down, at most 64, if USER bit 27 is 1, else 0
in       = MISO_DLEN 9:0 + 1 bits as bytes, rounded up, at most 64, if USER bit 28 is 1, else 0
```

With USER bit 25 the data that go out begin at W8, with bit 24 those that come in. Then `out` and `in` are at most 32.

### Conditions

| | |
|---|---|
| C01 | `sr[0]` bit 0 is 0 |
| C02 | the window in the target's memory shows `block(i)` for each `i` |

## 3. F

`D` is the offset, `v` the value.

```text
Z01  reset : mem stays. sr[0] bit 1 := 0. addr, status, w := 0. k1, k0, kc := their tables. autoload, freeze := 0. map := 0x100 for all. V01 for each
A01  an access of a size other than 4, or not aligned, or outside of the windows : return -1
Q01  read SPI1 CMD : 0. A command is over within the write that starts it
Q02  read ADDR, RD_STATUS, W0 to W15 : addr, status, w. A register of a table : its value. INT_RAW, INT_ST : 0
Q03  read ICACHE_SYNC_CTRL : 2. ICACHE_PRELOAD_CTRL : 2. ICACHE_LOCK_CTRL : 4. CACHE_STATE : 1. Each says: done, or idle
Q04  read ICACHE_AUTOLOAD_CTRL : autoload | 8. ICACHE_FREEZE : freeze, and bit 2 as bit 0
Q05  read entry i : map[i]
Q06  read any other place : 0
W01  write ADDR, RD_STATUS, W0 to W15 : all bits
W02  write a register of a table : the bits of the table
W03  write ICACHE_AUTOLOAD_CTRL : autoload := v & 0x77. ICACHE_FREEZE : freeze := v & 3
W04  write entry i : map[i] := v & 0x1ff. V01 if it changed
W05  write any other place : nothing, but CMD
M01  write CMD, the highest of the bits 31:17 that is 1 : it alone counts
M02    31 READ : bytes := mem[addr 23:0 ...] into W0 ..., as many as addr 31:24 says, at most 64
M03    30 WREN : N02.  29 WRDI : N03.  28 RDID : W0 := id, the maker in 7:0, 31:24 0.  27 RDSR : status 7:0 := sr[0], 15:8 := 0
M04    26 WRSR : N07 with 7:0 of status, and 15:8 too if CTRL bit 22 is 1
M05    25 PP : N04 at addr 23:0 with the bytes of W0 ..., as many as addr 31:24 says, at most 64
M06    24 SE : N05 with 4 KiB.  23 BE : N05 with 32 KiB.  22 CE : N06.  21 DP, 20 RES, 19 HPM : nothing
M07    18 USR : with USER bit 31 the chip gets opcode, A and the bytes out. The bytes in come from its answer. Bits of the last byte beyond the
       length are 0. Without bit 31 : nothing goes out, in is FF
M08    17 PE : nothing by itself
N01  the chip answers FF to what it does not know, and to more bytes than an answer has
N02  06 : sr[0] bit 1 := 1
N03  04 : sr[0] bit 1 := 0
N04  02, 32, with the latch : for each byte n mem[page + (at + n) mod 256] &= byte, page = at - at mod 256. Then the latch := 0. V02
N05  20, 52, D8, with the latch : the 4, 32 or 64 KiB around at := FF. Then the latch := 0. V02
N06  60, C7, with the latch : mem := FF. Then the latch := 0. V02
N07  01, with the latch or after 50 : sr[0] := byte 0 without bits 1:0. With a second byte sr[1] := it. 31, 11 : sr[1], sr[2] := byte 0. Then the latch := 0
N08  05, 35, 15 : sr[0], sr[1], sr[2], again and again.  9F : id
N09  03, 0B, 3B, 6B, BB, EB : mem from at, on from the start after the end.  5A : FF, there is no table of parameters.  4B : 0
N10  B9, AB, 66, 99, 50 : nothing. AB with bytes in : id 23:16 - 1
V01  -> the target's memory at window + i * 64 KiB := block(i)
V02  -> the same, only for bytes that changed, for each i that shows them
```

Without the latch N04 to N07 change nothing. 50 sets the latch too, as a latch of its own cannot be seen here.

## 4. Test specifications

### As F says

| | What | Expected |
|---|---|---|
| F01 | reset, all offsets of the four windows, sizes, places outside | the tables, 0, -1 |
| F02 | all bits into each register | the bits of the tables |
| F03 | what start-up code waits for: CMD, SYNC, PRELOAD, LOCK, AUTOLOAD, FREEZE, STATE | done at once |
| F04 | RDID, RDSR, WREN, WRDI by CMD bits and by USR | the same answers |
| F05 | read by CMD bit and by USR with 03, 0B, 3B, BB: 1, 4, 5, 64 bytes, across a page, across the end of the chip | the contents |
| F06 | program with and without the latch, bits from 0 to 1, across a page, 65 bytes asked | only 1 to 0; around within 256 bytes; at most 64 |
| F07 | erase 4, 32, 64 KiB and all, at an address in the middle | FF around it, the rest stays |
| F08 | status registers by 01 with one and two bytes, 31, 11, and WRSR | kept, without bits 1:0 |
| F09 | data in W8 to W15, 12 bits in | the other half stays, bits beyond are 0 |
| F10 | an entry written: a block, another, the same again, none, one beyond the end of the chip | the window; no write for the same again |
| F11 | one block in two entries, then program and erase in it | both change, only at those bytes |
| F12 | an image shorter than the chip, none, one that is too long | FF behind it, FF, not created |
| F13 | an unknown command; USR without a command phase; an address of 28 bits | FF; the first 24 bits count |
| F14 | reset after all this | `mem` stays, the window is empty |

### Goes on the same

Each script and the random runs, restored after each step. A restore writes the window again (C02): the target's memory may have been restored before or after.

### Nothing too much, and broken values

Without any one of the values of X, some run goes on differently. 2000 states with broken values do no harm.

## 5. Comparison with the code

X as in 2. Everything else is P.

### Open

| | Lines | Question and choice |
|---|---|---|
| O1 | Q03, reset | The SVD gives ICACHE_SYNC_CTRL 1 after a reset: an invalidation runs. When it ends is not said. F: at once |
| O2 | M01 | What the chip does with two bits of CMD. F: the highest counts |
| O3 | block | What an entry without a block gives. The chip raises an error interrupt. F: zeros, no interrupt |
| O4 | M02 | A length of 0 in ADDR 31:24. F: nothing |

### Simplifications

- Commands, erasing and programming take no time; the chip is never busy. Suspend and resume are only kept in registers. No interrupts of SPI1 and the cache.
- The cache is not there: every access hits, and nothing is old. Counters, locks, preload, encryption and access rights do nothing.
- A program that forgets to invalidate the cache works here, and not on the chip.
- SPI0 does not have to be set up. The window works with the cache switched off.
- The number of lines (dual, quad), dummy cycles and the clock do not matter.
- Protection bits of the status register are kept and protect nothing.

## 6. The ESP32-S3

Compatible and saved type `espressif,esp32s3-flash`. It has a cache for instructions and one for data. The differences:

- **The table has 512 entries** of 16 bits for a window of 32 MiB, so its window in `reg` has 0x800 bytes. Bit 14: nothing is there; bits 13:0 say which
  64 KiB of the flash. `map` is 0x4000 after a reset. Bit 15 asks for the external RAM, which this part does not have: `block(i)` is zeros.
- **The caches are always done.** Q03: DCACHE_LOCK_CTRL and ICACHE_LOCK_CTRL read 4, DCACHE_SYNC_CTRL 8, ICACHE_SYNC_CTRL 2, DCACHE_OCCUPY_CTRL 2,
  DCACHE_PRELOAD_CTRL and ICACHE_PRELOAD_CTRL 2, CACHE_STATE 0x1001. DCACHE_AUTOLOAD_CTRL and ICACHE_AUTOLOAD_CTRL are in KC and read with bit 3 set.
- **Two freezes**, DCACHE_FREEZE and ICACHE_FREEZE. They are in KC, so `autoload` and `freeze` are not there. Q04 holds for each: bit 2 reads as bit 0. After a
  reset bit 2 is set, until the first write.
- **The tables** are the ones below. What is common to both chips, the commands M01 to M08 and the flash chip N01 to N10, is the same.

Table K1, SPI1:

| | Offset | Bits | Reset | | Offset | Bits | Reset |
|---|---|---|---|---|---|---|---|
| CTRL | 0x8 | 0x1fceff8 | 0x2ca000 | CACHE_FCTRL | 0x3c | 0x1fa | 0x0 |
| CTRL1 | 0xc | 0xfff | 0xffc | FLASH_WAITI_CTRL | 0x98 | 0xffff | 0x14 |
| CTRL2 | 0x10 | 0x80000000 | 0x0 | FLASH_SUS_CMD | 0x9c | 0x3f | 0x0 |
| CLOCK | 0x14 | 0x80ffffff | 0x30103 | FLASH_SUS_CTRL | 0xa0 | 0x1ffff | 0xeaf4 |
| USER | 0x18 | 0xff00f200 | 0x80000000 | SUS_STATUS | 0xa4 | 0x7d | 0x0 |
| USER1 | 0x1c | 0xfc00003f | 0x5c000007 | TIMING_CALI | 0xa8 | 0x1e | 0x0 |
| USER2 | 0x20 | 0xf000ffff | 0x70000000 | DDR | 0xe0 | 0x7f7fcfff | 0x20 |
| MOSI_DLEN | 0x24 | 0x3ff | 0x0 | CLOCK_GATE | 0xe8 | 0x1 | 0x1 |
| MISO_DLEN | 0x28 | 0x3ff | 0x0 | INT_ENA | 0xf0 | 0xf | 0x0 |
| EXT_ADDR | 0x30 | 0xffffffff | 0x0 | DATE | 0x3fc | 0xfffffff | 0x2101040 |
| MISC | 0x34 | 0xe03 | 0x2 | | | | |

Table K0, SPI0:

| | Offset | Bits | Reset | | Offset | Bits | Reset |
|---|---|---|---|---|---|---|---|
| CTRL | 0x8 | 0x1bc63f8 | 0x2c2000 | TIMING_CALI | 0xa8 | 0x1f | 0x0 |
| CTRL1 | 0xc | 0x40000003 | 0x0 | DIN_MODE | 0xac | 0x7ffffff | 0x0 |
| CTRL2 | 0x10 | 0xfe007fff | 0x2c21 | DIN_NUM | 0xb0 | 0x3ffff | 0x0 |
| CLOCK | 0x14 | 0x80ffffff | 0x30103 | DOUT_MODE | 0xb4 | 0x1ff | 0x0 |
| USER | 0x18 | 0x240002c0 | 0x0 | SPI_SMEM_TIMING_CALI | 0xbc | 0x1f | 0x0 |
| USER1 | 0x1c | 0xfc00003f | 0x5c000007 | SPI_SMEM_DIN_MODE | 0xc0 | 0x7ffffff | 0x0 |
| USER2 | 0x20 | 0xf000ffff | 0x70000000 | SPI_SMEM_DIN_NUM | 0xc4 | 0x3ffff | 0x0 |
| RD_STATUS | 0x2c | 0xff0000 | 0x0 | SPI_SMEM_DOUT_MODE | 0xc8 | 0x1ff | 0x0 |
| EXT_ADDR | 0x30 | 0xffffffff | 0x0 | ECC_CTRL | 0xcc | 0x1ff | 0xa |
| MISC | 0x34 | 0x780 | 0x0 | SPI_SMEM_AC | 0xdc | 0x7f01ffff | 0xb084 |
| CACHE_FCTRL | 0x3c | 0x1ff | 0x0 | DDR | 0xe0 | 0x7f7fffff | 0x3020 |
| CACHE_SCTRL | 0x40 | 0xfffcfff | 0x55c070 | SPI_SMEM_DDR | 0xe4 | 0x7f7fffff | 0x3020 |
| SRAM_CMD | 0x44 | 0x7fffff | 0x0 | CLOCK_GATE | 0xe8 | 0x1 | 0x1 |
| SRAM_DRD_CMD | 0x48 | 0xf000ffff | 0x0 | CORE_CLK_SEL | 0xec | 0x3 | 0x0 |
| SRAM_DWR_CMD | 0x4c | 0xf000ffff | 0x0 | INT_ENA | 0xf0 | 0x14 | 0x0 |
| SRAM_CLK | 0x50 | 0x80ffffff | 0x30103 | DATE | 0x3fc | 0xfffffff | 0x2101040 |

Table KC, cache:

| | Offset | Bits | Reset | | Offset | Bits | Reset |
|---|---|---|---|---|---|---|---|
| DCACHE_CTRL | 0x0 | 0x1d | 0x0 | ICACHE_AUTOLOAD_CTRL | 0xa0 | 0x3f7 | 0x8 |
| DCACHE_CTRL1 | 0x4 | 0x3 | 0x3 | ICACHE_AUTOLOAD_SCT0_ADDR | 0xa4 | 0xffffffff | 0x0 |
| DCACHE_TAG_POWER_CTRL | 0x8 | 0x7 | 0x5 | ICACHE_AUTOLOAD_SCT0_SIZE | 0xa8 | 0x7ffffff | 0x0 |
| DCACHE_PRELOCK_CTRL | 0xc | 0x3 | 0x0 | ICACHE_AUTOLOAD_SCT1_ADDR | 0xac | 0xffffffff | 0x0 |
| DCACHE_PRELOCK_SCT0_ADDR | 0x10 | 0xffffffff | 0x0 | ICACHE_AUTOLOAD_SCT1_SIZE | 0xb0 | 0x7ffffff | 0x0 |
| DCACHE_PRELOCK_SCT1_ADDR | 0x14 | 0xffffffff | 0x0 | IBUS_TO_FLASH_START_VADDR | 0xb4 | 0xffffffff | 0x44000000 |
| DCACHE_PRELOCK_SCT_SIZE | 0x18 | 0xffffffff | 0x0 | IBUS_TO_FLASH_END_VADDR | 0xb8 | 0xffffffff | 0x47ffffff |
| DCACHE_LOCK_ADDR | 0x20 | 0xffffffff | 0x0 | DBUS_TO_FLASH_START_VADDR | 0xbc | 0xffffffff | 0x0 |
| DCACHE_LOCK_SIZE | 0x24 | 0xffff | 0x0 | DBUS_TO_FLASH_END_VADDR | 0xc0 | 0xffffffff | 0x0 |
| DCACHE_SYNC_ADDR | 0x2c | 0xffffffff | 0x0 | CACHE_ILG_INT_ENA | 0xdc | 0x1ff | 0x0 |
| DCACHE_SYNC_SIZE | 0x30 | 0x7fffff | 0x0 | CORE0_ACS_CACHE_INT_ENA | 0xe8 | 0x1f | 0x0 |
| DCACHE_OCCUPY_ADDR | 0x38 | 0xffffffff | 0x0 | CORE1_ACS_CACHE_INT_ENA | 0xf4 | 0x1f | 0x0 |
| DCACHE_OCCUPY_SIZE | 0x3c | 0xffff | 0x0 | CACHE_WRAP_AROUND_CTRL | 0x128 | 0x3 | 0x0 |
| DCACHE_PRELOAD_ADDR | 0x44 | 0xffffffff | 0x0 | CACHE_MMU_POWER_CTRL | 0x12c | 0x7 | 0x5 |
| DCACHE_PRELOAD_SIZE | 0x48 | 0xffff | 0x0 | CACHE_ENCRYPT_DECRYPT_RECORD_DISABLE | 0x134 | 0x3 | 0x0 |
| DCACHE_AUTOLOAD_CTRL | 0x4c | 0x3f7 | 0x8 | CACHE_ENCRYPT_DECRYPT_CLK_FORCE_ON | 0x138 | 0x7 | 0x7 |
| DCACHE_AUTOLOAD_SCT0_ADDR | 0x50 | 0xffffffff | 0x0 | CACHE_BRIDGE_ARBITER_CTRL | 0x13c | 0x1 | 0x0 |
| DCACHE_AUTOLOAD_SCT0_SIZE | 0x54 | 0x7ffffff | 0x0 | CACHE_PRELOAD_INT_CTRL | 0x140 | 0x12 | 0x0 |
| DCACHE_AUTOLOAD_SCT1_ADDR | 0x58 | 0xffffffff | 0x0 | CACHE_SYNC_INT_CTRL | 0x144 | 0x12 | 0x0 |
| DCACHE_AUTOLOAD_SCT1_SIZE | 0x5c | 0x7ffffff | 0x0 | CACHE_MMU_OWNER | 0x148 | 0xffffff | 0x0 |
| ICACHE_CTRL | 0x60 | 0xf | 0x0 | CACHE_CONF_MISC | 0x14c | 0x7 | 0x7 |
| ICACHE_CTRL1 | 0x64 | 0x3 | 0x3 | DCACHE_FREEZE | 0x150 | 0x3 | 0x4 |
| ICACHE_TAG_POWER_CTRL | 0x68 | 0x7 | 0x5 | ICACHE_FREEZE | 0x154 | 0x3 | 0x4 |
| ICACHE_PRELOCK_CTRL | 0x6c | 0x3 | 0x0 | ICACHE_ATOMIC_OPERATE_ENA | 0x158 | 0x1 | 0x1 |
| ICACHE_PRELOCK_SCT0_ADDR | 0x70 | 0xffffffff | 0x0 | DCACHE_ATOMIC_OPERATE_ENA | 0x15c | 0x1 | 0x1 |
| ICACHE_PRELOCK_SCT1_ADDR | 0x74 | 0xffffffff | 0x0 | CACHE_REQUEST | 0x160 | 0x1 | 0x0 |
| ICACHE_PRELOCK_SCT_SIZE | 0x78 | 0xffffffff | 0x0 | CLOCK_GATE | 0x164 | 0x1 | 0x1 |
| ICACHE_LOCK_ADDR | 0x80 | 0xffffffff | 0x0 | CACHE_TAG_OBJECT_CTRL | 0x180 | 0x3 | 0x0 |
| ICACHE_LOCK_SIZE | 0x84 | 0xffff | 0x0 | CACHE_TAG_WAY_OBJECT | 0x184 | 0x7 | 0x0 |
| ICACHE_SYNC_ADDR | 0x8c | 0xffffffff | 0x0 | CACHE_VADDR | 0x188 | 0xffffffff | 0x0 |
| ICACHE_SYNC_SIZE | 0x90 | 0x7fffff | 0x0 | CACHE_TAG_CONTENT | 0x18c | 0xffffffff | 0x0 |
| ICACHE_PRELOAD_ADDR | 0x98 | 0xffffffff | 0x0 | DATE | 0x3fc | 0xfffffff | 0x2012310 |
| ICACHE_PRELOAD_SIZE | 0x9c | 0xffff | 0x0 | | | | |

| | Lines | Question and choice |
|---|---|---|
| O5 | CACHE_STATE | The SVD has 12 bits for each cache and does not say what they mean. The mask ROM waits for 1 in each. F: 0x1001 |
| O6 | W04, bit 15 | What an entry for the external RAM shows without one. F: zeros |

The TRM's rule that a program may use the window only while the cache is on does not hold here. The test leaves out the entries of the table all at once;
the ESP32-C3's test, of the same lines of code, does it one by one.
