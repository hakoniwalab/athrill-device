# SD memory card

Code: `src/models/sdcard_card.c` and `sdcard.c`. The same card is used below every SD controller: AM1808, STM32, BCM2835 and
BCM2711.

**The present code is the specification. It is looked at again when a driver and the card do not fit together.** This is an exception for the
SD card only. It was not compared with the SD specification. The sources are the code, our requirements ADV-SD-001 to 004,
the AM1808's manual for the controller, and the systems that run with the card. Numbers below have the prefix `ADV-SDCARD-`.

**No clock appears in F.** The card answers at once. When something happens is up to its controller.

## 1. Parameters P

| Name | From | Meaning |
|---|---|---|
| `base` | `DEVICE_CONFIG_SDCARD_IMAGE`, or its older name | the image file that the machine was started with; its contents do not change during a run |
| `size` | `base` | its length, down to a multiple of 512 KiB |
| `present` | `base` | there is a usable image |
| events | controller | `command(index, argument)`, `read(n)`, `write(bytes)`, `done` |

## 2. Hidden state X

| Name | Type | Range | Meaning |
|---|---|---|---|
| `state` | u8 | IDLE 0, READY 1, IDENT 2, STBY 3, TRAN 4, DATA 5, RCV 6 | as in R1, CURRENT_STATE |
| `app` | bool | | the next command is an application command (after CMD55) |
| `high_speed` | bool | | chosen with CMD6. It changes no time, but CMD6 tells it |
| `rca` | u16 | 0 or 0x1234 | relative address, given by CMD3 |
| `payload` | bytes | at most 64 | what is left of a register that a command sends (SCR, SD status, switch status) |
| `offset` | u64 | | next byte of a block transfer |
| `multi` | bool | | the block transfer goes on until CMD12 |
| `written` | blocks | each with its number, below `size` | **the contents that were written since the start from `base`**, also if they are the same as before |

`disk[i]`, the byte that a program sees at `i`, is worked out: that of `written` if its block is there, else that of `base`.

### Conditions

| | |
|---|---|
| C01 | not `present`: all of X as after power-on, `written = {}` |
| C02 | `payload`, `offset` and `multi` are saved in every state. One would expect them to matter only in DATA and RCV, but because of N7 and N3 an old value can be seen later |
| C03 | `offset` may be any byte, as a controller can move less than a block at a time |
| C04 | `written` is in the order of the block numbers, without doubles |
| C05 | `base` is the same file as when saving: the SHA-256 is equal |

### Worked out, never saved

```text
R1        = state << 9 | READY_FOR_DATA | APP_CMD for A01 to A05         state before the command
CID, OCR  = constants;   CSD = from size
SCR, SDS  = constants, 8 and 64 bytes
switch(a) = 64 bytes from the argument a and high_speed after the command
```

## 3. F

Each command gives `-> response(kind, value, data direction)`. Not `present`: no response, nothing changes.

```text
Command index, argument a
A01  55                : app := 1;  R1
A02  app, index not 55 : app := 0, and the lines A03 to A06
A03  ACMD41            : OCR, "ready";  IDLE : state := READY
A04  ACMD6, 23, 42     : R1
A05  ACMD51, ACMD13    : R1, data to the host;  payload := SCR or SDS;  state := DATA;  multi := 0
A06  other             : an ordinary command, go on at C01

C01  0      : state := IDLE;  app := 0;  high_speed := 0;  no response
C02  2      : R2 with CID;  state := IDENT
C03  3      : rca := 0x1234;  R6 = rca << 16 | state << 9 | READY_FOR_DATA;  state := STBY
C04  6      : a bit 31 and the function 0 or 1 : high_speed := the function
C05           R1, data to the host;  payload := switch(a);  state := DATA;  multi := 0
C06  7      : a >> 16 = rca : R1;  state := TRAN
C07           otherwise    : no response;  state := STBY
C08  8      : R7 = a & 0xFFF
C09  9      : R2 with CSD
C10  12     : R1;  state := TRAN
C11  13, 16 : R1
C12  17, 18 : R1, data to the host;    offset := a * 512;  payload := [];  multi := (18);  state := DATA
C13  24, 25 : R1, data from the host;  offset := a * 512;  payload := [];  multi := (25);  state := RCV
C14  other  : no response, nothing changes

Data, n bytes
D01  read, payload != [] : -> the first n of payload, zeros after its end;  payload := the rest;  offset stays
D02  read, else          : -> disk[offset .. offset + n), zeros from size on;  offset := offset + n
D03  write               : disk[offset .. offset + n) := the bytes, as far as below size;  offset := offset + n
D04                        every block touched is in written from now on
D05  the host cannot read or write base : a warning, and it goes on as if (see N6). No state can be saved from then on
D06  done                : not multi : state := TRAN

Z01  machine reset : as at power-on, but written stays: a card does not forget
```

## 4. Saving the difference only

`base` is a parameter and only `written` is state, so a snapshot has the blocks written since the start, and the name and
SHA-256 of `base`. The size follows from what the program wrote, not from the size of the card.

How it is done (`src/models/disk_changes.c`, which knows nothing of SD):

| | |
|---|---|
| **`base` must not change** | in a run with snapshots the image is only read. Replacing or changing it from outside meanwhile refuses the next snapshot |
| which blocks were written | one bit for each unit, set in D04. D03 is the only place that writes |
| the unit | 4096 bytes: 256 KiB of marks for a card of 8 GiB. The first write into a unit copies the rest of it from `base` |
| marks after a restore | the units in the file. Without them a second snapshot would lose the first one's blocks |
| where the units are | in a file of the run's own directory, one for each machine |

The mark costs one bit operation for each write of the controller, and nothing for an instruction.

Three ways to keep `base`:

| | Way | For | Against |
|---|---|---|---|
| **a** | The image is opened read-only. Written units go to a temporary file beside it, and reading looks at the mark first | works on every file system; a restore puts the snapshot's units into the same place and copies no image | what was written does not reach the image |
| b | A copy at the start (a clone on APFS, Btrfs, XFS) and writing into the copy | the card's reads and writes stay as they are | ext4 and NTFS have no clones: a full copy at each start |
| c | Writing into the image, and keeping the old contents of a unit before its first write | normal runs keep their meaning | two files belong together, and an abort between them destroys `base` |

Decided: **a**, only when a snapshot can be taken or was restored. All other runs write into the image as before, so
ADV-SDMMC-B006 (the contents persist through the image) stays true for them.

The SHA-256 of `base` reads the whole file once. How long that takes is not measured.

## 5. Test specifications

### 1. As F says

| Test | Lines | Stimulus | Expected |
|---|---|---|---|
| F01 | C01-C03, C06, C08, C09, A01-A03 | the usual start: 0, 8, 55, 41, 2, 3, 9, 7 | types and fields as in ADV-SD-001.T1. State in 3: IDENT, then 13 tells TRAN |
| F02 | A02, A06 | 55, 13; then 55, 17 | SD status; for 17 an ordinary read whose R1 has no APP_CMD |
| F03 | C10, C12, C13, D02, D03, D06 | 24 then 17; 25 with two blocks, 12, then 18 with two and 12 | the same bytes in order. R1 of 12: RCV, then DATA |
| F04 | A04, A05, C04, C05, D01 | 55 before each of 51, 13, 6; then 6 without 55: asks, sets high speed, asks again with 0xF | constants, R1; the last tells high speed |
| F05 | C07, C11, C14 | 7 with another address, 5, 1, 16 | no response and STBY; none; none; R1 |
| F06 | D02, D03 | the last block, and one beyond `size` | the block; zeros, and nothing written |
| F07 | D04 | write blocks 3 and 9, and the last one with the bytes that it had | the three are in `written` (units 0, 1 and the last); the file of `base` is byte for byte as before |
| F08 | Z01 | reset after F07 | IDLE, and the blocks are still there |

### 2. Goes on the same: the moments

| Test | Moment | What has to follow |
|---|---|---|
| S01 | between 55 and 41 | OCR, not silence |
| S02 | 25: one block is done, half of the next is written | the rest lands behind it, and both blocks are whole |
| S03 | 18 after the first block | the second block, then 12 answers with DATA |
| S04 | half of the switch status is read | the other half |
| S05 | 24 answered, no data yet | the block is written once |
| S06 | blocks written, then 0 and a new start | the new contents |
| S07 | save, restore, write another block, save, restore | the blocks of **both** runs; `base` is unchanged |
| S08 | restore with another image, or `base` missing | refused, with its name |
| S09 | two runs from one snapshot | neither sees what the other wrote |

S02 and S04 need a controller that moves less than a block at a time, as the AM1808's does. S08 is in `tests/test_disk_changes.c`, the
others are in `tests/state/sd_card.c`.

### 3. Nothing too much: leave one out

| Left out | At | What differs |
|---|---|---|
| `state` | S03 | R1 of 12 |
| `app` | S01 | no response to 41 |
| `high_speed` | F04 before the third question | the switch status |
| `rca` | after 3, before 7 | no response to 7 |
| `payload` | S04, with image bytes that are not 0 | the second half |
| `offset` | S02 | the data land in block 0 |
| `multi` | S03, between the read and `done` | 12 tells TRAN |
| `written`: `count`, `unit`, `data` | S06 | the old contents, or the new ones at another place |

## 6. Comparison with the code

`SdcardType` (`sdcard_card.h`), `SdCardModel` (`sdcard.c`) and `DiskChanges` (`disk_changes.c`). The line numbers in this document are
those of `sdcard_card.c` before `disk_changes.c` was added.

| Member | Class | |
|---|---|---|
| `state`, `app_cmd`, `high_speed`, `rca`, `offset`, `multi` | X | the same |
| `reg`, `reg_len`, `reg_pos` | X | together `payload`. What was sent already is not state |
| `changes` | X | `written`: its count, and the number and data of each unit in their order |
| `fd` | P | the open image of a run without snapshots, which has no state to save |
| `size` | P | from the image at each reset (`sdcard_card.c:79`) |
| `target_ops`, `target` | P | |

### Was missing in F after the first draft

| Line | What the code told |
|---|---|
| A02, A06 | an unknown application command is taken as an ordinary one, and then without APP_CMD (`:247-253`) |
| D01 | zeros after the end of a register (`:321`) |
| C02 | `offset` stays from the last block transfer (`:333, 346`). The first draft saved it during a transfer only |

### Checked by running

`tests/state/sd_card.c`: F01 to F08 with their expected values, and 12 random runs of 120 events, with two sizes of image and without
one. The runs are below no host: the test gives commands, reads and writes itself. They are runs with snapshots.

| Test | Result |
|---|---|
| 1. next X, answers, data | equal in all, with the code's way in N8 |
| 2. saved and put into a new model | equal in all, the contents too. The new model gets a fresh `base` and only `written`. S01 to S07 were all met |
| `base` | byte for byte as before at the end of every run |
| S09 | three cards from one state, each written differently: none sees the others' data |
| D05 | the program goes on, and saving is refused from then on |
| a run without snapshots | F01 to F08: the same answers, and what was written is in the image |
| 3. one member left out | each of the 12 members of the code makes runs differ, `high_speed` in the fewest: 3 of 22 |
| conditions on what is saved | C01, C02, C04 and C05 always hold, but C01 for the values that N8 moves |
| 4. broken values | 2000, 1256 of them accepted: no harm. Needed: `reg_pos` and `reg_pos + reg_len` (else reads outside `reg`), and one check each of `count`, of the unit's number, and of their order (else accesses outside the marks). The size of the image is compared to notice another card |
| the test itself | six mistakes put into the code were all found: no marks after a restore, the rest of a unit not copied, no mark for the same bytes, a failed read forgotten, units saved from the image, a reset that forgets |

Earlier runs had the card below the BCM2711's host as described in [its specification](bcm2711-emmc2.md). N1, N2 and N7 below were
seen in them.

### Existing bugs: the code differs from F

| | Code | F and its source | Seen by the program |
|---|---|---|---|
| N8 | `read`, `write` and `transfer_done` without a card change `offset` and `state` (`sdcard.c`, `sdcard_card.c:318-350`) | C01: without a card X stays as after power-on | nothing: a host gives data only after a command was answered. It breaks a condition of X only |

### Decided: as the code

The code is the specification, see section 7. The third column is another possible way. It has no source, so it is not a requirement.

| | Code | Another way | Seen by the program |
|---|---|---|---|
| N1 | CMD0 does not clear `rca` (`:255-259`) | after CMD0 the address is 0 again | the old address works before CMD3 |
| N2 | CMD7 with address 0 before CMD3 selects the card, as 0 = `rca` (`:273-277`) | address 0 deselects all cards | a response and TRAN from IDLE |
| N3 | A command is obeyed in every state, as a read in IDLE (`:254-311`) | it is illegal and gets no response | a driver's mistake is not seen |
| N4 | An address beyond the end is accepted and the data are lost (`:327, 340`) | R1 has OUT_OF_RANGE | writing seems to work |
| N5 | The SD status always tells a 4-bit bus (`:228-231`), and ACMD6 is not kept | it tells the width in use | the status only |
| N6 | If the host cannot write the image, a line is printed and the program goes on (`:342-344`) | nothing is said | lost data without an error |
| N7 | After a register was read to its end, `read` goes on in the image at the old `offset` (`:318-333`), as D02 says | nothing more to send | On the AM1808, whose controller calls the card directly in pieces of 32 or 64 bytes (`am1808_mmc.c:224-267`): a block length above that of the register returns bytes of the image. Not through `protocol_sd.c`, which allows one read for each command. **It also makes X larger:** without it, `offset` would matter only during a transfer |

## 7. Decisions

What was considered where F could have been written in another way. A line changes only together with F.

| | Considered | Decided, and why | Issue |
|---|---|---|---|
| N1 to N7 | another way, or as the code | **as the code.** The SD specification is not used, and memory is not a source. The drivers below work with the card as it is | #274 |
| N7 | `offset` in X only during a transfer, or always | always. The code uses the old value, and a restored machine has to go on as the saved one | #274 |
| N8 | X without a card: always as after power-on, or whatever the calls left | as after power-on | #274 |
| 4 | ways a, b and c of section 4, and what `base` is: the image that the run writes into, or one that does not change | **a**: one that does not change, if a snapshot is used. Else there is no difference to save. It needs no file system with clones, and a restore copies no image. | #271 |

### When this is looked at again

Only when a driver and the card do not fit together. Then the case becomes an issue, F and X are corrected first, and the code after them.

### Drivers that ran with the card

Only what was run and written down is listed.

| Driver | Controller | What went through | Record |
|---|---|---|---|
| EV3RT (HRP3) | AM1808 MMC/SD | start of the card, and reading until the FAT file system was mounted. No record of a write | its console, with a card and without |
| Linux, Raspberry Pi OS bookworm and trixie | BCM2835 SDHOST | first start with growth of the file system, login, reboot, power off. `fstrim` ends without an error | #247, #257, hakoniwalab/athrill-target-armv8a#30 and #47 |
| Linux, Raspberry Pi OS bookworm and trixie | BCM2711 EMMC2, with ADMA | first start, login over ssh, power off | #267, hakoniwalab/athrill-target-armv8a#47 |
| NuttX, in PX4 v1.17.0 | STM32F7 SDMMC (Pixhawk 4) | mount, parameters and flight log written. The image is the same in each run | #69, #124 |
| NuttX, in PX4 v1.17.0 | STM32H7 SDMMC (Pixhawk 6C) | as above | #103, #105 |
| ChibiOS, in ArduCopter V4.7.2 | STM32H7 SDMMC (Pixhawk 6C) | mount at the start, with reads. After it the parameters were set and it flew. What it wrote to the card is not recorded | #110 |

The PX4 and ArduPilot runs on the Pixhawk 6X are not listed, as no record speaks of its card.

One difference between a driver and the card was found so far: the card told of an erase that it does not have, and Linux tried it. It was
corrected in #257. The differences of #103 and #110 were in the controller and the board, not in the card.

### What a correction adds to X

The state is saved as the model has it today. When one of these points is corrected, the values are added and the version of the part's saved
state goes up. A file with the older version is refused: the new values cannot be worked out from it.

| | Would be added | Why not now |
|---|---|---|
| N3, N4, N6 | marks of errors that stay until the program has read them | no source says that they are needed |
| N5 | the width of the bus | as above |

N1, N2 and N8 add no value. N7 can only make X smaller.
