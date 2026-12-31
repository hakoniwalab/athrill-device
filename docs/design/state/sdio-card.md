# Raspberry Pi Wi-Fi chips on SDIO

Code: `src/models/sdio_card.c`, `brcm_backplane.c`, `brcm_boot.c`, `sdpcm.c`, `bcdc.c`, `brcm_fmac.c`, `brcm_events.c`, `brcm_data.c`,
`virtual_ap.c`. What the chip does is described by the driver-side behaviour that `tests/test_brcm_*.c`, `test_sdio_*.c`, `test_sdpcm.c` and
`test_bcdc.c` check. Tests of the state: `tests/state/sdio_card.c`, with F in `sdio_card_formula.h`.

The layers, from the bus to the network: commands and transfers of bytes; the registers and the RAM of the chip; frames between the driver and
the program of the chip; requests with their answers; the connection to one access point; Ethernet frames.
A real program is not executed. The access point is a part of the chip here. Behind it there can be a cable: a TCP connection of the host.

## 1. Parameters P

| Name | From | Meaning |
|---|---|---|
| `chip` | `athrill,chip` | 43430 by default, or 43455. Other values refuse creation |
| `ssid`, `own` | `athrill,ssid`, `local-mac-address` | the name of the access point, "athrill" without it, and the address of the chip |
| `rate` | the target | clocks in a second |
| `cable` | `DEVICE_CONFIG_WIFI_TCP_PORT` | there is one behind the access point |
| events | SDHCI, runtime | a command, data of a transfer, its end, tick, reset |

| | BCM43430 | CYW43455 |
|---|---|---|
| Chipcommon word 0 | 0x1002a9a6 | 0x15264345 |
| Cores in order, with revisions | 0x800 (40), 0x829 (12), 0x82a (7), 0x80e (23), 0x812 (48) | 0x800 (40), 0x829 (12), 0x83e (7), 0x812 (48) |
| RAM base and size | 0, 512 KiB | 0x198000, 800 KiB |
| CIS card ID | 0xa9a6 | 0x4345 |
| Revision information at +4, +12, +44 | 0xa9a6, 2, 43430 | 0x4345, 6, 0x4345 |
| Version text | BCM43430 | BCM43455 |
| Snapshot version | 1 | 2 |

The access point has channel 6, the address 02:00:00:00:00:06, no encryption, and the rates of 802.11g.

## 2. Hidden state X

### Functions and transfers

| Name | Type | Meaning |
|---|---|---|
| `selected` | bit | by CMD7 |
| `t.fn`, `t.at`, `t.size`, `t.write`, `t.on` | u2, u17, u32, bits | the transfer that a CMD53 began: `size` 0 is none, `on` is an address that goes on |
| `t.moved` | bit | its data are over, only the end is missing |
| `enable`, `ready`, `ints`, `pend` | bits | the registers 2 to 5: functions that are wanted, that work, may interrupt, want to |
| `bus`, `power`, `control` | u8 | the registers 7, 13 and F1 |
| `piece[3]` | u16 | the size of a block |

### The chip

| Name | Type | Meaning |
|---|---|---|
| `ram` | bytes | the length in P |
| `image`, `vars`, `end`, `wrong` | u32, bit | how much of the program was written, where its variables begin and how far they are, a write in between |
| `runs` | bit | the program works |
| `status`, `mask`, `box`, `host` | u32 | the interrupts of the chip, and the mailboxes |
| `window`, `hsi`, `dev`, `mark`, `wake`, `sleep`, `pulls`, `sr`, `pmu` | | registers |
| `bank` | u3 | the selected RAM bank, 0 to 7 or 0 to 3 |
| `pda[8]` | u32 | BCM43430 only |
| `io`, `rst` | u32 | the control and reset of each core in P |
| `vector` | u32 | CYW43455 only, the word at address 0 |
| `control_index`, `chip_control[8]` | u3, u32 | CYW43455 only, the selected chip control word and all eight words |

### Frames

| Name | Type | Meaning |
|---|---|---|
| `q` | up to 4 | frames for the driver. Of the first one only what was not read |
| `at` | u32 | how much of the first was read |
| `in` | bytes | a frame of the driver that is not complete |
| `rx`, `tx`, `limit` | u8 | the next number to the driver, from it, and the first that it may not send |
| `synced` | bit | the numbers of the driver are looked at |

### Network

| Name | Type | Meaning |
|---|---|---|
| `up`, `clm` | bit | the interface is on, the table of channels is there |
| `loading`, `clm_size`, `clm_id` | bit, u32, u16 | a table that is not complete |
| `scan` | | on, its number, the ms until the access point is found (0: not any more) and until the end, stopped, begun and when |
| `told` | up to 4 | events that the driver has to be told: type, status, reason, link |
| `joined`, `allowed` | bit | |
| `sent`, `sent_bytes` | u32, u64 | frames since then |
| `set[16]` | u32 | settings that are given back, and of which `auth`, `wsec`, `wpa` and `allmulti` do something |
| `ie` | bit | the driver wants encryption |
| `mac`, `events`, `country`, `multi`, `prefer` | bytes | |

### The cable

| Name | Type | Meaning |
|---|---|---|
| `look` | clock | the next look at it. 0 without one |

### Conditions

| | |
|---|---|
| C01 | `at` is 0 without a frame, and less than the size of the first one |
| C02 | function 2 works only if it is wanted |
| C03 | the image ends before the variables |
| C04 | a program works only with the processor out of reset and, on CR4, out of halt |
| C05 | the driver may send at most 4 frames |
| C06 | a connection needs the interface |
| C07 | `look` is 0 without a cable |
| C08 | the list of groups fits into its place |

### Worked out

The processor runs when bit 0 of `rst[2]` is clear. On CR4, bit 5 of `io[2]` must also be clear.
The running condition is separate from `runs`, which says that the program passed the download checks.

The interrupt line. The place in the ring of the frames: a restore begins at 0. The frames that came from the cable are counted for
`sta_info`, but they are 0 without a cable, and with one a restore ends the connection (R01).

### What F needs in addition

With a cable: the frames that wait in it. They are the host's.

## 3. F

`T` is the clock, `le` a number with the lowest byte first. *Tell e* appends to `told`. *Push* is S01.

```text
Z01  reset, CMD0, bit 3 of register 6 : all of X := 0, but power := 1, io[] := 1. The RAM too. Then Z02, I02
Z02  the program begins anew : nothing in q and in, rx = tx := 0, limit := 4, no synced, network := 0, mac := own
C01  each command but CMD52 ends a transfer
C02  CMD3 : 0x00010500. CMD5 : 0x20FF8000, and bit 31 if it gives a voltage
C03  CMD7 : selected := the address is 1. If not, no answer
C04  CMD52 : a byte of a function, B01 to B12. Written without bit 27 : the answer is the byte itself. Not selected : only register 6
C05  CMD53, but nothing to move, or over the end of the function's addresses : 0x100. No such function : 0x200. Not ready or selected : 0x800
C06  else t := what it says. 0 bytes are 512, blocks have piece[fn] bytes
T01  data of another size or direction, or for the second time : -1
T02  function 2, read : S04
T03  function 2, written : S09 to S12
T04  the others : a byte at a time, B01 to B12. The first error ends it. Then, as after T02 and T03, moved, I03
T05  the end : no transfer. -1 if nothing was moved
I01  while the program runs : pend := 2 if any of status and mask, else 0
I02  the line := ints bit 0, and any of ints and pend. -> SDHCI
I03  ready := enable, function 2 only while the program runs. Then I01, I02
I04  if function 2 changed : Z02. On : host := 0x00040008, status bit 7 := 1. Off : status, pend := 0
B01  function 0, register 2 : enable := v and 6, I03
B02  4 : ints := v and 7, I02
B03  6, v is 0 to 2 : 2 is B09 and B10. A transfer of that function ends
B04  read 0 to 1F : 22 02 enable ready ints pend 0 bus 02, 13 : power, the rest 0
B05  10, 11 of each function : piece, at most 32, 64, 512
B06  the information about the chip from 1000 on : read only, with the card ID in P
B07  function 1 up to FFFF : the chip's address window + 14:0, P01 to P13
B08  1000A to 1000C : window 31:15
B09  1000D bit 1 : in := nothing
B10  1000D bit 0 : if a part of the first frame was read, S02. Then S03
B11  10019, 1001A : the bytes in in. 1001B, 1001C : those left of a frame that was begun
B12  the other registers. 1000E : the clocks asked for are there. 1001F : bit 0 gives 3
P01  the RAM. Written while processor 2 is stopped : P02 to P04 with offsets from the base in P
P02  no vars, at image : image + 1
P03  no vars, above image : vars = end := the address, then P04
P04  at end : end + 1. Everywhere else : wrong
P05  stopped to running : runs if not wrong, at least 4 bytes of image, and variables up to the end of RAM with a correct size.
     On CR4 the vector must match the first word of the image. With room for them, 64 bytes after the aligned image
     are cleared but for a 3, and the last word of RAM is their backplane address
P06  status : write 1 to clear
P07  the mailbox to the chip : bit 1 clears status bit 7. It reads 0
P08  io[] and rst[] of a core
P09  running to stopped : no program, image, vars, end, wrong, status := 0
P10  BCM43430 : pda[bank]
P11  bank, 0 to 7 on BCM43430, 0 to 3 on CR4 at offset 40
P12  a register that keeps what is written. On CR4 this includes the vector at 0 and chip control at 650 and 654
P13  constants in P. CR4 offset 04 gives 4 banks of type A and 0 of type B. Offset 44 gives 24 for each bank
S01  push : 12 bytes with the size and its complement, rx, the channel, limit, then the data. rx + 1, limit := tx + 4
S02  the first frame is gone
S03  a frame left, and somebody waits for room (a scan, told, or a cable at 3 frames) : look := 0, a tick
S04  read : the next bytes of the first frame, then zeros. At its end S02. Then S03
S05  after an Ethernet frame of the driver : limit := tx + 4 in the last frame that it has not begun to read
S06  without one, and at most 2 are left : push an empty frame
S07  the connection ends : Ethernet frames in q that were not begun are dropped, later ones get smaller numbers
S08  an Ethernet frame while joined, with 14 to 1518 bytes : sent, sent_bytes, -> cable
S09  written bytes are collected until a frame is complete
S10  a size under 12 or over 8204, or a wrong complement : in := nothing, -1
S11  a frame with a wrong number, a channel over 2, or without permission : -1
S12  else tx := its number + 1. Channel 2 : S08, then S05 or S06. Channel 0 : M01 to M13. Another frame can follow at once or at a word
M01  a request of less than 16 bytes : -1
M02  a request : command, size, flags with its number, data
M03  -> push the answer, with the error, and without data if there is one or if it was a setting
M04  1 : 2. Command 98 gives the revision information in P
M05  a setting is asked for : set[i]
M06  is set, with 4 bytes, and not over its limit : set[i]
M07  262 and 263 : a name with a zero, then the value
M08  what this chip does not do is always 0, and may be set to 0
M09  bw_cap : 1. Only 2, 1 may be set
M10  an unknown name : -23
M11  chanspecs : the channels 1 to 11
M12  while joined : the rate, the address, the name, the signal and all about the network. Else -17
M13  another command : -23
V01  mcast_list : a number and as many addresses
V02  a list of bytes is kept, and given back
V03  a table of channels : its first part. loading, clm_size := 0
V04  each part, with the next number, and at most 1 MB in all : added. The last one : clm
V05  a wrong part : no clm, not loading, not up, J01
V06  event_msgs : those that are not given are 0
V07  sta_info : the counters
V08  assoc_info, assoc_req_ies, assoc_resp_ies, wme_ac_sta : only while joined
V09  clmver : with clm. ver gives the version text in P
V10  chanspec : 6 while joined, else 1
V11  escan 3 with the number of the scan : it stops
V12  no time is given for a channel : what was set, or 40 ms, 110 ms if it only listens
V13  escan 1 : a scan over the channels given, or 1 to 11
V14  wpaie : ie
V15  2, 3 : up. Off is J01, and a scan stops
V16  50 with channel -1 : a scan stops
J01  leave : told := nothing
J02  if joined : not any more. Tell 11 with the reason, tell 16 without link
J03  26, join : during a scan, with something in told, or joined : -16
J04  not this access point : tell 0 with status 3
J05  with encryption : tell 3 with status 1, reason 13, tell 0 with status 1
J06  else joined, the counters 0. Tell 3, 7, 16 with link, 0
J07  121, 122 : allowed
D01  the driver did not ask for this event : it is left out
D02  3 frames in q : the event waits
D03  push it on channel 1, as an Ethernet frame of its own kind
D04  from the cable, not joined, under 14 or over 1518 bytes, or not for this station : lost
D05  else push it on channel 2
K01  tick : the events of told, one after the other
K02  a scan begins with the first tick after it was asked for
K03  its time is over : tell 69 with the access point (status 8), then with the end (0, or 4 if it was stopped)
K04  a cable, and less than 3 frames in q : up to 256 frames of it, each 100 us
K05  something was pushed : status bit 6 := 1, I01, I02
R01  a restore, with a cable and joined : J02 with reason 3, then S07
```

On CR4, the driver halts with IOCTL 0x23 or 0x03, RESET 1, IOCTL 0x23, RESET 0 and IOCTL 0x21.
It resets D11, writes the image and variables, reads them back and copies the first word to address 0.
It starts with IOCTL 0x23, RESET 1, IOCTL 0x03, RESET 0 and IOCTL 0x01. The second reset
preserves the download because the processor is already stopped. Chipcommon 0x650 selects one
of eight words at 0x654. All start at zero, including bit 2 of word 3 for save and restore support.

## 4. Test specifications

### As F says

| | What |
|---|---|
| F01 | the commands, the registers of function 0, wrong accesses |
| F02 | transfers: bytes, blocks, one address, wrong ones, one that ends itself |
| F03, F12 | each register of the chip, all banks and cores |
| F04, F12 | a program that is too short, has a hole, was written twice, and one that starts |
| F05 | frames in pieces, wrong ones, a full queue |
| F06 | scans: found, not found, by name, stopped in both ways |
| F07 | connections: before the interface is on, another name, with encryption, one that works, the driver's end |
| F08, F13 | all settings, and events that nobody asked for |
| F09 | frames of the cable, those that are not for this station, a full queue |
| F10 | R01, and a new connection |
| F11 | a frame that was read in part |
| F14 | a table of more than a megabyte |
| F15 | CYW43455 identification, banks, chip control, download, vector, start, revision and stop |
| F16 | the list of groups, written without a connection and used in the next one. The harm of a list that is too long shows here |

### Goes on the same

Each script and the random runs, restored after each step and at these moments. F09, F10, F14 and F16 only at the moments.

| | |
|---|---|
| S01, S02 | a transfer without its data, and without its end |
| S03 | a part of a frame has come |
| S04 | some frames wait, the first was read in part |
| S05, S06 | a scan, before and after the access point was found |
| S07 | several events wait |
| S08 | connected |
| S09, S12 | a part of the table has come |
| S10 | a part of the program was written |
| S11 | connected with a cable, and frames wait: R01 |
| S13 | CR4 halted with two bytes of the image |
| S14 | CR4 halted after the download and before the vector |
| S15 | CR4 running |

### Nothing too much, and broken values

T1 to T4 include both chips. The backplane and boot tests also check both ends of CR4 RAM, a wrong vector, bad NVRAM and a second download.
Without any one of the values of X some run goes on differently. 2000 states with broken values do no harm.

## 5. Comparison with the code

`SdioCard`, `BrcmBackplane`, `BrcmBoot`, `Sdpcm`, `BrcmFmac`, `BrcmScan`, `BrcmEvent`: as in section 2, with longer names.

Not saved: the chip and the access point (P), `unknown`, `clm_failed` (which notes were made, so that they can come again), `roam_trigger`, `roam_delta` (nobody
asks for them).

### Decisions

| | |
|---|---|
| E1 | With a cable the other end has not lived through the same time, so its connections cannot go on. A save tells that there is one. After a restore the driver is told that the connection to the access point ended. It connects again by itself, as after a real interruption (below) |
| E2 | Without a cable nothing outside is there, and everything goes on as if nothing had happened |
| E3 | The CYW43455 core revisions and RAM size in P are assumed. Chipcommon word 0 is the one that Linux 6.18.65 read on a Raspberry Pi 5 Model B Rev 1.0. Four banks of 200 KiB give 800 KiB. |
| E4 | The saved values of the BCM43430 stay as they are. With the CYW43455 those of the CR4 and its RAM take the place of the SOCRAM's, and a snapshot of the other chip is refused by their names. |

Raspberry Pi OS with NetworkManager after such a restore, in the time of the guest: `wlan0` is disconnected at once. It scans and is connected again
after 1.7 s, DHCP gives the same address, and 1 s later a ping gets its answer. What the guest had open to the outside, as TCP connections, is not
known to the other end any more and ends as after any interruption.

### Existing bugs

| | |
|---|---|
| N1 | `vndr_ie` is refused, so the first scan of Linux after a disconnection fails. The next one, 1 s later, works. X no |
