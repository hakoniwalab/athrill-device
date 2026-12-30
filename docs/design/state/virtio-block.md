# virtio disk

Code: `src/models/virtio_block.c`, `virtio_mmio.c`, `disk_changes.c`. Document: VIRTIO 1.2 of OASIS, sections 2.7 (split queues), 4.2 (registers) and
5.2 (the disk). Tests: `tests/state/virtio_block.c`, `virtio_formula.h`, `tests/test_virtio_block.c`.

The driver writes requests into its own memory and notifies the queue. The disk does all of them within this write, so it has no time. The lines V
are for every virtio device. The network card uses them too.

## 1. Parameters P

| Name | From | Meaning |
|---|---|---|
| `base` | `reg` | a window of 0x200 bytes |
| `offered` | the device | its features. The disk: VERSION_1 (32), FLUSH (9), and RO (5) with `read-only` |
| `name` | `athrill,disk` | the image is `DEVICE_CONFIG_DISK_<name>`, of `N` sectors |
| events | CPU | read, write, reset |

The queues are in the memory of the guest, which the snapshot has as memory.

## 2. Hidden state X

| Name | Type | Meaning |
|---|---|---|
| `fsel`, `gsel`, `qsel` | u32 | which half of the features, and which queue, the registers show |
| `wanted` | u64 | the features that the driver accepted |
| `bits` | u32 | reasons of the interrupt |
| `status` | u32 | as the driver wrote it, with NEEDS_RESET (64) |
| `generation` | u32 | of the configuration. The disk's never changes |
| `high` | bit | the interrupt line |
| `q` | for each queue | |
| `q.num`, `q.ready` | u32, bit | its size, and that it is used |
| `q.desc`, `q.driver`, `q.device` | u64 | where its three parts are |
| `q.next`, `q.used` | u16 | the next index of the driver's ring, and that of the device's |
| `disk` | | what the program has written, by units of 4 KB: see [SD card](sd-card.md) |

### Conditions

| | |
|---|---|
| C01 | `high` exactly if `bits` is not 0 |
| C02 | a queue that is ready has a size of 1 to 256 |
| C03 | `next` = `used` : each request is answered in the write that notifies |

## 3. F

`at` is the offset, `z` the size of the access, `v` the value, `q` the queue `qsel` if it is there.

```text
V01  reset : V12, generation := 0, and the line is told
V02  at is over 0x1FF or no multiple of z, or z is not 4 below 0x100, or over 4 : return -1
V03  read : 000 "virt", 004 2, 008 the kind of device, 00C "ATHR", 010 offered >> 32 fsel (0 if fsel > 1), 034 256 for a q, 044 q.ready, 060 bits, 070 status, 0FC generation. Others 0
V06  read from 100 on : the bytes of the configuration
V07  write 014, 024, 030 : fsel, gsel, qsel
V08  write 020 : the half gsel of wanted. Nothing if gsel > 1
V09  write 038 : q.num. 080 and 084, 090 and 094, 0A0 and 0A4 : the halves of q.desc, q.driver, q.device
V10  write 044 : q.next, q.used := 0. q.ready := v is 1 and q.num a power of 2 up to 256
V11  write 050 : the device does what is in queue v, if it is there
V12  write 0 to 070 : all queues, fsel, gsel, qsel, wanted, bits, status := 0. The line
V13  write 064 : bits := bits without v. The line
V14  high := bits is not 0. -> the line if it changed
V16  write another v to 070 : status := v 7:0, without bit 3 if wanted has more than offered or not VERSION_1. NEEDS_RESET stays
V17  the next chain : none if the index at q.driver + 2 is q.next. Else its first descriptor is at q.driver + 4 + 2 (q.next modulo q.num)
V18  the device cannot go on : NEEDS_RESET, bits 1 := 1, the line. It works while status has bit 2 and not NEEDS_RESET
V19  a chain : descriptors of 16 bytes by their next, below q.num, at most q.num, none indirect
V20  a chain goes back : its first descriptor and the bytes written, at q.device + 4 + 8 (q.used modulo q.num). q.next, q.used += 1, -> q.used. Unless the driver's flags have bit 0, bits 0 := 1 and the line
B01  notified, but it does not work or q is not ready : nothing
B02  a part of q would go over the end of all addresses : V18
B03  else one chain after the other, until there is none
B04  more than q.num of them, one out of the memory or a wrong one : V18
R01  a chain : what is written comes last, its last byte is for the answer. No other flags
R02  first 16 bytes are read : type, 4 bytes of nothing, sector
R03  the type and the direction of the rest fit : IN and ID write only, OUT reads only
X01  type 0, IN : -> the sectors
X02  the answer is 1 : not whole sectors, none, not all within N, or OUT for a disk that is read only
X03  type 1, OUT : disk := the bytes
X04  type 4, FLUSH : nothing. A run without snapshots waits for the file
X05  type 8, ID : -> name, 20 bytes
X06  no room for it : the answer is 1
X07  another type : the answer is 2
C01  the configuration of the disk : N as 8 bytes, else 0
```

Each write below 0x100 ends the CPU's batch.

## 4. Test specifications

### As F says

| | What | Expected |
|---|---|---|
| F01 | the registers, wrong accesses | V02 to V06 |
| F02 | features: without VERSION_1, too many, right | FEATURES_OK stays or not |
| F03 | a sector is read | its bytes, the answer, the interrupt |
| F04 | written and read back, in chains of several forms, over the end of the ring | the same bytes, no interrupt as the driver wishes |
| F05 | outside, half a sector, nothing, unknown, no room for the name | an answer with an error, and it goes on |
| F06 | a write to a disk that is read only | the answer is 1 |
| F07 | fourteen wrong chains | it needs a reset, and works after it |
| F08 | queues at wrong addresses | the same |
| F09 | not ready, sizes that are not allowed | nothing |

### Goes on the same

Each script and the random runs, restored after each step and at these moments. The test keeps the guest's memory and the image.

| | |
|---|---|
| S01 | the features are not agreed yet |
| S02 | a queue has a size but is not ready |
| S03 | requests wait for the notification |
| S04 | an interrupt was not acknowledged, and the ring has gone round |
| S05 | it needs a reset |

### Nothing too much, and broken values

Without any one of the values of X but `generation`, some run goes on differently. 2000 states with broken values do no harm.

## 5. Comparison with the code

`VirtioMmio`: X `irq_level`, `device_features_sel`, `driver_features_sel`, `driver_features`, `queue_sel`, `interrupts`, `status`, `generation`.
`VirtioQueue`: `num`, `ready`, `desc`, `driver`, `device`, `next`, `used`.

### Existing bugs

| | Code | F | What a program sees | X may change |
|---|---|---|---|---|
| N1 | `write_queue` | V09 | The size of a queue can be written while it is ready, which a driver must not do. The disk looks at it again. The network card does not: a size of 0 is a division by 0 there, a large one a long loop. Not in the tests | no |

## 6. Decisions

In a run with snapshots the image is only read, as that of the SD card. What the program writes is in the snapshot. The image has to be the same file
at the restore. In other runs the disk writes into the image, as before.
