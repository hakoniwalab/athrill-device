# SHA accelerator of the ESP32-C3 and ESP32-S3

Code: `src/models/esp32c3_sha.c`. Manual: "ESP32-C3 Technical Reference Manual" 1.4 (TRM), chapter 21; the algorithms: FIPS PUB 180-4. Reset values: Espressif's
`esp32c3.svd`. Tests: `tests/state/esp32c3_sha.c`, `tests/test_esp32c3_sha.c`.
For the ESP32-S3: its TRM 1.8, chapter 18, `esp32s3.svd`, `tests/state/esp32s3_sha.c`. [Section 6](#6-the-esp32-s3) has what is different.

It takes a block of 64 bytes and a hash so far, and gives the next hash. Padding is the program's work. There is no time in this part: T is not used.

## 1. Parameters P

| Name | From | Meaning |
|---|---|---|
| `base` | `reg` | a window of 0x100 bytes or more |
| events | CPU | read, write, reset |

## 2. Hidden state X

| Name | Type | Meaning |
|---|---|---|
| `mode` | u3 | 0 SHA-1, 1 SHA-224, 2 SHA-256 |
| `blocks` | u6 | DMA_BLOCK_NUM |
| `ena` | bit | IRQ_ENA |
| `date` | u30 | DATE |
| `h` | 8 u32 | H_0 to H_7, the hash |
| `m` | 16 u32 | M_0 to M_15, the block |

Bytes are in the order of the message: bits 7:0 of M_0 are its first byte, and bits 7:0 of H_0 the first byte of the hash. The words of FIPS PUB 180-4 are
the other way round: `W(x)` is x with its four bytes in reverse.

### Worked out

```text
init(mode)    = the H(0) of the algorithm: 5 words of SHA-1, 8 of SHA-224 or SHA-256
next(mode, g) = the hash that FIPS PUB 180-4 6.1.2 or 6.2.2 gives for the block W(m[0..15]) and the hash g
```

## 3. F

`D` is the offset, `v` the value.

```text
Z01  reset : X := 0, but date := 0x20200616
A01  an access of a size other than 4, or not aligned, or outside of the window : return -1
Q01  read MODE, DMA_BLOCK_NUM, IRQ_ENA, DATE, 0x40 + 4 * i (i < 8), 0x80 + 4 * i (i < 16) : mode, blocks, ena, date, h[i], m[i]
Q02  read BUSY and any other place : 0. A block is done within the write that starts it
W01  write one of the places of Q01 : its bits
W02  write START with bit 0, mode < 3 : g := init(mode). H01
W03  write CONTINUE with bit 0, mode < 3 : g := W(h[0..7]). H01
W04  write DMA_START or DMA_CONTINUE with bit 0 : nothing, but once in a run a line in the log says that there is no DMA here
W05  write any other place : nothing. So do START and CONTINUE with mode 3 or more
H01  h[i] := W(next(mode, g)[i]) for the words the algorithm has: 5 for SHA-1, 8 else. The others stay
```

## 4. Test specifications

| | What | Expected |
|---|---|---|
| F01 | reset, all offsets, sizes, places outside | X as in Z01, -1 |
| F02 | all bits into each register | the bits of X |
| F03 | the examples of FIPS 180: "abc", the empty message, 56 bytes in two blocks, one million times "a", for each algorithm | the known hashes |
| F04 | two messages in turn, with `h` read and written back | both hashes |
| F05 | mode 3 to 7, START with 0 | nothing |
| F06 | the message block after a hash | it is still there |
| F07 | DMA | nothing in X, one line in the log |

Goes on the same, nothing too much, and broken values: as in [the README](README.md).

## 5. Comparison with the code

X as in 2. That DMA was told of is not saved: after a restore it may be told once more.

### Open

| | Lines | Question and choice |
|---|---|---|
| O1 | H01 | H_7 after SHA-224: the TRM says that the hash has 7 words, not what is in the eighth. F: the eighth word of the calculation, which the next block needs |

### Simplifications

- A block takes no time. No interrupt, as only DMA raises it.
- The working mode with DMA is not there. HMAC and RSA_DS do not use this part.

## 6. The ESP32-S3

Compatible and saved type `espressif,esp32s3-sha`. The differences:

- **More words:** H_0 to H_15 from 0x40 and M_0 to M_31 from 0x80, for the algorithms with blocks of 128 bytes. SHA-1, SHA-224 and SHA-256 use the first
  8 and 16, as above.
- **Two registers more:** `t_string` (T_STRING, 0x04, u32) and `t_length` (T_LENGTH, 0x08, u6). They only keep what is written.
- **SHA-384, SHA-512, SHA-512/224, SHA-512/256 and SHA-512/t are not there.** MODE 3 to 7 is W05, and once in a run a line in the log says so.
- `date` is 0x20190402 after a reset.
