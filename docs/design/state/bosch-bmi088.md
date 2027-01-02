# Bosch BMI088

Two chips in one: an accelerometer, A (`bosch,bmi088-accel`), and a gyroscope, G (`bosch,bmi088-gyro`). Each has its own select line on SPI, registers, FIFO and interrupt pin, and is a node of its own.
Code in `src/models/bosch_bmi088_accel.c` and `bosch_bmi088_gyro.c`, which hold the tables of chapter 3, and in `athrill_imu_impl.h`, which does what the tables say and has no number of this chip.
Tests in `tests/test_bosch_bmi088.c` (this chip), `tests/imu/` (what the tables say) and `tests/test_athrill_imu_common.c` (the shared code with a chip that does not exist).
The filter is the one of all IMUs, [imu-filter.md](imu-filter.md).

Sources are the data sheet (BST-BMI088-DS000-19, revision 1.9), the register names of Bosch's BMI08x Sensor API (`bmi08_defs.h`, BSD-3-Clause) and PX4's driver (`bosch/bmi088`, BSD-3-Clause).
What they leave open is in chapter 4. What is left out is in chapter 5. Registers and their values are hexadecimal.

## 1. Connections P

| Name | From | Meaning |
|---|---|---|
| P01 pin | `int-gpios` 0 | INT1 of A, INT3 of G. Required |
| P02 values | `value-source` | acceleration in m/s2, angular velocity in rad/s, both forward, right and down, and temperature in degrees, at a time or only the latest. All 0 without it |
| P03 mounting | `athrill,mount-rotation` | the axes of the chip on the board |
| P04 ideal | `athrill,ideal-filters` | no filter |
| P05 clock | the board | hz, clocks of the target in a second |

## 2. Hidden state X

| Name | Type | Meaning |
|---|---|---|
| `regs` | 12 (A) or 9 (G) bytes | the registers that keep a value, in the order of chapter 3 |
| `error` | bool, A | ACC_CONF was given a value that cannot be |
| `next` | u64 | the clock of the next sample. 0: the chip does not measure |
| `count`, `frames` | u32, 6 bytes each | the samples in the FIFO, the oldest first |
| `lost` | u8 | A: samples that did not fit, at most FF. G: 1 if there was one |
| `phase` | 0 to 2 | of the transaction: 0 the command comes, 1 the dummy byte of a read of A, 2 data |
| `reading`, `address` | bool, 0 to 7F | of the transaction |
| `spi` | bool, A | the chip has seen its select line go up, and listens to SPI |
| `pos` | u8 | the next byte of the piece of FIFO_DATA that is being read |
| `ended` | 0 to 2, A | in this transaction 1: the FIFO became empty, 2: and that was said |
| `taken`, `shown` | bool, 11 (A) or 6 (G) bytes | `taken`: the transaction has read one of DATA, SENSORTIME and TEMP. Their bytes: x, y, z, and of A time and TEMP |
| `told` | u64 | the sample period in ns that the source was told last |
| `line` | bool | the level of the pin |
| `filter` | filter | X of [imu-filter.md](imu-filter.md) |

| Condition | |
|---|---|
| C01 | measures: A with PWR_CTRL 4 and PWR_CONF 0. G with LPM1 0. `next` is 0 exactly while it does not |
| C02 | stores: A with FIFO_CONFIG_1 bit 6. G with FIFO_CONFIG_1 not 0 |
| C03 | the FIFO has room for 146 samples (A), 100 (G with 40), 99 (G with 80 or 0). Full: A with FIFO_CONFIG_0 bit 0 and G with 40 stop, the others drop the oldest |
| C04 | step = hz / rate clocks, rounded down, at least 1. Rate of A: 12.5 Hz x 2^(ACC_CONF bits 0 to 3 - 5). Rate of G, by BANDWIDTH bits 0 to 2: 2000 2000 1000 400 200 100 200 100 Hz |
| C05 | a transaction reads the FIFO while `phase` is 2, `reading` is set and `address` is that of FIFO_DATA |
| C06 | refused in an image: bits that the table does not keep, settings that W04 refuses, `next` against C01, more samples than C03, `lost` above 1 (G), `phase` 1 without `reading` or with G, `taken` except in a read in `phase` 2, `pos` or `ended` not 0 except with C05, `pos` that is not inside its piece, `ended` not 0 with samples left, `error`, `ended` or not `spi` with G |

## 3. Behaviour F

**A**, in the order of `regs`

| Register | At | After a reset | Keeps |
|---|---|---|---|
| ACC_CONF | 40 | A8 | all. Bits 4 to 7 must be 8, 9 or A, bits 0 to 3 must be 5 to C |
| ACC_RANGE | 41 | 01 | bits 0, 1 |
| FIFO_DOWNS | 45 | 80 | bit 7 |
| FIFO_WTM | 46, 47 | 00, 02 | bits 0 to 7, bits 0 to 4 |
| FIFO_CONFIG_0, 1 | 48, 49 | 02, 10 | bits 0, 1. Bits 4, 6 |
| INT1_IO_CONF, INT2_IO_CONF | 53, 54 | 00, 00 | bits 1 (active high), 2 (open drain), 3 (output) |
| INT1_INT2_MAP_DATA | 58 | 00 | bit 1, the watermark on INT1 |
| ACC_PWR_CONF, ACC_PWR_CTRL | 7C, 7D | 03, 00 | bits 0, 1. Bit 2 |

| Read only, and commands of A | At | |
|---|---|---|
| ACC_CHIP_ID | 00 | 1E |
| ACC_ERR_REG | 02 | 04 if `error` |
| ACC_STATUS, ACC_INT_STAT_1 | 03, 1D | bit 7 while it measures. Bit 4 of ACC_STATUS is always 1 |
| DATA, SENSORTIME, TEMP | 12 to 17, 18 to 1A, 22 and 23 | `shown`, V01 |
| FIFO_LENGTH_0, 1 | 24, 25 | 7 x `count`, the low byte first. 00 and 80 if `count` is 0 |
| FIFO_DATA | 26 | L01 |
| ACC_SOFTRESET | 7E | B6 is Z02, B0 is N01. Reads 0 |

**G**, in the order of `regs`

| Register | At | After a reset | Keeps |
|---|---|---|---|
| GYRO_RANGE | 0F | 00 | bits 0 to 2, at most 4 |
| GYRO_BANDWIDTH | 10 | 80 | bits 0 to 2. Bit 7 is always 1, and writing it has no effect |
| GYRO_LPM1 | 11 | 00 | bit 7, suspended |
| GYRO_INT_CTRL | 15 | 00 | bit 6, the FIFO interrupt |
| INT3_INT4_IO_CONF | 16 | 0F | bits 0 (INT3 active high), 1, 2, 3 |
| INT3_INT4_IO_MAP | 18 | 00 | bit 2, the FIFO interrupt on INT3 |
| FIFO_WM_ENABLE | 1E | 08 | bits 3, 7 (the watermark) |
| FIFO_CONFIG_0 | 3D | 00 | bits 0 to 6, the watermark in samples |
| FIFO_CONFIG_1 | 3E | 00 | bits 6, 7. Not both |

| Read only, and commands of G | At | |
|---|---|---|
| GYRO_CHIP_ID | 00 | 0F |
| DATA | 02 to 07 | `shown`, V01 |
| GYRO_INT_STAT_1 | 0A | bit 7 while it measures, bit 4 while `count` is at least L05 and it stores |
| FIFO_STATUS | 0E | `count`, and bit 7 if `lost` |
| GYRO_SELF_TEST | 3C | 10 |
| FIFO_DATA | 3F | L02 |
| GYRO_SOFTRESET | 14 | B6 is Z02. Other values have no effect and are said on stderr. Reads 0 |

Other addresses read as 0.

```text
Z01  reset of the machine : `phase`, `reading`, `address`, `pos`, `ended`, `taken`, `shown`, `told`, `spi` := 0 (`spi` := 1 for G).  Z02.  The pin is told its level in any case
Z02  reset by software, at once : every register := its value after a reset, `error` := 0, N01, N02

T01  the chip is selected or let go : a piece of G that is read in part is gone with its sample, L03.  `phase`, `reading`, `address`, `pos`, `ended`, `taken`, `shown` := 0.
     If it was let go : `spi` := 1.  Then I01, and a tick is asked for if the pin can become active
T02  `phase` 0 : N03 up to now.  `reading` := bit 7, `address` := bits 0 to 6.  `phase` := 1 for a read of A, else 2.  Answers 0
T03  `phase` 1 : `phase` := 2.  Answers 0
T04  `phase` 2 : the register at `address` is read or written, then `address` := `address` + 1 of 128, but that of FIFO_DATA stays.  A write answers 0
T05  while `spi` is 0 : every byte answers FF and has no effect
T06  after each byte : I01

W01  before each write : N03 up to now
W02  bits that the register does not keep are dropped, and said on stderr
W03  GYRO_BANDWIDTH : bit 7 stays 1
W04  a value that the tables do not allow : said on stderr, the register stays.  For ACC_CONF : `error` := 1 as well
W05  another value than before in ACC_CONF, ACC_PWR_CONF, ACC_PWR_CTRL, GYRO_BANDWIDTH or GYRO_LPM1 : N02
W06  FIFO_CONFIG_0 or FIFO_CONFIG_1 of G, with any value it allows : N01
W07  what is read only or not there : a value that is not 0 is said on stderr.  Nothing changes
W08  after a write, if it stores and measures, and 1e9 / rate, in ns, is not `told` : the source is told, and `told` := it

N01  the FIFO is emptied : `count`, `lost` := 0
N02  a new start : `next` := now + step, or 0 if it does not measure.  The filter starts at now with step and V03
N03  the samples up to now, those at `next`, `next` + step and so on : if it stores, each goes into the FIFO with V02 of its own time, as C03 says.
     `next` := the first that is later than now.  `lost` := 1 (G), or + 1 for each that did not fit or was dropped, at most FF (A)

L01  a byte of FIFO_DATA of A, byte `pos` of a piece.  The piece is the first of these that fits
       `lost` is not 0   : 40, `lost`.  At its end `lost` := 0
       `count` is not 0  : 84 and the 6 bytes of the oldest sample.  At its end L03, and if `count` is 0 now, `ended` := 1 and the time of V01 is taken into `shown`
       `ended` is 1      : 44 and the 3 bytes of that time.  At its end `ended` := 2
       else              : 80, 00
L02  a byte of FIFO_DATA of G : byte `pos` of the oldest sample.  At its end L03.  0 if `count` is 0
L03  the oldest sample goes.    L04  after the last byte of a piece `pos` := 0, else `pos` + 1.  At the FIFO of G it stays 0 while that is empty

V01  the first read of DATA, SENSORTIME or TEMP in a transaction takes all of them : x, y, z (A and G) := V02 at `next` - step,
     time := the lowest 24 bits of now x 25600 / hz, rounded down, TEMP := (temperature at `next` - step - 23) x 8, rounded, within -1023 to 1023, in bits 5 to 15 of two bytes, the high one first.
     While it does not measure : x, y, z := 0, TEMP := 80, 00
V02  a sample at a time : the acceleration (A) or angular velocity (G) of the source, filtered except with `ideal`, turned into the axes of the chip, then (x, -y, -z).
     A : x 32768 / (1.5 x 2^(ACC_RANGE + 1)) for each g of 9.80665 m/s2.  G : x 16.384 x 2^GYRO_RANGE for each degree/s.
     Rounded, half away from 0, within 16 bits, the lowest if it is not a number.  The low byte first
V03  the filter : second order.  G, by GYRO_BANDWIDTH bits 0 to 2 : 532 230 116 47 23 12 64 32 Hz.  A, by ACC_CONF bits 0 to 3 from 5 to C :
       A normal  5 10 20 40 80 145 230 280 Hz.    9 OSR2  2 5 9 19 38 75 140 234 Hz.    8 OSR4  1 3 5 10 20 40 80 145 Hz

L05  the FIFO interrupt needs : A  FIFO_WTM / 7 samples, rounded up.  G  FIFO_CONFIG_0 with FIFO_WM_ENABLE bit 7, else as many as there is room for.  At least 1
I01  the pin : active if it stores, INT1_IO_CONF bit 3 and INT1_INT2_MAP_DATA bit 1 (A) or GYRO_INT_CTRL bit 6 and INT3_INT4_IO_MAP bit 2 (G) are set, `count` after N03 would be at least L05,
     and A is not reading the FIFO (C05). Also while it does not measure.  Active high with bit 1 of INT1_IO_CONF or bit 0 of INT3_INT4_IO_CONF, else active low.  A change is told at once
I02  tick : I01.  It takes no samples.  The next event is the sample that makes the pin active.
     There is none if the pin is active, if C03 has no room for L05 samples, and while A reads the FIFO (C05)
B01  restore : X.  What the filter works with follows from `regs`
```

## 4. What the sources leave open

| | Open point | Choice |
|---|---|---|
| U1 | Samples that come during a transaction | They are seen from the next one on. So a FIFO never changes under its reader |
| U2 | The pin as a pulse or a level | A level: active while there is enough, as the data sheet says of A. A stays quiet while its FIFO is read, as it says too. So a driver that leaves enough for the next interrupt gets a new edge |
| U3 | The watermark of G: 4.9.4.4 says reached, 5.5.15 says exceeded | Reached |
| U4 | A watermark of 0 | As 1 |
| U5 | The FIFO of G when it is empty | 0 |
| U6 | What a write of several bytes does | The address goes on, as in a read |
| U7 | The reset values that the two tables of the data sheet give differently: 1E and 3E of G | 08 and 00 |
| U8 | The data ready bits | They stay while it measures. The chip takes them away when the data is read, or after a while |
| U9 | The first transaction of A after power on | The data sheet says that the answer is invalid. It is FF, and a write is lost |
| U10 | The data of a chip that does not measure | 0. G keeps the last one |
| U11 | An open drain | As push-pull |
| U12 | The ranges of G | Of the data sheet: 3 is 250, 4 is 125 degree/s. PX4's header has 4 and 5, which it does not use |

## 5. Left out

Settings that ask for these are refused and said on stderr.

| | |
|---|---|
| INT2 and INT4, the data ready and FIFO full interrupts of A, the data ready interrupt of G | PX4 uses the watermark on INT1 and INT3 |
| FIFO_DOWNS above 0, tags and pins as inputs, self tests, deep suspend | no driver here uses them |
| the frames for a new setting and a dropped sample in the FIFO of A | PX4 sets the chip before it empties the FIFO |
| the time a reset and a start take, 1.28 s from one temperature to the next, and the lower bandwidths of the z axis of A | the effect is at once |
| I2C | the board has SPI |
