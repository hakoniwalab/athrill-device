# Bosch BMP388

A pressure and temperature chip on I2C (`bosch,bmp388`): registers, measurements that take time, raw values that a driver turns into pressure with 14 coefficients.
Code in `src/models/bosch_bmp388.c`.

The source is PX4's driver (`bmp388.cpp`, `bmp388.h`, `bmp388_i2c.cpp`, BSD-3-Clause), whose formulas come from Bosch's BMP3 Sensor API (BSD-3-Clause), as it says itself.
The data sheet was not used. What the driver leaves open is in chapter 4. What is left out is in chapter 5.

## 1. Connections P

| Name | From | Meaning |
|---|---|---|
| P01 chip | `reg` | its address. 0x76 and 0x77 are usual. The model takes what the board says |
| P02 values | `value-source` | pressure in hPa and temperature in degrees. Without it, or if it has none to give: 1013.25 hPa, 20 degrees |
| P03 calls | the I2C controller | start, write a byte, read a byte and stop, or whole messages. Both do the same |

## 2. Hidden state X

| Name | Type | Meaning |
|---|---|---|
| `regs` | 3 bytes | POWER, TIMES, RATE |
| `pointer` | u8 | the register of the next byte |
| `address_next` | bool | the next byte of a write is a register address |
| `ready` | u8 | bit 5: a pressure was not read yet. Bit 6: a temperature was not read yet |
| `error` | u8 | bit 1: an unknown command. Bit 2: settings that cannot be |
| `shown` | 6 bytes | the registers DATA: 3 bytes of raw pressure, 3 of raw temperature, the lowest first |
| `measuring` | bool | a measurement runs |
| `ready_at` | u64, only if `measuring` | when it is over, in clocks of the target |
| `measured` | 6 bytes, only if `measuring` | what a single measurement will show |

| Condition | |
|---|---|
| C01 | refused in an image: bits that the table does not keep, flags other than these four, `measuring` with MODE 0, or with MODE 3 and RATE above 17 |
| C02 | MODE 0 sleeps, 1 and 2 measure once, 3 measures again and again |
| C03 | a measurement takes 900 us, and 2000 us x 2^n more for the pressure if it is on, and for the temperature if it is on, with its n of TIMES |
| C04 | the time from one measurement to the next is 5000 us x 2^RATE. Both times are in whole clocks of the target, rounded down |

## 3. Behaviour F

| Register | At | After a reset | |
|---|---|---|---|
| ID, REVISION | 0x00, 0x01 | 0x50, 0x01 | read only |
| ERROR | 0x02 | 0 | `error`. Reading it clears it |
| STATUS | 0x03 | 0x10 | `ready`, and bit 4, which is always 1: a command can be given |
| DATA | 0x04 to 0x09 | 0 | `shown`, read only |
| POWER | 0x1b | 0 | keeps bit 0 pressure on, bit 1 temperature on, MODE bits 4 and 5 |
| TIMES | 0x1c | 0 | keeps bits 0 to 2 for the pressure, 3 to 5 for the temperature |
| RATE | 0x1d | 0 | keeps bits 0 to 4 |
| FILTER | 0x1f | 0 | bits 1 to 3 cannot be set (U5) |
| CHECKSUM | 0x30 | 0xbc | read only |
| COEFFICIENTS | 0x31 to 0x45 | below | read only |
| COMMAND | 0x7e | 0 | 0xb6 is a restart |

| t1 | t2 | t3 | p1 | p2 | p3 | p4 | p5 | p6 | p7 | p8 | p9 | p10 | p11 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 27000 | 18000 | -5 | 26384 | 15484 | 12 | 3 | 1500 | 12000 | 9 | -4 | 400 | 7 | 2 |
| u16 | u16 | s8 | s16 | s16 | s8 | s8 | u16 | u16 | s8 | s8 | s16 | s8 | s8 |

They follow each other in this order, the lowest byte first. They were chosen for this model and are not those of any real chip.
The checksum is a CRC-8 over the 21 bytes, highest bit first, polynomial 0x1d, from 0xff, all bits turned over at the end.

```text
Z01  reset : the three registers, `ready`, `error`, `shown` and `measuring` := 0, `pointer` := 0, `address_next` := 0
S01  start : `address_next` := 1 for a write, 0 for a read.  It always answers
W01  a byte of a write : with `address_next` it is the `pointer`, else it is stored in the register at `pointer`.  Then `address_next` changes.
     So a write is a list of pairs, each with its own address
R01  a byte of a read : the register at `pointer`, and `pointer` := `pointer` + 1, from 0xff on to 0.  An address without a register gives 0
M01  before a byte is stored or read : if `measuring` and `ready_at` is not later than now, E01
K01  store POWER : keep the bits, then B01.  TIMES and RATE : keep the bits, and B01 if MODE is 3.  FILTER : 0 changes nothing
K02  COMMAND : 0xb6 does Z01 for everything except `pointer` and `address_next`.  Any other value : error bit 1 := 1
K03  what cannot be set, and stores to what is read only or not there : a line on stderr, and nothing changes
B01  `measuring` := 0.  With MODE 0 nothing else.  If one of the two n of TIMES is above 5, or MODE is 3 and RATE is above 17 or C03 is longer than C04 : error bit 2 := 1.
     Else `measured` := V01, `ready_at` := now + C03, `measuring` := 1
E01  with MODE 3 : `ready_at` := the first `ready_at` + k x C04 that is later than now, `measured` := V01.   Else `measuring` := 0 and MODE := 0.
     Then, if the pressure is on, its 3 bytes of `shown` := those of `measured` and ready bit 5 := 1.  The same for the temperature and bit 6
D01  reading a byte of the raw pressure clears ready bit 5, of the raw temperature bit 6
V01  take the values of P02 once, the temperature not below -40 and not above 85 degrees.  raw temperature := the lowest of 0 to 0xffffff for which T(raw) is at least the temperature x 65536, rounded.
     raw pressure := the lowest one for which P(raw) is at least the pressure in 1/100 Pa, rounded, with t := T(raw temperature).  0xffffff if there is none
I01  no tick is needed.  What is over is found at the next access
B02  restore : X
```

With whole numbers, where every division drops what is left over, towards 0:

```text
T(r) : d := r - 256 t1.   ( t2 d 2^18 + t3 d^2 ) / 2^32                               in 1/65536 degrees
P(r) : t2 := t t.   t3 := ((t2 / 64) t) / 256
       offset := p5 2^47 + p6 t 2^22 + p7 t2 16 + (p8 t3) / 32
       slope  := (p1 - 2^14) 2^46 + (p2 - 2^14) t 2^21 + p3 t2 4 + (p4 t3) / 32
       square := ((((p10 t + p9 2^16) r) / 2^13) r) / 2^9
       cube   := (((p11 r^2) / 2^16) r) / 2^7
       ((offset / 4 + (slope / 2^24) r + square + cube) / 2^20) 25 / 2^20             in 1/100 Pa
```

In P, t, t2 and t3 are numbers of the formula and not the coefficients of the temperature.
So a driver with the formulas of its source gets back what went in, to 1/100 Pa and 1/100 degree, for 300 to 1100 hPa.

## 4. What the sources leave open

| | Open point | Choice |
|---|---|---|
| U1 | When the ready bits go to 0 | When a byte of that value is read |
| U2 | What a write of several bytes does | Pairs of address and value. PX4 only writes one pair |
| U3 | When settings are looked at | When POWER is written, and with MODE 3 also when TIMES or RATE are |
| U4 | Time steps above RATE 3 | The four that PX4 names double from step to step, so the others do as well. 17 is the highest |
| U5 | The filter | Not modelled. Asking for it is said on stderr, and PX4 asks for none |
| U6 | The real time of a measurement against the longest one | The usual one of the driver's table. PX4 waits for the longest |
| U7 | When the value is taken | At the start of a single measurement. With MODE 3, when the end of one is noticed |
| U8 | MODE 2 | As 1 |
| U9 | Values outside what a chip can measure | The temperature is held at -40 or 85 degrees, the raw pressure at its lowest or highest value |

## 5. Left out

| | |
|---|---|
| SPI, the FIFO, the interrupt pin and its settings, the sensor time | no driver here uses them. The registers read as 0, and a write is said on stderr |
| the noise of the chip | it comes from the source of the values. PX4 does not use a barometer whose value never changes |
