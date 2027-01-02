/*
 * TI INA228 I2C power monitor.
 * SPDX-License-Identifier: MIT
 *
 * The first access after a conversion samples the inputs once, even if
 * several cycles elapsed. Averaging affects timing only. Energy, charge,
 * limit alerts and shunt temperature compensation are outside the model.
 */
#include "models.h"
#include "battery_source.h"

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum {
	CONFIG, ADC_CONFIG, SHUNT_CAL, SHUNT_TEMPCO,
	VSHUNT, VBUS, DIETEMP, CURRENT, POWER, ENERGY, CHARGE, DIAG_ALRT,
	SOVL, SUVL, BOVL, BUVL, TEMP_LIMIT, PWR_LIMIT,
	MANUFACTURER_ID = 0x3e, DEVICE_ID = 0x3f
};

enum {
	RST = 0x8000, RSTACC = 0x4000, ADCRANGE = 0x10,
	CONTINUOUS = 0x8000, MEASURE_TEMP = 0x4000, MEASURE_SHUNT = 0x2000,
	MEASURE_BUS = 0x1000, INPUTS = 0x7000,
	MATHOF = 0x200, CNVRF = 0x02, MEMSTAT = 0x01,
	MAX_CODE = 524287, MIN_CODE = -524288
};

typedef enum {
	IDLE, POINTER, HIGH_BYTE, LOW_BYTE, READING
} Phase;

typedef struct {
	const AthrillDeviceNode *node;
	const AthrillDeviceTargetOps *target_ops;
	void *target;
	BatterySource battery;
	uint32 shunt_uohm;
	sint32 temperature_mc;

	uint32 reg[DEVICE_ID + 1];
	uint64 frequency;
	std_bool running;
	uint64 started;
	uint64 delay;
	uint64 period;		/* of ADC_CONFIG, 0 if it is beyond the clock range */
	uint64 completed;

	uint32 phase;		/* Phase */
	uint8 pointer;
	uint8 high;
	uint8 remaining;
	uint64 snapshot;
} Ina228;

/* [ADV-CHIP-INA228-004] */
static sint32 validate(const AthrillDeviceNode *node, char *error, uint32 error_size)
{
	uint32 address;
	if (node->ops->get_u32(node->context, "reg", 0U, &address) != 0 ||
	    address < 0x40U || address > 0x4fU) {
		(void)snprintf(error, error_size, "reg-must-be-0x40-to-0x4f");
		return -1;
	}
	return 0;
}

static sint32 invalid_property(const AthrillDeviceNode *node, const char *name)
{
	fprintf(stderr, "%s: missing or invalid %s\n", node->path, name);
	return -1;
}

static sint32 read_inputs(Ina228 *chip)
{
	const AthrillDeviceNode *node = chip->node;
	const char *shunt = "shunt-resistor-micro-ohms";
	const char *temp = "athrill,temperature-millicelsius";
	uint32 value = 25000U;

	if (!battery_source_read_cell(node, shunt, &chip->shunt_uohm, TRUE) ||
	    chip->shunt_uohm == 0U || chip->shunt_uohm > 1000000U) {
		return invalid_property(node, shunt);
	}
	if (battery_source_read(&chip->battery, node, TRUE) != 0) {
		return -1;
	}
	if (!battery_source_read_cell(node, temp, &value, FALSE)) {
		return invalid_property(node, temp);
	}
	chip->temperature_mc = (sint32)value;
	if (chip->temperature_mc < -40000 || chip->temperature_mc > 125000) {
		return invalid_property(node, temp);
	}
	return 0;
}

/* [ADV-CHIP-INA228-004] */
static sint32 connect_model(void *instance, const AthrillDeviceConnectArgs *args)
{
	Ina228 *chip = instance;
	return battery_source_connect(&chip->battery, chip->node, args);
}

/* [ADV-CHIP-INA228-002] Round the magnitude before restoring the sign.
 * The numerator is a current times a resistance in picovolts. */
static sint32 shunt_code(const Ina228 *chip, int64_t current_ua)
{
	int64_t pv = current_ua * chip->shunt_uohm;
	int64_t magnitude = pv < 0 ? -pv : pv;
	uint32 step = (chip->reg[CONFIG] & ADCRANGE) ? 78125U : 312500U;
	int64_t code = (magnitude + step / 2U) / step;
	if (pv < 0) {
		return code > -MIN_CODE ? MIN_CODE : (sint32)-code;
	}
	return code > MAX_CODE ? MAX_CODE : (sint32)code;
}

static sint32 current_code(Ina228 *chip, sint32 shunt)
{
	uint32 cal = chip->reg[SHUNT_CAL];
	if (cal == 0U) {
		return 0;
	}
	int64_t code = (int64_t)shunt * 4096 / cal;
	if (code < MIN_CODE || code > MAX_CODE) {
		chip->reg[DIAG_ALRT] |= MATHOF;
		return code < MIN_CODE ? MIN_CODE : MAX_CODE;
	}
	return (sint32)code;
}

static uint32 bus_code(int64_t bus_uv)
{
	if (bus_uv <= 0) {
		return 0U;
	}
	int64_t code = (bus_uv * 16 + 1562) / 3125;
	return code > MAX_CODE ? MAX_CODE : (uint32)code;
}

static uint32 temperature_code(sint32 mc)
{
	sint32 scaled = mc * 16;
	return (uint16)((scaled + (scaled < 0 ? -62 : 62)) / 125);
}

static uint32 pack_signed(sint32 code)
{
	return ((uint32)code & 0xfffffU) << 4;
}

/* [ADV-CHIP-INA228-002] [ADV-CHIP-INA228-003] */
static void sample(Ina228 *chip)
{
	uint32 mode = chip->reg[ADC_CONFIG];
	int64_t bus_uv;
	int64_t current_ua;
	battery_source_sample(&chip->battery, &bus_uv, &current_ua);
	if (mode & MEASURE_TEMP) {
		chip->reg[DIETEMP] = temperature_code(chip->temperature_mc);
	}
	if (mode & MEASURE_SHUNT) {
		sint32 shunt = shunt_code(chip, current_ua);
		chip->reg[VSHUNT] = pack_signed(shunt);
		chip->reg[CURRENT] = pack_signed(current_code(chip, shunt));
	}
	if (mode & MEASURE_BUS) {
		uint32 bus = bus_code(bus_uv);
		uint32 current = chip->reg[CURRENT] >> 4;
		if (current > MAX_CODE) {
			current = 0x100000U - current;
		}
		if (chip->reg[SHUNT_CAL] == 0U) {
			current = 0U;	/* 7.3.2: no power without a calibration */
		}
		chip->reg[VBUS] = bus << 4;
		chip->reg[POWER] = (uint32)((uint64)current * bus / 16384U);
	}
	chip->reg[DIAG_ALRT] |= CNVRF;
}

/* [ADV-CHIP-INA228-003] The fractional product fits even for the
 * longest cycle. A duration beyond the clock range cannot complete. */
static uint64 clocks(uint64 frequency, uint64 us)
{
	uint64 whole = frequency / 1000000U;
	uint64 fraction = (frequency % 1000000U * us + 999999U) / 1000000U;
	if (us != 0U && whole > (UINT64_MAX - fraction) / us) {
		return 0U;
	}
	return whole * us + fraction;
}

static uint64 cycle_us(uint32 adc)
{
	static const uint32 times[] = { 50, 84, 150, 280, 540, 1052, 2074, 4120 };
	static const uint32 averages[] = { 1, 4, 16, 64, 128, 256, 512, 1024 };
	uint32 us = 0U;
	if (adc & MEASURE_BUS) {
		us += times[(adc >> 9) & 7U];
	}
	if (adc & MEASURE_SHUNT) {
		us += times[(adc >> 6) & 7U];
	}
	if (adc & MEASURE_TEMP) {
		us += times[(adc >> 3) & 7U];
	}
	return us * averages[adc & 7U];
}

static void start_conversions(Ina228 *chip, uint64 now)
{
	uint32 adc = chip->reg[ADC_CONFIG];
	chip->running = FALSE;
	if (!(adc & INPUTS)) {
		return;
	}
	chip->reg[DIAG_ALRT] &= ~(CNVRF | MATHOF);
	chip->started = now;
	chip->completed = 0U;
	chip->delay = clocks(chip->frequency, (chip->reg[CONFIG] >> 6) * 2000U);
	chip->period = clocks(chip->frequency, cycle_us(adc));
	chip->running = chip->period != 0U;
}

static uint64 update(Ina228 *chip)
{
	uint64 now = chip->target_ops->time_now(chip->target);
	uint64 elapsed = now - chip->started;
	if (!chip->running || elapsed < chip->delay) {
		return now;
	}
	uint64 cycles = (elapsed - chip->delay) / chip->period;
	if (cycles > chip->completed) {
		sample(chip);
		chip->completed = cycles;
		if (!(chip->reg[ADC_CONFIG] & CONTINUOUS)) {
			chip->running = FALSE;
		}
	}
	return now;
}

/* [ADV-CHIP-INA228-001] [ADV-CHIP-INA228-003] */
static void reset_registers(Ina228 *chip, uint64 now)
{
	static const uint32 defaults[] = {
		[ADC_CONFIG] = 0xfb68, [SHUNT_CAL] = 0x1000, [DIAG_ALRT] = MEMSTAT,
		[SOVL] = 0x7fff, [SUVL] = 0x8000, [BOVL] = 0x7fff,
		[TEMP_LIMIT] = 0x7fff, [PWR_LIMIT] = 0xffff,
		[MANUFACTURER_ID] = 0x5449, [DEVICE_ID] = 0x2281
	};
	memcpy(chip->reg, defaults, sizeof(chip->reg));
	start_conversions(chip, now);
}

static sint32 reset(void *instance)
{
	Ina228 *chip = instance;
	chip->pointer = CONFIG;
	chip->phase = IDLE;
	reset_registers(chip, chip->target_ops->time_now(chip->target));
	return 0;
}

static sint32 create(const AthrillDeviceCreateArgs *args, void **instance)
{
	const AthrillDeviceTargetOps *ops = args->target_ops;
	if (ops == NULL || ops->time_now == NULL || ops->time_frequency_hz == NULL) {
		return -1;
	}
	uint64 frequency = ops->time_frequency_hz(args->target);
	if (frequency == 0U) {
		return -1;
	}
	Ina228 *chip = calloc(1U, sizeof(*chip));
	if (chip == NULL) {
		return -1;
	}
	chip->node = args->node;
	chip->target_ops = ops;
	chip->target = args->target;
	chip->frequency = frequency;
	if (read_inputs(chip) != 0) {
		free(chip);
		return -1;
	}
	reset(chip);
	*instance = chip;
	return 0;
}

/* [ADV-CHIP-INA228-001] [ADV-CHIP-INA228-002] [ADV-CHIP-INA228-003] */
static void write_register(Ina228 *chip, uint16 value, uint64 now)
{
	switch (chip->pointer) {
	case CONFIG:
		if (value & RST) {
			reset_registers(chip, now);
			break;
		}
		if (value & RSTACC) {
			chip->reg[DIAG_ALRT] &= ~MATHOF;
		}
		chip->reg[CONFIG] = value & 0x3ff0U;
		break;
	case ADC_CONFIG:
		chip->reg[ADC_CONFIG] = value;
		start_conversions(chip, now);
		break;
	case DIAG_ALRT:
		chip->reg[DIAG_ALRT] = (chip->reg[DIAG_ALRT] & 0x0fffU) | (value & 0xf000U);
		break;
	case SHUNT_TEMPCO:
		chip->reg[SHUNT_TEMPCO] = value & 0x3fffU;
		break;
	case SHUNT_CAL:
	case BOVL:
	case BUVL:
		chip->reg[chip->pointer] = value & 0x7fffU;
		break;
	case SOVL:
	case SUVL:
	case TEMP_LIMIT:
	case PWR_LIMIT:
		chip->reg[chip->pointer] = value;
		break;
	default:
		break;
	}
}

static uint8 register_size(uint8 address)
{
	switch (address) {
	case VSHUNT:
	case VBUS:
	case CURRENT:
	case POWER:
		return 3U;
	case ENERGY:
	case CHARGE:
		return 5U;
	default:
		return 2U;
	}
}

/* [ADV-CHIP-INA228-001] [ADV-CHIP-INA228-003] [ADV-CHIP-INA228-005] */
static std_bool start(void *instance, std_bool read)
{
	Ina228 *chip = instance;
	update(chip);
	if (!read) {
		chip->phase = POINTER;
		return TRUE;
	}
	chip->phase = READING;
	chip->remaining = register_size(chip->pointer);
	chip->snapshot = chip->pointer <= DEVICE_ID ? chip->reg[chip->pointer] : 0U;
	if (chip->pointer == DIAG_ALRT) {
		chip->reg[DIAG_ALRT] &= ~CNVRF;
	}
	return TRUE;
}

static void write_byte(void *instance, uint8 data)
{
	Ina228 *chip = instance;
	uint64 now = update(chip);
	switch (chip->phase) {
	case POINTER:
		chip->pointer = data;
		chip->phase = HIGH_BYTE;
		break;
	case HIGH_BYTE:
		chip->high = data;
		chip->phase = LOW_BYTE;
		break;
	case LOW_BYTE:
		write_register(chip, (chip->high << 8) | data, now);
		chip->phase = IDLE;
		break;
	default:
		break;
	}
}

static uint8 read_byte(void *instance)
{
	Ina228 *chip = instance;
	update(chip);
	if (chip->phase != READING || chip->remaining == 0U) {
		return 0xffU;
	}
	chip->remaining--;
	return (uint8)(chip->snapshot >> (chip->remaining * 8U));
}

static void stop(void *instance)
{
	Ina228 *chip = instance;
	update(chip);
	chip->phase = IDLE;
}

static sint32 transfer(void *instance, AthrillDeviceI2cMessage *messages,
	uint32 message_count)
{
	if (messages == NULL && message_count != 0U) {
		return -1;
	}
	for (uint32 i = 0U; i < message_count; i++) {
		AthrillDeviceI2cMessage *message = &messages[i];
		if (message->size != 0U && message->data == NULL) {
			return -1;
		}
		start(instance, message->read);
		for (uint32 byte = 0U; byte < message->size; byte++) {
			if (message->read) {
				message->data[byte] = read_byte(instance);
			} else {
				write_byte(instance, message->data[byte]);
			}
		}
		if (message->stop) {
			stop(instance);
		}
	}
	return 0;
}

static const AthrillDeviceI2cPeripheralOps i2c_ops = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceI2cPeripheralOps), transfer,
	start, write_byte, read_byte, stop
};

/* docs/design/state/ina228.md */
static void ina228_fields(void *instance, const AthrillStateIo *io)
{
	Ina228 *chip = instance;
	uint32 adc = 0U;

	for (uint32 i = CONFIG; i <= PWR_LIMIT; i++) {
		if (i == ENERGY || i == CHARGE) {
			continue;
		}
		uint32 value = ATHRILL_STATE_U32(io, chip, reg[i], UINT32_MAX);
		if (i == ADC_CONFIG) {
			adc = value;
		}
	}
	if (ATHRILL_STATE_BOOL(io, chip, running)) {
		if (clocks(chip->frequency, cycle_us(adc)) == 0U) {
			io->refuse(io->context, "No conversion can be running");
		}
		ATHRILL_STATE_U64(io, chip, started);
		ATHRILL_STATE_U64(io, chip, delay);
		ATHRILL_STATE_U64(io, chip, completed);
	}
	ATHRILL_STATE_U8(io, chip, pointer, UINT8_MAX);
	uint32 phase = ATHRILL_STATE_U32(io, chip, phase, READING);
	if (phase == LOW_BYTE) {
		ATHRILL_STATE_U8(io, chip, high, UINT8_MAX);
	}
	if (phase == READING) {
		ATHRILL_STATE_U8(io, chip, remaining, 5U);
		ATHRILL_STATE_U64(io, chip, snapshot);
	}
}

static void ina228_loaded(void *instance)
{
	Ina228 *chip = instance;
	chip->period = clocks(chip->frequency, cycle_us(chip->reg[ADC_CONFIG]));
}

static const AthrillDeviceStateOps ina228_state = {
	ATHRILL_STATE_ABI, sizeof(AthrillDeviceStateOps), "ti,ina228", 1, NULL, ina228_fields, ina228_loaded, NULL
};

const AthrillDeviceModelOps athrill_device_ina228_model = {
	.abi_major = ATHRILL_DEVICE_ABI_MAJOR,
	.abi_minor = ATHRILL_DEVICE_ABI_MINOR,
	.struct_size = sizeof(AthrillDeviceModelOps),
	.model_name = "ina228",
	.model_version = "1",
	.validate = validate,
	.create = create,
	.destroy = free,
	.i2c = &i2c_ops,
	.connect = connect_model,
	.reset = reset,
	.state = &ina228_state
};
