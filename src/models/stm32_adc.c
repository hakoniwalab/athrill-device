/*
 * STM32H7 and STM32F7 ADCs. Software starts complete in the write itself.
 * Only SQ1 is converted and only the first ADC has wired inputs.
 * SPDX-License-Identifier: MIT
 */
#include "models.h"
#include "battery_source.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum {
	WINDOW_SIZE = 0x400, STRIDE = 0x100, COMMON = 3,
	WORDS = STRIDE / 4, MAX_CHANNELS = 20,
	STATUS = 0, CONTROL = 0x08 / 4, HTR = 0x24 / 4
};

enum {
	H7_CFGR = 0x0c / 4, H7_CFGR2 = 0x10 / 4, H7_PCSEL = 0x1c / 4,
	H7_SQR1 = 0x30 / 4, H7_DR = 0x40 / 4, H7_HTR2 = 0xb4 / 4, H7_HTR3 = 0xbc / 4,
	H7_ADRDY = 1U, H7_EOSMP = 1U << 1, H7_EOC = 1U << 2, H7_EOS = 1U << 3,
	H7_OVR = 1U << 4, H7_ADEN = 1U, H7_ADDIS = 1U << 1, H7_ADSTART = 1U << 2,
	H7_ADSTP = 1U << 4, H7_ADVREGEN = 1U << 28, H7_DEEPPWD = 1U << 29,
	H7_ADCALDIF = 1U << 30, H7_LINCALRDYW = 63U << 22, H7_ADCALLIN = 1U << 16,
	H7_BOOST = 3U << 8,
	H7_SETTINGS = H7_ADCALDIF | H7_DEEPPWD | H7_ADVREGEN | H7_LINCALRDYW | H7_ADCALLIN | H7_BOOST,
	H7_EXTEN = 3U << 10, H7_OVRMOD = 1U << 12, H7_CONT = 1U << 13, H7_DMNGT = 3U
};

enum {
	F7_CR1 = 0x04 / 4, F7_SQR1 = 0x2c / 4, F7_SQR3 = 0x34 / 4, F7_DR = 0x4c / 4,
	F7_EOC = 1U << 1, F7_STRT = 1U << 4, F7_OVR = 1U << 5,
	F7_ADON = 1U, F7_CONT = 1U << 1, F7_DMA = 1U << 8, F7_EOCS = 1U << 10,
	F7_ALIGN = 1U << 11, F7_JSWSTART = 1U << 22, F7_SWSTART = 1U << 30
};

typedef enum { UNUSED, FIXED, VOLTAGE, CURRENT } InputKind;

typedef struct {
	InputKind kind;
	uint32 value;
} Input;

typedef struct Adc Adc;

typedef struct {
	const char *compatible;
	uint32 count;
	uint32 channels;
	uint32 dr;
	uint32 eoc;
	uint32 status_mask;
	uint32 status_shift;
	std_bool clear_on_one;
	uint32 cdr;
	uint32 cdr_count;
	const uint32 *defaults;
	void (*control)(Adc *adc, uint32 index, uint32 written, uint32 mask);
} Family;

struct Adc {
	const AthrillDeviceNode *node;
	const Family *family;
	uint64 base;
	uint32 reg[COMMON + 1][WORDS];
	Input inputs[MAX_CHANNELS];
	BatterySource battery;
	uint32 reference_uv;
	std_bool warned_sequence;
	std_bool warned_continuous;
	std_bool warned_dma;
};

/* [ADV-ADC-004] */
static uint32 battery_pin(const Adc *adc, const Input *input)
{
	int64_t bus_uv;
	int64_t current_ua;
	battery_source_sample(&adc->battery, &bus_uv, &current_ua);
	int64_t units = input->kind == VOLTAGE ? bus_uv : current_ua;
	if (units <= 0) {
		return 0U;
	}
	/* Saturate before multiplying a large motor current by its scale. */
	uint64 limit = (uint64)adc->reference_uv * 1000000U;
	if ((uint64)units > limit / input->value) {
		return adc->reference_uv;
	}
	return (uint32)((uint64)units * input->value / 1000000U);
}

/* [ADV-ADC-003] */
static uint32 convert(const Adc *adc, uint32 index, uint32 channel, uint32 bits)
{
	if (index != 0U || channel >= adc->family->channels) {
		return 0U;
	}
	const Input *input = &adc->inputs[channel];
	uint32 uv = input->value;
	if (input->kind == VOLTAGE || input->kind == CURRENT) {
		uv = battery_pin(adc, input);
	}
	uint32 codes = 1U << bits;
	if (uv >= adc->reference_uv) {
		return codes - 1U;
	}
	return (uint32)((uint64)uv * codes / adc->reference_uv);
}

/* [ADV-ADC-002] */
static void warn_modes(Adc *adc, std_bool sequence, std_bool continuous, std_bool dma)
{
	if (sequence && !adc->warned_sequence) {
		fprintf(stderr, "%s: multi-channel sequence not modelled, converting SQ1 only\n", adc->node->path);
		adc->warned_sequence = TRUE;
	}
	if (continuous && !adc->warned_continuous) {
		fprintf(stderr, "%s: continuous mode not modelled, converting once\n", adc->node->path);
		adc->warned_continuous = TRUE;
	}
	if (dma && !adc->warned_dma) {
		fprintf(stderr, "%s: DMA and DFSDM output not modelled, results stay in DR\n", adc->node->path);
		adc->warned_dma = TRUE;
	}
}

/* [ADV-ADC-002] [ADV-ADC-003] [ADV-ADC-005] */
static void h7_convert(Adc *adc, uint32 index)
{
	static const uint32 resolution[] = { 16, 14, 12, 10, 8, 14, 12, 8 };
	uint32 *r = adc->reg[index];
	uint32 config = r[H7_CFGR];
	uint32 channel = (r[H7_SQR1] >> 6) & 31U;
	uint32 bits = resolution[(config >> 2) & 7U];
	uint32 value = 0U;

	warn_modes(adc, (r[H7_SQR1] & 15U) != 0U, (config & H7_CONT) != 0U,
		(config & H7_DMNGT) != 0U);
	if (r[H7_PCSEL] & (1U << channel)) {
		value = convert(adc, index, channel, bits);
	}
	std_bool overrun = (r[STATUS] & H7_EOC) != 0U;
	if (overrun) {
		r[STATUS] |= H7_OVR;
	}
	if (!overrun || (config & H7_OVRMOD)) {
		r[H7_DR] = value << (r[H7_CFGR2] >> 28);
	}
	r[STATUS] |= H7_EOSMP | H7_EOC | H7_EOS;
}

/* [ADV-ADC-001] [ADV-ADC-002] [ADV-ADC-005] */
static void h7_control(Adc *adc, uint32 index, uint32 written, uint32 mask)
{
	uint32 *r = adc->reg[index];
	uint32 old = r[CONTROL];
	uint32 cr = ((old & ~mask) | written) & H7_SETTINGS;
	cr |= old & (H7_ADEN | H7_ADSTART);
	if (cr & H7_DEEPPWD) {
		cr &= ~H7_ADVREGEN;
	}
	if ((written & H7_ADDIS) && (old & H7_ADEN)) {
		r[CONTROL] = cr & ~(H7_ADEN | H7_ADSTART);
		return;
	}
	if ((written & H7_ADEN) && (cr & H7_ADVREGEN) && !(old & H7_ADEN)) {
		cr |= H7_ADEN;
		r[STATUS] |= H7_ADRDY;
	}
	r[CONTROL] = cr;
	if (written & H7_ADSTP) {
		r[CONTROL] &= ~H7_ADSTART;
		return;
	}
	if (!(written & H7_ADSTART) || !(cr & H7_ADEN) || (old & H7_ADSTART)) {
		return;
	}
	if (r[H7_CFGR] & H7_EXTEN) {
		r[CONTROL] |= H7_ADSTART;
		return;
	}
	h7_convert(adc, index);
	if (r[H7_CFGR] & H7_CONT) {
		r[CONTROL] |= H7_ADSTART;
	}
}

/* [ADV-ADC-002] [ADV-ADC-003] [ADV-ADC-005] */
static void f7_convert(Adc *adc, uint32 index)
{
	static const uint32 shifts[] = { 4, 6, 8, 2 };
	uint32 *r = adc->reg[index];
	uint32 cr2 = r[CONTROL];
	uint32 res = (r[F7_CR1] >> 24) & 3U;
	uint32 channel = r[F7_SQR3] & 31U;

	warn_modes(adc, (r[F7_SQR1] & (15U << 20)) != 0U, (cr2 & F7_CONT) != 0U,
		(cr2 & F7_DMA) != 0U);
	std_bool detect = (cr2 & (F7_EOCS | F7_DMA)) != 0U;
	if (detect && (r[STATUS] & F7_OVR)) {
		return; /* Starts are ignored until OVR is cleared. */
	}
	uint32 value = convert(adc, index, channel, 12U - 2U * res);
	if (cr2 & F7_ALIGN) {
		value <<= shifts[res];
	}
	if (detect && (r[STATUS] & F7_EOC)) {
		r[STATUS] |= F7_OVR;
	} else {
		r[F7_DR] = value;
	}
	r[STATUS] |= F7_STRT | F7_EOC;
}

/* [ADV-ADC-001] [ADV-ADC-005] */
static void f7_control(Adc *adc, uint32 index, uint32 written, uint32 mask)
{
	uint32 *r = adc->reg[index];
	uint32 cr2 = (r[CONTROL] & ~mask) | written;
	r[CONTROL] = cr2 & ~(F7_SWSTART | F7_JSWSTART);
	if ((written & F7_SWSTART) && (cr2 & F7_ADON)) {
		f7_convert(adc, index);
	}
}

/* [ADV-ADC-001] */
static const uint32 h7_defaults[WORDS] = {
	[CONTROL] = H7_DEEPPWD, [H7_CFGR] = 0x80000000U,
	[HTR] = 0x03ffffffU, [H7_HTR2] = 0x03ffffffU, [H7_HTR3] = 0x03ffffffU
};

static const uint32 f7_defaults[WORDS] = { [HTR] = 0xfffU };

static const Family families[] = {
	{ "athrill,stm32h7-adc", 2, 20, H7_DR, H7_EOC, 0x7ff, 16, TRUE,
		0x0c / 4, 2, h7_defaults, h7_control },
	{ "athrill,stm32f7-adc", 3, 19, F7_DR, F7_EOC, 0x3f, 8, FALSE,
		0x08 / 4, 1, f7_defaults, f7_control }
};

static sint32 reset(void *instance)
{
	Adc *adc = instance;
	memset(adc->reg, 0, sizeof(adc->reg));
	for (uint32 i = 0U; i < adc->family->count; i++) {
		memcpy(adc->reg[i], adc->family->defaults, sizeof(adc->reg[i]));
	}
	return 0;
}

/* [ADV-ADC-002] */
static uint32 common_status(const Adc *adc)
{
	const Family *family = adc->family;
	uint32 status = 0U;
	for (uint32 i = 0U; i < family->count; i++) {
		uint32 flags = adc->reg[i][STATUS] & family->status_mask;
		status |= flags << (i * family->status_shift);
	}
	return status;
}

/* [ADV-ADC-001] */
static std_bool valid_access(const Adc *adc, uint64 address, uint32 size)
{
	return address >= adc->base && address - adc->base < WINDOW_SIZE &&
		(size == 1U || size == 2U || size == 4U) && (address & 3U) + size <= 4U;
}

static uint32 byte_mask(uint32 size)
{
	return UINT32_MAX >> (32U - 8U * size);
}

/* [ADV-ADC-001] [ADV-ADC-002] */
static sint32 read_register(void *instance, uint64 address, uint32 size, uint64 *result)
{
	Adc *adc = instance;
	if (result == NULL || !valid_access(adc, address, size)) {
		return -1;
	}
	uint32 offset = (uint32)(address - adc->base);
	uint32 index = offset / STRIDE;
	uint32 word = (offset % STRIDE) / 4U;
	uint32 *r = adc->reg[index];
	uint32 value = r[word];
	if (index == COMMON && word == STATUS) {
		value = common_status(adc);
	}
	if (index < adc->family->count && word == adc->family->dr) {
		r[STATUS] &= ~adc->family->eoc;
	}
	*result = (value >> (8U * (offset & 3U))) & byte_mask(size);
	return 0;
}

/* [ADV-ADC-001] [ADV-ADC-002] */
static sint32 write_register(void *instance, uint64 address, uint32 size, uint64 value)
{
	Adc *adc = instance;
	const Family *family = adc->family;
	if (!valid_access(adc, address, size)) {
		return -1;
	}
	uint32 offset = (uint32)(address - adc->base);
	uint32 index = offset / STRIDE;
	uint32 word = (offset % STRIDE) / 4U;
	uint32 shift = 8U * (offset & 3U);
	uint32 mask = byte_mask(size) << shift;
	uint32 written = ((uint32)value << shift) & mask;
	uint32 *r = adc->reg[index];

	if (index == COMMON && (word == STATUS ||
	    (word >= family->cdr && word < family->cdr + family->cdr_count))) {
		return 0;
	}
	if (index < family->count) {
		if (word == family->dr) {
			return 0;
		}
		if (word == STATUS) {
			uint32 clear = family->clear_on_one ? written : mask & ~written;
			r[STATUS] &= ~clear;
			return 0;
		}
		if (word == CONTROL) {
			family->control(adc, index, written, mask);
			return 0;
		}
	}
	r[word] = (r[word] & ~mask) | written;
	return 0;
}

static sint32 invalid_property(const AthrillDeviceNode *node, const char *name)
{
	fprintf(stderr, "%s: missing or invalid %s\n", node->path, name);
	return -1;
}

/* [ADV-ADC-004] */
static sint32 read_channels(Adc *adc, const char *name, InputKind kind, uint32 max_value)
{
	const AthrillDeviceNode *node = adc->node;
	const void *data;
	uint32 size;
	if (node->ops->get_property == NULL) {
		uint32 value;
		size = 0U;
		while (size <= 8U * MAX_CHANNELS &&
		    node->ops->get_u32(node->context, name, size / 4U, &value) == 0) {
			size += 4U;
		}
		if (size == 0U) {
			return 0;
		}
	} else if (node->ops->get_property(node->context, name, &data, &size) != 0) {
		return 0;
	}
	if (size == 0U || size % 8U != 0U || size > 8U * adc->family->channels ||
	    (kind != FIXED && size != 8U)) {
		return invalid_property(node, name);
	}
	for (uint32 i = 0U; i < size / 4U; i += 2U) {
		uint32 channel;
		uint32 value;
		if (node->ops->get_u32(node->context, name, i, &channel) != 0 ||
		    node->ops->get_u32(node->context, name, i + 1U, &value) != 0 ||
		    channel >= adc->family->channels || adc->inputs[channel].kind != UNUSED ||
		    value > max_value || (kind != FIXED && value == 0U)) {
			return invalid_property(node, name);
		}
		adc->inputs[channel] = (Input){ kind, value };
	}
	return 0;
}

/* [ADV-ADC-003] [ADV-ADC-004] */
static sint32 read_inputs(Adc *adc)
{
	const AthrillDeviceNode *node = adc->node;
	const char *reference = "athrill,adc-reference-microvolt";
	uint32 phandle;
	if (!battery_source_read_cell(node, "value-source", &phandle, FALSE)) {
		return invalid_property(node, "value-source");
	}
	adc->reference_uv = 3300000U;
	if (!battery_source_read_cell(node, reference, &adc->reference_uv, FALSE) ||
	    adc->reference_uv < 1000000U || adc->reference_uv > 5000000U) {
		return invalid_property(node, reference);
	}
	if (read_channels(adc, "athrill,adc-channel-microvolts", FIXED, UINT32_MAX) != 0 ||
	    read_channels(adc, "athrill,adc-battery-voltage-channel", VOLTAGE, 1000000U) != 0 ||
	    read_channels(adc, "athrill,adc-battery-current-channel", CURRENT, 1000000000U) != 0) {
		return -1;
	}
	for (uint32 i = 0U; i < adc->family->channels; i++) {
		if (adc->inputs[i].kind == VOLTAGE) {
			return battery_source_read(&adc->battery, node, TRUE);
		}
	}
	return battery_source_read(&adc->battery, node, FALSE);
}

/* [ADV-ADC-001] */
static sint32 read_window(Adc *adc)
{
	const AthrillDeviceNode *node = adc->node;
	uint64 size;
	uint64 extra;
	if (node->ops->struct_size < sizeof(AthrillDeviceNodeOps) || node->ops->get_reg == NULL ||
	    node->ops->get_reg(node->context, 0U, &adc->base, &size) != 0 ||
	    size != WINDOW_SIZE || node->ops->get_reg(node->context, 1U, &extra, &size) == 0) {
		fprintf(stderr, "%s: reg must give one 0x400-byte window\n", node->path);
		return -1;
	}
	return 0;
}

static sint32 create(const AthrillDeviceCreateArgs *args, void **instance)
{
	const AthrillDeviceNode *node = args->node;
	Adc *adc = calloc(1U, sizeof(*adc));
	if (adc == NULL) {
		return -1;
	}
	adc->node = node;
	for (uint32 i = 0U; i < sizeof(families) / sizeof(families[0]); i++) {
		if (strcmp(node->matched_compatible, families[i].compatible) == 0) {
			adc->family = &families[i];
			break;
		}
	}
	if (adc->family == NULL || read_window(adc) != 0 || read_inputs(adc) != 0) {
		free(adc);
		return -1;
	}
	reset(adc);
	*instance = adc;
	return 0;
}

/* [ADV-ADC-001] [ADV-ADC-004] */
static sint32 connect_model(void *instance, const AthrillDeviceConnectArgs *args)
{
	Adc *adc = instance;
	AthrillDeviceIrqLine line;
	if (args->resources->get_interrupt != NULL) {
		for (uint32 i = 0U; i < 32U; i++) {
			if (args->resources->get_interrupt(args->context, NULL, i, &line) != 0) {
				break;
			}
		}
	}
	return battery_source_connect(&adc->battery, adc->node, args);
}

static const AthrillDeviceMmioOps mmio_ops = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceMmioOps), read_register, write_register
};

static void adc_fields(void *instance, const AthrillStateIo *io)
{
	Adc *adc = instance;

	for (uint32 i = 0U; i <= COMMON; i++) {
		for (uint32 word = 0U; word < WORDS; word++) {
			ATHRILL_STATE_U32(io, adc, reg[i][word], UINT32_MAX);
		}
	}
	ATHRILL_STATE_BOOL(io, adc, warned_sequence);
	ATHRILL_STATE_BOOL(io, adc, warned_continuous);
	ATHRILL_STATE_BOOL(io, adc, warned_dma);
}

static const AthrillDeviceStateOps adc_state = {
	ATHRILL_STATE_ABI, sizeof(AthrillDeviceStateOps), "athrill,stm32-adc", 1, NULL, adc_fields, NULL, NULL
};

const AthrillDeviceModelOps athrill_device_stm32_adc_model = {
	.abi_major = ATHRILL_DEVICE_ABI_MAJOR,
	.abi_minor = ATHRILL_DEVICE_ABI_MINOR,
	.struct_size = sizeof(AthrillDeviceModelOps),
	.model_name = "stm32-adc",
	.model_version = "1",
	.create = create,
	.destroy = free,
	.mmio = &mmio_ops,
	.connect = connect_model,
	.reset = reset,
	.state = &adc_state
};
