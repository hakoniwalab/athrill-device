/* SPDX-License-Identifier: MIT */
#ifndef UART_WORLD_H
#define UART_WORLD_H

#include "athrill_device_if.h"

#define COUNT(a) (sizeof(a) / sizeof((a)[0]))

typedef struct {
	const char *name;
	uint32 offset, width, mask;
	const uint32 *often;
	size_t choices;
} Register;

typedef struct {
	uint32 offset, width, value;
} Write;

typedef struct {
	std_bool console, chip, bus, dma, file, prompt, fixed_clock;
	unsigned peer_line;	/* how the chip is set. 0: not told */
	uint32 periph_id;
	std_bool own_clock;	/* the part has a faster clock than the CPU */
} Config;

typedef struct {
	const char *name;
	AthrillStateType type;
	uint64 limit, mask;
	const char *reason;
	/* One-based indices into the preceding fields. */
	unsigned gate, repeat;
	unsigned block;
	uint64 gate_mask, low_limit;
	std_bool whole;		/* a value with a bit outside the mask is refused */
} Field;

typedef struct {
	const AthrillDeviceModelOps *model;
	const Register *registers;
	size_t register_count;
	const Write *start;
	size_t start_count;
	const Config *configs;
	size_t config_count;
	const Field *fields;
	size_t field_count;
	uint32 window, rx, tx;
	void (*release)(void *instance);	/* gives the terminal to another part */
} Part;

extern const Part part;

/* Of uart_part.c: how many blocks of memory and open files the part holds, and whether it gets no memory. */
extern size_t part_holds;
extern std_bool no_memory;

typedef struct {
	uint64 clock, interval, stamp, request;
	uint32 random;
	std_bool pending, irq;
	uint8 key;
	AthrillDeviceBusSerial serial;
} Outside;

typedef struct {
	const char *name;
	uint64 value;
} Output;

typedef struct {
	void *instance;
	Config config;
	Outside outside;
	AthrillDeviceNode node;
	AthrillDeviceTargetOps target;
	AthrillDeviceResourceOps resources;
	AthrillDeviceUartFlow *flow;
	const AthrillDeviceBusListenerOps *bus;
	void *listener, *chip, *console;
	sint32 (*receive)(void *, uint8);
	sint32 (*type)(void *, uint8);
	std_bool restoring, saving, in_dma;
	std_bool alone;		/* the chip, which goes before its UART, and the bus are no more */
	uint64 image[64];
	size_t cursor;
	Output output[8192];	/* a tick can take all that a chip has sent */
	size_t count;
} World;

typedef enum { READ, WRITE, CHIP, BUS, KEY, TYPE, CTS, TICK, RESET, SAVE, LOAD } Action;

typedef struct {
	Action action;
	uint64 clock;
	uint32 offset, width, value;
} Event;

void fail(const char *message, const char *name);
uint32 random32(uint32 *seed);
void open_world(World *world, Config config, const Outside *outside);
void close_world(World *world);
void step(World *world, Event event);
const char *difference(const World *a, const World *b);

#endif
