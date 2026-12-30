/* docs/design/state/esp32c3-sha.md
 *
 * esp32s3_sha.c includes this file for the ESP32-S3, with ESP32S3 defined.
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "part_check.h"
#include "models.h"

#include <string.h>

enum { READ, WRITE, RESET };
#define BASE 0x6003b000U
#define WINDOW 0x1000U
#define ACCESS(offset, size) ((uint32)(offset) | ((uint64)(size) << 32))

#ifdef ESP32S3
#define MODEL athrill_device_esp32s3_sha_model
#define HASH_WORDS 16
#define BLOCK_WORDS 32
#define DATE_VALUE 0x20190402U
#else
#define MODEL athrill_device_esp32c3_sha_model
#define HASH_WORDS 8
#define BLOCK_WORDS 16
#define DATE_VALUE 0x20200616U
#endif

static const AthrillDeviceModelOps *const model = &MODEL;

static sint32 get_reg(void *context, uint32 index, uint64 *address, uint64 *size)
{
	(void)context;
	*address = BASE;
	*size = WINDOW;
	return index ? -1 : 0;
}

static void *open_world(unsigned config, std_bool restoring)
{
	static const AthrillDeviceNodeOps ops = {.struct_size = sizeof(ops), .get_reg = get_reg};
	AthrillDeviceNode node = {.path = "/sha", .ops = &ops};
	AthrillDeviceCreateArgs args = {.node = &node};
	void *sha = NULL;

	(void)config;
	(void)restoring;
	if (model->create(&args, &sha) || model->reset(sha)) {
		part_fail("the model does not start");
	}
	return sha;
}

static void *instance(void *world)
{
	return world;
}

static uint64 call(void *world, const PartEvent *event, uint64 clock)
{
	uint64 address = BASE + (int32_t)event->a;
	uint32 size = (uint32)(event->a >> 32);
	uint64 value;

	(void)clock;
	if (event->op == RESET) {
		return (uint64)(int64_t)model->reset(world);
	}
	if (event->op == WRITE) {
		return (uint64)(int64_t)model->mmio->write(world, address, size, event->b);
	}
	return model->mmio->read(world, address, size, &value) ? UINT64_MAX : value;
}

#define LINES(X) X(Z01) X(A01) X(Q01) X(Q02) X(W01) X(W02) X(W03) X(W04) X(W05) X(H01)
PART_LINES(LINES);

typedef struct {
	uint32 mode, blocks, ena, date;
	uint32 h[HASH_WORDS], m[BLOCK_WORDS];
#ifdef ESP32S3
	uint32 t_string, t_length;
#endif
} F;

static void start(void *context, unsigned config)
{
	F *f = context;

	(void)config;
	*f = (F){.date = DATE_VALUE};
}

static uint64 due(const void *context)
{
	(void)context;
	return PART_NO_CLOCK;
}

static uint32 W(uint32 x)
{
	uint32 result = 0;

	for (unsigned i = 0; i < 4; i++) {
		result = (result << 8) | (x & 255U);
		x >>= 8;
	}
	return result;
}

static uint32 right(uint32 x, unsigned n)
{
	return (x >> n) | (x << (32 - n));
}

/* FIPS 180-4, section 6.1.3. Keep only the last 16 words of the schedule. */
static void sha1(uint32 g[8], uint32 w[16])
{
	static const uint32 k[] = {0x5a827999, 0x6ed9eba1, 0x8f1bbcdc, 0xca62c1d6};
	uint32 v[5];

	memcpy(v, g, sizeof(v));
	for (unsigned t = 0; t < 80; t++) {
		unsigned i = t % 16;
		if (t >= 16) {
			w[i] = right(w[(t - 3) % 16] ^ w[(t - 8) % 16] ^ w[(t - 14) % 16] ^ w[i], 31);
		}
		uint32 b = v[1], c = v[2], d = v[3];
		uint32 f = b ^ c ^ d;
		if (t < 20) {
			f = d ^ (b & (c ^ d));
		} else if (t >= 40 && t < 60) {
			f = (b & c) ^ (c & d) ^ (b & d);
		}
		uint32 next = right(v[0], 27) + f + v[4] + k[t / 20] + w[i];
		v[4] = d;
		v[3] = c;
		v[2] = right(b, 2);
		v[1] = v[0];
		v[0] = next;
	}
	for (unsigned i = 0; i < 5; i++) {
		g[i] += v[i];
	}
}

/* FIPS 180-4, sections 4.2.2 and 6.2.2. */
static void sha2(uint32 g[8], uint32 w[16])
{
	static const uint32 k[64] = {
		0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4, 0xab1c5ed5,
		0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3, 0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174,
		0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc, 0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da,
		0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7, 0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967,
		0x27b70a85, 0x2e1b2138, 0x4d2c6dfc, 0x53380d13, 0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85,
		0xa2bfe8a1, 0xa81a664b, 0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070,
		0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3,
		0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208, 0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2
	};
	uint32 v[8];

	memcpy(v, g, sizeof(v));
	for (unsigned t = 0; t < 64; t++) {
		unsigned i = t % 16;
		if (t >= 16) {
			uint32 p = w[(t - 15) % 16], q = w[(t - 2) % 16];
			uint32 sigma0 = right(p, 7) ^ right(p, 18) ^ (p >> 3);
			uint32 sigma1 = right(q, 17) ^ right(q, 19) ^ (q >> 10);
			w[i] += sigma1 + w[(t - 7) % 16] + sigma0;
		}
		uint32 a = v[0], e = v[4];
		uint32 choose = (e & v[5]) | (~e & v[6]);
		uint32 majority = (a & v[1]) | (a & v[2]) | (v[1] & v[2]);
		uint32 sum0 = right(a, 2) ^ right(a, 13) ^ right(a, 22);
		uint32 sum1 = right(e, 6) ^ right(e, 11) ^ right(e, 25);
		uint32 t1 = v[7] + sum1 + choose + k[t] + w[i];
		for (unsigned j = 7; j > 0; j--) {
			v[j] = v[j - 1];
		}
		v[4] += t1;
		v[0] = t1 + sum0 + majority;
	}
	for (unsigned i = 0; i < 8; i++) {
		g[i] += v[i];
	}
}

static void next(F *f, std_bool first)
{
	static const uint32 initial[3][8] = {
		{0x67452301, 0xefcdab89, 0x98badcfe, 0x10325476, 0xc3d2e1f0},
		{0xc1059ed8, 0x367cd507, 0x3070dd17, 0xf70e5939, 0xffc00b31, 0x68581511, 0x64f98fa7, 0xbefa4fa4},
		{0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a, 0x510e527f, 0x9b05688c, 0x1f83d9ab, 0x5be0cd19}
	};
	uint32 g[8], w[16];

	for (unsigned i = 0; i < 8; i++) {
		g[i] = first ? initial[f->mode][i] : W(f->h[i]);
	}
	for (unsigned i = 0; i < 16; i++) {
		w[i] = W(f->m[i]);
	}
	if (f->mode == 0) {
		sha1(g, w);
	} else {
		sha2(g, w);
	}
	L(H01);
	for (unsigned i = 0; i < (f->mode == 0 ? 5U : 8U); i++) {
		f->h[i] = W(g[i]);
	}
}

static uint64 formula(void *context, const PartEvent *event, uint64 clock, unsigned known)
{
	F *f = context;
	uint32 d = (uint32)event->a;
	uint32 v = (uint32)event->b;
	uint32 *place = NULL;
	unsigned bits = 32;

	(void)clock;
	(void)known;
	if (event->op == RESET) {
		L(Z01);
		start(f, 0);
		return 0;
	}
	if ((event->a >> 32) != 4 || d % 4 || d >= WINDOW) {
		L(A01);
		return UINT64_MAX;
	}
	if (d == 0) {
		place = &f->mode;
		bits = 3;
	} else if (d == 12) {
		place = &f->blocks;
		bits = 6;
	} else if (d == 40) {
		place = &f->ena;
		bits = 1;
	} else if (d == 44) {
		place = &f->date;
		bits = 30;
#ifdef ESP32S3
	} else if (d == 4) {
		place = &f->t_string;
	} else if (d == 8) {
		place = &f->t_length;
		bits = 6;
#endif
	} else if (d >= 64 && d < 64 + 4 * HASH_WORDS) {
		place = &f->h[(d - 64) / 4];
	} else if (d >= 128 && d < 128 + 4 * BLOCK_WORDS) {
		place = &f->m[(d - 128) / 4];
	}
	if (event->op == READ) {
		if (place) {
			L(Q01);
			return *place;
		}
		L(Q02);
		return 0;
	}
	if (place) {
		L(W01);
		*place = v % (1ULL << bits);
	} else if (d == 16 && (v & 1) && f->mode < 3) {
		L(W02);
		next(f, TRUE);
	} else if (d == 20 && (v & 1) && f->mode < 3) {
		L(W03);
		next(f, FALSE);
	} else if ((d == 28 || d == 32) && (v & 1)) {
		/* The runtime test checks the diagnostic across a reset. */
		L(W04);
	} else {
		L(W05);
	}
	return 0;
}

static void x(const void *context, PartX *to)
{
	const F *f = context;

	part_x(to, "mode", f->mode);
	part_x(to, "blocks", f->blocks);
	part_x(to, "ena", f->ena);
	part_x(to, "date", f->date);
	for (unsigned i = 0; i < HASH_WORDS; i++) {
		part_x(to, "h", f->h[i]);
	}
	for (unsigned i = 0; i < BLOCK_WORDS; i++) {
		part_x(to, "m", f->m[i]);
	}
#ifdef ESP32S3
	part_x(to, "t_string", f->t_string);
	part_x(to, "t_length", f->t_length);
#endif
}

static void conditions(const PartX *saved, const void *context, uint64 clock)
{
	(void)context;
	(void)clock;
	PART_CHECK(part_value(saved, "mode") < 8, "mode");
	PART_CHECK(part_value(saved, "blocks") < 64, "blocks");
	PART_CHECK(part_value(saved, "ena") < 2, "ena");
	PART_CHECK(part_value(saved, "date") < (1U << 30), "date");
#ifdef ESP32S3
	PART_CHECK(part_value(saved, "t_length") < 64, "t_length");
#endif
}

static std_bool any(const void *context)
{
	(void)context;
	return TRUE;
}

static const PartBad bad[] = {
#ifdef ESP32S3
	{"t_length", "t_length", 64, any},
#endif
	{"mode", "mode", 8, any}, {"blocks", "blocks", 64, any},
	{"ena", "ena", 2, any}, {"date", "date", 1U << 30, any}
};

static PartEvent event(PartRandom *random, const void *context)
{
	static const unsigned offsets[] = {0, 12, 16, 20, 24, 40, 44, 64, 68, 92, 128, 188, 192, 0xffc};
	static const unsigned sizes[] = {0, 1, 2, 3, 4, 8};
	uint32 d = PART_PICK(random, offsets);
	uint32 size = 4;
	uint32 value = part_random(random, UINT32_MAX);

	(void)context;
	if (part_random(random, 40) == 0) {
		return (PartEvent){RESET, 0, 0};
	}
	if (part_random(random, 2)) {
		d = 4 * part_random(random, 64);
	}
	if (part_random(random, 10) == 0) {
		size = PART_PICK(random, sizes);
		d += part_random(random, 4);
	}
	return (PartEvent){part_random(random, 2) ? READ : WRITE, ACCESS(d, size), value};
}

static PartStep f01[1 + WINDOW / 4];
static PartStep f02[2 * 0x100 / 4];
static PartStep f03[3 * (1 + 4 * 17)];
static PartStep f04[1 + 3 * 17 + 2 * 8];
static PartStep f05[5 * 3];

static const PartStep invalid[] = {
	{0, {READ, ACCESS(-4, 4), 0}, -1}, {0, {WRITE, ACCESS(-4, 4), 1}, -1},
	{0, {READ, ACCESS(WINDOW, 4), 0}, -1}, {0, {WRITE, ACCESS(WINDOW, 4), 1}, -1},
	{0, {READ, ACCESS(1, 4), 0}, -1}, {0, {WRITE, ACCESS(2, 4), 1}, -1},
	{0, {READ, ACCESS(WINDOW - 1, 4), 0}, -1}, {0, {WRITE, ACCESS(3, 4), 1}, -1},
	{0, {READ, ACCESS(0, 0), 0}, -1}, {0, {WRITE, ACCESS(0, 1), 1}, -1},
	{0, {READ, ACCESS(0, 2), 0}, -1}, {0, {WRITE, ACCESS(0, 3), 1}, -1},
	{0, {READ, ACCESS(0, 8), 0}, -1}, {0, {WRITE, ACCESS(0, 8), 1}, -1}
};

static const PartStep f06[] = {
	{0, {WRITE, ACCESS(0, 4), 0}, 0},
	{0, {WRITE, ACCESS(84, 4), 1}, 0},
	{0, {WRITE, ACCESS(88, 4), 2}, 0},
	{0, {WRITE, ACCESS(92, 4), 3}, 0},
	{0, {WRITE, ACCESS(128, 4), 0x80636261}, 0},
	{0, {WRITE, ACCESS(188, 4), 0x18000000}, 0},
	{0, {WRITE, ACCESS(16, 4), 2}, 0},
	{0, {WRITE, ACCESS(20, 4), 0}, 0},
	{0, {WRITE, ACCESS(16, 4), 1}, 0},
	{0, {READ, ACCESS(84, 4), 0}, 1},
	{0, {READ, ACCESS(88, 4), 0}, 2},
	{0, {READ, ACCESS(92, 4), 0}, 3},
	{0, {READ, ACCESS(128, 4), 0}, 0x80636261},
	{0, {READ, ACCESS(188, 4), 0}, 0x18000000},
	{0, {READ, ACCESS(24, 4), 0}, 0}
};

static const PartStep f07[] = {
	{0, {WRITE, ACCESS(12, 4), 63}, 0},
	{0, {WRITE, ACCESS(40, 4), 1}, 0},
	{0, {WRITE, ACCESS(28, 4), 1}, 0},
	{0, {WRITE, ACCESS(32, 4), 1}, 0},
	{0, {READ, ACCESS(24, 4), 0}, 0}
};

static const PartScript scripts[] = {
	PART_SLOW_SCRIPT("F01", 0, f01), PART_SCRIPT("F01 invalid", 0, invalid),
	PART_SCRIPT("F02", 0, f02), PART_SCRIPT("F03", 0, f03), PART_SCRIPT("F04", 0, f04),
	PART_SCRIPT("F05", 0, f05), PART_SCRIPT("F06", 0, f06), PART_SCRIPT("F07", 0, f07)
};

static PartStep write_word(uint32 d, uint32 v)
{
	return (PartStep){0, {WRITE, ACCESS(d, 4), v}, 0};
}

static PartStep *block(PartStep *steps, const uint8 bytes[64], std_bool first)
{
	for (unsigned i = 0; i < 16; i++) {
		uint32 word = 0;

		for (unsigned j = 0; j < 4; j++) {
			word += (uint32)bytes[i * 4 + j] << (8 * j);
		}
		*steps++ = write_word(128 + 4 * i, word);
	}
	*steps++ = write_word(first ? 16 : 20, 1);
	return steps;
}

static void fill_scripts(void)
{
	static const uint8 abc[64] = {'a', 'b', 'c', 0x80, [63] = 24};
	static const uint8 empty[64] = {0x80};
	static const uint8 first[64] = "abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq\x80";
	static const uint8 second[64] = {[62] = 1, [63] = 0xc0};
	PartStep *step = f03;

	f01[0] = (PartStep){0, {RESET, 0, 0}, 0};
	for (unsigned i = 0; i < WINDOW / 4; i++) {
		f01[1 + i] = (PartStep){0, {READ, ACCESS(4 * i, 4), 0}, i == 11 ? DATE_VALUE : 0};
	}
	for (unsigned i = 0; i < 0x100 / 4; i++) {
		f02[2 * i] = write_word(4 * i, UINT32_MAX);
		f02[2 * i + 1] = (PartStep){0, {READ, ACCESS(4 * i, 4), 0}, PART_ANY};
	}
	for (unsigned mode = 0; mode < 3; mode++) {
		*step++ = write_word(0, mode);
		step = block(step, abc, TRUE);
		step = block(step, empty, TRUE);
		step = block(step, first, TRUE);
		step = block(step, second, FALSE);
	}

	/* F04. The saved words are the result of F on the first block. */
	F f = {0};
	step = f04;
	*step++ = write_word(0, 1);
	step = block(step, first, TRUE);
	for (PartStep *s = f04; s < step; s++) {
		formula(&f, &s->event, 0, 0);
	}
	for (unsigned i = 0; i < 8; i++) {
		*step++ = (PartStep){0, {READ, ACCESS(64 + 4 * i, 4), 0}, f.h[i]};
	}
	step = block(step, abc, TRUE);
	for (unsigned i = 0; i < 8; i++) {
		*step++ = write_word(64 + 4 * i, f.h[i]);
	}
	block(step, second, FALSE);

	step = f05;
	for (unsigned mode = 3; mode < 8; mode++) {
		*step++ = write_word(0, mode);
		*step++ = write_word(16, 1);
		*step++ = write_word(20, 1);
	}
}

/* F03. Compare every block of the million-byte message without replaying
 * the entire prefix for each omitted word. */
static void million(void)
{
	void *world = open_world(0, FALSE);

	for (unsigned mode = 0; mode < 3; mode++) {
		F f = {0};
		PartEvent set = {WRITE, ACCESS(0, 4), mode};
		formula(&f, &set, 0, 0);
		call(world, &set, 0);
		for (unsigned i = 0; i < 16; i++) {
			PartEvent data = {WRITE, ACCESS(128 + 4 * i, 4), 0x61616161};
			formula(&f, &data, 0, 0);
			call(world, &data, 0);
		}
		for (unsigned i = 0; i <= 1000000U / 64U; i++) {
			if (i == 1000000U / 64U) {
				static const uint8 padding[64] = {0x80, [61] = 0x7a, [62] = 0x12};
				PartStep tail[17];
				block(tail, padding, FALSE);
				for (unsigned j = 0; j < 16; j++) {
					formula(&f, &tail[j].event, 0, 0);
					call(world, &tail[j].event, 0);
				}
			}
			PartEvent command = {WRITE, ACCESS(i ? 20 : 16, 4), 1};
			formula(&f, &command, 0, 0);
			call(world, &command, 0);
			for (unsigned j = 0; j < 8; j++) {
				PartEvent read = {READ, ACCESS(64 + 4 * j, 4), 0};
				if (call(world, &read, 0) != f.h[j]) {
					part_fail("F03 mode %u block %u H_%u", mode, i, j);
				}
			}
		}
	}
	model->destroy(world);
}

int main(int argc, char **argv)
{
	static const uint32 waits[] = {0};
	static const char *const each[] = {"h", "m", NULL};
	const PartCheck check = {
#ifndef ESP32S3
		.name = "esp32c3-sha",
#else
		.name = "esp32s3-sha",
#endif
		.state = model->state, .configs = 1, .open = open_world, .close = model->destroy,
		.instance = instance, .model = call, .formula_size = sizeof(F), .start = start, .formula = formula,
		.x = x, .due = due, .conditions = conditions, .lines = line_names, .line_count = LINE_COUNT,
		.event = event, .tick = {READ, ACCESS(24, 4), 0}, .waits = waits, .wait_count = PART_COUNT(waits),
		.scripts = scripts, .script_count = PART_COUNT(scripts), .bad = bad, .bad_count = PART_COUNT(bad),
		.each = each, .more = million
	};

	fill_scripts();
	return part_check_main(&check, argc, argv);
}
