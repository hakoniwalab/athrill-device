/* SHA accelerator of the ESP32-C3. See docs/design/state/esp32c3-sha.md.
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "models.h"
#include "sha256.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum {
	MODE = 0x00, DMA_BLOCK_NUM = 0x0c, START = 0x10, CONTINUE = 0x14,
	DMA_START = 0x1c, DMA_CONTINUE = 0x20, IRQ_ENA = 0x28, DATE = 0x2c,
	H = 0x40, M = 0x80
};

typedef struct {
	uint64 base, size;
	uint32 mode, blocks, ena, date;
	uint32 h[8], m[16];
	std_bool told_dma;
} Sha;

static uint32 reverse_bytes(uint32 word)
{
	return (word << 24) | ((word & 0xff00U) << 8) | ((word >> 8) & 0xff00U) | (word >> 24);
}

static uint32 left(uint32 word, unsigned bits)
{
	return (word << bits) | (word >> (32U - bits));
}

/* FIPS 180-4, section 6.1.2 */
static void sha1_compress(uint32 hash[5], const uint32 block[16])
{
	uint32 w[80];
	uint32 a = hash[0], b = hash[1], c = hash[2], d = hash[3], e = hash[4];

	memcpy(w, block, 16U * sizeof(*w));
	for (unsigned i = 16; i < 80; i++) {
		w[i] = left(w[i - 3] ^ w[i - 8] ^ w[i - 14] ^ w[i - 16], 1);
	}
	for (unsigned i = 0; i < 80; i++) {
		uint32 f, k;

		if (i < 20) {
			f = (b & c) | (~b & d);
			k = 0x5a827999U;
		} else if (i < 40) {
			f = b ^ c ^ d;
			k = 0x6ed9eba1U;
		} else if (i < 60) {
			f = (b & c) | (b & d) | (c & d);
			k = 0x8f1bbcdcU;
		} else {
			f = b ^ c ^ d;
			k = 0xca62c1d6U;
		}
		uint32 next = left(a, 5) + f + e + k + w[i];
		e = d;
		d = c;
		c = left(b, 30);
		b = a;
		a = next;
	}
	hash[0] += a;
	hash[1] += b;
	hash[2] += c;
	hash[3] += d;
	hash[4] += e;
}

static void compress(Sha *s, std_bool start)
{
	static const uint32 sha1_initial[5] = {
		0x67452301U, 0xefcdab89U, 0x98badcfeU, 0x10325476U, 0xc3d2e1f0U
	};
	static const uint32 sha224_initial[8] = {
		0xc1059ed8U, 0x367cd507U, 0x3070dd17U, 0xf70e5939U,
		0xffc00b31U, 0x68581511U, 0x64f98fa7U, 0xbefa4fa4U
	};
	static const uint32 *const initial[] = {sha1_initial, sha224_initial, athrill_sha256_initial};
	uint32 hash[8], block[16];
	/* SHA-224 needs the eighth word for the next block. */
	unsigned count = s->mode == 0U ? 5U : 8U;

	for (unsigned i = 0; i < 16; i++) {
		block[i] = reverse_bytes(s->m[i]);
	}
	for (unsigned i = 0; i < count; i++) {
		hash[i] = start ? initial[s->mode][i] : reverse_bytes(s->h[i]);
	}
	if (s->mode == 0U) {
		sha1_compress(hash, block);
	} else {
		athrill_sha256_compress(hash, block);
	}
	for (unsigned i = 0; i < count; i++) {
		s->h[i] = reverse_bytes(hash[i]);
	}
}

static std_bool valid(const Sha *s, uint64 address, uint32 size)
{
	uint64 offset = address - s->base;

	return size == 4U && !(offset & 3U) && offset <= s->size - 4U;
}

static uint32 *reg(Sha *s, uint64 offset, uint32 *mask)
{
	*mask = UINT32_MAX;
	switch (offset) {
	case MODE:
		*mask = 7U;
		return &s->mode;
	case DMA_BLOCK_NUM:
		*mask = 0x3fU;
		return &s->blocks;
	case IRQ_ENA:
		*mask = 1U;
		return &s->ena;
	case DATE:
		*mask = 0x3fffffffU;
		return &s->date;
	default:
		if (offset >= H && offset < H + sizeof(s->h)) {
			return &s->h[(offset - H) / 4U];
		}
		if (offset >= M && offset < M + sizeof(s->m)) {
			return &s->m[(offset - M) / 4U];
		}
		return NULL;
	}
}

static sint32 read_mmio(void *instance, uint64 address, uint32 size, uint64 *value)
{
	Sha *s = instance;
	uint32 mask;

	if (!value || !valid(s, address, size)) {
		return -1;
	}
	uint32 *word = reg(s, address - s->base, &mask);
	*value = word ? *word : 0U;
	return 0;
}

static sint32 write_mmio(void *instance, uint64 address, uint32 size, uint64 value)
{
	Sha *s = instance;
	uint32 mask;

	if (!valid(s, address, size)) {
		return -1;
	}
	uint64 offset = address - s->base;
	uint32 *word = reg(s, offset, &mask);
	if (word) {
		*word = (uint32)value & mask;
	} else if (value & 1U) {
		if ((offset == START || offset == CONTINUE) && s->mode < 3U) {
			compress(s, offset == START);
		} else if ((offset == DMA_START || offset == DMA_CONTINUE) && !s->told_dma) {
			fprintf(stderr, "esp32c3-sha: no DMA support\n");
			s->told_dma = TRUE;
		}
	}
	return 0;
}

static sint32 create(const AthrillDeviceCreateArgs *args, void **instance)
{
	const AthrillDeviceNode *node = args->node;
	uint64 base, size;

	if (node->ops->get_reg(node->context, 0U, &base, &size) != 0 || size < 0x100U) {
		return -1;
	}
	Sha *s = calloc(1U, sizeof(*s));
	if (!s) {
		return -1;
	}
	s->base = base;
	s->size = size;
	*instance = s;
	return 0;
}

static sint32 reset(void *instance)
{
	Sha *s = instance;

	s->mode = 0U;
	s->blocks = 0U;
	s->ena = 0U;
	s->date = 0x20200616U;
	memset(s->h, 0, sizeof(s->h));
	memset(s->m, 0, sizeof(s->m));
	return 0;
}

static const AthrillDeviceMmioOps mmio = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(AthrillDeviceMmioOps),
	read_mmio, write_mmio
};

static void sha_fields(void *instance, const AthrillStateIo *io)
{
	Sha *s = instance;

	ATHRILL_STATE_U32(io, s, mode, UINT32_MAX);
	ATHRILL_STATE_U32(io, s, blocks, UINT32_MAX);
	ATHRILL_STATE_U32(io, s, ena, UINT32_MAX);
	ATHRILL_STATE_U32(io, s, date, UINT32_MAX);
	for (unsigned i = 0; i < 8; i++) {
		ATHRILL_STATE_U32(io, s, h[i], UINT32_MAX);
	}
	for (unsigned i = 0; i < 16; i++) {
		ATHRILL_STATE_U32(io, s, m[i], UINT32_MAX);
	}
}

static const AthrillDeviceStateOps sha_state = {
	ATHRILL_STATE_ABI, sizeof(AthrillDeviceStateOps), "espressif,esp32c3-sha", 1, NULL, sha_fields, NULL, NULL
};

const AthrillDeviceModelOps athrill_device_esp32c3_sha_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "esp32c3-sha", "1", NULL,
	create, free, &mmio, NULL, NULL, NULL, NULL, reset, NULL, NULL, NULL, &sha_state
};
