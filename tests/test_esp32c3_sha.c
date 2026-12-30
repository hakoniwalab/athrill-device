/* ESP32-C3 SHA through the device runtime.
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "athrill_device_if.h"
#include "test_check.h"

#include <string.h>
#ifdef _WIN32
#define dup _dup
#define dup2 _dup2
#define close _close
#define fileno _fileno
#else
#include <unistd.h>
#endif

#define BASE 0x6003b000U

static AthrillDeviceRuntime *runtime;
static const AthrillDeviceMmioOps *mmio;
static void *sha;
static uint64 window_size;

static sint32 register_window(void *target, uint64 address, uint64 size,
	const AthrillDeviceMmioOps *ops, void *instance, AthrillDeviceMmioToken *token)
{
	(void)target;
	TEST_CHECK(address == BASE && size == window_size && !mmio);
	mmio = ops;
	sha = instance;
	token->value = 1U;
	return 0;
}

static void unregister_window(void *target, AthrillDeviceMmioToken token)
{
	(void)target;
	TEST_CHECK(token.value == 1U);
	mmio = NULL;
}

static sint32 build(const char *path, uint64 size)
{
	static const AthrillDeviceTargetOps ops = {
		.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR,
		.struct_size = sizeof(ops), .mmio_register = register_window, .mmio_unregister = unregister_window
	};
	AthrillDeviceBuildOptions options = {.dtb_path = path};

	window_size = size;
	return athrill_device_build(&options, &ops, NULL, &runtime);
}

static void write_reg(uint32 offset, uint32 value)
{
	TEST_CHECK(mmio->write(sha, BASE + offset, 4U, value) == 0);
}

static uint32 read_reg(uint32 offset)
{
	uint64 value;

	TEST_CHECK(mmio->read(sha, BASE + offset, 4U, &value) == 0 && value <= UINT32_MAX);
	return (uint32)value;
}

static void construction(void)
{
	uint64 value;

	TEST_CHECK(build(TEST_DTB_DIR "/esp32c3-sha-short.dtb", 0xfc) == -1 && !runtime && !mmio);
	TEST_CHECK(build(TEST_DTB_DIR "/esp32c3-sha-min.dtb", 0x100) == 0 && mmio);
	TEST_CHECK(athrill_device_reset(runtime) == 0 && read_reg(0x2c) == 0x20200616U);
	TEST_CHECK(read_reg(0xfc) == 0U);
	TEST_CHECK(mmio->read(sha, BASE + 0x100, 4U, &value) == -1);
	TEST_CHECK(mmio->write(sha, BASE + 0x100, 4U, 1U) == -1);
	athrill_device_destroy(runtime);
	TEST_CHECK(!mmio);
}

/* F03. The last column gives the digest of a million copies of 'a'. */
static const char *const digests[3][4] = {
	{
		"a9993e364706816aba3e25717850c26c9cd0d89d",
		"da39a3ee5e6b4b0d3255bfef95601890afd80709",
		"84983e441c3bd26ebaae4aa1f95129e5e54670f1",
		"34aa973cd4c4daa4f61eeb2bdbad27316534016f"
	}, {
		"23097d223405d8228642a477bda255b32aadbce4bda0b3f7e36c9da7",
		"d14a028c2a3a2bc9476102bb288234c415a2b01f828ea62ac5b3e42f",
		"75388b16512776cc5dba5da1fd890150b0c6455cb4f58b1952522525",
		"20794655980c91d8bbb4c1ea97618a4bf03f42581948b2ee4ee7ad67"
	}, {
		"ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad",
		"e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855",
		"248d6a61d20638b8e5c026930c3e6039a33ce45964ff2167f6ecedd419db06c1",
		"cdc76e5c9914fb9281a1c7e284d73e67f1809a48a497200e046d39ccc7112cd0"
	}
};

static void check_digest(const char *expected)
{
	static const char hex[] = "0123456789abcdef";
	char actual[65];
	size_t length = strlen(expected);

	for (size_t i = 0; i < length / 8; i++) {
		uint32 word = read_reg(0x40 + 4U * i);
		for (unsigned j = 0; j < 4; j++) {
			actual[8 * i + 2 * j] = hex[(word >> 4) & 15U];
			actual[8 * i + 2 * j + 1] = hex[word & 15U];
			word >>= 8;
		}
	}
	actual[length] = '\0';
	TEST_CHECK(strcmp(actual, expected) == 0);
}

static void block(const uint8 bytes[64], std_bool first)
{
	uint32 words[16];

	for (unsigned i = 0; i < 16; i++) {
		words[i] = 0U;
		for (unsigned j = 0; j < 4; j++) {
			words[i] |= (uint32)bytes[4 * i + j] << (8 * j);
		}
		write_reg(0x80 + 4 * i, words[i]);
	}
	write_reg(first ? 0x10 : 0x14, 1U);
	TEST_CHECK(read_reg(0x18) == 0U);
	for (unsigned i = 0; i < 16; i++) {
		TEST_CHECK(read_reg(0x80 + 4 * i) == words[i]);
	}
}

static void examples(uint32 mode)
{
	static const char message[] = "abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq";
	uint8 bytes[64] = {'a', 'b', 'c', 0x80};

	write_reg(0, mode);
	bytes[63] = 24;
	block(bytes, TRUE);
	check_digest(digests[mode][0]);

	memset(bytes, 0, sizeof(bytes));
	bytes[0] = 0x80;
	block(bytes, TRUE);
	check_digest(digests[mode][1]);

	memcpy(bytes, message, 56);
	bytes[56] = 0x80;
	block(bytes, TRUE);
	memset(bytes, 0, sizeof(bytes));
	bytes[62] = 1;
	bytes[63] = 0xc0;
	block(bytes, FALSE);
	check_digest(digests[mode][2]);

	memset(bytes, 'a', sizeof(bytes));
	for (unsigned i = 0; i < 1000000U / 64U; i++) {
		block(bytes, i == 0);
	}
	memset(bytes, 0, sizeof(bytes));
	bytes[0] = 0x80;
	bytes[61] = 0x7a;
	bytes[62] = 0x12;
	block(bytes, FALSE);
	check_digest(digests[mode][3]);
}

/* F04. Suspend the two-block message while hashing "abc". */
static void interleave(uint32 mode)
{
	uint8 first[64] = "abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq";
	uint8 second[64] = {[62] = 1, [63] = 0xc0};
	uint8 abc[64] = {'a', 'b', 'c', 0x80, [63] = 24};
	uint32 saved[8];

	write_reg(0, mode);
	first[56] = 0x80;
	block(first, TRUE);
	for (unsigned i = 0; i < 8; i++) {
		saved[i] = read_reg(0x40 + 4 * i);
	}
	block(abc, TRUE);
	check_digest(digests[mode][0]);
	for (unsigned i = 0; i < 8; i++) {
		write_reg(0x40 + 4 * i, saved[i]);
	}
	block(second, FALSE);
	check_digest(digests[mode][2]);
}

static void dma(void)
{
	FILE *log = tmpfile();
	int saved = dup(fileno(stderr));
	char line[128];

	TEST_CHECK(log && saved >= 0 && fflush(stderr) == 0 && dup2(fileno(log), fileno(stderr)) >= 0);
	write_reg(0x1c, 0U);
	write_reg(0x20, 2U);
	TEST_CHECK(fflush(stderr) == 0 && ftell(log) == 0);
	write_reg(0x1c, 1U);
	write_reg(0x20, 1U);
	TEST_CHECK(athrill_device_reset(runtime) == 0);
	write_reg(0x20, 1U);
	TEST_CHECK(fflush(stderr) == 0 && dup2(saved, fileno(stderr)) >= 0);
	close(saved);
	rewind(log);
	TEST_CHECK(fgets(line, sizeof(line), log) && strstr(line, "no DMA"));
	TEST_CHECK(fgets(line, sizeof(line), log) == NULL && feof(log));
	fclose(log);
}

int main(void)
{
	construction();
	TEST_CHECK(build(TEST_DTB_DIR "/esp32c3-sha.dtb", 0x1000) == 0 && mmio);
	TEST_CHECK(athrill_device_reset(runtime) == 0);
	TEST_CHECK(read_reg(0xffc) == 0U);
	for (uint32 mode = 0; mode < 3; mode++) {
		examples(mode);
		interleave(mode);
	}
	dma();
	athrill_device_destroy(runtime);
	TEST_CHECK(!mmio);
	return 0;
}
