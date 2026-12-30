/* SPDX-License-Identifier: MIT */
#ifndef ATHRILL_DEVICE_SHA256_H
#define ATHRILL_DEVICE_SHA256_H

#include <stddef.h>
#include <stdint.h>

/* FIPS 180-4, section 6.2.2. The caller supplies the chaining value and the block in FIPS word order. */
extern const uint32_t athrill_sha256_initial[8];
void athrill_sha256_compress(uint32_t hash[8], const uint32_t words[16]);

void athrill_sha256(const void *data, size_t size, uint8_t digest[32]);

#endif
