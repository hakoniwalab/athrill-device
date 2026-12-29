/* SPDX-License-Identifier: MIT */
#define IMU_TEST_SHARED
#include "test_icm42688p_state.c"

static const Chip chip = {
	&athrill_device_icm20689_model, "invensense,icm20689", 128, 512, 128, 199, 1, 8000000
};

static const Step steps[] = {
	AT(1000), R(0x3b), X(0), AT(9000), X(0), V(0x3a, 0),
	W(0x6b, 0), V(0x3a, 1), W(0x38, 1), W(0x23, 0xf8), W(0x6a, 0x40),
	T(9000, 1000), T(9999, 1), T(10000, 1000), T(10001, 999),
	AT(30000), R(0x74), X(0), X(0), B(12), X(0), X(0),
	R(0x72), X(0), AT(31000), E(22), W(0x1a, 1), R(0x74), X(0), X(0),
	AT(64000), W(0x1c, 0x10), W(0x1d, 3), R(0x74), B(14),
	AT(81000), W(0x19, 1), W(0x6a, 0), AT(90000), R(0x74), X(0), X(0),
	W(0x23, 0), W(0x23, 0xf8), W(0x6a, 0x40), AT(920000),
	V(0x72, 1), E(0xf8), V(0x3a, 1), R(0x74), B(15), X(0), R(0x43), X(0), X(0),
	W(0x6a, 0x44), W(0x19, 0), W(0x1a, 0), AT(928000), R(0x74), B(14),
	W(0x1a, 1), W(0x1a, 0), V(0x72, 0), E(98),
	W(0x6a, 0x44), AT(929000), R(0x74), X(0), W(0x1a, 7), R(0x74), X(0),
	W(0x6b, 0x40), R(0x74), X(0), W(0x6b, 0), AT(940000), R(0x3b), X(0),
	AT(949000), X(0), W(0x1b, 1), W(0x1d, 8), R(0x43), X(0), {RESET, 0, 0}
};

int main(void)
{
	limits(&chip);
	run(&chip, steps, SIZE(steps));
	return 0;
}
