/* SPDX-License-Identifier: MIT */
#define IMU_TEST_SHARED
#include "test_icm42688p_state.c"

static const Chip chips[] = {
	{&athrill_device_bmi055_model, "bosch,bma280", 64, 192, 64, 105, 0, 8000000},
	{&athrill_device_bmi055_model, "bosch,bmg160", 64, 600, 64, 105, 0, 8000000}
};

static const Step steps[] = {
	AT(1000), R(2), X(0), AT(9000), X(0), R(0x0a), X(0),
	W(0x10, 0x09), W(0x10, 0x0f),
	W(0x17, 0x40), W(0x1a, 2), W(0x30, 2), W(0x15, 0x40), W(0x18, 4),
	W(0x1e, 0x80), W(0x3d, 2), W(0x13, 0x80), W(0x3e, 0x80),
	T(10000, 6000), T(15999, 1), T(16000, 8000), T(16001, 7999),
	AT(98000), R(0x3f), X(0), X(0), X(0), B(3), X(0), X(0),
	W(0x13, 0), W(0x0f, 5), R(0x3f), B(7), AT(150000), W(0x10, 0x0e),
	AT(201000), R(0x3f), B(11), R(2), X(0), AT(203000), X(0),
	W(0x3e, 0), V(0x0a, 0), W(0x10, 0x0f), W(0x13, 0x80), W(0x3e, 0x80),
	AT(220000), R(0x3f), X(0), AT(900000), X(0), B(4), R(0x0e), X(0),
	AT(1800000), R(0x0e), X(0), R(0x0e), X(0), W(0x13, 0), W(0x10, 0x0e),
	AT(1900000), R(2), X(0), AT(1910000), X(0), W(0x3e, 0), W(0x3e, 0x40),
	AT(2000000), R(0x3f), X(0), X(0), W(0x14, 0xb6)
};

static void retained_step(void)
{
	Chip chip = chips[0];
	chip.frequency = 1000;
	Host a = {.chip = &chip}, b = {.chip = &chip, .restoring = TRUE};
	start(&a);
	start(&b);
	step(&a, (Step)W(0x10, 9));
	step(&a, (Step)W(0x13, 0x80));
	step(&a, (Step)W(0x30, 2));
	step(&a, (Step)W(0x3e, 0x80));
	a.checking = b.checking = TRUE;
	state_check(chip.model->state, a.device, b.device);
	StateBuffer image = {0};
	save(&a, &image);
	size_t offset = chip.hi + 8 + chip.store;
	memset(image.data + offset, 0, 8);
	reject(&a, &image, offset, 0);
	reject(&a, &image, offset + 7, 0x80);
	free(image.data);
	a.checking = b.checking = b.restoring = FALSE;
	step(&a, (Step)AT(64));
	step(&b, (Step)AT(64));
	step(&a, (Step)V(0x0e, 2));
	step(&b, (Step)V(0x0e, 2));
	compare(&a, &b);
	chip.model->destroy(a.device);
	chip.model->destroy(b.device);
}

int main(void)
{
	retained_step();
	for (size_t i = 0; i < SIZE(chips); i++) {
		limits(&chips[i]);
		run(&chips[i], steps, SIZE(steps));
	}
	return 0;
}
