/* SPDX-License-Identifier: MIT */
#include "bcm_bt_patch.h"
#include "test_check.h"

int main(void)
{
	static BcmPatch patch;
	const uint8 a[] = {0x10, 0x18, 0x21, 0, 0x11, 0x22};
	const uint8 b[] = {0xff, 0xff, 0x23, 0, 0x44, 0x55};
	const uint8 launch[] = {0xff, 0xff, 0xff, 0xff};

	TEST_CHECK(bcm_patch_command(&patch, 0xfc4c, a, sizeof(a)) == HCI_DISALLOWED);
	TEST_CHECK(bcm_patch_command(&patch, 0xfc2e, a, 1) == HCI_INVALID);
	TEST_CHECK(bcm_patch_command(&patch, 0xfc2e, NULL, 0) == HCI_OK);
	TEST_CHECK(bcm_patch_command(&patch, 0xfc4e, launch, 4) == HCI_INVALID);
	TEST_CHECK(bcm_patch_command(&patch, 0xfc4c, a, 4) == HCI_INVALID);
	TEST_CHECK(bcm_patch_command(&patch, 0xfc4c, b, 6) == HCI_INVALID);
	TEST_CHECK(bcm_patch_command(&patch, 0xfc4c, a, 6) == HCI_OK);
	TEST_CHECK(bcm_patch_command(&patch, 0xfc2e, NULL, 0) == HCI_OK);
	TEST_CHECK(!patch.records && !patch.bytes && !patch.ram[0x11810]);
	TEST_CHECK(bcm_patch_command(&patch, 0xfc4c, a, 6) == HCI_OK);
	TEST_CHECK(bcm_patch_command(&patch, 0xfc4c, b, 5) == HCI_OK);
	TEST_CHECK(patch.ram[0x11810] == 0x11 && patch.ram[0x11811] == 0x22);
	TEST_CHECK(patch.ram[RAM_SIZE - 1] == 0x44 && patch.bytes == 3 && patch.records == 2);
	TEST_CHECK(bcm_patch_command(&patch, 0xfc4e, launch, 3) == HCI_INVALID);
	TEST_CHECK(bcm_patch_command(&patch, 0xfc4e, launch, 4) == HCI_OK);
	TEST_CHECK(patch.launched && !patch.loading);
	TEST_CHECK(bcm_patch_command(&patch, 0xfc4c, a, 6) == HCI_DISALLOWED);

	/* The BCM4345C0's second range, with both ends */
	const uint8 low[] = {0, 0, 0x0d, 0, 0x66, 0x77};
	const uint8 high[] = {0xff, 0xff, 0x0d, 0, 0x88, 0x99};
	const uint8 below[] = {0xff, 0xff, 0x0c, 0, 0xaa};
	TEST_CHECK(bcm_patch_command(&patch, 0xfc2e, NULL, 0) == HCI_OK);
	TEST_CHECK(bcm_patch_command(&patch, 0xfc4c, low, 6) == HCI_INVALID);
	patch.rom_fixes = TRUE;
	bcm_patch_reset(&patch);
	TEST_CHECK(bcm_patch_command(&patch, 0xfc2e, NULL, 0) == HCI_OK);
	TEST_CHECK(bcm_patch_command(&patch, 0xfc4c, low, 6) == HCI_OK);
	TEST_CHECK(bcm_patch_command(&patch, 0xfc4c, high, 5) == HCI_OK);
	TEST_CHECK(bcm_patch_command(&patch, 0xfc4c, high, 6) == HCI_INVALID);
	TEST_CHECK(bcm_patch_command(&patch, 0xfc4c, below, 5) == HCI_INVALID);
	TEST_CHECK(bcm_patch_command(&patch, 0xfc4c, a, 6) == HCI_OK);
	TEST_CHECK(patch.first == 0xd0000U && patch.end == 0x211812U && patch.records == 3 && patch.bytes == 5);
	TEST_CHECK(bcm_patch_command(&patch, 0xfc4e, launch, 4) == HCI_OK);
	return 0;
}
