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
	return 0;
}
