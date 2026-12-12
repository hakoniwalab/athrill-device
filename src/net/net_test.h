/* SPDX-License-Identifier: MIT */
#ifndef ATHRILL_DEVICE_NET_TEST_H
#define ATHRILL_DEVICE_NET_TEST_H

#include "net.h"

/* Built only when BUILD_TESTING is enabled. Returns 0, 1, or -NET_Exxx. */
int net_test_get_nodelay(NetSocket s);

#endif /* ATHRILL_DEVICE_NET_TEST_H */
