/*
 * Native Windows (MSVC) only: BSD sockets come from Winsock 2. Athrill core
 * calls WSAStartup at start-up (winsock_init in main.cpp); a socket is closed
 * with closesocket(), not close(), so callers keep that difference themselves.
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#ifndef ATHRILL_DEVICE_COMPAT_SYS_SOCKET_H
#define ATHRILL_DEVICE_COMPAT_SYS_SOCKET_H

#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <winsock2.h>
#include <ws2tcpip.h>
#include <windows.h>

#endif /* ATHRILL_DEVICE_COMPAT_SYS_SOCKET_H */
