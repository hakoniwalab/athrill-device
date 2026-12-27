/* SPDX-License-Identifier: MIT */
#include "net.h"

#ifdef ATHRILL_DEVICE_NET_TESTING
#include "net_test.h"
#endif

#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <winsock2.h>
#include <ws2tcpip.h>
#include <mstcpip.h>
#include <mswsock.h>
#include <windows.h>

#include <limits.h>
#include <stdio.h>

/* Older MinGW headers omit this Winsock control code. */
#ifndef SIO_UDP_NETRESET
#define SIO_UDP_NETRESET _WSAIOW(IOC_VENDOR, 15)
#endif

#ifdef _MSC_VER
static __declspec(thread) int last_os_error;
#else
static _Thread_local int last_os_error;
#endif
static INIT_ONCE winsock_once = INIT_ONCE_STATIC_INIT;
static int startup_error;
static volatile LONG winsock_started;

static int os_error(int error)
{
	last_os_error = error;
	switch (error) {
	case WSAETIMEDOUT:
		return -NET_ETIMEDOUT;
	case WSAEADDRINUSE:
	case WSAEACCES:
		return -NET_EADDRINUSE;
	case WSAECONNRESET:
	case WSAECONNABORTED:
		return -NET_ECONNRESET;
	case WSAECONNREFUSED:
		return -NET_ECONNREFUSED;
	case WSAENOTCONN:
		return -NET_ENOTCONN;
	case WSAEMSGSIZE:
		return -NET_EMSGSIZE;
	case WSAEINVAL:
	case WSAENOTSOCK:
		return -NET_EINVAL;
	case WSAENOBUFS:
		return -NET_ENOMEM;
	default:
		return -NET_EOTHER;
	}
}

int net_last_os_error(void)
{
	return last_os_error;
}

const char *net_strerror(int err)
{
	switch (err) {
	case NET_OK:
		return "success";
	case -NET_ETIMEDOUT:
		return "timed out";
	case -NET_EADDRINUSE:
		return "address in use";
	case -NET_ECONNRESET:
		return "connection reset";
	case -NET_ECONNREFUSED:
		return "connection refused";
	case -NET_ENOTCONN:
		return "not connected";
	case -NET_EMSGSIZE:
		return "message too large";
	case -NET_EINVAL:
		return "invalid argument";
	case -NET_ENOMEM:
		return "out of memory";
	default:
		return "socket error";
	}
}

static BOOL CALLBACK start_winsock(PINIT_ONCE once, PVOID parameter, PVOID *context)
{
	(void)once;
	(void)parameter;
	(void)context;
	WSADATA data;
	startup_error = WSAStartup(MAKEWORD(2, 2), &data);
	if (startup_error == 0) {
		if (data.wVersion == MAKEWORD(2, 2)) {
			InterlockedExchange(&winsock_started, 1);
		} else {
			startup_error = WSAVERNOTSUPPORTED;
			(void)WSACleanup();
		}
	}
	/* Cache the startup result for all callers, even when it failed. */
	return TRUE;
}

int net_init(void)
{
	if (!InitOnceExecuteOnce(&winsock_once, start_winsock, NULL, NULL)) {
		last_os_error = (int)GetLastError();
		return -NET_EOTHER;
	}
	if (startup_error != 0) {
		last_os_error = startup_error;
		return -NET_EOTHER;
	}
	return NET_OK;
}

void net_fini(void)
{
	if (InterlockedExchange(&winsock_started, 0) != 0 && WSACleanup() == SOCKET_ERROR) {
		last_os_error = WSAGetLastError();
	}
}

int net_addr_parse(const char *text, uint16_t port, NetAddr *out)
{
	if (text == NULL || out == NULL) {
		return -NET_EINVAL;
	}
	struct in_addr ip;
	int result = InetPtonA(AF_INET, text, &ip);
	if (result < 0) {
		last_os_error = WSAGetLastError();
	}
	if (result != 1) {
		return -NET_EINVAL;
	}
	*out = (NetAddr){ ntohl(ip.s_addr), port };
	return NET_OK;
}

void net_addr_format(const NetAddr *a, char *buf, size_t size)
{
	if (a == NULL || buf == NULL || size == 0) {
		return;
	}
	snprintf(buf, size, "%u.%u.%u.%u:%u", (unsigned)(a->ip >> 24),
		(unsigned)((a->ip >> 16) & 255u), (unsigned)((a->ip >> 8) & 255u),
		(unsigned)(a->ip & 255u), (unsigned)a->port);
}

static struct sockaddr_in native_addr(const NetAddr *a)
{
	struct sockaddr_in addr = { 0 };
	addr.sin_family = AF_INET;
	addr.sin_addr.s_addr = htonl(a->ip);
	addr.sin_port = htons(a->port);
	return addr;
}

static NetAddr host_addr(const struct sockaddr_in *addr)
{
	return (NetAddr){ ntohl(addr->sin_addr.s_addr), ntohs(addr->sin_port) };
}

static int set_socket_option(SOCKET s, int level, int option, int value)
{
	if (setsockopt(s, level, option, (const char *)&value, sizeof(value)) == SOCKET_ERROR) {
		return os_error(WSAGetLastError());
	}
	return NET_OK;
}

int net_local_addr(NetSocket s, NetAddr *out)
{
	if (out == NULL || !net_socket_valid(s)) {
		return -NET_EINVAL;
	}
	struct sockaddr_in addr;
	int len = sizeof(addr);
	if (getsockname((SOCKET)s.h, (struct sockaddr *)&addr, &len) == SOCKET_ERROR) {
		return os_error(WSAGetLastError());
	}
	*out = host_addr(&addr);
	return NET_OK;
}

static int bind_socket(SOCKET s, const NetAddr *requested)
{
	int error = set_socket_option(s, SOL_SOCKET, SO_EXCLUSIVEADDRUSE, 1);
	if (error != NET_OK) {
		return error;
	}

	const NetAddr loopback = { NET_LOOPBACK, 0 };
	struct sockaddr_in addr = native_addr(requested != NULL ? requested : &loopback);
	if (bind(s, (const struct sockaddr *)&addr, sizeof(addr)) == SOCKET_ERROR) {
		return os_error(WSAGetLastError());
	}
	return NET_OK;
}

static int finish_open(SOCKET s, int error, NetSocket *out)
{
	if (error != NET_OK) {
		/* Preserve the original error captured before cleanup. */
		(void)closesocket(s);
		return error;
	}
	*out = (NetSocket){ (uintptr_t)s };
	return NET_OK;
}

int net_tcp_listen(NetAddr *bind, int backlog, NetSocket *out)
{
	if (out == NULL) {
		return -NET_EINVAL;
	}
	*out = net_socket_invalid();
	SOCKET s = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
	if (s == INVALID_SOCKET) {
		return os_error(WSAGetLastError());
	}

	int error = bind_socket(s, bind);
	if (error == NET_OK && listen(s, backlog) == SOCKET_ERROR) {
		error = os_error(WSAGetLastError());
	}
	if (error == NET_OK && bind != NULL && bind->port == 0) {
		error = net_local_addr((NetSocket){ (uintptr_t)s }, bind);
	}
	return finish_open(s, error, out);
}

static int disable_udp_reset(SOCKET s, DWORD control)
{
	BOOL disabled = FALSE;
	DWORD returned;
	if (WSAIoctl(s, control, &disabled, sizeof(disabled), NULL, 0,
		&returned, NULL, NULL) == SOCKET_ERROR) {
		return os_error(WSAGetLastError());
	}
	return NET_OK;
}

int net_udp_open(NetAddr *bind, NetSocket *out)
{
	if (out == NULL) {
		return -NET_EINVAL;
	}
	*out = net_socket_invalid();
	SOCKET s = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
	if (s == INVALID_SOCKET) {
		return os_error(WSAGetLastError());
	}

	int error = bind_socket(s, bind);
	if (error == NET_OK) {
		error = disable_udp_reset(s, SIO_UDP_CONNRESET);
	}
	if (error == NET_OK) {
		error = disable_udp_reset(s, SIO_UDP_NETRESET);
	}
	if (error == NET_OK && bind != NULL && bind->port == 0) {
		error = net_local_addr((NetSocket){ (uintptr_t)s }, bind);
	}
	return finish_open(s, error, out);
}

static int configure_tcp(SOCKET s, unsigned flags)
{
	if ((flags & NET_TCP_NODELAY) != 0) {
		(void)set_socket_option(s, IPPROTO_TCP, TCP_NODELAY, 1);
	}
	return NET_OK;
}

int net_accept(NetSocket listener, unsigned flags, NetSocket *out)
{
	if (out == NULL) {
		return -NET_EINVAL;
	}
	*out = net_socket_invalid();
	if (!net_socket_valid(listener)) {
		return -NET_EINVAL;
	}

	SOCKET s = accept((SOCKET)listener.h, NULL, NULL);
	if (s == INVALID_SOCKET) {
		return os_error(WSAGetLastError());
	}
	u_long nonblocking = 0;
	int error = NET_OK;
	if (ioctlsocket(s, (long)FIONBIO, &nonblocking) == SOCKET_ERROR) {
		error = os_error(WSAGetLastError());
	} else {
		error = configure_tcp(s, flags);
	}
	return finish_open(s, error, out);
}

int net_tcp_connect(const NetAddr *to, unsigned flags, NetSocket *out)
{
	if (out == NULL) {
		return -NET_EINVAL;
	}
	*out = net_socket_invalid();
	if (to == NULL) {
		return -NET_EINVAL;
	}

	SOCKET s = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
	if (s == INVALID_SOCKET) {
		return os_error(WSAGetLastError());
	}
	struct sockaddr_in addr = native_addr(to);
	int error = configure_tcp(s, flags);
	if (error == NET_OK && connect(s, (const struct sockaddr *)&addr, sizeof(addr)) == SOCKET_ERROR) {
		error = os_error(WSAGetLastError());
	}
	return finish_open(s, error, out);
}

int net_set_rcvbuf(NetSocket s, int bytes)
{
	if (!net_socket_valid(s) || bytes <= 0) {
		return -NET_EINVAL;
	}
	return set_socket_option((SOCKET)s.h, SOL_SOCKET, SO_RCVBUF, bytes);
}

int net_set_send_timeout(NetSocket s, uint32_t timeout_ms)
{
	if (!net_socket_valid(s) || timeout_ms == 0u || timeout_ms > INT_MAX) {
		return -NET_EINVAL;
	}
	return set_socket_option((SOCKET)s.h, SOL_SOCKET, SO_SNDTIMEO, (int)timeout_ms);
}

int net_wait_readable(NetSocket s, uint32_t timeout_ms)
{
	if (!net_socket_valid(s)) {
		return -NET_EINVAL;
	}
	fd_set read_set;
	FD_ZERO(&read_set);
	FD_SET((SOCKET)s.h, &read_set);
	struct timeval timeout = { (long)(timeout_ms / 1000u), (long)(timeout_ms % 1000u) * 1000L };
	int result = select(0, &read_set, NULL, NULL, &timeout);
	if (result == SOCKET_ERROR) {
		return os_error(WSAGetLastError());
	}
	return result == 0 ? -NET_ETIMEDOUT : 1;
}

long net_send(NetSocket s, const void *buf, size_t len)
{
	if (len > INT_MAX) {
		return -NET_EMSGSIZE;
	}
	if (!net_socket_valid(s) || (buf == NULL && len != 0)) {
		return -NET_EINVAL;
	}
	char empty = 0;
	int result = send((SOCKET)s.h, buf != NULL ? (const char *)buf : &empty, (int)len, 0);
	return result == SOCKET_ERROR ? os_error(WSAGetLastError()) : result;
}

long net_recv(NetSocket s, void *buf, size_t cap)
{
	if (cap > INT_MAX) {
		return -NET_EMSGSIZE;
	}
	if (!net_socket_valid(s) || (buf == NULL && cap != 0)) {
		return -NET_EINVAL;
	}
	char empty;
	int result = recv((SOCKET)s.h, buf != NULL ? (char *)buf : &empty, (int)cap, 0);
	return result == SOCKET_ERROR ? os_error(WSAGetLastError()) : result;
}

long net_sendto(NetSocket s, const void *buf, size_t len, const NetAddr *to)
{
	if (len > INT_MAX) {
		return -NET_EMSGSIZE;
	}
	if (!net_socket_valid(s) || (buf == NULL && len != 0) || to == NULL) {
		return -NET_EINVAL;
	}
	char empty = 0;
	struct sockaddr_in addr = native_addr(to);
	int result = sendto((SOCKET)s.h, buf != NULL ? (const char *)buf : &empty, (int)len, 0,
		(const struct sockaddr *)&addr, sizeof(addr));
	return result == SOCKET_ERROR ? os_error(WSAGetLastError()) : result;
}

long net_recvfrom(NetSocket s, void *buf, size_t cap, NetAddr *from, int *truncated)
{
	if (cap > INT_MAX) {
		return -NET_EMSGSIZE;
	}
	if (!net_socket_valid(s) || (buf == NULL && cap != 0)) {
		return -NET_EINVAL;
	}
	char empty;
	for (;;) {
		struct sockaddr_in addr = { 0 };
		int addr_len = sizeof(addr);
		int cut = 0;
		int result = recvfrom((SOCKET)s.h, buf != NULL ? (char *)buf : &empty, (int)cap, 0,
			(struct sockaddr *)&addr, &addr_len);
		if (result == SOCKET_ERROR) {
			int error = WSAGetLastError();
			if (error == WSAECONNRESET || error == WSAENETRESET) {
				continue;
			}
			if (error != WSAEMSGSIZE) {
				return os_error(error);
			}
			result = (int)cap;
			cut = 1;
		}
		if (from != NULL) {
			*from = host_addr(&addr);
		}
		if (truncated != NULL) {
			*truncated = cut;
		}
		return result;
	}
}

void net_close(NetSocket *s)
{
	if (s == NULL || !net_socket_valid(*s)) {
		return;
	}
	SOCKET handle = (SOCKET)s->h;
	*s = net_socket_invalid();
	if (closesocket(handle) == SOCKET_ERROR) {
		last_os_error = WSAGetLastError();
	}
}

void net_sleep_us(uint32_t us)
{
	Sleep((DWORD)(((uint64_t)us + 999u) / 1000u));
}

#ifdef ATHRILL_DEVICE_NET_TESTING
int net_test_get_nodelay(NetSocket s)
{
	if (!net_socket_valid(s)) {
		return -NET_EINVAL;
	}
	int value;
	int size = sizeof(value);
	if (getsockopt((SOCKET)s.h, IPPROTO_TCP, TCP_NODELAY, (char *)&value, &size) == SOCKET_ERROR) {
		return os_error(WSAGetLastError());
	}
	return value != 0;
}
#endif
