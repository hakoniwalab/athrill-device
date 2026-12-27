/* SPDX-License-Identifier: MIT */
#ifndef ATHRILL_DEVICE_NET_H
#define ATHRILL_DEVICE_NET_H

#include <stddef.h>
#include <stdint.h>

/* Holds the full Winsock SOCKET on Windows or the descriptor on POSIX.
 * Check validity with net_socket_valid(). */
typedef struct {
	uintptr_t h;
} NetSocket;

#define NET_SOCKET_INVALID_VALUE UINTPTR_MAX

static inline NetSocket net_socket_invalid(void)
{
	NetSocket s = { NET_SOCKET_INVALID_VALUE };
	return s;
}

static inline int net_socket_valid(NetSocket s)
{
	return s.h != NET_SOCKET_INVALID_VALUE;
}

/* An IPv4 address and port, both in host byte order. */
typedef struct {
	uint32_t ip;
	uint16_t port;
} NetAddr;

#define NET_LOOPBACK 0x7F000001u
#define NET_ANY      0x00000000u

/* Errors are returned as -NET_Exxx and have the same values on every OS. */
enum {
	NET_OK = 0,
	NET_ETIMEDOUT = 1,
	NET_EADDRINUSE,
	NET_ECONNRESET,
	NET_ECONNREFUSED,
	NET_ENOTCONN,
	NET_EMSGSIZE,
	NET_EINVAL,
	NET_ENOMEM,
	NET_EOTHER
};

#define NET_TCP_NODELAY 0x1u

/* Initialize once before opening sockets. Repeated calls are allowed. */
int net_init(void);
/* Test teardown only, after all socket use has ended. */
void net_fini(void);

/* Accepts numeric dotted-decimal IPv4. */
int net_addr_parse(const char *text, uint16_t port, NetAddr *out);
void net_addr_format(const NetAddr *a, char *buf, size_t size);

/* A NULL bind address selects loopback and an ephemeral port. When bind
 * points to an address with port zero, the chosen port is written back. */
int net_tcp_listen(NetAddr *bind, int backlog, NetSocket *out);
int net_udp_open(NetAddr *bind, NetSocket *out);
int net_local_addr(NetSocket s, NetAddr *out);

/* Accepted and connected sockets are blocking. If setting NET_TCP_NODELAY
 * fails, both calls record the error for net_last_os_error() and still
 * return NET_OK with the open socket in *out if all other steps succeed.
 * Connecting to a closed port can take seconds on Windows. */
int net_accept(NetSocket listener, unsigned flags, NetSocket *out);
int net_tcp_connect(const NetAddr *to, unsigned flags, NetSocket *out);

/* Use immediately after opening, before sharing the socket with a thread. */
int net_set_rcvbuf(NetSocket s, int bytes);
/* Bound a blocking send when the peer stops reading: it is -NET_ETIMEDOUT then. */
int net_set_send_timeout(NetSocket s, uint32_t timeout_ms);

/* Returns 1 when a read or accept can proceed, or -NET_ETIMEDOUT if idle.
 * To stop a receiver, set its stop flag and join it before closing. */
int net_wait_readable(NetSocket s, uint32_t timeout_ms);

/* One sender and one receiver may use a socket concurrently. Lengths over
 * INT_MAX return -NET_EMSGSIZE. TCP sends may be partial and TCP EOF is 0. */
long net_send(NetSocket s, const void *buf, size_t len);
long net_recv(NetSocket s, void *buf, size_t cap);
/* A successful sendto sends one complete datagram. A truncated receive
 * returns the copied length and sets *truncated if supplied. */
long net_sendto(NetSocket s, const void *buf, size_t len, const NetAddr *to);
long net_recvfrom(NetSocket s, void *buf, size_t cap, NetAddr *from, int *truncated);

/* Call after other threads are done with the socket. Invalidates *s. */
void net_close(NetSocket *s);
/* Windows rounds up to milliseconds and uses the system timer resolution. */
void net_sleep_us(uint32_t us);

/* The calling thread's last native error. Successful calls preserve it
 * except when net_accept() or net_tcp_connect() records a TCP_NODELAY error. */
int net_last_os_error(void);
const char *net_strerror(int err);

#endif /* ATHRILL_DEVICE_NET_H */
