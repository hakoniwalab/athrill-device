/* SPDX-License-Identifier: MIT */
#include "net.h"

#ifdef ATHRILL_DEVICE_NET_TESTING
#include "net_test.h"
#endif

#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <limits.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <stdio.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <sys/uio.h>
#include <time.h>
#include <unistd.h>

#if !defined(MSG_NOSIGNAL) && !defined(SO_NOSIGPIPE)
#error "Socket sends require MSG_NOSIGNAL or SO_NOSIGPIPE"
#endif

static _Thread_local int last_os_error;

static int os_error(int error)
{
	last_os_error = error;
	switch (error) {
	case EAGAIN:
		return -NET_ETIMEDOUT;
	case EADDRINUSE:
		return -NET_EADDRINUSE;
	case ECONNRESET:
	case EPIPE:
	case ECONNABORTED:
		return -NET_ECONNRESET;
	case ECONNREFUSED:
		return -NET_ECONNREFUSED;
	case ENOTCONN:
		return -NET_ENOTCONN;
	case EMSGSIZE:
		return -NET_EMSGSIZE;
	case EINVAL:
	case EAFNOSUPPORT:
	case EBADF:
		return -NET_EINVAL;
	case ENOMEM:
	case ENOBUFS:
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

int net_init(void)
{
	return NET_OK;
}

void net_fini(void)
{
}

int net_addr_parse(const char *text, uint16_t port, NetAddr *out)
{
	if (text == NULL || out == NULL) {
		return -NET_EINVAL;
	}
	struct in_addr ip;
	int result = inet_pton(AF_INET, text, &ip);
	if (result < 0) {
		last_os_error = errno;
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

static int create_socket(int type)
{
	int fd;
	do {
		fd = socket(AF_INET, type, 0);
	} while (fd < 0 && errno == EINTR);
	return fd;
}

static int set_socket_option(int fd, int level, int option, int value)
{
	int result;
	do {
		result = setsockopt(fd, level, option, &value, sizeof(value));
	} while (result < 0 && errno == EINTR);
	return result < 0 ? os_error(errno) : NET_OK;
}

int net_local_addr(NetSocket s, NetAddr *out)
{
	if (out == NULL || !net_socket_valid(s)) {
		return -NET_EINVAL;
	}
	struct sockaddr_in addr;
	int result;
	do {
		socklen_t len = sizeof(addr);
		result = getsockname((int)s.h, (struct sockaddr *)&addr, &len);
	} while (result < 0 && errno == EINTR);
	if (result < 0) {
		return os_error(errno);
	}
	*out = host_addr(&addr);
	return NET_OK;
}

static int bind_socket(int fd, const NetAddr *requested)
{
	const NetAddr loopback = { NET_LOOPBACK, 0 };
	struct sockaddr_in addr = native_addr(requested != NULL ? requested : &loopback);
	int result;
	do {
		result = bind(fd, (const struct sockaddr *)&addr, sizeof(addr));
	} while (result < 0 && errno == EINTR);
	return result < 0 ? os_error(errno) : NET_OK;
}

static int listen_socket(int fd, int backlog)
{
	int result;
	do {
		result = listen(fd, backlog);
	} while (result < 0 && errno == EINTR);
	return result < 0 ? os_error(errno) : NET_OK;
}

static int finish_open(int fd, int error, NetSocket *out)
{
	if (error != NET_OK) {
		/* Preserve the original error captured before cleanup. */
		(void)close(fd);
		return error;
	}
	*out = (NetSocket){ (uintptr_t)fd };
	return NET_OK;
}

int net_tcp_listen(NetAddr *bind, int backlog, NetSocket *out)
{
	if (out == NULL) {
		return -NET_EINVAL;
	}
	*out = net_socket_invalid();
	int fd = create_socket(SOCK_STREAM);
	if (fd < 0) {
		return os_error(errno);
	}

	int error = set_socket_option(fd, SOL_SOCKET, SO_REUSEADDR, 1);
	if (error == NET_OK) {
		error = bind_socket(fd, bind);
	}
	if (error == NET_OK) {
		error = listen_socket(fd, backlog);
	}
	if (error == NET_OK && bind != NULL && bind->port == 0) {
		error = net_local_addr((NetSocket){ (uintptr_t)fd }, bind);
	}
	return finish_open(fd, error, out);
}

int net_udp_open(NetAddr *bind, NetSocket *out)
{
	if (out == NULL) {
		return -NET_EINVAL;
	}
	*out = net_socket_invalid();
	int fd = create_socket(SOCK_DGRAM);
	if (fd < 0) {
		return os_error(errno);
	}

	int error = bind_socket(fd, bind);
	if (error == NET_OK && bind != NULL && bind->port == 0) {
		error = net_local_addr((NetSocket){ (uintptr_t)fd }, bind);
	}
	return finish_open(fd, error, out);
}

static int set_blocking(int fd)
{
	int flags;
	do {
		flags = fcntl(fd, F_GETFL);
	} while (flags < 0 && errno == EINTR);
	if (flags < 0) {
		return os_error(errno);
	}

	int result;
	do {
		result = fcntl(fd, F_SETFL, flags & ~O_NONBLOCK);
	} while (result < 0 && errno == EINTR);
	return result < 0 ? os_error(errno) : NET_OK;
}

static int configure_tcp(int fd, unsigned flags)
{
#ifdef SO_NOSIGPIPE
	int error = set_socket_option(fd, SOL_SOCKET, SO_NOSIGPIPE, 1);
	if (error != NET_OK) {
		return error;
	}
#endif
	if ((flags & NET_TCP_NODELAY) != 0) {
		(void)set_socket_option(fd, IPPROTO_TCP, TCP_NODELAY, 1);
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

	int fd;
	do {
		fd = accept((int)listener.h, NULL, NULL);
	} while (fd < 0 && errno == EINTR);
	if (fd < 0) {
		return os_error(errno);
	}
	int error = set_blocking(fd);
	if (error == NET_OK) {
		error = configure_tcp(fd, flags);
	}
	return finish_open(fd, error, out);
}

static int get_socket_option(int fd, int level, int option, int *value)
{
	int result;
	do {
		socklen_t size = sizeof(*value);
		result = getsockopt(fd, level, option, value, &size);
	} while (result < 0 && errno == EINTR);
	return result < 0 ? os_error(errno) : NET_OK;
}

static int finish_connect(int fd)
{
	/* An interrupted blocking connect continues asynchronously. */
	struct pollfd ready = { .fd = fd, .events = POLLOUT };
	int result;
	do {
		result = poll(&ready, 1, -1);
	} while (result < 0 && errno == EINTR);
	if (result < 0) {
		return os_error(errno);
	}

	int connect_error;
	int error = get_socket_option(fd, SOL_SOCKET, SO_ERROR, &connect_error);
	if (error != NET_OK) {
		return error;
	}
	return connect_error == 0 ? NET_OK : os_error(connect_error);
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

	int fd = create_socket(SOCK_STREAM);
	if (fd < 0) {
		return os_error(errno);
	}
	struct sockaddr_in addr = native_addr(to);
	int error = configure_tcp(fd, flags);
	if (error == NET_OK && connect(fd, (const struct sockaddr *)&addr, sizeof(addr)) < 0) {
		error = errno == EINTR ? finish_connect(fd) : os_error(errno);
	}
	return finish_open(fd, error, out);
}

int net_set_rcvbuf(NetSocket s, int bytes)
{
	if (!net_socket_valid(s) || bytes <= 0) {
		return -NET_EINVAL;
	}
	return set_socket_option((int)s.h, SOL_SOCKET, SO_RCVBUF, bytes);
}

int net_set_send_timeout(NetSocket s, uint32_t timeout_ms)
{
	struct timeval timeout = { timeout_ms / 1000u, (timeout_ms % 1000u) * 1000u };

	if (!net_socket_valid(s) || timeout_ms == 0u) {
		return -NET_EINVAL;
	}
	if (setsockopt((int)s.h, SOL_SOCKET, SO_SNDTIMEO, &timeout, sizeof(timeout)) < 0) {
		return os_error(errno);
	}
	return NET_OK;
}

static int monotonic_ns(uint64_t *ns)
{
	struct timespec now;
	if (clock_gettime(CLOCK_MONOTONIC, &now) < 0) {
		return os_error(errno);
	}
	*ns = (uint64_t)now.tv_sec * 1000000000u + (uint64_t)now.tv_nsec;
	return NET_OK;
}

int net_wait_readable(NetSocket s, uint32_t timeout_ms)
{
	if (!net_socket_valid(s)) {
		return -NET_EINVAL;
	}
	uint64_t now;
	int error = monotonic_ns(&now);
	if (error != NET_OK) {
		return error;
	}
	uint64_t deadline = now + (uint64_t)timeout_ms * 1000000u;
	struct pollfd ready = { .fd = (int)s.h, .events = POLLIN };

	for (;;) {
		uint64_t remaining_ms = (deadline - now + 999999u) / 1000000u;
		int interval = remaining_ms > INT_MAX ? INT_MAX : (int)remaining_ms;
		int result = poll(&ready, 1, interval);
		if (result > 0) {
			if ((ready.revents & POLLNVAL) != 0) {
				return os_error(EBADF);
			}
			/* A pending socket error or hangup can also be read. */
			return 1;
		}
		if (result < 0 && errno != EINTR) {
			return os_error(errno);
		}
		if (result == 0 && remaining_ms <= INT_MAX) {
			return -NET_ETIMEDOUT;
		}

		error = monotonic_ns(&now);
		if (error != NET_OK) {
			return error;
		}
		if (now >= deadline) {
			return -NET_ETIMEDOUT;
		}
	}
}

long net_send(NetSocket s, const void *buf, size_t len)
{
	if (len > INT_MAX) {
		return -NET_EMSGSIZE;
	}
	if (!net_socket_valid(s) || (buf == NULL && len != 0)) {
		return -NET_EINVAL;
	}
	int flags = 0;
#ifdef MSG_NOSIGNAL
	flags = MSG_NOSIGNAL;
#endif
	ssize_t result;
	do {
		result = send((int)s.h, buf, len, flags);
	} while (result < 0 && errno == EINTR);
	return result < 0 ? os_error(errno) : (long)result;
}

long net_recv(NetSocket s, void *buf, size_t cap)
{
	if (cap > INT_MAX) {
		return -NET_EMSGSIZE;
	}
	if (!net_socket_valid(s) || (buf == NULL && cap != 0)) {
		return -NET_EINVAL;
	}
	ssize_t result;
	do {
		result = recv((int)s.h, buf, cap, 0);
	} while (result < 0 && errno == EINTR);
	return result < 0 ? os_error(errno) : (long)result;
}

long net_sendto(NetSocket s, const void *buf, size_t len, const NetAddr *to)
{
	if (len > INT_MAX) {
		return -NET_EMSGSIZE;
	}
	if (!net_socket_valid(s) || (buf == NULL && len != 0) || to == NULL) {
		return -NET_EINVAL;
	}
	struct sockaddr_in addr = native_addr(to);
	ssize_t result;
	do {
		result = sendto((int)s.h, buf, len, 0, (const struct sockaddr *)&addr, sizeof(addr));
	} while (result < 0 && errno == EINTR);
	return result < 0 ? os_error(errno) : (long)result;
}

long net_recvfrom(NetSocket s, void *buf, size_t cap, NetAddr *from, int *truncated)
{
	if (cap > INT_MAX) {
		return -NET_EMSGSIZE;
	}
	if (!net_socket_valid(s) || (buf == NULL && cap != 0)) {
		return -NET_EINVAL;
	}

	struct sockaddr_in addr;
	struct iovec data = { .iov_base = buf, .iov_len = cap };
	for (;;) {
		struct msghdr msg = { 0 };
		msg.msg_name = &addr;
		msg.msg_namelen = sizeof(addr);
		msg.msg_iov = &data;
		msg.msg_iovlen = 1;

		ssize_t result = recvmsg((int)s.h, &msg, 0);
		if (result < 0) {
			int error = errno;
			if (error == EINTR || error == ECONNREFUSED) {
				continue;
			}
			return os_error(error);
		}
		if (from != NULL) {
			*from = host_addr(&addr);
		}
		if (truncated != NULL) {
			*truncated = (msg.msg_flags & MSG_TRUNC) != 0;
		}
		return (long)result;
	}
}

void net_close(NetSocket *s)
{
	if (s == NULL || !net_socket_valid(*s)) {
		return;
	}
	int fd = (int)s->h;
	*s = net_socket_invalid();
	/* Linux and macOS may release the descriptor before close reports an
	 * error. Retrying could close a descriptor another thread just opened. */
	if (close(fd) < 0) {
		last_os_error = errno;
	}
}

void net_sleep_us(uint32_t us)
{
	struct timespec remaining = { us / 1000000u, (long)(us % 1000000u) * 1000L };
	while (nanosleep(&remaining, &remaining) < 0) {
		if (errno != EINTR) {
			last_os_error = errno;
			return;
		}
	}
}

#ifdef ATHRILL_DEVICE_NET_TESTING
int net_test_get_nodelay(NetSocket s)
{
	if (!net_socket_valid(s)) {
		return -NET_EINVAL;
	}
	int value;
	int error = get_socket_option((int)s.h, IPPROTO_TCP, TCP_NODELAY, &value);
	return error == NET_OK ? (value != 0) : error;
}
#endif
