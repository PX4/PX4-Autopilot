/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file socket.cpp
 *
 * <sys/socket.h> for every kind of socket: blocking, timeouts, flags of calls and general options.
 */

#include "socket.h"
#include "parts.h"

#include <fcntl.h>
#include <pthread.h>
#include <sys/ioctl.h>
#include <sys/socket.h>

namespace px4_posix
{

Socket::Socket(int socket_domain, int socket_type, int socket_protocol, int open_flags) :
	Object(Kind::socket, O_RDWR | open_flags),
	domain(socket_domain),
	type(socket_type),
	protocol(socket_protocol)
{
}

ssize_t Socket::read(void *buffer, size_t count)
{
	bool truncated;
	return receive(buffer, count, 0, nullptr, truncated);
}

ssize_t Socket::write(const void *buffer, size_t count)
{
	return send(buffer, count, 0, nullptr, 0);
}

int Socket::ioctl(unsigned long request, void *argument)
{
	int value;

	switch (request) {
	case FIONREAD:
		value = available();
		break;

	case SIOCATMARK:
		value = at_mark();
		break;

	default:
		return interface_ioctl(request, argument);
	}

	if (value >= 0) {
		*static_cast<int *>(argument) = value;
	}

	return value < 0 ? -1 : 0;
}

namespace
{

Reference<Socket> find_socket(int fd)
{
	return find<Socket>(fd, ENOTSOCK);
}

bool is_blocking(const Socket &socket, int message_flags)
{
	return !(socket.flags & O_NONBLOCK) && !(message_flags & MSG_DONTWAIT);
}

/** Gives an address to the caller, who may have less room than it needs. */
void copy_address(Address &address, struct sockaddr *target, socklen_t *length)
{
	if (target) {
		std::copy_n(address.bytes, std::min<socklen_t>(address.length, *length), reinterpret_cast<unsigned char *>(target));
	}

	if (length) {
		*length = address.length;
	}
}

ssize_t receive(Socket &socket, void *buffer, size_t count, int flags, Address *sender, bool &truncated)
{
	// What arrives in pieces is collected only if the caller wants all of it, and never from datagrams
	const bool collect = (flags & MSG_WAITALL) && !(flags & (MSG_PEEK | MSG_OOB)) && socket.type == SOCK_STREAM;
	const bool blocking = is_blocking(socket, flags);
	const short events = (flags & MSG_OOB) ? URGENT : READABLE;
	size_t received = 0;
	Deadline deadline = NEVER;
	bool had_signal = false;

	do {
		const ssize_t result = retry(socket, events, blocking, [&] {
			return socket.receive(static_cast<char *>(buffer) + received, std::min<size_t>(count - received, INT_MAX),
					      flags & (MSG_PEEK | MSG_OOB), sender, truncated);
		}, deadline, had_signal);

		if (result < 0) {
			return received ? static_cast<ssize_t>(received) : result;
		}

		if (result == 0) {
			break;
		}

		received += result;
	} while (collect && received < count);

	return static_cast<ssize_t>(received);
}

ssize_t receive_from(int fd, void *buffer, size_t count, int flags, struct sockaddr *address, socklen_t *length)
{
	const Reference<Socket> socket = find_socket(fd);

	if (!socket) {
		return -1;
	}

	Address sender;
	bool truncated = false;
	const ssize_t result = receive(*socket, buffer, count, flags, address ? &sender : nullptr, truncated);

	if (result >= 0 && address) {
		copy_address(sender, address, length);
	}

	return result;
}

ssize_t receive_message(int fd, struct msghdr &message, int flags)
{
	const Reference<Socket> socket = find_socket(fd);
	Parts buffer(message.msg_iov, message.msg_iovlen);

	if (!socket || !buffer.allocate(EMSGSIZE)) {
		return -1;
	}

	Address sender;
	bool truncated = false;
	const ssize_t result = receive(*socket, buffer.data(), buffer.size(), flags, message.msg_name ? &sender : nullptr, truncated);

	if (result >= 0) {
		buffer.scatter(result);
		message.msg_flags = truncated ? MSG_TRUNC : 0;
		message.msg_controllen = 0;

		if (message.msg_name) {
			copy_address(sender, static_cast<struct sockaddr *>(message.msg_name), &message.msg_namelen);
		}
	}

	return result;
}

ssize_t send(Socket &socket, const void *buffer, size_t count, int flags, const struct sockaddr *address, socklen_t length)
{
	if (socket.type != SOCK_STREAM && count > INT_MAX) {
		return fail(EMSGSIZE);
	}

	return retry_until_written(socket, count, is_blocking(socket, flags), [&](size_t sent) {
		return socket.send(static_cast<const char *>(buffer) + sent, std::min<size_t>(count - sent, INT_MAX),
				   flags & (MSG_OOB | MSG_DONTROUTE), address, length);
	});
}

ssize_t send_to(int fd, const void *buffer, size_t count, int flags, const struct sockaddr *address, socklen_t length)
{
	const Reference<Socket> socket = find_socket(fd);
	return socket ? send(*socket, buffer, count, flags, address, length) : -1;
}

ssize_t send_message(int fd, const struct msghdr &message, int flags)
{
	const Reference<Socket> socket = find_socket(fd);
	Parts buffer(message.msg_iov, message.msg_iovlen);

	if (!socket || !buffer.allocate(EMSGSIZE)) {
		return -1;
	}

	if (message.msg_controllen) {
		return fail(EOPNOTSUPP);
	}

	buffer.gather();
	return send(*socket, buffer.data(), buffer.size(), flags, static_cast<const struct sockaddr *>(message.msg_name),
		    message.msg_namelen);
}

int accept_connection(int fd, struct sockaddr *address, socklen_t *length, int flags)
{
	const Reference<Socket> socket = find_socket(fd);

	if (!socket) {
		return -1;
	}

	if (flags & ~(SOCK_NONBLOCK | SOCK_CLOEXEC)) {
		return fail(EINVAL);
	}

	Socket *accepted = nullptr;
	Address peer;
	const ssize_t result = retry(*socket, READABLE, is_blocking(*socket, 0), [&] {
		// The number comes first, because a client that has no descriptor in the end would be lost
		accepted = has_free_number() ? socket->accept(peer) : nullptr;
		return accepted ? 0 : -1;
	});

	if (result < 0) {
		return static_cast<int>(result);
	}

	if (flags & SOCK_NONBLOCK) {
		accepted->flags |= O_NONBLOCK;
	}

	const int accepted_fd = install(accepted, (flags & SOCK_CLOEXEC) ? O_CLOEXEC : 0);

	if (accepted_fd >= 0 && address) {
		copy_address(peer, address, length);
	}

	return accepted_fd;
}

int connect_to(int fd, const struct sockaddr *address, socklen_t length)
{
	const Reference<Socket> socket = find_socket(fd);

	if (!socket) {
		return -1;
	}

	if (socket->connect(address, length) == 0) {
		return 0;
	}

	if (errno != EINPROGRESS || !is_blocking(*socket, 0)) {
		return -1;
	}

	// After an interruption or a timeout the connection goes on without the caller
	const int64_t patience = socket->patience(WRITABLE);
	const int ready = wait_until_ready(*socket, WRITABLE, patience < 0 ? NEVER : deadline_after(patience), Restart::never);

	if (ready <= 0) {
		return ready == 0 ? fail(EINPROGRESS) : ready;
	}

	const int error = socket->take_error();
	return error ? fail(error) : 0;
}

/** SO_RCVTIMEO and SO_SNDTIMEO: a time of 0 is no limit. */
int set_timeout(std::atomic<int64_t> &timeout, const void *value, socklen_t length)
{
	if (length < sizeof(struct timeval)) {
		return fail(EINVAL);
	}

	const struct timeval &time = *static_cast<const struct timeval *>(value);

	if (time.tv_usec < 0 || time.tv_usec >= 1000000) {
		return fail(EDOM);
	}

	// Longer than a year counts as no limit
	const bool limited = time.tv_sec >= 0 && time.tv_sec < 366 * 86400 && (time.tv_sec > 0 || time.tv_usec > 0);
	timeout = limited ? time.tv_sec * NS_PER_S + time.tv_usec * INT64_C(1000) : -1;
	return 0;
}

template<class Value>
int return_value(const Value &result, void *value, socklen_t *length)
{
	*length = std::min<socklen_t>(*length, sizeof(result));
	std::copy_n(reinterpret_cast<const char *>(&result), *length, static_cast<char *>(value));
	return 0;
}

int get_timeout(int64_t timeout, void *value, socklen_t *length)
{
	struct timeval time {};

	if (timeout > 0) {
		time.tv_sec = timeout / NS_PER_S;
		time.tv_usec = static_cast<long>(timeout % NS_PER_S / 1000);
	}

	return return_value(time, value, length);
}

ssize_t finish(ssize_t result)
{
	return result == INTERRUPTED ? interrupted() : result;
}

} // namespace

} // namespace px4_posix

using namespace px4_posix;

int px4_posix_socket(int domain, int type, int protocol)
{
	const int open_flags = (type & SOCK_NONBLOCK) ? O_NONBLOCK : 0;
	const int descriptor_flags = (type & SOCK_CLOEXEC) ? O_CLOEXEC : 0;
	type &= ~(SOCK_NONBLOCK | SOCK_CLOEXEC);
	Socket *socket = domain == AF_UNIX ? create_unix_socket(type, open_flags)
			 : create_internet_socket(domain, type, protocol, open_flags);
	return socket ? install(socket, descriptor_flags) : -1;
}

int px4_posix_socketpair(int domain, int type, int, int fds[2])
{
	const int open_flags = (type & SOCK_NONBLOCK) ? O_NONBLOCK : 0;
	const int descriptor_flags = (type & SOCK_CLOEXEC) ? O_CLOEXEC : 0;

	if (domain != AF_UNIX) {
		return fail(domain == AF_INET || domain == AF_INET6 ? EOPNOTSUPP : EAFNOSUPPORT);
	}

	Socket *sockets[2];

	if (!create_unix_socket_pair(type & ~(SOCK_NONBLOCK | SOCK_CLOEXEC), open_flags, sockets)) {
		return -1;
	}

	const int first = install(sockets[0], descriptor_flags);
	const int second = install(sockets[1], descriptor_flags);

	if (first < 0 || second < 0) {
		const int error = errno;

		if (first >= 0) {
			px4_posix_close(first);
		}

		return fail(error);
	}

	fds[0] = first;
	fds[1] = second;
	return 0;
}

int px4_posix_accept(int fd, struct sockaddr *address, socklen_t *length, int flags)
{
	pthread_testcancel();
	return static_cast<int>(finish(accept_connection(fd, address, length, flags)));
}

int px4_posix_connect(int fd, const struct sockaddr *address, socklen_t length)
{
	pthread_testcancel();
	return static_cast<int>(finish(connect_to(fd, address, length)));
}

ssize_t px4_posix_recvfrom(int fd, void *buffer, size_t count, int flags, struct sockaddr *address, socklen_t *length)
{
	pthread_testcancel();
	return finish(receive_from(fd, buffer, count, flags, address, length));
}

ssize_t px4_posix_recvmsg(int fd, struct msghdr *message, int flags)
{
	pthread_testcancel();
	return finish(receive_message(fd, *message, flags));
}

ssize_t px4_posix_sendto(int fd, const void *buffer, size_t count, int flags, const struct sockaddr *address, socklen_t length)
{
	pthread_testcancel();
	return finish(send_to(fd, buffer, count, flags, address, length));
}

ssize_t px4_posix_sendmsg(int fd, const struct msghdr *message, int flags)
{
	pthread_testcancel();
	return finish(send_message(fd, *message, flags));
}

int px4_posix_bind(int fd, const struct sockaddr *address, socklen_t length)
{
	const Reference<Socket> socket = find_socket(fd);
	return socket ? socket->bind(address, length) : -1;
}

int px4_posix_listen(int fd, int backlog)
{
	const Reference<Socket> socket = find_socket(fd);
	return socket ? socket->listen(backlog) : -1;
}

int px4_posix_getsockname(int fd, struct sockaddr *address, socklen_t *length)
{
	const Reference<Socket> socket = find_socket(fd);
	Address own;

	if (!socket || socket->own_address(own) != 0) {
		return -1;
	}

	copy_address(own, address, length);
	return 0;
}

int px4_posix_getpeername(int fd, struct sockaddr *address, socklen_t *length)
{
	const Reference<Socket> socket = find_socket(fd);
	Address peer;

	if (!socket || socket->peer_address(peer) != 0) {
		return -1;
	}

	copy_address(peer, address, length);
	return 0;
}

int px4_posix_getsockopt(int fd, int level, int name, void *value, socklen_t *length)
{
	const Reference<Socket> socket = find_socket(fd);

	if (!socket) {
		return -1;
	}

	if (level == SOL_SOCKET) {
		switch (name) {
		case SO_ERROR:
			return return_value(socket->take_error(), value, length);

		case SO_TYPE:
			return return_value(socket->type, value, length);

		case SO_DOMAIN:
			return return_value(socket->domain, value, length);

		case SO_PROTOCOL:
			return return_value(socket->protocol, value, length);

		case SO_RCVLOWAT:
		case SO_SNDLOWAT:
			return return_value(1, value, length); // Windows wakes a thread for every byte

		case SO_RCVTIMEO:
			return get_timeout(socket->receive_timeout, value, length);

		case SO_SNDTIMEO:
			return get_timeout(socket->send_timeout, value, length);

		case SO_LINGER: {
				const int seconds = socket->linger;
				return return_value(::linger{seconds >= 0, std::max(seconds, 0)}, value, length);
			}

		default:
			break;
		}
	}

	return socket->get_option(level, name, value, *length);
}

int px4_posix_setsockopt(int fd, int level, int name, const void *value, socklen_t length)
{
	const Reference<Socket> socket = find_socket(fd);

	if (!socket) {
		return -1;
	}

	if (level == SOL_SOCKET) {
		switch (name) {
		case SO_RCVTIMEO:
			return set_timeout(socket->receive_timeout, value, length);

		case SO_SNDTIMEO:
			return set_timeout(socket->send_timeout, value, length);

		case SO_LINGER: {
				if (length < sizeof(struct linger)) {
					return fail(EINVAL);
				}

				const struct linger &wanted = *static_cast<const struct linger *>(value);
				const int seconds = wanted.l_onoff ? std::max(wanted.l_linger, 0) : -1;

				if (socket->set_linger(seconds) != 0) {
					return -1; // Winsock takes it for connections only
				}

				socket->linger = seconds;
				return 0;
			}

		default:
			break;
		}
	}

	return socket->set_option(level, name, value, length);
}

int px4_posix_shutdown(int fd, int how)
{
	const Reference<Socket> socket = find_socket(fd);

	if (!socket) {
		return -1;
	}

	if (how != SHUT_RD && how != SHUT_WR && how != SHUT_RDWR) {
		return fail(EINVAL);
	}

	const int result = socket->shutdown(how);
	const int error = errno;
	socket->wake(); // threads that wait for data see the end
	errno = error;
	return result;
}

int px4_posix_sockatmark(int fd)
{
	const Reference<Socket> socket = find_socket(fd);
	return socket ? socket->at_mark() : -1;
}
