/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file socket.h
 *
 * What <sys/socket.h> needs from a socket. There are two kinds: InternetSocket is one of Winsock,
 * UnixSocket is a named pipe.
 *
 * As with every Object, no function blocks. The callers in socket.cpp do that, with the timeouts of
 * SO_RCVTIMEO and SO_SNDTIMEO, which are kept here: Winsock's own timeouts leave a socket in a state
 * that is not defined.
 *
 * This header names no type of <sys/socket.h>, so that it can be used next to <winsock2.h>.
 */

#pragma once

#include "descriptor.h"

struct sockaddr;

namespace px4_posix
{

/** The address of a socket. As large as struct sockaddr_storage. */
struct Address {
	alignas(8) unsigned char bytes[128];
	unsigned int length;

	struct sockaddr *get() { return reinterpret_cast<struct sockaddr *>(bytes); }
	const struct sockaddr *get() const { return reinterpret_cast<const struct sockaddr *>(bytes); }
};

class Socket : public Object
{
public:
	static constexpr Kind object_kind = Kind::socket;

	/** @param open_flags O_NONBLOCK or 0 */
	Socket(int socket_domain, int socket_type, int socket_protocol, int open_flags);

	const int domain;
	const int type; ///< without flags
	const int protocol;

	virtual int bind(const struct sockaddr *address, unsigned int length) = 0;
	virtual int listen(int backlog) = 0;

	/** The next connection, or null with errno: EAGAIN if there is none. */
	virtual Socket *accept(Address &peer) = 0;

	/** Starts to connect. Fails with EINPROGRESS if that takes time. Then the socket becomes writable. */
	virtual int connect(const struct sockaddr *address, unsigned int length) = 0;

	/** The errno of an error that no function has returned yet, or 0. Asking for it resets it. */
	virtual int take_error() = 0;

	virtual int own_address(Address &address) = 0;
	virtual int peer_address(Address &address) = 0;

	/**
	 * Receives what is there.
	 *
	 * @param flags MSG_PEEK or MSG_OOB. Others have been dealt with
	 * @param sender null if the caller does not want the address
	 * @param truncated becomes true if a datagram was longer than the buffer
	 */
	virtual ssize_t receive(void *buffer, size_t count, int flags, Address *sender, bool &truncated) = 0;

	/** Sends what fits. `receiver` is null for a connected socket. */
	virtual ssize_t send(const void *buffer, size_t count, int flags, const struct sockaddr *receiver, unsigned int length) = 0;

	/** @param how SHUT_RD, SHUT_WR or SHUT_RDWR */
	virtual int shutdown(int how) = 0;

	/** 1 if the next byte to read is the one after out-of-band data, else 0. */
	virtual int at_mark() = 0;

	/** Bytes that can be received. */
	virtual int available() = 0;

	/** Options whose values need no translation. SO_ERROR, SO_TYPE, timeouts and others are done by the callers. */
	virtual int get_option(int level, int name, void *value, unsigned int &length) = 0;
	virtual int set_option(int level, int name, const void *value, unsigned int length) = 0;

	/** SO_LINGER: close() waits up to `seconds` for data that is not sent yet, -1 is off. */
	virtual int set_linger(int seconds) = 0;

	ssize_t read(void *buffer, size_t count) override;
	ssize_t write(const void *buffer, size_t count) override;
	int ioctl(unsigned long request, void *argument) override;

	int64_t patience(short events) const override { return events == READABLE ? receive_timeout : send_timeout; }

	// Nanoseconds, -1 is no limit
	std::atomic<int64_t> receive_timeout{-1};
	std::atomic<int64_t> send_timeout{-1};
	std::atomic<int> linger{-1};

	HANDLE runtime_handle() const override { return nullptr; }
};

/** Null with errno if Windows does not have such a socket. In internet_socket.cpp. */
Socket *create_internet_socket(int domain, int type, int protocol, int open_flags);

/**
 * Starts Winsock for the first function that needs it. It runs until the process ends, and not only
 * while there are sockets: when the last user in the process ends it, Wine closes all sockets in a list
 * without a lock. A thread that is in socket() or close() at that moment loses its socket, or closes a
 * handle that belongs to another thread by then (WSACleanup() in dlls/ws2_32/socket.c).
 */
void start_winsock();

/**
 * The last thing that a program does. Windows resets the connections that a process leaves open, and the peer
 * loses what it has not read yet. If they are closed, Windows sends everything, also after the end of the process.
 *
 * And if a program ended while one of its threads sends, the server of Wine would keep the socket, and with it
 * the port, until it ends itself (server/async.c of Wine 11: async_destroy() does not give back the reference
 * of the request). So a second px4 could not use the ports of the first.
 */
void stop_internet_sockets();

/** In unix_socket.cpp. */
Socket *create_unix_socket(int type, int open_flags);
bool create_unix_socket_pair(int type, int open_flags, Socket *sockets[2]);

/** The requests SIOCGIF... of ioctl(), which work on any socket. In net_interface.cpp. */
int interface_ioctl(unsigned long request, void *argument);

} // namespace px4_posix
