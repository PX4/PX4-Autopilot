/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file sockets.h
 *
 * Sockets on the loopback interface. The system chooses every port, so tests can run in parallel.
 */

#pragma once

#include "conformance.h"
#include "reference_gaps.h"

#include <arpa/inet.h>
#include <netinet/in.h>
#include <string.h>
#include <sys/socket.h>

namespace conformance
{

/** How much too early the time limit of a socket may end. */
#ifdef LACKS_EXACT_SOCKET_TIMES
constexpr double kEarlyMs = 4;
#else
constexpr double kEarlyMs = 0;
#endif

inline sockaddr_in loopback(uint16_t port = 0)
{
	sockaddr_in address{};
	address.sin_family = AF_INET;
	address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
	address.sin_port = htons(port);
	return address;
}

inline sockaddr *generic(sockaddr_in &address) { return reinterpret_cast<sockaddr *>(&address); }

inline int bind_to(int fd, sockaddr_in address) { return bind(fd, generic(address), sizeof(address)); }
inline int connect_to(int fd, sockaddr_in address) { return connect(fd, generic(address), sizeof(address)); }

inline ssize_t send_to(int fd, const std::string &data, sockaddr_in address)
{
	return sendto(fd, data.data(), data.size(), 0, generic(address), sizeof(address));
}

/** The address that the system gave to a socket. */
inline sockaddr_in address_of(int fd)
{
	sockaddr_in address{};
	socklen_t length = sizeof(address);
	EXPECT_EQ(getsockname(fd, generic(address), &length), 0);
	EXPECT_EQ(length, sizeof(address));
	return address;
}

/** A socket with a port of its own. */
inline Fd bound_socket(int type)
{
	Fd fd{socket(AF_INET, type, 0)};
	EXPECT_GE(fd, 0);
	EXPECT_EQ(bind_to(fd, loopback()), 0);
	return fd;
}

inline Fd listening_socket(int backlog = 5)
{
	Fd fd = bound_socket(SOCK_STREAM);
	EXPECT_EQ(listen(fd, backlog), 0);
	return fd;
}

/** A port that is closed: it belonged to a socket until a moment ago. */
inline sockaddr_in closed_port(int type)
{
	return address_of(bound_socket(type));
}

/** The two ends of a connection: the first one asked for it, the second one accepted it. */
struct TcpPair {
	TcpPair()
	{
		const Fd listener = listening_socket();
		first.reset(socket(AF_INET, SOCK_STREAM, 0));
		const int result = connect_to(first, address_of(listener));
		EXPECT_EQ(result, 0) << strerror(errno);

		if (result == 0) { // otherwise accept() waits for ever, for example when a stress run has used up the ports
			second.reset(accept(listener, nullptr, nullptr));
		}

		EXPECT_GE(second, 0);
	}

	Fd first;
	Fd second;
};

/** Two sockets that send to each other. */
struct UdpPair {
	UdpPair()
	{
		EXPECT_EQ(connect_to(first, address_of(second)), 0);
		EXPECT_EQ(connect_to(second, address_of(first)), 0);
	}

	Fd first = bound_socket(SOCK_DGRAM);
	Fd second = bound_socket(SOCK_DGRAM);
};

struct UnixPair {
	explicit UnixPair(int type = SOCK_STREAM)
	{
		int fds[2] {-1, -1};
		EXPECT_EQ(socketpair(AF_UNIX, type, 0, fds), 0);
		first.reset(fds[0]);
		second.reset(fds[1]);
	}

	Fd first;
	Fd second;
};

} // namespace conformance
