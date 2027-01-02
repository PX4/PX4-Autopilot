/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file sockets.hpp
 *
 * The other end of a connection, for a program or a thread in the place of px4.
 */
#pragma once

#include "fake_px4.hpp"

#include <connection.hpp>

#include <functional>
#include <stdexcept>

#if defined(_WIN32)
#if !defined(NOMINMAX)
#define NOMINMAX
#endif
#include <winsock2.h>
#include <ws2tcpip.h>
#else
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

#if defined(_WIN32)
using Native = SOCKET;
using Length = int;
#else
using Native = int;
using Length = std::size_t;
#endif

inline Native native(const px4_sitl::Socket &socket) { return static_cast<Native>(socket.handle()); }

inline void check(bool is_good, const char *what) { if (!is_good) { throw std::runtime_error{what}; } }

struct Ends {
	intptr_t program; ///< for somebody who takes it over
	px4_sitl::Socket px4;
};

inline Ends connect()
{
#if defined(_WIN32)
	WSADATA data;
	check(WSAStartup(MAKEWORD(2, 2), &data) == 0, "WSAStartup");
	const px4_sitl::Socket listener{static_cast<intptr_t>(::socket(AF_INET, SOCK_STREAM, 0))};
	sockaddr_in address{};
	address.sin_family = AF_INET;
	address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
	int size = sizeof(address);
	check(::bind(native(listener), reinterpret_cast<const sockaddr *>(&address), size) == 0 && ::listen(native(listener), 1) == 0
	      && ::getsockname(native(listener), reinterpret_cast<sockaddr *>(&address), &size) == 0, "a port");
	px4_sitl::Socket px4{static_cast<intptr_t>(::socket(AF_INET, SOCK_STREAM, 0))};
	check(::connect(native(px4), reinterpret_cast<const sockaddr *>(&address), size) == 0, "connect()");
	return {static_cast<intptr_t>(::accept(native(listener), nullptr, nullptr)), std::move(px4)};
#else
	int ends[2];
	check(::socketpair(AF_UNIX, SOCK_STREAM, 0, ends) == 0, "socketpair()");
	return {ends[0], px4_sitl::Socket{ends[1]}};
#endif
}

/** @return a socket that has this UDP port as a px4 has it, at every address of the computer or at one */
inline px4_sitl::Socket take_port(uint16_t port, uint32_t address = INADDR_ANY)
{
	px4_sitl::Socket socket = px4_sitl::Socket::make(SOCK_DGRAM);
#if defined(_WIN32)
	const BOOL yes = TRUE;
	setsockopt(native(socket), SOL_SOCKET, SO_EXCLUSIVEADDRUSE, reinterpret_cast<const char *>(&yes), sizeof(yes));
#endif
	sockaddr_in place {};
	place.sin_family = AF_INET;
	place.sin_addr.s_addr = htonl(address);
	place.sin_port = htons(port);
	check(::bind(native(socket), reinterpret_cast<const sockaddr *>(&place), sizeof(place)) == 0, "the port");
	return socket;
}

/** @return false if the other side is gone */
inline bool send_all(const px4_sitl::Socket &socket, const Bytes &bytes)
{
#if defined(MSG_NOSIGNAL)
	constexpr int FLAGS = MSG_NOSIGNAL;
#else
	constexpr int FLAGS = 0;
#endif

	for (std::size_t sent = 0; sent < bytes.size();) {
		const auto count = ::send(native(socket), reinterpret_cast<const char *>(bytes.data() + sent), static_cast<Length>(bytes.size() - sent),
					  FLAGS);

		if (count <= 0) { return false; }

		sent += static_cast<std::size_t>(count);
	}

	return true;
}

/** @return the next turn of the program, empty if the program is gone */
inline Bytes receive_turn(const px4_sitl::Socket &socket)
{
	Bytes turn;
	char buffer[4096];

	while (simulator_link::turn_size(turn.data(), turn.size()) == 0) {
		const auto count = ::recv(native(socket), buffer, sizeof(buffer), 0);

		if (count <= 0) { return {}; }

		turn.insert(turn.end(), buffer, buffer + count);
	}

	return turn;
}

/** What px4 does until the program is gone. @param change gets each answer and its number before it goes: 0 is the greeting, 3 that to the
 * first step. It returns false to end */
inline void serve(const px4_sitl::Socket &socket, FakePx4 &px4, const std::function<bool(Bytes &answer, int number)> &change = {})
{
	Bytes answer = px4.greet();

	for (int number = 0; (!change || change(answer, number)) && send_all(socket, answer); number++) {
		const Bytes turn = receive_turn(socket);

		if (turn.empty()) { return; }

		answer = px4.answer(turn);
	}
}
