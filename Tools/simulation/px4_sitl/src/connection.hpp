/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file connection.hpp
 *
 * Carries turns to PX4 and its answers back. What they say is none of its business.
 */
#pragma once

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <string>
#include <utility>
#include <vector>

namespace px4_sitl
{

using Deadline = std::chrono::steady_clock::time_point; ///< max(): none

/** @return the rest of the time for functions that take milliseconds, -1 if there is no deadline */
int milliseconds_to(Deadline deadline);

class Connection
{
public:
	virtual ~Connection() = default;

	/** Hand over a whole turn. Does not wait */
	virtual void send(const std::vector<uint8_t> &turn) = 0;

	enum class Event : uint8_t {
		Answer,
		Late,     ///< nothing is lost, receive() can go on waiting
		Closed,   ///< PX4 is gone
		Nonsense, ///< PX4, or whoever that is, does not speak the protocol of the link
	};

	/** Wait for PX4's next turn. The first one is its greeting. @param answer valid until the next call */
	virtual Event receive(Deadline deadline, const uint8_t *&answer, std::size_t &size) = 0;

	/** Nothing more comes, and PX4 may have ended already. If something of it goes on, `problem` gets one more sentence */
	virtual void end(Deadline /*deadline*/, std::string &/*problem*/) {}
};

/** Owns a socket of the operating system */
class Socket
{
public:
	Socket() = default;
	explicit Socket(intptr_t handle) : _handle(handle) {}
	~Socket() { close(); }

	Socket(Socket &&other) noexcept : _handle(std::exchange(other._handle, NONE)) {}
	Socket &operator=(Socket &&other) noexcept { std::swap(_handle, other._handle); return *this; }

	bool is_open() const { return _handle != NONE; }
	intptr_t handle() const { return _handle; }
	void close();

	/** Wait until there is something to read or, if wanted, room to write. @return false when the time is over */
	bool wait(Deadline deadline, bool to_write = false) const;

	/** @param type SOCK_STREAM or SOCK_DGRAM, for IPv4. Children of this program do not get it */
	static Socket make(int type);

	static constexpr intptr_t NONE = -1;

private:
	intptr_t _handle{NONE};
};

/** @return whether px4 can have this UDP port, for all computers or only for programs on this one */
bool is_free(uint16_t port, bool for_all);

/** PX4 behind a stream socket. When this program is gone, however it ends, PX4 notices, and the other way round */
class SocketConnection final : public Connection
{
public:
	explicit SocketConnection(Socket socket);
	~SocketConnection() override;

	SocketConnection(const SocketConnection &) = delete;
	SocketConnection &operator=(const SocketConnection &) = delete;

	void send(const std::vector<uint8_t> &turn) override;
	Event receive(Deadline deadline, const uint8_t *&answer, std::size_t &size) override;

private:
	bool send_more();

	const Socket _socket;
	const int _owner; ///< the process that has made it, because fork() copies it into others
	std::vector<uint8_t> _outgoing{};
	std::size_t _sent{0};
	std::vector<uint8_t> _incoming;
	std::size_t _received{0};
	std::size_t _finished{0}; ///< size of the answer that the caller has got
	bool _is_greeted{false};
};

} // namespace px4_sitl
