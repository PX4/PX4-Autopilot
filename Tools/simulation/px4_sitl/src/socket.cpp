/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "connection.hpp"
#include "link_protocol.hpp"

#include <algorithm>
#include <climits>
#include <cstring>

#if defined(_WIN32)
#if !defined(NOMINMAX)
#define NOMINMAX // std::min()
#endif
#include <winsock2.h>
#include <ws2tcpip.h>
#else
#include <cerrno>
#include <fcntl.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

namespace px4_sitl
{

namespace
{

// What the two kinds of sockets call differently
#if defined(_WIN32)

using Native = SOCKET;
using Pollable = WSAPOLLFD;
constexpr int SHUT_RDWR = SD_BOTH;
constexpr int SEND_FLAGS = 0;

Native new_socket(int type)
{
	// Stays until the program ends, because a Vehicle can be a global object
	static const int error = [] { WSADATA data; return WSAStartup(MAKEWORD(2, 2), &data); }();
	return (error != 0) ? INVALID_SOCKET : WSASocketW(AF_INET, type, 0, nullptr, 0, WSA_FLAG_OVERLAPPED | WSA_FLAG_NO_HANDLE_INHERIT);
}

bool is_only_busy() { return WSAGetLastError() == WSAEWOULDBLOCK; }
int length(std::size_t size) { return static_cast<int>(size); }
int poll_one(Pollable &item, int timeout_ms) { return WSAPoll(&item, 1, timeout_ms); }
void close_native(Native socket) { closesocket(socket); }
void never_block(Native socket) { unsigned long yes = 1; ioctlsocket(socket, static_cast<long>(FIONBIO), &yes); }
int this_process() { return static_cast<int>(GetCurrentProcessId()); }

#else

using Native = int;
using Pollable = pollfd;
#if defined(MSG_NOSIGNAL)
constexpr int SEND_FLAGS = MSG_NOSIGNAL; // a px4 that is gone is no reason for a signal
#else
constexpr int SEND_FLAGS = 0; // macOS has SO_NOSIGPIPE
#endif

Native new_socket(int type)
{
	const int socket = ::socket(AF_INET, type, 0);
	fcntl(socket, F_SETFD, FD_CLOEXEC);
	return socket;
}

bool is_only_busy() { return errno == EAGAIN || errno == EINTR; }
std::size_t length(std::size_t size) { return size; }
int poll_one(Pollable &item, int timeout_ms) { return ::poll(&item, 1, timeout_ms); }
void close_native(Native socket) { ::close(socket); }
void never_block(Native socket) { fcntl(socket, F_SETFL, fcntl(socket, F_GETFL) | O_NONBLOCK); }
int this_process() { return getpid(); }

#endif

Native native(const Socket &socket) { return static_cast<Native>(socket.handle()); }

void switch_on(const Socket &socket, int level, int option)
{
	const int yes = 1;
	setsockopt(native(socket), level, option, reinterpret_cast<const char *>(&yes), sizeof(yes));
}

} // namespace

int milliseconds_to(Deadline deadline)
{
	if (deadline == Deadline::max()) { return -1; }

	const auto left = std::chrono::ceil<std::chrono::milliseconds>(deadline - std::chrono::steady_clock::now()).count();
	return static_cast<int>(std::clamp<long long>(left, 0, INT_MAX));
}

Socket Socket::make(int type) { return Socket{static_cast<intptr_t>(new_socket(type))}; }

void Socket::close()
{
	if (is_open()) { close_native(static_cast<Native>(std::exchange(_handle, NONE))); }
}

bool Socket::wait(Deadline deadline, bool to_write) const
{
	for (;;) {
		const int timeout_ms = milliseconds_to(deadline);
		Pollable item{};
		item.fd = native(*this);
		item.events = static_cast<short>(to_write ? POLLIN | POLLOUT : POLLIN);
		const int ready = poll_one(item, timeout_ms);

		if (ready > 0 || (ready < 0 && !is_only_busy())) { return true; } // whoever reads or writes learns about the error

		if (timeout_ms == 0) { return false; }
	}
}

bool is_free(uint16_t port, bool for_all)
{
	const Socket socket = Socket::make(SOCK_DGRAM);
	sockaddr_in address{};
	address.sin_family = AF_INET;
	address.sin_addr.s_addr = htonl(for_all ? INADDR_ANY : INADDR_LOOPBACK);
	address.sin_port = htons(port);
#if defined(SO_EXCLUSIVEADDRUSE)
	switch_on(socket, SOL_SOCKET, SO_EXCLUSIVEADDRUSE); // as px4.exe does. Otherwise two programs can have it at different addresses
#endif
	return !socket.is_open() || ::bind(native(socket), reinterpret_cast<const sockaddr *>(&address), sizeof(address)) == 0;
}

SocketConnection::SocketConnection(Socket socket) : _socket(std::move(socket)), _owner(this_process()), _incoming(65536)
{
	never_block(native(_socket));
	switch_on(_socket, IPPROTO_TCP, TCP_NODELAY); // a local socket has no such delay
#if defined(SO_NOSIGPIPE)
	switch_on(_socket, SOL_SOCKET, SO_NOSIGPIPE);
#endif
}

SocketConnection::~SocketConnection()
{
	// This is the end for PX4 even if a process that fork() has made still has a copy. The copy itself ends nothing
	if (_owner == this_process()) { ::shutdown(native(_socket), SHUT_RDWR); }
}

/** @return false if PX4 is gone */
bool SocketConnection::send_more()
{
	while (_sent < _outgoing.size()) {
		const auto count = ::send(native(_socket), reinterpret_cast<const char *>(_outgoing.data() + _sent),
					  length(_outgoing.size() - _sent), SEND_FLAGS);

		if (count < 0) { return is_only_busy(); }

		_sent += static_cast<std::size_t>(count);
	}

	return true;
}

void SocketConnection::send(const std::vector<uint8_t> &turn)
{
	_outgoing.assign(turn.begin(), turn.end());
	_sent = 0;
	send_more(); // receive() does the rest, and finds out if PX4 is gone
}

Connection::Event SocketConnection::receive(Deadline deadline, const uint8_t *&answer, std::size_t &size)
{
	_received -= _finished;
	std::memmove(_incoming.data(), _incoming.data() + _finished, _received);
	_finished = 0;

	for (;;) {
		const std::size_t complete = _is_greeted ? simulator_link::turn_size(_incoming.data(), _received)
					     : simulator_link::greeting_size(_incoming.data(), _received);

		if (complete == simulator_link::BROKEN || _received > simulator_link::MAX_TURN_SIZE) { return Event::Nonsense; }

		if (complete > 0) {
			_is_greeted = true;
			_finished = complete;
			answer = _incoming.data();
			size = complete;
			return Event::Answer;
		}

		if (!_socket.wait(deadline, _sent < _outgoing.size())) { return Event::Late; }

		if (!send_more()) { return Event::Closed; }

		if (_received == _incoming.size()) { _incoming.resize(2 * _received); }

		const auto count = ::recv(native(_socket), reinterpret_cast<char *>(_incoming.data() + _received),
					  length(_incoming.size() - _received), 0);

		if (count > 0) {
			_received += static_cast<std::size_t>(count);

		} else if (count == 0 || !is_only_busy()) {
			return Event::Closed;
		}
	}
}

} // namespace px4_sitl
