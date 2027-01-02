/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

#include "SocketPort.hpp"
#include "link_protocol.hpp"

#include <px4_platform_common/log.h>

#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <limits.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <unistd.h>

using namespace simulator_link;

/** @return the number in the text, or -1 if there is anything else in it */
static int to_number(const char *text)
{
	char *end = nullptr;
	const long number = strtol(text, &end, 10);
	return (end != text && *end == '\0' && number >= 0 && number <= INT_MAX) ? static_cast<int>(number) : -1;
}

int SocketPort::connect()
{
	const char *const descriptor = getenv("PX4_SIM_FD");
	const char *const port = getenv("PX4_SIM_PORT");
	int connection = -1;

	if (descriptor != nullptr && *descriptor != '\0') { // the startup script does not see the difference between empty and not set
		connection = to_number(descriptor);
		int type = 0;
		socklen_t size = sizeof(type);

		if (getsockopt(connection, SOL_SOCKET, SO_TYPE, &type, &size) != 0 || type != SOCK_STREAM) {
			PX4_ERR("PX4_SIM_FD=%s is no stream socket", descriptor);
			return -1;
		}

	} else {
		const int number = (port != nullptr) ? to_number(port) : -1;

		if (number < 1 || number > UINT16_MAX) {
			PX4_ERR("PX4_SIM_PORT=%s is no TCP port", port ? port : "");
			return -1;
		}

		sockaddr_in address{};
		address.sin_family = AF_INET;
		address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
		address.sin_port = htons(static_cast<uint16_t>(number));
		connection = ::socket(AF_INET, SOCK_STREAM, 0);

		if (::connect(connection, reinterpret_cast<sockaddr *>(&address), sizeof(address)) != 0) {
			PX4_ERR("no simulation program listens on TCP port %d: %s", number, strerror(errno));
			::close(connection);
			return -1;
		}

		const int yes = 1;
		setsockopt(connection, IPPROTO_TCP, TCP_NODELAY, &yes, sizeof(yes));
	}

	fcntl(connection, F_SETFD, FD_CLOEXEC); // the end of px4 has to be the end of the connection
	return connection;
}

SocketPort::~SocketPort()
{
	::close(_socket);
}

size_t SocketPort::receive(const uint8_t *&turn)
{
	// Behind the last turn there is nothing yet, unless the program does not wait for its answer
	_buffer.erase(_buffer.begin(), _buffer.begin() + static_cast<std::ptrdiff_t>(_last_turn));
	_used -= _last_turn;
	_last_turn = 0;

	while (!_is_broken) {
		const size_t size = turn_size(_buffer.data(), _used);

		if (size == BROKEN) {
			PX4_ERR("this is not the protocol of the link");
			_is_broken = true;

		} else if (size > 0) {
			turn = _buffer.data();
			_last_turn = size;
			return size;

		} else {
			_buffer.resize(_used + 8192);
			const ssize_t received = ::recv(_socket, _buffer.data() + _used, _buffer.size() - _used, 0);

			if (received > 0) {
				_used += static_cast<size_t>(received);

			} else if (received == 0 || errno != EINTR) {
				return 0;
			}
		}
	}

	return 0;
}

bool SocketPort::is_open() const
{
	uint8_t next;
	pollfd state{_socket, POLLIN, 0};
	// -1 if a signal such as SIGCONT comes in this moment, and the next call finds out. recv() would wait here for a turn
	return ::poll(&state, 1, 0) <= 0 || ::recv(_socket, &next, 1, MSG_PEEK) > 0;
}

bool SocketPort::send(const std::vector<uint8_t> &turn)
{
	size_t sent = 0;

	while (sent < turn.size()) {
		const ssize_t size = ::send(_socket, turn.data() + sent, turn.size() - sent, 0); // px4 ignores SIGPIPE

		if (size > 0) {
			sent += static_cast<size_t>(size);

		} else if (errno != EINTR) {
			return false;
		}
	}

	return true;
}
