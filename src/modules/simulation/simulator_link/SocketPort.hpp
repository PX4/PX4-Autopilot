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

/**
 * @file SocketPort.hpp
 *
 * Finds whole turns in the stream of a connected socket, and sends the answers. A function call needs no port, it goes to
 * LinkSession directly.
 */

#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

class SocketPort
{
public:
	/**
	 * The connection that the program has given to px4: PX4_SIM_FD has been inherited, PX4_SIM_PORT is a TCP port of this computer.
	 * @return -1 if it cannot be used
	 */
	static int connect();

	explicit SocketPort(int socket) : _socket(socket) {}
	~SocketPort();

	SocketPort(const SocketPort &) = delete;
	SocketPort &operator=(const SocketPort &) = delete;

	/** Wait for the next turn of the program. @return its size, 0 if the program is gone or the connection is broken */
	size_t receive(const uint8_t *&turn);

	/** The other side does not speak the protocol of the link */
	bool is_broken() const { return _is_broken; }

	/** @return false if the program is gone. Does not wait */
	bool is_open() const;

	/** @return false if the program is gone */
	bool send(const std::vector<uint8_t> &turn);

private:
	const int _socket;
	std::vector<uint8_t> _buffer{};
	size_t _used{0};
	size_t _last_turn{0}; ///< size of the one that the caller has finished with
	bool _is_broken{false};
};
