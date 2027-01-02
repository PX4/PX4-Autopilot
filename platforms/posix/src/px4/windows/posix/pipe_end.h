/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file pipe_end.h
 *
 * The two ends of a named pipe that carries data in one direction, without blocking.
 *
 * AF_UNIX sockets are made of them, with one pipe for each direction. Named pipes are the only channel
 * with an access list that Windows and Wine both have.
 *
 *  - The reading end waits for data with a read of 0 bytes. Windows completes it when something is
 *    written or the other end is closed.
 *  - The writing end is in the mode PIPE_NOWAIT, in which a write returns at once and has written
 *    everything or nothing. Microsoft advises against this mode for asynchronous I/O. Here it only
 *    keeps a write from waiting: an overlapped one would have to be cancelled after a timeout, and
 *    there is no way to tell how much of it the reader has got.
 */

#pragma once

#include "descriptor.h"
#include "guarded_handle.h"

#include <string>

namespace px4_posix
{

constexpr DWORD PIPE_SIZE = 65536;

/** What Windows knows about an end of a pipe. */
struct PipeState {
	bool is_listening; ///< no client has come yet
	bool is_connected; ///< the other end is open
	DWORD readable;    ///< bytes
	DWORD writable;    ///< bytes
};

PipeState pipe_state(HANDLE pipe);

class PipeReader : public GuardedHandle
{
public:
	/**
	 * Takes what is there: up to `count` bytes, or one message if the pipe has messages.
	 *
	 * @param peek leaves the data in the pipe
	 * @param truncated becomes true if a message was longer than `count`. Its rest is gone
	 * @return the number of bytes, 0 after the other end is closed, or -1 with errno, EAGAIN if there is nothing
	 */
	ssize_t read(void *buffer, size_t count, bool peek, bool &truncated);

	/** READABLE if there is data. After the other end is closed, READABLE and HUNG_UP. */
	short poll();

	PipeState state();

	/** Bytes in the pipe. */
	int available() { return static_cast<int>(state().readable); }

	/** Sets the event of the waiter when something arrives or the other end is closed. */
	void watch(Waiter &waiter);

	/** The same for the arrival of a client. */
	void watch_for_client(Waiter &waiter);

	void unwatch(Waiter &waiter);
};

class PipeWriter : public GuardedHandle
{
public:
	/** Writes what fits, or a whole message. Fails with EAGAIN if nothing does and EPIPE if the other end is closed. */
	ssize_t write(const void *buffer, size_t count, bool message);

	/** WRITABLE if there is room, and BROKEN as well if the other end is closed. Windows does not report a change. */
	short poll();

	PipeState state();

private:
	std::atomic<int64_t> _full_since{0}; ///< CLOCK_MONOTONIC when the last write found no room, else 0
};

/** Creates a pipe between two objects of this process. False with errno. */
bool create_pipe(PipeReader &reader, PipeWriter &writer, bool messages);

/** Creates the end of a named pipe that waits for a client. Only the user of this process can open it. */
HANDLE create_pipe_server(const wchar_t *name, bool reads, bool messages, bool is_first);

/** Opens a pipe that exists. */
HANDLE open_pipe(const wchar_t *name, bool reads, bool messages);

/** A name from 128 random bits, so that no other program can guess it or take it first. */
std::wstring random_pipe_name();

} // namespace px4_posix
