/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file guarded_handle.h
 */

#pragma once

#include "lock.h"

#include <utility>

namespace px4_posix
{

/**
 * A handle that several threads use. close() in one of them waits until the others have ended their
 * call, so that no call reaches a new object to which Windows has given the same number.
 */
class GuardedHandle
{
public:
	explicit GuardedHandle(HANDLE handle = INVALID_HANDLE_VALUE) : _handle(handle) {}
	~GuardedHandle() { close(); }

	GuardedHandle(const GuardedHandle &) = delete;
	GuardedHandle &operator=(const GuardedHandle &) = delete;

	void close() { open(INVALID_HANDLE_VALUE); }

	/** Closes the handle that it had. */
	void open(HANDLE handle)
	{
		const HANDLE previous = exchange(handle);

		if (previous != INVALID_HANDLE_VALUE) {
			CloseHandle(previous);
		}
	}

	/** Hands the handle to the caller. */
	HANDLE take() { return exchange(INVALID_HANDLE_VALUE); }

	/** One call of one thread. The handle is INVALID_HANDLE_VALUE after close(). */
	class Use
	{
	public:
		explicit Use(GuardedHandle &owner) : handle(owner._handle), _guard(owner._lock) {}

		const HANDLE &handle;

	private:
		const LockGuard _guard;
	};

private:
	HANDLE exchange(HANDLE handle)
	{
		const LockGuard guard(_lock);
		return std::exchange(_handle, handle);
	}

	SRWLOCK _lock = SRWLOCK_INIT;
	HANDLE _handle;
};

} // namespace px4_posix
