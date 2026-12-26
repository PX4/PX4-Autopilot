/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file lock.h
 *
 * Locks of the layer. A scope that owns one moves memory or makes a call that does not block.
 */

#pragma once

#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>

extern "C" BOOLEAN NTAPI RtlDllShutdownInProgress(void); // no header has it

namespace px4_posix
{

/**
 * Whether the calling thread is the last one of a process that ends.
 *
 * Windows first stops all other threads, wherever they are, and then runs the destructors of the static
 * objects in DLLs. PX4's modules can be DLLs. A stopped thread may own any lock and may have left any
 * list half changed. But no thread is left to lock out or to wake, so the layer does neither.
 */
inline bool is_alone() { return RtlDllShutdownInProgress(); }

/** Owns a lock until the end of the scope. */
class LockGuard
{
public:
	explicit LockGuard(SRWLOCK &lock)
	{
		if (!is_alone()) {
			AcquireSRWLockExclusive(&lock);
			_lock = &lock;
		}
	}

	~LockGuard()
	{
		if (_lock) {
			ReleaseSRWLockExclusive(_lock);
		}
	}

	LockGuard(const LockGuard &) = delete;
	LockGuard &operator=(const LockGuard &) = delete;

private:
	SRWLOCK *_lock{nullptr};
};

/** The same for a scope that only reads. Several threads can own the lock in this way at once. */
class SharedLockGuard
{
public:
	explicit SharedLockGuard(SRWLOCK &lock)
	{
		if (!is_alone()) {
			AcquireSRWLockShared(&lock);
			_lock = &lock;
		}
	}

	~SharedLockGuard()
	{
		if (_lock) {
			ReleaseSRWLockShared(_lock);
		}
	}

	SharedLockGuard(const SharedLockGuard &) = delete;
	SharedLockGuard &operator=(const SharedLockGuard &) = delete;

private:
	SRWLOCK *_lock{nullptr};
};

} // namespace px4_posix
