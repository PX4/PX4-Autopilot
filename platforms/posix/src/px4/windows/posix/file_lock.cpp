/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file file_lock.cpp
 *
 * Locks on files: the record locks of fcntl() and lockf(), and flock().
 *
 * LockFileEx() differs from both in four ways:
 *
 *  - Its locks keep others from reading and writing. So the layer locks bytes far behind the end of
 *    any file, where no program reads or writes: byte n of the file stands for byte 2^62 + n.
 *  - Its locks belong to a handle, a record lock to the process. So the layer has one handle for each
 *    file with record locks, and a list of what this process has locked.
 *  - It cannot change a part of a lock, or turn one kind into the other. The layer takes the old lock
 *    away and sets the new ones.
 *  - It does not tell who has a lock. The only way to ask is to try.
 *
 * The last two mean that a lock is gone, or there, for a moment in which it should not be. A client of
 * px4 that asks whether a server runs would make a server fail that starts at the same moment. So
 * every operation on record locks first locks one more byte of the file, the guard, and gives it back
 * at the end. That takes microseconds, also in a process that is ended meanwhile, because Windows
 * releases the locks of a process. What an operation sees is therefore true, and F_SETLK does not have
 * to try again.
 *
 * To answer F_GETLK with the process that has a lock, every process that has one on a file also locks
 * the byte 2^61 + its id.
 */

#include "file.h"

#include <px4_posix/files.h>

#include <fcntl.h>
#include <pthread.h>
#include <sys/file.h>
#include <unistd.h>

#include <algorithm>
#include <vector>

namespace px4_posix
{

namespace
{

constexpr int64_t NO_END = RECORDS - 1; ///< the end of a lock that covers whatever the file will have

OVERLAPPED at_offset(int64_t offset)
{
	OVERLAPPED operation{};
	operation.Offset = static_cast<DWORD>(offset);
	operation.OffsetHigh = static_cast<DWORD>(offset >> 32);
	return operation;
}

bool try_lock(HANDLE file, int64_t offset, int64_t length, bool is_exclusive)
{
	OVERLAPPED operation = at_offset(offset);
	return LockFileEx(file, LOCKFILE_FAIL_IMMEDIATELY | (is_exclusive ? LOCKFILE_EXCLUSIVE_LOCK : 0), 0, static_cast<DWORD>(length),
			  static_cast<DWORD>(length >> 32), &operation);
}

void unlock(HANDLE file, int64_t offset, int64_t length)
{
	OVERLAPPED operation = at_offset(offset);
	UnlockFileEx(file, 0, static_cast<DWORD>(length), static_cast<DWORD>(length >> 32), &operation);
}

/** Takes the guard of a file, see above. */
class Guard
{
public:
	explicit Guard(HANDLE file) : _file(file)
	{
		// Another process has it for microseconds. Two seconds pass only if that process is stopped
		const ULONGLONG start = GetTickCount64();

		for (int attempt = 0; !(_is_mine = try_lock(file, GUARD_BYTE, 1, true)) && GetTickCount64() - start < 2000; attempt++) {
			attempt < 1000 ? static_cast<void>(SwitchToThread()) : Sleep(1);
		}
	}

	~Guard()
	{
		if (_is_mine) {
			unlock(_file, GUARD_BYTE, 1);
		}
	}

	explicit operator bool() const { return _is_mine; }

private:
	const HANDLE _file;
	bool _is_mine{false};
};

struct Range {
	int64_t begin;
	int64_t end; ///< the first byte behind it, or NO_END
	short type;  ///< F_RDLCK or F_WRLCK

	bool operator==(const Range &other) const { return begin == other.begin && end == other.end && type == other.type; }

	bool lock(HANDLE file) const { return try_lock(file, RECORDS + begin, end - begin, type == F_WRLCK); }
	void unlock(HANDLE file) const { px4_posix::unlock(file, RECORDS + begin, end - begin); }
};

using Ranges = std::vector<Range>;

/** The record locks that this process has on a file. */
class RecordLocks
{
public:
	RecordLocks(HANDLE file, uint64_t volume, uint64_t index) : _file(file), _volume(volume), _index(index) {}

	bool is_for(uint64_t volume, uint64_t index) const { return _volume == volume && _index == index; }
	bool is_empty() const { return _ranges.empty(); }

	/** Locks or unlocks a range. False if another process is in the way; then nothing has changed. */
	bool set(const Range &range)
	{
		Ranges wanted;

		for (const Range &old : _ranges) {
			if (old.begin < range.begin) {
				wanted.push_back({old.begin, std::min(old.end, range.begin), old.type});
			}

			if (old.end > range.end) {
				wanted.push_back({std::max(old.begin, range.end), old.end, old.type});
			}
		}

		if (range.type != F_UNLCK) {
			wanted.push_back(range);
		}

		if (wanted.empty()) {
			return change_to(wanted); // no other lock can be in the way
		}

		const Guard guard(_file.get());
		return guard && change_to(wanted);
	}

	/** Finds a lock of another process that would keep this one from locking a range. 1, 0 if there is none, or -1 with errno. */
	int find_other(Range &range, pid_t &owner)
	{
		const Guard guard(_file.get());

		if (!guard) {
			return fail(ENOLCK); // another process has stopped in the middle of such a call
		}

		const Ranges own = _ranges;
		change_to({});
		const bool is_found = !is_free(RECORDS + range.begin, RECORDS + range.end, range.type == F_WRLCK);

		if (is_found) {
			describe(range);
			const int64_t first = first_locked(OWNERS, OWNERS + UINT32_MAX, true);
			owner = is_free(first, first + 1, true) ? -1 : static_cast<pid_t>(first - OWNERS);
		}

		change_to(own);
		return is_found;
	}

private:
	/** Replaces the locks. The caller has the guard, so no other process gets one in between. */
	bool change_to(const Ranges &wanted)
	{
		const Ranges old = _ranges;
		const int64_t owner = OWNERS + GetCurrentProcessId();

		if (old.empty() && !wanted.empty()) {
			try_lock(_file.get(), owner, 1, true);
		}

		for (const Range &range : old) { range.unlock(_file.get()); }

		size_t count = 0;

		while (count < wanted.size() && wanted[count].lock(_file.get())) { count++; }

		const bool is_done = count == wanted.size();

		if (!is_done) {
			while (count > 0) { wanted[--count].unlock(_file.get()); }

			for (const Range &range : old) { range.lock(_file.get()); }
		}

		_ranges = is_done ? wanted : old;

		if (_ranges.empty()) {
			unlock(_file.get(), owner, 1);
		}

		return is_done;
	}

	bool is_free(int64_t begin, int64_t end, bool is_exclusive) const
	{
		if (!try_lock(_file.get(), begin, end - begin, is_exclusive)) {
			return false;
		}

		unlock(_file.get(), begin, end - begin);
		return true;
	}

	/** The first byte of a range that another process has locked, or the last byte if there is none. */
	int64_t first_locked(int64_t begin, int64_t end, bool is_exclusive) const
	{
		int64_t from = begin;
		int64_t to = end - 1;

		while (from < to && is_free(from, from + 1, is_exclusive)) {
			const int64_t middle = from + (to - from) / 2;

			if (is_free(begin, middle + 1, is_exclusive)) {
				from = middle + 1;

			} else {
				to = middle;
			}
		}

		return from;
	}

	int64_t last_locked(int64_t begin, int64_t end, bool is_exclusive) const
	{
		int64_t from = begin;
		int64_t to = end - 1;

		while (from < to && is_free(to, to + 1, is_exclusive)) {
			const int64_t middle = from + (to - from + 1) / 2;

			if (is_free(middle, end, is_exclusive)) {
				to = middle - 1;

			} else {
				from = middle;
			}
		}

		return to;
	}

	/** Replaces the range that a caller asked about by the lock that is in it. */
	void describe(Range &range) const
	{
		const bool is_exclusive = range.type == F_WRLCK;
		const int64_t first = first_locked(RECORDS + range.begin, RECORDS + range.end, is_exclusive);
		range.type = is_free(first, first + 1, false) ? F_RDLCK : F_WRLCK;
		range.end = last_locked(first, RECORDS + NO_END, is_exclusive) + 1 - RECORDS;
		range.begin = first - RECORDS;
	}

	const Handle _file; ///< a duplicate of the descriptor's, so that the locks do not depend on that one
	const uint64_t _volume;
	const uint64_t _index;
	Ranges _ranges;
};

// For all files on which this process has record locks. There are never many
SRWLOCK list_lock = SRWLOCK_INIT;
std::vector<RecordLocks *> list;
std::atomic<size_t> list_size{0};

/** Calls a function with the record locks of a file. Forgets them if there are none left. */
template<typename Function>
auto with_locks_of(HANDLE file, Function function)
{
	BY_HANDLE_FILE_INFORMATION information{};
	GetFileInformationByHandle(file, &information);
	const uint64_t index = static_cast<uint64_t>(information.nFileIndexHigh) << 32 | information.nFileIndexLow;
	const uint64_t volume = information.dwVolumeSerialNumber;

	const LockGuard guard(list_lock);
	auto found = std::find_if(list.begin(), list.end(), [&](const RecordLocks * locks) { return locks->is_for(volume, index); });

	if (found == list.end()) {
		HANDLE own = INVALID_HANDLE_VALUE;
		DuplicateHandle(GetCurrentProcess(), file, GetCurrentProcess(), &own, 0, FALSE, DUPLICATE_SAME_ACCESS);
		found = list.insert(list.end(), new RecordLocks(own, volume, index));
	}

	const auto result = function(**found);

	if ((*found)->is_empty()) {
		delete *found;
		list.erase(found);
	}

	list_size = list.size();
	return result;
}

/** Tries something until it works, a signal arrives or the thread is cancelled. */
template<typename Attempt>
int wait_until(Attempt attempt)
{
	for (int64_t pause = 1; !attempt(); pause = std::min<int64_t>(pause * 2, 16)) {
		if (wait_for(nullptr, 0, deadline_after(pause * 1000000), Restart::allowed) == WAIT_INTERRUPTED) {
			return INTERRUPTED;
		}
	}

	return 0;
}

/** Turns what a caller asks for into a range from the start of the file. */
bool resolve(File &file, const struct flock &lock, Range &range)
{
	off_t origin = 0;

	if (lock.l_whence == SEEK_CUR || lock.l_whence == SEEK_END) {
		LARGE_INTEGER size{};
		GetFileSizeEx(file.handle(), &size);
		origin = lock.l_whence == SEEK_CUR ? file.seek(0, SEEK_CUR) : size.QuadPart;

	} else if (lock.l_whence != SEEK_SET) {
		return false;
	}

	const off_t start = origin + lock.l_start;
	range.type = lock.l_type;
	range.begin = lock.l_len < 0 ? start + lock.l_len : start;
	range.end = lock.l_len < 0 ? start : lock.l_len == 0 || lock.l_len > NO_END - start ? NO_END : start + lock.l_len;
	return range.begin >= 0 && range.begin < range.end;
}

} // namespace

void release_locks(HANDLE file)
{
	if (list_size != 0) {
		with_locks_of(file, [](RecordLocks & locks) { return locks.set({0, NO_END, F_UNLCK}); });
	}
}

} // namespace px4_posix

using namespace px4_posix;

static int lock_records(int fd, int command, struct flock &lock)
{
	const Reference<File> file = find<File>(fd, EINVAL);
	Range range;

	if (!file) {
		return -1;
	}

	if ((lock.l_type != F_RDLCK && lock.l_type != F_WRLCK && (lock.l_type != F_UNLCK || command == F_GETLK))
	    || !resolve(*file, lock, range)) {
		return fail(EINVAL);
	}

	if (command == F_GETLK) {
		pid_t owner = 0;

		const int found = with_locks_of(file->handle(), [&](RecordLocks & locks) { return locks.find_other(range, owner); });

		if (found == 0) {
			lock.l_type = F_UNLCK;
		}

		if (found != 1) {
			return found;
		}

		lock.l_type = range.type;
		lock.l_whence = SEEK_SET;
		lock.l_start = range.begin;
		lock.l_len = range.end == NO_END ? 0 : range.end - range.begin;
		lock.l_pid = owner;
		return 0;
	}

	const int needed = lock.l_type == F_RDLCK ? O_WRONLY : lock.l_type == F_WRLCK ? O_RDONLY : -1;

	if ((file->flags & O_ACCMODE) == needed) { // the access mode that does not go with the lock
		return fail(EBADF);
	}

	const auto attempt = [&] {
		return with_locks_of(file->handle(), [&](RecordLocks & locks) { return locks.set(range); });
	};

	if (command == F_SETLKW) {
		return wait_until(attempt);
	}

	return attempt() ? 0 : fail(EAGAIN);
}

int px4_posix_lock(int fd, int command, struct flock *lock)
{
	if (command == F_SETLKW) {
		pthread_testcancel();
	}

	const int result = lock_records(fd, command, *lock);
	return result == INTERRUPTED ? interrupted() : result;
}

int px4_posix_lockf(int fd, int command, off_t size)
{
	struct flock lock {};
	lock.l_type = command == F_ULOCK ? F_UNLCK : F_WRLCK;
	lock.l_whence = SEEK_CUR;
	lock.l_len = size;

	switch (command) {
	case F_ULOCK:
	case F_TLOCK:
		return px4_posix_lock(fd, F_SETLK, &lock);

	case F_LOCK:
		return px4_posix_lock(fd, F_SETLKW, &lock);

	case F_TEST:
		return px4_posix_lock(fd, F_GETLK, &lock) == -1 ? -1 : lock.l_type == F_UNLCK ? 0 : fail(EACCES);

	default:
		return fail(EINVAL);
	}
}

static int lock_file(int fd, int operation)
{
	const Reference<File> file = find<File>(fd, EINVAL);
	const int kind = operation & ~LOCK_NB;

	if (!file) {
		return -1;
	}

	if (kind != LOCK_SH && kind != LOCK_EX && kind != LOCK_UN) {
		return fail(EINVAL);
	}

	// Also before another kind of lock, because Windows cannot convert one. BSD and Linux do the same
	unlock(file->handle(), WHOLE_FILE, 1);

	if (kind == LOCK_UN) {
		return 0;
	}

	const auto attempt = [&] { return try_lock(file->handle(), WHOLE_FILE, 1, kind == LOCK_EX); };

	if (operation & LOCK_NB) {
		return attempt() ? 0 : fail(EWOULDBLOCK);
	}

	return wait_until(attempt);
}

int px4_posix_flock(int fd, int operation)
{
	const int result = lock_file(fd, operation);
	return result == INTERRUPTED ? interrupted() : result;
}
