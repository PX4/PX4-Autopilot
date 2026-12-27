/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file descriptor.cpp
 *
 * The table of descriptors, and the functions that work on every kind of descriptor.
 */

#include "descriptor.h"
#include "parts.h"
#include "socket.h"

#include <fcntl.h>
#include <limits.h>
#include <pthread.h>
#include <sys/ioctl.h>
#include <sys/stat.h>
#include <sys/uio.h>
#include <unistd.h>

#include <io.h>
#include <winternl.h>

#include <algorithm>
#include <bitset>

namespace px4_posix
{

/**
 * What the numbers refer to.
 *
 * Which number is free is up to the C runtime, so an entry follows its slot there. The runtime locks
 * a slot while a thread is inside printf() or fgets() with it, and a call that closes or replaces
 * the slot waits for that thread. So no function that changes a slot is called with the lock of the
 * table held: that would stop every other thread as well. claim() keeps two threads from changing
 * the same slot, and publish() ends that.
 */
class Table
{
public:
	static constexpr int SIZE = 8192; // the runtime has no more numbers

	static Reference<Object> find(int fd);
	static int install(Object *object, bool close_on_exec, int lowest);
	static int duplicate(int fd, bool close_on_exec, int lowest);
	static int duplicate_to(int fd, int wanted, bool close_on_exec);
	static int close(int fd);
	static void forget(int fd);

	static bool close_on_exec(int fd);
	static void set_close_on_exec(int fd, bool value);

private:
	struct Entry {
		Object *object; ///< null if the number is free, or if the layer has not met it yet
		intptr_t slot;  ///< what the slot holds. It changes if the runtime closes the descriptor itself
		bool claimed;
		bool close_on_exec;
	};

	static Reference<Object> adopt(int fd);
	static Object *share(int fd);
	static void claim(int fd);
	static void publish(int fd, Object *object, bool close_on_exec);
	static void release_claim(int fd);

	// Constant from the start, so that constructors of global objects can use descriptors
	static Entry _entries[SIZE];
	static SRWLOCK _lock;
	static CONDITION_VARIABLE _claim_ended;
};

Table::Entry Table::_entries[Table::SIZE];
SRWLOCK Table::_lock = SRWLOCK_INIT;
CONDITION_VARIABLE Table::_claim_ended = CONDITION_VARIABLE_INIT;

namespace
{

/** O_RDONLY, O_WRONLY or O_RDWR for a handle that the layer has not opened. */
int access_mode(HANDLE handle)
{
	PUBLIC_OBJECT_BASIC_INFORMATION information{};
	NtQueryObject(handle, ObjectBasicInformation, &information, sizeof(information), nullptr);

	const bool reads = information.GrantedAccess & FILE_READ_DATA;
	const bool writes = information.GrantedAccess & (FILE_WRITE_DATA | FILE_APPEND_DATA);
	return reads == writes ? O_RDWR : reads ? O_RDONLY : O_WRONLY;
}

/** A handle that the runtime can own and close: a duplicate, or one that allows nothing. */
HANDLE handle_for_slot(HANDLE handle)
{
	if (!handle) {
		handle = CreateFileW(L"NUL", 0, FILE_SHARE_READ | FILE_SHARE_WRITE, nullptr, OPEN_EXISTING, 0, nullptr);
		return handle == INVALID_HANDLE_VALUE ? nullptr : handle;
	}

	const HANDLE process = GetCurrentProcess();
	HANDLE duplicate = nullptr;
	return DuplicateHandle(process, handle, process, &duplicate, 0, FALSE, DUPLICATE_SAME_ACCESS) ? duplicate : nullptr;
}

/** Puts a handle for an object into the lowest free slot that is not below `lowest`. */
int occupy_slot(const Object &object, int lowest)
{
	const int mode = _O_BINARY | _O_NOINHERIT | ((object.flags & O_APPEND) ? _O_APPEND : 0);
	std::bitset<Table::SIZE> too_low; // stay occupied until the search has ended
	int fd;

	for (;;) {
		const HANDLE handle = handle_for_slot(object.runtime_handle());

		if (!handle) {
			fd = fail_windows(); // Windows has no handles left
			break;
		}

		fd = _open_osfhandle(reinterpret_cast<intptr_t>(handle), mode);

		if (fd < 0) {
			CloseHandle(handle);
			errno = EMFILE;
			break;
		}

		if (fd >= lowest) {
			break;
		}

		too_low.set(fd);
	}

	const int error = errno;

	for (int number = 0; number < lowest; ++number) {
		if (too_low.test(number)) {
			_close(number);
		}
	}

	errno = error;
	return fd;
}

} // namespace

Reference<Object> Table::find(int fd)
{
	if (fd < 0 || fd >= SIZE) {
		errno = EBADF;
		return Reference<Object>();
	}

	Reference<Object> object;
	{
		const SharedLockGuard guard(_lock);
		const Entry &entry = _entries[fd];

		// While dup2() replaces a slot, the number refers to its previous object. For a number that is closed the
		// runtime returns -1. It does not end the program, because start_up() has told it so
		if (entry.object && (entry.claimed || entry.slot == _get_osfhandle(fd))) {
			object = entry.object->reference();
		}
	}
	return object ? std::move(object) : adopt(fd);
}

/** Makes an object for a descriptor that the runtime has opened itself. */
Reference<Object> Table::adopt(int fd)
{
	start_up(); // has run already. The call makes the linker take startup.cpp from the library

	// No other thread may close the number while the handle is duplicated: Windows soon uses its value again
	claim(fd);
	const intptr_t slot = _get_osfhandle(fd);
	Reference<Object> known;
	{
		const SharedLockGuard guard(_lock);
		const Entry &entry = _entries[fd];

		if (entry.object && entry.slot == slot) {
			known = entry.object->reference();
		}
	}

	if (known) { // another thread has met it first
		release_claim(fd);
		return known;
	}

	if (slot == -1 || slot == -2) { // -2 is a standard stream that the program was started without
		release_claim(fd);
		errno = EBADF;
		return Reference<Object>();
	}

	const HANDLE handle = reinterpret_cast<HANDLE>(slot);
	const int flags = access_mode(handle);
	Object *object = adopt_console(handle, flags);

	if (!object && !(object = px4_posix::adopt(handle, flags))) {
		release_claim(fd);
		return Reference<Object>();
	}

	Reference<Object> result = object->reference();
	publish(fd, object, false);
	return result;
}

/**
 * The object of a descriptor with one more descriptor, which the caller has to install or to give back.
 *
 * The caller has claimed the number, so no close() in another thread can take the last descriptor away.
 */
Object *Table::share(int fd)
{
	const SharedLockGuard guard(_lock);
	Object *const object = _entries[fd].object;

	if (object) {
		object->_references.fetch_add(1);
		object->_descriptors.fetch_add(1);

	} else {
		errno = EBADF; // another thread has closed the descriptor
	}

	return object;
}

/** Waits until no other thread changes the slot of a number. After that the caller may. */
void Table::claim(int fd)
{
	const LockGuard guard(_lock);

	while (_entries[fd].claimed && !is_alone()) {
		SleepConditionVariableSRW(&_claim_ended, &_lock, INFINITE, 0); // another thread changes it
	}

	_entries[fd].claimed = true;
}

/** Ends a claim and says what the number refers to: an object, whose descriptor this is, or nothing. */
void Table::publish(int fd, Object *object, bool close_on_exec)
{
	Object *previous;
	{
		const LockGuard guard(_lock);
		previous = _entries[fd].object;
		_entries[fd] = Entry{object, object ? _get_osfhandle(fd) : 0, false, close_on_exec};
	}
	WakeAllConditionVariable(&_claim_ended);

	if (previous) {
		previous->leave_descriptor();
	}
}

/** Ends a claim without a change. */
void Table::release_claim(int fd)
{
	{
		const LockGuard guard(_lock);
		_entries[fd].claimed = false;
	}
	WakeAllConditionVariable(&_claim_ended);
}

int Table::install(Object *object, bool close_on_exec, int lowest)
{
	const int fd = occupy_slot(*object, lowest);

	if (fd < 0) {
		const int error = errno;
		object->leave_descriptor();
		return fail(error);
	}

	claim(fd);
	publish(fd, object, close_on_exec);
	return fd;
}

int Table::duplicate(int fd, bool close_on_exec, int lowest)
{
	if (!find(fd)) {
		return -1;
	}

	claim(fd);
	Object *const object = share(fd);
	release_claim(fd);
	return object ? install(object, close_on_exec, lowest) : -1;
}

int Table::duplicate_to(int fd, int wanted, bool close_on_exec)
{
	if (!find(fd)) {
		return -1;
	}

	if (wanted < 0 || wanted >= SIZE) {
		return fail(EBADF);
	}

	if (fd == wanted) {
		return wanted;
	}

	// In the same order in every thread, so that two of them cannot wait for each other
	claim(std::min(fd, wanted));
	claim(std::max(fd, wanted));
	Object *const object = share(fd);
	const int result = object ? _dup2(fd, wanted) : -1;
	const int error = errno;
	release_claim(fd);

	if (result != 0) {
		release_claim(wanted);

		if (object) {
			object->leave_descriptor();
		}

		return fail(error);
	}

	// _dup2() makes the new handle inheritable
	SetHandleInformation(reinterpret_cast<HANDLE>(_get_osfhandle(wanted)), HANDLE_FLAG_INHERIT, 0);
	publish(wanted, object, close_on_exec);
	return wanted;
}

int Table::close(int fd)
{
	if (fd < 0 || fd >= SIZE) {
		return fail(EBADF);
	}

	claim(fd);
	Object *object;
	{
		const LockGuard guard(_lock);
		object = std::exchange(_entries[fd].object, nullptr); // from here on the number is closed for other threads
	}

	const int result = _close(fd); // fails if the number is not open
	publish(fd, nullptr, false);

	if (object) {
		object->leave_descriptor();
	}

	return result;
}

void Table::forget(int fd)
{
	if (fd >= 0 && fd < SIZE) {
		claim(fd);
		publish(fd, nullptr, false);
	}
}

bool Table::close_on_exec(int fd)
{
	const SharedLockGuard guard(_lock);
	return _entries[fd].close_on_exec;
}

void Table::set_close_on_exec(int fd, bool value)
{
	const LockGuard guard(_lock);
	_entries[fd].close_on_exec = value;
}

Object::Object(Kind object_kind, int open_flags) :
	kind(object_kind),
	flags(open_flags & (O_ACCMODE | O_APPEND | O_NONBLOCK | O_SYNC))
{
}

int Object::ioctl(unsigned long, void *)
{
	return fail(ENOTTY);
}

ssize_t Object::blocking_read(void *buffer, size_t count)
{
	return retry(*this, READABLE, true, [&] { return read(buffer, count); });
}

int64_t Object::patience(short) const
{
	return -1;
}

void Object::release()
{
	if (_references.fetch_sub(1) == 1) {
		delete this;
	}
}

/** One descriptor less, together with the reference that it had. The last one closes the object. */
void Object::leave_descriptor()
{
	if (_descriptors.fetch_sub(1) == 1) {
		_closed = true; // before close(), which can wake a thread. It would take the object for a broken one
		close();
		wake();
	}

	release();
}

Reference<Object> find(int fd)
{
	return Table::find(fd);
}

int install(Object *object, int flags)
{
	return Table::install(object, flags & O_CLOEXEC, 0);
}

bool has_free_number()
{
	const HANDLE handle = handle_for_slot(nullptr);
	const int fd = _open_osfhandle(reinterpret_cast<intptr_t>(handle), _O_BINARY | _O_NOINHERIT);

	if (fd < 0) {
		CloseHandle(handle);
		errno = EMFILE;
		return false;
	}

	Table::close(fd); // another thread may have met it already
	return true;
}

void forget(int fd)
{
	Table::forget(fd);
}

void discard(Object *object)
{
	object->leave_descriptor();
}

bool is_inherited(int fd)
{
	return find(fd) && !Table::close_on_exec(fd);
}

namespace
{

bool is_blocking(const Object &object)
{
	return !(object.flags & O_NONBLOCK);
}

/** One transfer never has more bytes than this, because the functions of Windows count with 32 bits. */
size_t limited(size_t count)
{
	return std::min<size_t>(count, INT_MAX);
}

ssize_t read_from(int fd, void *buffer, size_t count)
{
	const Reference<Object> object = find(fd);

	if (!object) {
		return -1;
	}

	if ((object->flags & O_ACCMODE) == O_WRONLY) {
		return fail(EBADF);
	}

	if (count == 0) { // unlike recv(), which takes a datagram with 0 bytes too
		return 0;
	}

	return is_blocking(*object) ? object->blocking_read(buffer, limited(count)) : object->read(buffer, limited(count));
}

ssize_t write_to(int fd, const void *buffer, size_t count)
{
	const Reference<Object> object = find(fd);

	if (!object) {
		return -1;
	}

	if ((object->flags & O_ACCMODE) == O_RDONLY) {
		return fail(EBADF);
	}

	if (count == 0 && object->kind != Kind::socket) {
		return 0;
	}

	return retry_until_written(*object, count, is_blocking(*object), [&](size_t written) {
		return object->write(static_cast<const char *>(buffer) + written, limited(count - written));
	});
}

ssize_t finish(ssize_t result)
{
	return result == INTERRUPTED ? interrupted() : result;
}

} // namespace

} // namespace px4_posix

using namespace px4_posix;

int px4_posix_close(int fd)
{
	pthread_testcancel();
	return Table::close(fd);
}

int px4_posix_dup(int fd)
{
	return Table::duplicate(fd, false, 0);
}

int px4_posix_dup2(int fd, int wanted)
{
	return Table::duplicate_to(fd, wanted, false);
}

int px4_posix_dup3(int fd, int wanted, int flags)
{
	if (fd == wanted || (flags & ~O_CLOEXEC)) {
		return fail(EINVAL);
	}

	return Table::duplicate_to(fd, wanted, flags & O_CLOEXEC);
}

int px4_posix_fcntl(int fd, int command, int argument)
{
	const Reference<Object> object = find(fd);

	if (!object) {
		return -1;
	}

	switch (command) {
	case F_DUPFD:
	case F_DUPFD_CLOEXEC:
		if (argument < 0 || argument >= Table::SIZE) {
			return fail(EINVAL);
		}

		return Table::duplicate(fd, command == F_DUPFD_CLOEXEC, argument);

	case F_GETFD:
		return Table::close_on_exec(fd) ? FD_CLOEXEC : 0;

	case F_SETFD:
		Table::set_close_on_exec(fd, argument & FD_CLOEXEC);
		return 0;

	case F_GETFL:
		return object->flags;

	case F_SETFL: {
			constexpr int CHANGEABLE = O_APPEND | O_NONBLOCK;
			int flags = object->flags;

			while (!object->flags.compare_exchange_weak(flags, (flags & ~CHANGEABLE) | (argument & CHANGEABLE))) {}

			return 0;
		}

	default:
		return fail(EINVAL);
	}
}

int px4_posix_ioctl(int fd, unsigned long request, void *argument)
{
	const Reference<Object> object = find(fd);

	if (!object) {
		return -1;
	}

	if (request == FIONBIO) {
		if (*static_cast<const int *>(argument)) {
			object->flags |= O_NONBLOCK;

		} else {
			object->flags &= ~O_NONBLOCK;
		}

		return 0;
	}

	if (request == FIONREAD && object->kind == Kind::pipe) {
		DWORD available = 0;

		// Without a writer there is nothing to read, which is no error
		if (!PeekNamedPipe(object->handle(), nullptr, 0, nullptr, &available, nullptr) && GetLastError() != ERROR_BROKEN_PIPE) {
			return fail_windows();
		}

		*static_cast<int *>(argument) = static_cast<int>(available);
		return 0;
	}

	if (request == FIONREAD && object->kind == Kind::file) {
		struct stat status;
		const off_t position = lseek(fd, 0, SEEK_CUR);

		if (position < 0 || fstat(fd, &status) != 0) {
			return -1; // the file was on a network drive that is gone
		}

		if (!S_ISREG(status.st_mode)) {
			return fail(ENOTTY);
		}

		*static_cast<int *>(argument) = static_cast<int>(std::min<off_t>(std::max<off_t>(status.st_size - position, 0), INT_MAX));
		return 0;
	}

	return object->ioctl(request, argument);
}

int px4_posix_isatty(int fd)
{
	const Reference<Object> object = find(fd);

	if (!object) {
		return 0;
	}

	if (object->kind != Kind::console && object->kind != Kind::serial) {
		errno = ENOTTY;
		return 0;
	}

	return 1;
}

ssize_t px4_posix_read(int fd, void *buffer, size_t count)
{
	pthread_testcancel();
	return finish(read_from(fd, buffer, count));
}

ssize_t px4_posix_write(int fd, const void *buffer, size_t count)
{
	pthread_testcancel();
	return finish(write_to(fd, buffer, count));
}

ssize_t px4_posix_readv(int fd, const struct iovec *parts, int count)
{
	pthread_testcancel();
	ssize_t result;
	{
		Parts buffer(parts, count);
		result = buffer.allocate(EINVAL) ? read_from(fd, buffer.data(), buffer.size()) : -1;
		buffer.scatter(result);
	}
	return finish(result);
}

ssize_t px4_posix_writev(int fd, const struct iovec *parts, int count)
{
	pthread_testcancel();
	ssize_t result = -1;
	{
		Parts buffer(parts, count);

		if (buffer.allocate(EINVAL)) {
			buffer.gather();
			result = write_to(fd, buffer.data(), buffer.size());
		}
	}
	return finish(result);
}
