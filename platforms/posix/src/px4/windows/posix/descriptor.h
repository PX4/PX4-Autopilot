/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file descriptor.h
 *
 * The descriptor space of the POSIX layer.
 *
 * POSIX names files, pipes, sockets and terminals with one set of small numbers. Windows has three:
 * the descriptors of the C runtime, HANDLE and SOCKET. The layer uses the numbers of the runtime,
 * because fopen(), fileno() and third-party code live there, and keeps a table that says what a
 * number refers to. So a new descriptor is the lowest free one, two objects never share a number,
 * and code that calls the runtime directly cannot hit the wrong object.
 *
 *
 * What the runtime sees
 *
 * Every descriptor of the layer occupies a slot of the runtime. Object::runtime_handle() decides
 * what is in it:
 *
 *  - A handle. The slot gets a duplicate, and functions of the runtime work on the same object:
 *    fdopen(), or printf() after dup2(fd, 1). Files, pipes and the console do this. PX4 needs it
 *    for pipes, because its shells put one on 1 and 2 (pxh.cpp, mavlink_shell.cpp). The runtime
 *    reads and writes without OVERLAPPED, so the handle has to allow that.
 *  - Nothing, for sockets and serial ports. The slot gets a handle without access rights, and
 *    functions of the runtime fail with EBADF.
 *
 * A descriptor that the runtime has opened itself (0, 1 and 2, fopen()) gets an object when the
 * layer meets it for the first time.
 *
 *
 * Life of an object
 *
 * An Object is what POSIX calls an open file description: all duplicates of a descriptor share it.
 * find() returns a counted reference, which keeps the object alive while a function uses it. When
 * close() removes the last descriptor of an object,
 *
 *  1. Object::close() gives up what others may wait for, for example the port of a socket;
 *  2. threads that wait for the object wake up, and their calls fail with EBADF. POSIX leaves open
 *     what happens to them: on macOS and the BSDs they wake up as well, on Linux they go on waiting;
 *  3. the object goes away with the last reference. A number or a handle that Windows gives out
 *     again never reaches a function that began before the close().
 *
 *
 * Blocking
 *
 * Functions of an object never block, whether O_NONBLOCK is set or not. What they cannot do at once
 * fails with EAGAIN. The callers in descriptor.cpp do the rest for all kinds alike: without
 * O_NONBLOCK they wait until poll() reports the object ready, and try again. The wait also ends with
 * a timeout, a signal, a cancellation or the close() of another thread. Reading and writing a file
 * on a disk does not count as blocking.
 */

#pragma once

#include "error.h"
#include "lock.h"
#include "wait.h"

#include <sys/types.h>

#include <atomic>
#include <utility>

#include <windows.h>

namespace px4_posix
{

enum class Kind : unsigned char { file, directory, pipe, socket, serial, console };

/**
 * Conditions that a thread can wait for. They are the values of POLLIN, POLLPRI, ... of <poll.h>,
 * whose names have other values in Winsock's header.
 */
enum : short {
	READABLE = 0x0001,
	URGENT   = 0x0002,
	WRITABLE = 0x0004,
	BROKEN   = 0x0008,
	HUNG_UP  = 0x0010,
	CLOSED   = 0x0020,
};

/**
 * A thread that waits for an object.
 *
 * Both events are manual-reset events of the thread, one pair for everything that it waits for. An overlapped operation
 * needs one of its own, because Windows resets the event of an operation when it starts the operation. What another
 * thread or Winsock has said meanwhile would be gone.
 */
struct Waiter {
	HANDLE event;           ///< set by other threads and by Winsock. Only the waiting thread resets it, before it begins
	HANDLE operation_event; ///< for `operation`
	short events;           ///< conditions that the thread waits for
	OVERLAPPED operation;   ///< for a request that Object::watch() starts
	HANDLE handle;          ///< if Object::watch() sets it, the thread waits for this handle as well
	Waiter *next;
};

template<class T> class Reference;

class Object
{
public:
	/** @param open_flags the flags of open(), of which the access mode and the status flags are kept */
	Object(Kind object_kind, int open_flags);

	Object(const Object &) = delete;
	Object &operator=(const Object &) = delete;

	const Kind kind;

	/** What fcntl(F_GETFL) returns. F_SETFL changes O_APPEND and O_NONBLOCK. */
	std::atomic<int> flags;

	/**
	 * Transfer what is possible now and return the number of bytes, 0 for the end of the data, or
	 * -1 with errno. The caller has checked the access mode, and `count` is neither 0 nor above
	 * INT_MAX. (A socket also gets 0, which is an empty datagram.)
	 */
	virtual ssize_t read(void *buffer, size_t count) = 0;
	virtual ssize_t write(const void *buffer, size_t count) = 0;

	/** read() for a caller that waits. Serial ports have rules of their own for how long. */
	virtual ssize_t blocking_read(void *buffer, size_t count);

	/** How long an operation that needs `events` may block, in nanoseconds: SO_RCVTIMEO. -1 is no limit. */
	virtual int64_t patience(short events) const;

	/** The requests of ioctl() that this kind of object knows. Fails with ENOTTY for the others. */
	virtual int ioctl(unsigned long request, void *argument);

	/** The conditions that hold now: those of `events`, and always BROKEN and HUNG_UP. */
	virtual short poll(short events) = 0;

	/**
	 * Has Windows set waiter.event as soon as one of `events`, BROKEN or HUNG_UP may have come true, or
	 * starts waiter.operation, which ends then.
	 *
	 * The caller asks poll() before and once more after this call, so a change in between is not
	 * lost. An operation can also end for a reason that poll() does not see: a client has opened one
	 * pipe of two, or another thread has taken the data already. So the caller looks at the operation
	 * as well. Only one waiter is watched for at a time, with the events of all that wait for the
	 * object, and always by its own thread. unwatch() follows before the next watch().
	 *
	 * @return milliseconds after which the caller has to look again because Windows does not
	 *         report the change, INFINITE if it always does
	 */
	virtual DWORD watch(Waiter &waiter, short events);

	/** Ends what watch() began. Windows must not touch waiter.operation afterwards. */
	virtual void unwatch(Waiter &waiter);

	/** Wakes the threads that wait for this object, after a change that Windows does not report. */
	void wake();

	/** Wakes them for the last time, and returns when no operation of theirs runs any more. For close(). */
	void send_away_waiters();

	/** One more reference. */
	Reference<Object> reference();

	/** The last descriptor is gone. A function that is called later must fail with EBADF. */
	virtual void close() {}

	/** The kernel's handle: for functions of one kind of object, and for the streams of a child process. */
	virtual HANDLE handle() const = 0;

	/** What the C runtime may use, or null, see above. */
	virtual HANDLE runtime_handle() const { return handle(); }

protected:
	virtual ~Object() = default;

private:
	friend class Table; // descriptor.cpp
	friend class Watch; // poll.cpp
	friend void discard(Object *object);
	template<class T> friend class Reference;

	void release();
	void leave_descriptor();

	// A new object has one descriptor, which it gets from install()
	std::atomic<int> _references{1};
	std::atomic<int> _descriptors{1};
	std::atomic<bool> _closed{false};

	SRWLOCK _waiters_lock = SRWLOCK_INIT; ///< guards the members below, also while watch() and unwatch() run
	Waiter *_waiters{nullptr};
	Waiter *_watched{nullptr};            ///< the one of them that Windows wakes
	short _watched_events{0};
	DWORD _look_again{INFINITE};          ///< what watch() returned
};

/** Keeps an object alive. Empty if there is none. */
template<class T>
class Reference
{
public:
	/** Takes over a reference that the caller owns. */
	explicit Reference(T *object = nullptr) : _object(object) {}

	Reference(Reference &&other) : _object(other.take()) {}
	Reference &operator=(Reference &&other) { std::swap(_object, other._object); return *this; }

	~Reference()
	{
		if (_object) {
			const int error = errno; // the result of the function that ends here
			static_cast<Object *>(_object)->release();
			errno = error;
		}
	}

	explicit operator bool() const { return _object != nullptr; }
	T *operator->() const { return _object; }
	T &operator*() const { return *_object; }

	/** Hands the reference to the caller. */
	T *take()
	{
		T *object = _object;
		_object = nullptr;
		return object;
	}

private:
	T *_object;
};

inline Reference<Object> Object::reference()
{
	_references.fetch_add(1, std::memory_order_relaxed);
	return Reference<Object>(this);
}

/** The object of a descriptor. Empty with errno EBADF if the number is not open. */
Reference<Object> find(int fd);

/**
 * The object of a descriptor that has to be of the kind T::object_kind.
 *
 * @param error errno if it is of another kind, for example ENOTSOCK, ENOTTY, ENOTDIR or ESPIPE
 */
template<class T>
Reference<T> find(int fd, int error)
{
	Reference<Object> object = find(fd);

	if (object && object->kind != T::object_kind) {
		errno = error;
		return Reference<T>();
	}

	return Reference<T>(static_cast<T *>(object.take()));
}

/**
 * Gives a new object the lowest free descriptor.
 *
 * The descriptor takes over the reference of the caller. If there is none left, the object goes
 * away. Of `flags`, O_CLOEXEC counts here, because it belongs to the descriptor.
 *
 * @return the descriptor, or -1 with errno EMFILE
 */
int install(Object *object, int flags);

/** Whether another descriptor can be created. If not, errno is EMFILE. For what would be lost otherwise. */
bool has_free_number();

/** Forgets a descriptor that the C runtime is about to close itself, as fclose() does. */
void forget(int fd);

/**
 * True if a child process gets the descriptor, that is, if FD_CLOEXEC is not set. No handle of the
 * layer is inheritable. A function that starts a process passes on what this function allows.
 */
bool is_inherited(int fd);

/**
 * Waits until one of the conditions holds, or BROKEN or HUNG_UP. In poll.cpp.
 *
 * @param had_signal becomes true if a signal or a cancellation came too that ends the call. WRITABLE can mean no more
 *        than that another attempt is worth it, see PipeWriter::poll(). If that finds no room, the call has to end
 * @return 1 if one does, 0 after the deadline, -1 with errno, or INTERRUPTED
 */
int wait_until_ready(Object &object, short events, const Deadline &deadline, Restart restart, bool *had_signal = nullptr);

/**
 * The event for overlapped operations of the calling thread that Windows completes at once: a transfer of an
 * object that is ready. A thread that waits uses the events of a Waiter.
 */
HANDLE this_threads_event();

/**
 * Object::watch() calls it with the result of the function that starts `waiter.operation`.
 *
 * Windows marks an operation as running before it tries to start it. If that fails at once, for example
 * because a client has connected just now, the mark stays, and end_operation() would wait for ever.
 */
void operation_started(Waiter &waiter, BOOL result);

/** Cancels a request that may still run. Windows does not touch `operation` afterwards. */
void end_operation(HANDLE handle, OVERLAPPED &operation);

/** What functions return in place of -1 if a signal or a cancellation ended their wait. The function
 * that the program called then ends with interrupted() of wait.h, after its references are gone. */
constexpr int INTERRUPTED = -2;

/**
 * Tries an operation of an object until it no longer fails with EAGAIN, and waits in between.
 *
 * @param events what the operation needs, READABLE or WRITABLE
 * @param blocking false returns the EAGAIN of the first attempt
 * @param deadline of a call that needs several operations. The first one that waits sets it to the end of
 *        object.patience(), which is one time for all of them
 * @param had_signal the same for a signal that ends the call. None of them waits any more after that
 * @return the result of the last attempt, -1 with errno EAGAIN after the deadline, or INTERRUPTED
 */
template<class Attempt>
ssize_t retry(Object &object, short events, bool blocking, Attempt attempt, Deadline &deadline, bool &had_signal)
{
	ssize_t result = attempt();

	if (!blocking || result != -1 || errno != EAGAIN) {
		return result;
	}

	const int64_t patience = object.patience(events);
	const Restart restart = patience < 0 ? Restart::allowed : Restart::never;

	if (patience >= 0 && deadline.ns == NEVER.ns) {
		deadline = deadline_after(patience);
	}

	while (!had_signal) {
		const int ready = wait_until_ready(object, events, deadline, restart, &had_signal);

		if (ready <= 0) {
			return ready == 0 ? fail(EAGAIN) : ready;
		}

		result = attempt();

		if (result != -1 || errno != EAGAIN) {
			return result;
		}
	}

	return INTERRUPTED;
}

template<class Attempt>
ssize_t retry(Object &object, short events, bool blocking, Attempt attempt)
{
	Deadline deadline = NEVER;
	bool had_signal = false;
	return retry(object, events, blocking, attempt, deadline, had_signal);
}

/**
 * Writes with an operation that takes a part of the data at a time. A blocking call returns when all of
 * it is written, or after a signal when there is no more room. Another one returns after the first part.
 *
 * @param attempt gets the number of bytes that are written already and returns how many it adds
 * @return the bytes written, or the result of retry() if there are none
 */
template<class Attempt>
ssize_t retry_until_written(Object &object, size_t count, bool blocking, Attempt attempt)
{
	size_t written = 0;
	Deadline deadline = NEVER;
	bool had_signal = false;

	do {
		const ssize_t result = retry(object, WRITABLE, blocking, [&] { return attempt(written); }, deadline, had_signal);

		if (result < 0) {
			return written ? static_cast<ssize_t>(written) : result;
		}

		written += result;
	} while (blocking && written < count);

	return static_cast<ssize_t>(written);
}

/**
 * Opens a serial port (COM3, /dev/ttyS2, ...) or the console (/dev/tty).
 *
 * open() calls this first. The result is -1 with errno 0 if `path` is not the name of a device. Then
 * open() goes on with the file system.
 */
int open_device(const char *path, int flags);

/** True if `path` is the name of a device that exists. access() and stat() call this first. */
bool is_device(const char *path);

/**
 * True if a file is the name of an AF_UNIX socket. In unix_socket.cpp.
 *
 * bind() gives such a file the attribute FILE_ATTRIBUTE_SYSTEM, so stat() has to call this only for
 * the few files that have it. The handle may have any rights.
 */
bool is_socket_file(HANDLE file);

/**
 * Makes an object for a file, a pipe or the null device that the layer has not opened, for example
 * a redirected standard stream. In file.cpp.
 *
 * @param handle stays the caller's, the object has a duplicate
 * @param flags the access mode
 * @return null with errno if that fails
 */
Object *adopt(HANDLE handle, int flags);

/** The same for a handle of the console, or null with errno 0 if it is none. In console.cpp. */
Object *adopt_console(HANDLE handle, int flags);

/** Disposes of an object that has never got a descriptor. */
void discard(Object *object);

/** Runs before the constructors of the program. In startup.cpp. */
void start_up();

} // namespace px4_posix
