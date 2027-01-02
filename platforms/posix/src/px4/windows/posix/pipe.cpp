/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file pipe.cpp
 *
 * pipe(), and pipes that this program was started with.
 *
 * The two ends are handles of different kinds. The reading end is asynchronous: a pending read of no
 * bytes tells when data arrives, and poll() can wait for that. The writing end is synchronous, because
 * code that calls the C runtime directly has to be able to write to it: std::cout does, after dup2()
 * has put a pipe on descriptor 1. So writes must not start before there is room, and there is no event
 * for that. A thread that waits for room in a full pipe looks again every few milliseconds.
 */

#include "file.h"
#include "pipe_end.h"

#include <px4_posix/files.h>

#include <fcntl.h>
#include <limits.h>

#include <algorithm>
#include <atomic>
#include <memory>

#include <winternl.h>

extern "C" NTSTATUS NTAPI NtQueryInformationFile(HANDLE, PIO_STATUS_BLOCK, PVOID, ULONG,
		FILE_INFORMATION_CLASS); // not in every <winternl.h>

namespace px4_posix
{

namespace
{

/** FILE_PIPE_LOCAL_INFORMATION and the numbers for asking, which are only in the headers for drivers. */
struct PipeInformation {
	ULONG type, configuration, most_instances, instances, inbound_quota, readable, outbound_quota, writable, state, end;
};

constexpr int PIPE_LOCAL_INFORMATION = 24;
constexpr int MODE_INFORMATION = 16;
constexpr ULONG STATE_CONNECTED = 3;
constexpr ULONG CLIENT_END = 0;
constexpr ULONG SYNCHRONOUS = 0x10 | 0x20;

template<typename Information>
bool query(HANDLE handle, int kind, Information &information)
{
	IO_STATUS_BLOCK status;
	return NtQueryInformationFile(handle, &status, &information, sizeof(information), static_cast<FILE_INFORMATION_CLASS>(kind)) >= 0;
}

/** What the ends of a pipe know of each other, as long as both are in this process. */
struct Link {
	SRWLOCK lock = SRWLOCK_INIT;
	HANDLE reader{nullptr}; ///< until the reading end is closed
};

class ReadingEnd : public Object
{
public:
	ReadingEnd(HANDLE handle, int open_flags, std::shared_ptr<Link> link)
		: Object(Kind::pipe, open_flags), _handle(handle), _link(std::move(link)) {}

	~ReadingEnd() override
	{
		const LockGuard guard(_link->lock);
		_link->reader = nullptr;
		CloseHandle(_handle);
	}

	HANDLE handle() const override { return _handle; }

	ssize_t read(void *buffer, size_t count) override
	{
		const LockGuard guard(_reading); // so that what available() reports is still there when it is read
		const int64_t available = this->available();

		if (available <= 0) {
			return available == 0 ? fail(EAGAIN) : 0;
		}

		OVERLAPPED operation{};
		operation.hEvent = this_threads_event();
		DWORD length = static_cast<DWORD>(std::min<int64_t>(count, available));

		if (!ReadFile(_handle, buffer, length, &length, &operation)) {
			if (GetLastError() != ERROR_IO_PENDING) {
				return GetLastError() == ERROR_BROKEN_PIPE ? 0 : fail_windows();
			}

			// Another program that shares the pipe was faster
			end_operation(_handle, operation);

			if (!GetOverlappedResult(_handle, &operation, &length, FALSE)) {
				return fail(EAGAIN);
			}
		}

		return length;
	}

	ssize_t write(const void *, size_t) override { return fail(EBADF); }

	short poll(short events) override
	{
		const int64_t available = this->available();

		// The end is there as soon as no program can write any more, also if there is something left to read
		const bool has_ended = available < 0 || (available > 0 && !pipe_state(_handle).is_connected);
		return static_cast<short>((available > 0 ? events &READABLE : 0) | (has_ended ? HUNG_UP : 0));
	}

	DWORD watch(Waiter &waiter, short events) override
	{
		// A read would block this thread, or end at once and for ever because of data that it does not wait for
		if (is_synchronous() || (!(events & READABLE) && available() > 0)) {
			return LOOK_AGAIN;
		}

		waiter.operation = {};
		waiter.operation.hEvent = waiter.operation_event;

		operation_started(waiter, ReadFile(_handle, nullptr, 0, nullptr, &waiter.operation));
		return INFINITE;
	}

	void unwatch(Waiter &waiter) override
	{
		if (!is_synchronous()) {
			end_operation(_handle, waiter.operation);
		}
	}

private:
	static constexpr DWORD LOOK_AGAIN = 10;

	/** The bytes in the pipe, or -1 if there will be no more. */
	int64_t available() const
	{
		DWORD count = 0;
		return PeekNamedPipe(_handle, nullptr, 0, nullptr, &count, nullptr) ? static_cast<int64_t>(count) : -1;
	}

	/** Whether ReadFile() waits. Asked when a wait begins, because Windows answers only while no thread reads with the handle. */
	bool is_synchronous()
	{
		if (_mode == Mode::unknown) {
			ULONG mode = 0;
			_mode = query(_handle, MODE_INFORMATION, mode) && (mode & SYNCHRONOUS) ? Mode::synchronous : Mode::asynchronous;
		}

		return _mode == Mode::synchronous;
	}

	enum class Mode { unknown, synchronous, asynchronous };

	const HANDLE _handle;
	const std::shared_ptr<Link> _link;
	SRWLOCK _reading = SRWLOCK_INIT; ///< with that of the link, a thread that reads in a loop would hold up the writer
	std::atomic<Mode> _mode{Mode::unknown};
};

class WritingEnd : public Object
{
public:
	WritingEnd(HANDLE handle, int open_flags, std::shared_ptr<Link> link)
		: Object(Kind::pipe, open_flags), _handle(handle), _link(std::move(link)) {}

	HANDLE handle() const override { return _handle.get(); }

	ssize_t read(void *, size_t) override { return fail(EBADF); }

	ssize_t write(const void *buffer, size_t count) override
	{
		const LockGuard guard(_writing);
		return write_what_fits(buffer, count);
	}

	short poll(short events) override
	{
		size_t room;

		if (!find_room(room)) {
			return static_cast<short>((events & WRITABLE) | BROKEN); // a write returns at once, with EPIPE
		}

		return room >= std::min<size_t>(PIPE_BUF, _capacity) ? events & WRITABLE : 0;
	}

	DWORD watch(Waiter &, short) override { return 1; }

private:
	/** How much can be written without blocking. False if the other end is closed. */
	bool find_room(size_t &room)
	{
		PipeInformation state{};
		room = PIPE_BUF;

		if (!query(_handle.get(), PIPE_LOCAL_INFORMATION, state)) {
			return true; // a parent's stream of another kind
		}

		_capacity = state.end == CLIENT_END ? state.inbound_quota : state.outbound_quota;

		if (state.state != STATE_CONNECTED) {
			return false;
		}

		if (_capacity == 0) {
			return true; // made without a buffer: every write waits for the reader
		}

		room = state.writable;
		DWORD used = 0;
		bool is_reader_here;
		{
			const SharedLockGuard guard(_link->lock);
			is_reader_here = _link->reader != nullptr && PeekNamedPipe(_link->reader, nullptr, 0, nullptr, &used, nullptr);
		}

		if (is_reader_here) {
			// Wine always reports the whole capacity as free, or none in version 9 (server/named_pipe.c)
			room = _capacity - std::min<size_t>(used, _capacity);

		} else if (room < PIPE_BUF || is_wine()) {
			// Windows takes off what another program waits for with its read. So an empty pipe can show no room
			// at all, and only a write can tell. It may block, also with O_NONBLOCK
			room = PIPE_BUF;
		}

		return true;
	}

	ssize_t write_what_fits(const void *buffer, size_t count)
	{
		size_t room;

		if (!find_room(room)) {
			return fail(EPIPE);
		}

		// Up to PIPE_BUF bytes are written together or not at all
		if (room == 0 || (room < count && count <= PIPE_BUF && _capacity >= PIPE_BUF)) {
			return fail(EAGAIN);
		}

		OVERLAPPED operation{};
		operation.hEvent = this_threads_event();
		DWORD length = static_cast<DWORD>(std::min(count, room));

		// A parent can have given this program an asynchronous handle
		if (!WriteFile(_handle.get(), buffer, length, &length, &operation)
		    && (GetLastError() != ERROR_IO_PENDING || !GetOverlappedResult(_handle.get(), &operation, &length, TRUE))) {
			return fail_windows();
		}

		return length;
	}

	const Handle _handle;
	const std::shared_ptr<Link> _link;
	SRWLOCK _writing = SRWLOCK_INIT;
	std::atomic<size_t> _capacity{PIPE_SIZE};
};

/** A pipe in both directions, which only another program can have made: one of its handles as our 0, 1 or 2. */
class TwoWayPipe : public ReadingEnd
{
public:
	TwoWayPipe(HANDLE handle, HANDLE writer, int open_flags, const std::shared_ptr<Link> &link)
		: ReadingEnd(handle, open_flags, link), _writer(writer, open_flags, std::make_shared<Link>()) {}

	ssize_t write(const void *buffer, size_t count) override { return _writer.write(buffer, count); }

	short poll(short events) override
	{
		return static_cast<short>(ReadingEnd::poll(events) | (events & WRITABLE ? _writer.poll(events) : 0));
	}

	DWORD watch(Waiter &waiter, short events) override
	{
		return std::min(ReadingEnd::watch(waiter, events), events & WRITABLE ? _writer.watch(waiter, events) : INFINITE);
	}

private:
	WritingEnd _writer;
};

HANDLE duplicate_of(HANDLE handle)
{
	const HANDLE process = GetCurrentProcess();
	HANDLE duplicate = nullptr;
	return DuplicateHandle(process, handle, process, &duplicate, 0, FALSE, DUPLICATE_SAME_ACCESS) ? duplicate : nullptr;
}

struct Ends {
	Handle reader;
	Handle writer;
};

/** Makes a pipe. Without a writer it has failed, with errno. */
Ends make_pipe()
{
	const std::wstring name = random_pipe_name();
	Handle reader(create_pipe_server(name.c_str(), true, false, true));
	Handle writer(!reader ? INVALID_HANDLE_VALUE
		      : CreateFileW(name.c_str(), GENERIC_WRITE | FILE_READ_ATTRIBUTES, 0, nullptr, OPEN_EXISTING, 0, nullptr));

	if (!writer) {
		fail_windows(); // Windows has no handles left
	}

	return {std::move(reader), std::move(writer)};
}

/** Copies from a pipe to another one until one of them ends. */
DWORD WINAPI relay(void *ends)
{
	const std::unique_ptr<Ends> pipe(static_cast<Ends *>(ends));
	char data[4096];
	DWORD size;

	while (ReadFile(pipe->reader.get(), data, sizeof(data), &size, nullptr) && size > 0
	       && WriteFile(pipe->writer.get(), data, size, &size, nullptr)) {}

	return 0;
}

/**
 * The pipe itself if one can ask what is in it, or one that a thread fills from it.
 *
 * Under Wine the standard input can be a pipe of the host system: `echo shutdown | wine px4.exe`. PeekNamedPipe()
 * does not work for it, and ReadFile() waits until there is something. Windows has no such pipes, and there the
 * question itself would wait while another program reads with the same handle.
 */
Handle pipe_that_can_be_asked(Handle pipe)
{
	if (!is_wine() || PeekNamedPipe(pipe.get(), nullptr, 0, nullptr, nullptr, nullptr) || GetLastError() == ERROR_BROKEN_PIPE) {
		return pipe;
	}

	Ends ends = make_pipe();

	if (ends.writer) {
		const Handle thread(CreateThread(nullptr, 0, relay, new Ends{std::move(pipe), std::move(ends.writer)}, 0, nullptr));
	}

	return std::move(ends.reader);
}

} // namespace

Object *adopt(HANDLE handle, int flags)
{
	const HANDLE duplicate = duplicate_of(handle);

	if (duplicate == nullptr) {
		fail_windows();
		return nullptr;
	}

	const DWORD type = GetFileType(duplicate);

	if (type != FILE_TYPE_PIPE) {
		FILE_STANDARD_INFO information{};

		if (type == FILE_TYPE_DISK) { // the answer of a serial port would wait for those who read from it
			GetFileInformationByHandleEx(duplicate, FileStandardInfo, &information, sizeof(information));
		}

		// openat() needs the name. Windows does not know it on a volume without a drive letter, nor on the drives of some
		// other drivers, such as WinFsp
		const std::wstring name = information.Directory ? final_name(duplicate) : L"";
		return name.empty() ? static_cast<Object *>(new File(duplicate, flags)) : new Directory(duplicate, flags, name);
	}

	const auto link = std::make_shared<Link>();

	if ((flags & O_ACCMODE) == O_WRONLY) {
		return new WritingEnd(duplicate, flags, link);
	}

	const HANDLE reader = pipe_that_can_be_asked(Handle(duplicate)).take();
	link->reader = reader;

	if ((flags & O_ACCMODE) == O_RDWR) {
		return new TwoWayPipe(reader, duplicate_of(handle), flags, link);
	}

	return new ReadingEnd(reader, flags, link);
}

} // namespace px4_posix

using namespace px4_posix;

int px4_posix_pipe(int fds[2], int flags)
{
	if (flags & ~(O_NONBLOCK | O_CLOEXEC)) {
		return fail(EINVAL);
	}

	Ends ends = make_pipe();

	if (!ends.writer) {
		return -1; // Windows has no handles left
	}

	const auto link = std::make_shared<Link>();
	link->reader = ends.reader.get();
	Object *const reading_end = new ReadingEnd(ends.reader.take(), O_RDONLY | flags, link);
	Object *const writing_end = new WritingEnd(ends.writer.take(), O_WRONLY | flags, link);
	const int first = install(reading_end, flags);

	if (first == -1) {
		discard(writing_end);
		return -1;
	}

	const int second = install(writing_end, flags);

	if (second == -1) {
		const int error = errno;
		px4_posix_close(first);
		return fail(error);
	}

	fds[0] = first;
	fds[1] = second;
	return 0;
}
