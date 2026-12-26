/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file file.h
 *
 * The objects behind descriptors of files, directories and pipes.
 */

#pragma once

#include "descriptor.h"
#include "path.h"

#include <functional>
#include <string>
#include <vector>

namespace px4_posix
{

/** A file on a disk, or the null device. */
class File : public Object
{
public:
	static constexpr Kind object_kind = Kind::file;

	File(HANDLE handle, int open_flags) : Object(Kind::file, open_flags), _handle(handle) {}

	ssize_t read(void *buffer, size_t count) override;
	ssize_t write(const void *buffer, size_t count) override;
	short poll(short events) override { return events & (READABLE | WRITABLE); } // a file is always ready
	void close() override;
	HANDLE handle() const override { return _handle.get(); }

	ssize_t read_at(void *buffer, size_t count, off_t offset);
	ssize_t write_at(const void *buffer, size_t count, off_t offset);
	off_t seek(off_t offset, int whence);

private:
	/** Keeps the position while a function reads or writes somewhere else, and other threads away. */
	class PositionKeeper;

	const Handle _handle;
	SRWLOCK _position = SRWLOCK_INIT; ///< held while something uses or moves the position of the handle
};

// The layer locks bytes so far behind the end of any file that no program reads or writes there. See file_lock.cpp

constexpr off_t RECORDS = off_t{1} << 62;  ///< where the locks of fcntl() begin
constexpr off_t GUARD_BYTE = RECORDS - 1;  ///< for every operation on those
constexpr off_t WHOLE_FILE = RECORDS - 2;  ///< the lock of flock()
constexpr off_t APPEND_GUARD_BYTE = RECORDS - 3;
constexpr off_t OWNERS = off_t{1} << 61;   ///< one for each process that has locks of fcntl()

/** An entry of a directory. */
struct Entry {
	uint64_t number;
	unsigned char type; ///< DT_REG and so on
	std::string name;
};

/** A directory. Its content is read through <dirent.h>. In directory.cpp. */
class Directory : public Object
{
public:
	static constexpr Kind object_kind = Kind::directory;

	/** @param path the name by which it has been opened, in the form of Path::name */
	Directory(HANDLE handle, int open_flags, const std::wstring &path) : Object(Kind::directory, open_flags), _handle(handle), _path(path) {}

	ssize_t read(void *, size_t) override { return fail(EISDIR); }
	ssize_t write(const void *, size_t) override { return fail(EBADF); }
	short poll(short events) override { return events & (READABLE | WRITABLE); }
	HANDLE handle() const override { return _handle.get(); }
	const std::wstring &path() const { return _path; }

	/**
	 * Gives the next entries to a function until it returns false. An entry for which it does that is
	 * the next one again. The first call after rewind() reads the directory.
	 *
	 * @return false with errno if the directory cannot be read
	 */
	bool for_next(const std::function<bool(const Entry &)> &take);

	/** The position is the number of entries before the next one. */
	long position();
	void set_position(long position);
	void rewind();

private:
	bool read_entries();

	const Handle _handle;
	const std::wstring _path;
	SRWLOCK _lock = SRWLOCK_INIT; ///< guards the members below
	std::vector<Entry> _entries;
	size_t _next{0};
	bool _is_read{false};
};

/** Gives up the record locks that this process has on a file, because one of its descriptors is closed. */
void release_locks(HANDLE file);

} // namespace px4_posix
