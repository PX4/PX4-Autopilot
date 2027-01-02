/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file path.h
 *
 * From the path of a POSIX program to the path that Windows opens, and back.
 *
 * On the POSIX side a path is UTF-8 with slashes. Windows gets it as \\?\C:\px4\file in UTF-16. The
 * prefix turns off everything that Windows would otherwise do to a path:
 *
 *  - the limit of 260 characters;
 *  - names that mean a device in every directory: nul, aux.txt, com1;
 *  - the removal of dots and spaces at the end, which would make "a." another name of the file "a".
 *
 * So the layer has to do the rest itself: slashes, the working directory, "." and "..".
 *
 * What a path can start with:
 *
 *  | Path           | Meaning                                                                      |
 *  | -------------- | ---------------------------------------------------------------------------- |
 *  | C:/px4         | absolute. "C:" is the root directory of the drive                            |
 *  | //server/share | a directory in the network                                                   |
 *  | /tmp           | AppData/Local/Temp in the profile of the user, see below                     |
 *  | /dev/null      | the null device                                                              |
 *  | /px4           | on the drive of the working directory                                        |
 *  | anything else  | relative to the working directory, or to a directory for openat() and others |
 *
 * /tmp is one fixed directory for each user. Programs meet there: px4 and its clients at
 * /tmp/px4_lock-0 and /tmp/px4-sock-0. So the variables TMP and TEMP do not matter, which differ
 * between a PowerShell and an MSYS2 or Cygwin shell of the same user, and two users of one computer
 * do not meet.
 *
 * A path that starts like one of Windows, with C:\ or \\server, may have backslashes in place of the
 * slashes. In any other path only a slash separates names, as in POSIX. Programs rely on that: PX4
 * looks for "/../" in the paths that it gets for the file transfer of MAVLink, and "/..\..\file" must
 * not lead out of the directory.
 *
 * Windows does not allow \ < > : " | ? * and characters below 32 in a name. A file with one of them in
 * its name cannot exist: looking for it gives ENOENT, and creating it EILSEQ, the error of POSIX.1-2024
 * for a name that a file system cannot store.
 */

#pragma once

#include "error.h"

#include <string>

#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>

namespace px4_posix
{

/** Wine is not Windows in everything. A comment says what it does at every place that asks for it. */
bool is_wine();

/** No POSIX program keeps others from opening, renaming or removing a file. */
constexpr DWORD SHARE_ALL = FILE_SHARE_READ | FILE_SHARE_WRITE | FILE_SHARE_DELETE;

/** A handle that closes itself. */
class Handle
{
public:
	explicit Handle(HANDLE handle = INVALID_HANDLE_VALUE) : _handle(handle) {}
	Handle(Handle &&other) : _handle(other.take()) {}
	Handle &operator=(Handle &&) = delete;

	~Handle()
	{
		if (*this) {
			const DWORD error = GetLastError(); // the result of the function that ends here
			CloseHandle(_handle);
			SetLastError(error);
		}
	}

	explicit operator bool() const { return _handle != INVALID_HANDLE_VALUE && _handle != nullptr; }
	HANDLE get() const { return _handle; }

	/** Hands the handle to the caller. */
	HANDLE take()
	{
		const HANDLE handle = _handle;
		_handle = INVALID_HANDLE_VALUE;
		return handle;
	}

private:
	HANDLE _handle;
};

/** UTF-16 for UTF-8. False with errno EILSEQ if the text is not valid UTF-8. */
bool to_wide(const char *text, std::wstring &wide);

/** UTF-8 for UTF-16. */
std::string to_utf8(const wchar_t *wide, size_t length);
inline std::string to_utf8(const std::wstring &wide) { return to_utf8(wide.data(), wide.size()); }

/** True for a path that starts like one of Windows. In that a backslash separates names, and in no other, see above. */
bool is_windows_path(const char *path);

struct Path {
	std::wstring name;     ///< for the functions of Windows
	bool is_directory{false}; ///< the path ends in a slash, "." or "..", so what it names has to be a directory
};

enum class Purpose {
	lookup,
	create ///< the last name may be new, so a name that Windows cannot store is an error of its own
};

/**
 * Translates a path.
 *
 * @param directory where a relative path starts: a descriptor or AT_FDCWD
 * @return false with errno if the path cannot name a file
 */
bool translate(int directory, const char *path, Path &result, Purpose purpose = Purpose::lookup);

/**
 * Sets errno after a function of Windows has failed on a path, and returns -1.
 *
 * Windows reports the same error if a directory on the way is missing and if it is not a directory.
 * POSIX has ENOENT and ENOTDIR for the two.
 */
int fail_path(const std::wstring &name, DWORD error);
inline int fail_path(const Path &path) { return fail_path(path.name, GetLastError()); }

/** Opens a file or directory with all share modes and FILE_FLAG_BACKUP_SEMANTICS, which directories need. */
Handle open_existing(const std::wstring &name, DWORD access, bool follow_link = true);

/** Another handle for an open file, with other rights. */
Handle reopen(HANDLE handle, DWORD access);

/** The path of an open file without links, in the form of Path::name. Empty if it has none. */
std::wstring final_name(HANDLE handle);

/** The name that other programs of Windows understand: C:\\px4\\file or \\\\server\\share\\file. */
std::wstring without_prefix(std::wstring name);

/**
 * The same for starting a program. A name that is too long, or that means a device, such as C:\\px4\\aux.exe, keeps the prefix.
 *
 * Empty if Windows does not take the name as it is. It leaves out dots and spaces at the end here, with the prefix as well: for
 * "a." Wine starts the file "a", and Windows gives the program the name and the libraries of that.
 */
std::wstring plain_name(const std::wstring &name);

/** The same for the working directory of a process, which never has the prefix. Empty with errno if there cannot be one. */
std::wstring working_directory_name(const std::wstring &name);

/** The POSIX path for a path of Windows: UTF-8, slashes and no prefix. */
std::string to_posix(std::wstring name);

/**
 * Waits before the next attempt if the last error says that another program has the file in use.
 *
 * Virus scanners, the search index and backup programs open a new file for a moment and do not
 * share it. No POSIX program expects open(), rename() or unlink() to fail because of that.
 *
 * @param attempt counts up from 0. The pauses are 1, 2, 4, ... 1024 ms, two seconds in all
 * @return false if the error is another one or there have been enough attempts
 */
bool is_worth_another_try(int attempt);

} // namespace px4_posix
