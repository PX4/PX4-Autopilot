/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file path.cpp
 *
 * Translation of paths, the working directory, and the functions that only look at a path.
 */

#include "path.h"
#include "file.h"
#include "filesystem.h"
#include "wait.h"

#include <px4_posix/files.h>

#include <ctype.h>
#include <fcntl.h>
#include <limits.h>
#include <stdlib.h>
#include <string.h>

#include <algorithm>
#include <string_view>

#include <userenv.h>

namespace px4_posix
{

namespace
{

/** The longest name of a file on NTFS, in UTF-16 units. */
constexpr size_t LONGEST_NAME = 255;

/** SetCurrentDirectoryW() takes no more, and in a longer one CreateProcessW() fails. */
constexpr size_t LONGEST_DIRECTORY = MAX_PATH - 2;

bool is_separator(wchar_t c) { return c == L'/' || c == L'\\'; }

bool is_forbidden(wchar_t c) { return c < 32 || wcschr(L"<>:\"|?*", c) != nullptr; }

/** "C:" at the start of a path, but not "C:name": a file cannot have a colon in its name. */
bool is_drive(const wchar_t *path)
{
	const wchar_t letter = path[0] | 0x20;
	return letter >= L'a' && letter <= L'z' && path[1] == L':' && (path[2] == L'\0' || is_separator(path[2]));
}

/** Calls a function of Windows that returns the length it needs if the buffer is too small. */
template<typename Function>
std::wstring text_of(Function function)
{
	std::wstring text(MAX_PATH, L'\0');

	while (true) {
		const DWORD length = function(&text[0], static_cast<DWORD>(text.size()));

		if (length < text.size()) {
			text.resize(length); // 0 if the function failed
			return text;
		}

		text.resize(length + 1);
	}
}

/** The length of \\?\C:\ or \\?\UNC\server\share\ at the start of a name. ".." does not leave it. */
size_t root_length(const std::wstring &name)
{
	if (name.compare(0, 8, L"\\\\?\\UNC\\") != 0) {
		return 7;
	}

	const size_t server = name.find(L'\\', 8);
	const size_t share = server == std::wstring::npos ? server : name.find(L'\\', server + 1);
	return share == std::wstring::npos ? name.size() : share + 1;
}

/** Takes the drive or the server off an absolute path. False if the path has neither. */
bool take_root(const wchar_t *&rest, std::wstring &root)
{
	if (is_drive(rest)) {
		root.assign(L"\\\\?\\").append(rest, 2).append(L"\\");
		rest += 2;
		return true;
	}

	if (!is_separator(rest[0]) || !is_separator(rest[1]) || rest[2] == L'\0' || is_separator(rest[2])) {
		return false;
	}

	root = L"\\\\?\\UNC\\";

	for (int part = 0; part < 2; part++) { // the server and its share
		while (is_separator(*rest)) { rest++; }

		while (*rest != L'\0' && !is_separator(*rest)) { root += *rest++; }

		root += L'\\';
	}

	return true;
}

/** The working directory in the form of Path::name. */
std::wstring working_directory()
{
	const std::wstring current = text_of([](wchar_t *text, DWORD size) { return GetCurrentDirectoryW(size, text); });
	const wchar_t *rest = current.c_str();
	std::wstring name;

	if (current.compare(0, 4, L"\\\\?\\") == 0 || !take_root(rest, name)) {
		return current; // the program that started this one gave it a directory in the form of Path::name
	}

	while (is_separator(*rest)) { rest++; }

	return name + rest;
}

/** What /tmp stands for, see path.h. */
const std::wstring &temporary_directory()
{
	static const std::wstring directory = [] {
		wchar_t profile[MAX_PATH] {};
		DWORD size = MAX_PATH;
		HANDLE token = nullptr;

		if (OpenProcessToken(GetCurrentProcess(), TOKEN_QUERY, &token))
		{
			GetUserProfileDirectoryW(token, profile, &size);
			CloseHandle(token);
		}

		std::wstring name(profile);

		for (const wchar_t *part : {L"\\AppData", L"\\Local", L"\\Temp"})
		{
			name += part;
			CreateDirectoryW(name.c_str(), nullptr); // an account that never logged on has none yet
		}

		return name;
	}();
	return directory;
}

/**
 * The name of an open file without links. A directory of a server that has a drive letter keeps that,
 * because cmd.exe does not start in //server/share.
 *
 * @param name the path that led to it
 */
std::wstring real_name(const std::wstring &name, HANDLE handle)
{
	const std::wstring result = final_name(handle);

	if (is_drive(name.c_str() + 4) && result.compare(0, 8, L"\\\\?\\UNC\\") == 0) {
		std::wstring share = final_name(open_existing(name.substr(0, 7), 0).get()); // of "\\?\N:\"
		share.resize(share.find_last_not_of(L'\\') + 1);

		if (!share.empty() && result.compare(0, share.size(), share) == 0) {
			const std::wstring rest = result.substr(share.size());
			return name.substr(0, 6) + (rest.empty() ? L"\\" : rest);
		}
	}

	return result.empty() ? name : result;
}

/** Goes to the parent directory. A link is left through the real parent of the directory it leads to. */
bool leave_directory(std::wstring &name)
{
	if (name.size() <= root_length(name)) {
		return true; // the root directory is its own parent
	}

	DWORD attributes = GetFileAttributesW(name.c_str());
	std::string text;

	if (attributes != INVALID_FILE_ATTRIBUTES && (attributes & FILE_ATTRIBUTE_REPARSE_POINT)
	    && link_target(open_existing(name, 0, false).get(), text)) { // and not a volume that is mounted in this directory
		const Handle target = open_existing(name, 0);

		if (!target) {
			return fail_path(name, GetLastError()) == 0;
		}

		name = real_name(name, target.get());
		attributes = GetFileAttributesW(name.c_str());
	}

	if (attributes == INVALID_FILE_ATTRIBUTES) {
		return fail_path(name, GetLastError()) == 0;
	}

	if (!(attributes & FILE_ATTRIBUTE_DIRECTORY)) {
		errno = ENOTDIR;
		return false;
	}

	name.resize(std::max(name.rfind(L'\\'), root_length(name)));
	return true;
}

/** The directory that a relative path starts from, in the form of Path::name. */
bool start_directory(int descriptor, std::wstring &name)
{
	if (descriptor == AT_FDCWD) {
		name = working_directory();
		return true;
	}

	const Reference<Directory> start = find<Directory>(descriptor, ENOTDIR);
	FILE_STANDARD_INFO information{};

	if (!start) {
		return false;
	}

	GetFileInformationByHandleEx(start->handle(), FileStandardInfo, &information, sizeof(information));

	if (information.DeletePending) { // it has been removed, and only the descriptor keeps it
		errno = ENOENT;
		return false;
	}

	name = real_name(start->path(), start->handle());
	return true;
}

} // namespace

bool is_wine()
{
	static const bool has_version = GetProcAddress(GetModuleHandleW(L"ntdll.dll"), "wine_get_version") != nullptr;
	return has_version;
}

bool to_wide(const char *text, std::wstring &wide)
{
	const int length = MultiByteToWideChar(CP_UTF8, MB_ERR_INVALID_CHARS, text, -1, nullptr, 0);

	if (length == 0) {
		errno = EILSEQ;
		return false;
	}

	wide.resize(static_cast<size_t>(length));
	MultiByteToWideChar(CP_UTF8, 0, text, -1, &wide[0], length);
	wide.pop_back(); // the terminator
	return true;
}

std::string to_utf8(const wchar_t *wide, size_t length)
{
	const int units = static_cast<int>(length);
	std::string text(static_cast<size_t>(WideCharToMultiByte(CP_UTF8, 0, wide, units, nullptr, 0, nullptr, nullptr)), '\0');
	WideCharToMultiByte(CP_UTF8, 0, wide, units, &text[0], static_cast<int>(text.size()), nullptr, nullptr);
	return text;
}

std::wstring without_prefix(std::wstring name)
{
	if (name.compare(0, 8, L"\\\\?\\UNC\\") == 0) {
		name.replace(0, 8, L"\\\\");

	} else if (name.compare(0, 4, L"\\\\?\\") == 0) {
		name.erase(0, 4);
	}

	return name;
}

std::wstring plain_name(const std::wstring &name)
{
	const auto is_kept = [](const std::wstring & given) {
		const std::wstring meaning = text_of([&](wchar_t *text, DWORD size) { return GetFullPathNameW(given.c_str(), size, text, nullptr); });
		return _wcsicmp(given.c_str(), meaning.c_str()) == 0;
	};

	const std::wstring plain = without_prefix(name);
	return plain.size() < MAX_PATH && is_kept(plain) ? plain : is_kept(name) ? name : L"";
}

std::wstring working_directory_name(const std::wstring &name)
{
	const std::wstring plain = without_prefix(name);

	if (plain.size() > LONGEST_DIRECTORY || plain_name(name) != plain) {
		errno = plain.size() > LONGEST_DIRECTORY ? ENAMETOOLONG : ENOENT; // Windows would go to another directory or to none
		return {};
	}

	return plain;
}

std::string to_posix(std::wstring name)
{
	name = without_prefix(std::move(name));
	std::replace(name.begin(), name.end(), L'\\', L'/');
	return to_utf8(name);
}

bool is_windows_path(const char *path)
{
	const bool has_drive = isalpha(static_cast<unsigned char>(path[0])) && path[1] == ':' && path[2] == '\\';
	return has_drive || strncmp(path, "\\\\", 2) == 0;
}

bool translate(int directory, const char *path, Path &result, Purpose purpose)
{
	if (path == nullptr || *path == '\0') {
		errno = path ? ENOENT : EFAULT;
		return false;
	}

	if (strlen(path) >= PATH_MAX) {
		errno = ENAMETOOLONG;
		return false;
	}

	result.is_directory = false;

	if (strcmp(path, "/dev/null") == 0) {
		result.name = L"\\\\.\\NUL";
		return true;
	}

	const bool has_backslash = strchr(path, '\\') != nullptr && !is_windows_path(path);
	std::wstring wide;

	if (has_backslash || !to_wide(path, wide)) {
		errno = purpose == Purpose::create ? EILSEQ : ENOENT;
		return false;
	}

	const wchar_t *rest = wide.c_str();

	if (is_separator(rest[0]) && is_separator(rest[1]) && (rest[2] == L'.' || rest[2] == L'?') && is_separator(rest[3])) {
		// A name in the form of Windows, such as \\.\pipe\name, stays as it is
		std::replace(wide.begin(), wide.end(), L'/', L'\\');
		result.name = wide;
		return true;
	}

	if (wide.compare(0, 4, L"/tmp") == 0 && (wide.size() == 4 || is_separator(wide[4]))) {
		wide.replace(0, 4, temporary_directory());
		rest = wide.c_str();
	}

	if (!take_root(rest, result.name)) {
		if (is_separator(*rest)) {
			result.name = working_directory();
			result.name.resize(root_length(result.name));

		} else if (!start_directory(directory, result.name)) {
			return false;
		}
	}

	while (*rest != L'\0') {
		if (is_separator(*rest)) {
			rest++;
			continue;
		}

		size_t length = 0;

		while (rest[length] != L'\0' && !is_separator(rest[length])) { length++; }

		const std::wstring_view name(rest, length);
		rest += length;
		result.is_directory = *rest != L'\0' || name == L"." || name == L"..";

		if (name == L".") {
			continue;
		}

		if (name == L"..") {
			if (!leave_directory(result.name)) {
				return false;
			}

			continue;
		}

		if (length > LONGEST_NAME) {
			errno = ENAMETOOLONG;
			return false;
		}

		if (std::any_of(name.begin(), name.end(), is_forbidden)) {
			errno = purpose == Purpose::create ? EILSEQ : ENOENT;
			return false;
		}

		if (result.name.back() != L'\\') {
			result.name += L'\\';
		}

		result.name.append(name.data(), length);
	}

	return true;
}

int fail_path(const std::wstring &name, DWORD error)
{
	if (error != ERROR_PATH_NOT_FOUND) {
		return fail_windows(error);
	}

	// The first directory that exists above the file, if it is one
	for (size_t end = name.rfind(L'\\'); end != std::wstring::npos && end >= root_length(name); end = name.rfind(L'\\', end - 1)) {
		const DWORD attributes = GetFileAttributesW(name.substr(0, end).c_str());

		if (attributes != INVALID_FILE_ATTRIBUTES) {
			return fail(attributes & FILE_ATTRIBUTE_DIRECTORY ? ENOENT : ENOTDIR);
		}
	}

	return fail(ENOENT);
}

bool is_worth_another_try(int attempt)
{
	constexpr int ATTEMPTS = 11;

	if (GetLastError() != ERROR_SHARING_VIOLATION || attempt >= ATTEMPTS) {
		return false;
	}

	wait_for(nullptr, 0, deadline_after((int64_t{1} << attempt) * 1000000), Restart::allowed);
	return true;
}

Handle open_existing(const std::wstring &name, DWORD access, bool follow_link)
{
	const DWORD flags = FILE_FLAG_BACKUP_SEMANTICS | (follow_link ? 0 : FILE_FLAG_OPEN_REPARSE_POINT);

	for (int attempt = 0; ; attempt++) {
		const HANDLE handle = CreateFileW(name.c_str(), access, SHARE_ALL, nullptr,
						  OPEN_EXISTING, flags, nullptr);

		if (handle == INVALID_HANDLE_VALUE && GetLastError() == ERROR_ACCESS_DENIED && (access & FILE_WRITE_ATTRIBUTES) && is_wine()) {
			// It does not give this right for a read-only file, but it does not ask for it either
			access &= ~DWORD{FILE_WRITE_ATTRIBUTES};
			continue;
		}

		if (handle != INVALID_HANDLE_VALUE || !is_worth_another_try(attempt)) {
			return Handle(handle);
		}
	}
}

Handle reopen(HANDLE handle, DWORD access)
{
	if (is_wine()) {
		// Its ReOpenFile() keeps what the first handle has seen of a directory
		return open_existing(final_name(handle), access, false);
	}

	return Handle(ReOpenFile(handle, access, SHARE_ALL, FILE_FLAG_BACKUP_SEMANTICS));
}

std::wstring final_name(HANDLE handle)
{
	std::wstring name = text_of([handle](wchar_t *text, DWORD size) {
		return GetFinalPathNameByHandleW(handle, text, size, FILE_NAME_NORMALIZED | VOLUME_NAME_DOS);
	});

	if (name.size() > root_length(name) && name.back() == L'\\') { // a volume that is mounted in a directory
		name.pop_back();
	}

	return name;
}

} // namespace px4_posix

using namespace px4_posix;

/** Makes a directory the working directory. @param name the path that led to it */
static int change_directory(const std::wstring &name, HANDLE directory)
{
	BY_HANDLE_FILE_INFORMATION information;

	if (!GetFileInformationByHandle(directory, &information)) {
		return fail_windows();
	}

	if (!(information.dwFileAttributes & FILE_ATTRIBUTE_DIRECTORY)) {
		return fail(ENOTDIR);
	}

	// The real name, so that getcwd() has no links and ".." leads to the real parent
	const std::wstring plain = working_directory_name(real_name(name, directory));
	return plain.empty() ? -1 : SetCurrentDirectoryW(plain.c_str()) ? 0 : fail_windows();
}

int px4_posix_chdir(const char *path)
{
	Path directory;

	if (!translate(AT_FDCWD, path, directory)) {
		return -1;
	}

	const Handle handle = open_existing(directory.name, 0);
	return handle ? change_directory(directory.name, handle.get()) : fail_path(directory);
}

int px4_posix_fchdir(int fd)
{
	const Reference<Directory> directory = find<Directory>(fd, ENOTDIR);
	return directory ? change_directory(directory->path(), directory->handle()) : -1;
}

/** Copies a result to the caller's buffer, or to a new one if there is none. */
static char *give_text(const std::string &text, char *buffer, size_t size, int too_small)
{
	if (size <= text.size()) {
		errno = too_small;
		return nullptr;
	}

	if (buffer == nullptr) {
		buffer = static_cast<char *>(malloc(size));

		if (buffer == nullptr) {
			errno = ENOMEM;
			return nullptr;
		}
	}

	memcpy(buffer, text.c_str(), text.size() + 1);
	return buffer;
}

char *px4_posix_getcwd(char *buffer, size_t size)
{
	const std::string path = to_posix(working_directory());

	if (size == 0) {
		if (buffer != nullptr) {
			errno = EINVAL;
			return nullptr;
		}

		size = path.size() + 1; // as on Linux and macOS: as much as it takes
	}

	return give_text(path, buffer, size, ERANGE);
}

char *px4_posix_realpath(const char *path, char *resolved)
{
	Path file;

	if (path == nullptr) {
		errno = EINVAL;
		return nullptr;
	}

	if (!translate(AT_FDCWD, path, file)) {
		return nullptr;
	}

	if (file.name.compare(0, 4, L"\\\\.\\") == 0) {
		return give_text(path, resolved, PATH_MAX, ENAMETOOLONG); // a device
	}

	const Handle handle = open_existing(file.name, 0);
	BY_HANDLE_FILE_INFORMATION information;

	if (!handle || !GetFileInformationByHandle(handle.get(), &information)) {
		fail_path(file);
		return nullptr;
	}

	if (file.is_directory && !(information.dwFileAttributes & FILE_ATTRIBUTE_DIRECTORY)) {
		errno = ENOTDIR;
		return nullptr;
	}

	return give_text(to_posix(real_name(file.name, handle.get())), resolved, PATH_MAX, ENAMETOOLONG);
}
