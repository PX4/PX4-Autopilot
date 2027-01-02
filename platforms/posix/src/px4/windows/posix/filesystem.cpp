/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file filesystem.cpp
 *
 * Names in directories and what they stand for: attributes, links, creating, renaming and removing.
 */

#include "filesystem.h"
#include "descriptor.h"

#include <px4_posix/files.h>

#include <fcntl.h>
#include <limits.h>
#include <stdio.h>
#include <string.h>
#include <sys/statvfs.h>

#include <algorithm>
#include <atomic>
#include <vector>

#include <winioctl.h>

namespace px4_posix
{

namespace
{

// Values and types that the headers of mingw-w64 11 do not have
constexpr auto DISPOSITION_INFO_EX = static_cast<FILE_INFO_BY_HANDLE_CLASS>(21); // FileDispositionInfoEx
constexpr auto RENAME_INFO_EX = static_cast<FILE_INFO_BY_HANDLE_CLASS>(22);      // FileRenameInfoEx
constexpr DWORD TAG_SYMLINK = 0xa000000c;    // IO_REPARSE_TAG_SYMLINK
constexpr DWORD TAG_JUNCTION = 0xa0000003;   // IO_REPARSE_TAG_MOUNT_POINT
constexpr DWORD TAG_WSL_SYMLINK = 0xa000001d; // IO_REPARSE_TAG_LX_SYMLINK
constexpr DWORD TAG_WSL_FIFO = 0x80000024;    // IO_REPARSE_TAG_LX_FIFO
constexpr DWORD TAG_SOCKET = 0x80000023;     // IO_REPARSE_TAG_AF_UNIX

/** REPARSE_DATA_BUFFER, which is only in the headers for drivers. */
struct ReparsePoint {
	DWORD tag;
	WORD length; ///< of all that follows `reserved`
	WORD reserved;
	WORD substitute_offset; ///< in bytes, into the names
	WORD substitute_length;
	WORD print_offset;
	WORD print_length;
	wchar_t names[MAXIMUM_REPARSE_DATA_BUFFER_SIZE / sizeof(wchar_t)]; ///< after 4 bytes of flags in a symbolic link
};

constexpr size_t REPARSE_HEADER = offsetof(ReparsePoint, substitute_offset);

std::atomic<mode_t> creation_mask{022};

/** FILETIME counts 100 ns since 1601. */
constexpr int64_t UNIX_EPOCH = 116444736000000000;

struct timespec to_timespec(int64_t filetime)
{
	const int64_t ticks = filetime - UNIX_EPOCH;
	const int64_t seconds = ticks / 10000000 - (ticks % 10000000 < 0 ? 1 : 0);
	struct timespec time;
	time.tv_sec = static_cast<time_t>(seconds);
	time.tv_nsec = static_cast<long>((ticks - seconds * 10000000) * 100);
	return time;
}

int64_t to_filetime(const struct timespec &time)
{
	return static_cast<int64_t>(time.tv_sec) * 10000000 + time.tv_nsec / 100 + UNIX_EPOCH;
}

/** True if a file system does not know a request. FAT and most network shares lack the newer ones. */
bool is_unsupported(DWORD error)
{
	return error == ERROR_INVALID_PARAMETER || error == ERROR_NOT_SUPPORTED || error == ERROR_INVALID_FUNCTION;
}

bool is_dot_or_dot_dot(const char *path)
{
	const char *name = path + strlen(path);

	while (name > path && name[-1] != '/' && name[-1] != '\\') { name--; }

	return strcmp(name, ".") == 0 || strcmp(name, "..") == 0;
}

/** What stat() and others need to know first. */
struct Attributes {
	DWORD attributes;
	mode_t type;
	uint64_t volume;
	uint64_t index;
	DWORD links;

	bool is_directory() const { return type == S_IFDIR; }
	bool is_same_file(const Attributes &other) const { return volume == other.volume && index == other.index; }
};

bool read_attributes(HANDLE handle, Attributes &result)
{
	BY_HANDLE_FILE_INFORMATION information;
	FILE_ATTRIBUTE_TAG_INFO tag{};

	if (!GetFileInformationByHandle(handle, &information)) {
		return false;
	}

	if (information.dwFileAttributes & FILE_ATTRIBUTE_REPARSE_POINT) {
		GetFileInformationByHandleEx(handle, FileAttributeTagInfo, &tag, sizeof(tag));
	}

	std::string target;
	result.attributes = information.dwFileAttributes;
	result.type = file_type(information.dwFileAttributes, tag.ReparseTag);
	result.volume = information.dwVolumeSerialNumber;
	result.index = static_cast<uint64_t>(information.nFileIndexHigh) << 32 | information.nFileIndexLow;
	result.links = information.nNumberOfLinks;

	if (result.type == S_IFLNK && !link_target(handle, target)) {
		result.type = S_IFDIR; // a volume that is mounted in a directory

	} else if (result.type == S_IFREG && (information.dwFileAttributes & FILE_ATTRIBUTE_SYSTEM) && is_socket_file(handle)) {
		result.type = S_IFSOCK;
	}

	return true;
}

/** Opens what a path names. Follows a link at its end unless `flags` forbid it. */
Handle open_named(const Path &path, DWORD access, int flags)
{
	Handle handle = open_existing(path.name, access | FILE_READ_ATTRIBUTES, path.is_directory || !(flags & AT_SYMLINK_NOFOLLOW));
	BY_HANDLE_FILE_INFORMATION information;

	if (handle && path.is_directory && GetFileInformationByHandle(handle.get(), &information)
	    && !(information.dwFileAttributes & FILE_ATTRIBUTE_DIRECTORY)) {
		SetLastError(ERROR_DIRECTORY);
		return Handle();
	}

	return handle;
}

bool rename_to(HANDLE handle, const std::wstring &name)
{
	struct Information { // FILE_RENAME_INFO
		DWORD flags;
		HANDLE root;
		DWORD length;
		wchar_t name[1];
	};

	std::vector<char> buffer(sizeof(Information) + name.size() * sizeof(wchar_t));
	Information *information = reinterpret_cast<Information *>(buffer.data());
	information->flags = 0x1 | 0x2 | 0x40; // REPLACE_IF_EXISTS, POSIX_SEMANTICS, IGNORE_READONLY_ATTRIBUTE
	information->length = static_cast<DWORD>(name.size() * sizeof(wchar_t));
	memcpy(information->name, name.data(), information->length);
	const DWORD size = static_cast<DWORD>(buffer.size());

	for (int attempt = 0; !SetFileInformationByHandle(handle, RENAME_INFO_EX, information, size); attempt++) {
		if (is_unsupported(GetLastError())) {
			information->flags = TRUE; // ReplaceIfExists of the older request
			return SetFileInformationByHandle(handle, FileRenameInfo, information, size);
		}

		if (!is_worth_another_try(attempt)) {
			return false;
		}
	}

	return true;
}

/**
 * Renames onto a file that is open, where Windows' own way does not do that: in Wine, which ignores
 * POSIX_SEMANTICS for renaming (server/fd.c, set_fd_name()), and on file systems without it.
 *
 * The old file steps aside first and goes away at the end. If something fails it gets its name back.
 */
bool rename_onto_open_file(HANDLE handle, const std::wstring &name)
{
	const DWORD error = GetLastError();
	const Handle old_file = open_existing(name, DELETE, false);
	const std::wstring aside = name.substr(0, name.rfind(L'\\') + 1) + unique_name();

	if (!old_file || !rename_to(old_file.get(), aside)) {
		SetLastError(error);
		return false;
	}

	if (!rename_to(handle, name)) {
		const DWORD reason = GetLastError();
		rename_to(old_file.get(), name);
		SetLastError(reason);
		return false;
	}

	remove_name(old_file.get());
	return true;
}

/** Makes an existing empty directory a junction. */
bool make_junction(const std::wstring &link, const std::wstring &directory, const std::wstring &text)
{
	const std::wstring substitute = L"\\??\\" + directory.substr(4); // the form of the kernel
	ReparsePoint point{};
	const size_t names = substitute.size() + 1 + text.size() + 1;

	if (names > sizeof(point.names) / sizeof(wchar_t) / 2) {
		SetLastError(ERROR_FILENAME_EXCED_RANGE);
		return false;
	}

	point.tag = TAG_JUNCTION;
	point.substitute_length = static_cast<WORD>(substitute.size() * sizeof(wchar_t));
	point.print_offset = static_cast<WORD>(point.substitute_length + sizeof(wchar_t));
	point.print_length = static_cast<WORD>(text.size() * sizeof(wchar_t));
	memcpy(point.names, substitute.data(), point.substitute_length);
	memcpy(point.names + substitute.size() + 1, text.data(), point.print_length);
	point.length = static_cast<WORD>(4 * sizeof(WORD) + names * sizeof(wchar_t));

	const Handle handle = open_existing(link, GENERIC_WRITE, false);
	DWORD unused;
	return handle && DeviceIoControl(handle.get(), FSCTL_SET_REPARSE_POINT, &point, static_cast<DWORD>(REPARSE_HEADER + point.length),
					 nullptr, 0, &unused, nullptr);
}

} // namespace

mode_t file_type(DWORD attributes, DWORD reparse_tag)
{
	if (attributes & FILE_ATTRIBUTE_REPARSE_POINT) {
		switch (reparse_tag) {
		case TAG_SYMLINK:
		case TAG_JUNCTION:
		case TAG_WSL_SYMLINK:
			return S_IFLNK;

		case TAG_WSL_FIFO:
			return S_IFIFO;

		case TAG_SOCKET:
			return S_IFSOCK;

		default:
			break; // compressed, deduplicated or in a cloud: a file or directory like any other
		}
	}

	return attributes & FILE_ATTRIBUTE_DIRECTORY ? S_IFDIR : S_IFREG;
}

bool link_target(HANDLE link, std::string &target)
{
	ReparsePoint point;
	DWORD size;

	if (!DeviceIoControl(link, FSCTL_GET_REPARSE_POINT, nullptr, 0, &point, sizeof(point), &size, nullptr)) {
		return false;
	}

	if (point.tag == TAG_WSL_SYMLINK) {
		// A version of 4 bytes, then UTF-8 without a terminator
		target.assign(reinterpret_cast<const char *>(&point) + REPARSE_HEADER + 4, point.length - 4u);
		return true;
	}

	if (point.tag != TAG_SYMLINK && point.tag != TAG_JUNCTION) {
		return false;
	}

	const wchar_t *names = point.names + (point.tag == TAG_SYMLINK ? 2 : 0);
	const std::wstring substitute(names + point.substitute_offset / 2, point.substitute_length / 2u);
	const std::wstring print(names + point.print_offset / 2, point.print_length / 2u);

	if (point.tag == TAG_JUNCTION && substitute.compare(0, 10, L"\\??\\Volume") == 0) {
		return false; // a volume that is mounted in a directory
	}

	if (!print.empty()) {
		target = to_posix(print);

	} else {
		target = to_posix(substitute.compare(0, 4, L"\\??\\") == 0 ? substitute.substr(4) : substitute);
	}

	return true;
}

mode_t file_type(HANDLE handle)
{
	Attributes attributes;
	return read_attributes(handle, attributes) ? attributes.type : 0;
}

bool is_created_writable(mode_t mode) { return (mode & ~creation_mask & S_IWUSR) != 0; }

int stat_handle(HANDLE handle, struct stat &status)
{
	Attributes attributes;
	FILE_BASIC_INFO times;
	FILE_STANDARD_INFO sizes;

	if (!read_attributes(handle, attributes)
	    || !GetFileInformationByHandleEx(handle, FileBasicInfo, &times, sizeof(times))
	    || !GetFileInformationByHandleEx(handle, FileStandardInfo, &sizes, sizeof(sizes))) {
		return fail_windows();
	}

	status = {};
	status.st_dev = attributes.volume;
	status.st_ino = attributes.index;
	status.st_mode = attributes.type | 0777;
	status.st_nlink = attributes.links;
	status.st_uid = geteuid();
	status.st_gid = getegid();
	status.st_atim = to_timespec(times.LastAccessTime.QuadPart);
	status.st_mtim = to_timespec(times.LastWriteTime.QuadPart);
	status.st_ctim = to_timespec(times.ChangeTime.QuadPart);
	status.st_blksize = 4096;

	if (attributes.type == S_IFREG) {
		status.st_size = sizes.EndOfFile.QuadPart;
		status.st_blocks = sizes.AllocationSize.QuadPart / 512;

		if (attributes.attributes & FILE_ATTRIBUTE_READONLY) {
			status.st_mode &= ~0222u;
		}

	} else if (attributes.type == S_IFLNK) {
		std::string target;
		link_target(handle, target);
		status.st_size = static_cast<off_t>(target.size());
	}

	return 0;
}

bool remove_name(HANDLE handle)
{
	DWORD flags = 0x1 | 0x2 | 0x10; // DELETE, POSIX_SEMANTICS, IGNORE_READONLY_ATTRIBUTE

	if (SetFileInformationByHandle(handle, DISPOSITION_INFO_EX, &flags, sizeof(flags))) {
		return true;
	}

	if (!is_unsupported(GetLastError())) {
		return false;
	}

	// FAT, many servers and Wine before version 10: a read-only file stays
	const Handle writer = reopen(handle, FILE_READ_ATTRIBUTES | FILE_WRITE_ATTRIBUTES);
	FILE_BASIC_INFO information{};

	if (writer && GetFileInformationByHandleEx(writer.get(), FileBasicInfo, &information, sizeof(information))
	    && (information.FileAttributes & FILE_ATTRIBUTE_READONLY)) {
		information.FileAttributes &= ~DWORD{FILE_ATTRIBUTE_READONLY};
		SetFileInformationByHandle(writer.get(), FileBasicInfo, &information, sizeof(information));
	}

	// And the name of an open file stays until the last handle is closed. So the file gets another name, in the
	// directory for temporary files if that is on the same volume, or its own directory could not go
	const std::wstring name = final_name(handle);
	Path temporary;

	if (!(information.FileAttributes & FILE_ATTRIBUTE_DIRECTORY) && !name.empty() && translate(AT_FDCWD, "/tmp", temporary)
	    && !rename_to(handle, temporary.name + L'\\' + unique_name())) {
		rename_to(handle, name.substr(0, name.rfind(L'\\') + 1) + unique_name());
	}

	FILE_DISPOSITION_INFO disposition{TRUE};

	if (SetFileInformationByHandle(handle, FileDispositionInfo, &disposition, sizeof(disposition))) {
		return true;
	}

	const DWORD error = GetLastError();
	rename_to(handle, name);
	SetLastError(error);
	return false;
}

std::wstring unique_name()
{
	unsigned char bytes[16];
	std::wstring name = L".px4-";
	px4_posix_getentropy(bytes, sizeof(bytes));

	for (const unsigned char byte : bytes) {
		name += L"0123456789abcdef"[byte >> 4];
		name += L"0123456789abcdef"[byte & 15];
	}

	return name;
}

} // namespace px4_posix

using namespace px4_posix;

static bool is_device_name(const Path &path) { return path.name.compare(0, 4, L"\\\\.\\") == 0; }

static int stat_special(mode_t type, struct stat &status)
{
	status = {};
	status.st_mode = type | 0666;
	status.st_nlink = 1;
	status.st_uid = geteuid();
	status.st_gid = getegid();
	status.st_blksize = 4096;
	return 0;
}

int px4_posix_access(int directory, const char *path, int mode, int flags)
{
	if ((mode & ~(R_OK | W_OK | X_OK)) || (flags & ~AT_EACCESS)) {
		return fail(EINVAL);
	}

	if (path != nullptr && is_device(path)) {
		return mode & X_OK ? fail(EACCES) : 0;
	}

	Path file;

	if (!translate(directory, path, file)) {
		return -1;
	}

	if (is_device_name(file) && (mode & X_OK)) {
		return fail(EACCES);
	}

	// Windows checks the rights when it opens the file for them. For a directory the same bits mean
	// to list it, to create files in it and to pass through it
	const DWORD access = (mode & R_OK ? FILE_READ_DATA : 0) | (mode & W_OK ? FILE_WRITE_DATA : 0) | (mode & X_OK ? FILE_EXECUTE : 0);
	const Handle handle(CreateFileW(file.name.c_str(), access, FILE_SHARE_READ | FILE_SHARE_WRITE | FILE_SHARE_DELETE, nullptr,
					OPEN_EXISTING, FILE_FLAG_BACKUP_SEMANTICS, nullptr));

	if (!handle) {
		// Another program uses the file and does not share it. Windows has checked the rights before that
		return GetLastError() == ERROR_SHARING_VIOLATION ? 0 : fail_path(file);
	}

	Attributes attributes;
	return file.is_directory && read_attributes(handle.get(), attributes) && !attributes.is_directory() ? fail(ENOTDIR) : 0;
}

int px4_posix_stat(int directory, const char *path, struct stat *status, int flags)
{
	if (flags & ~AT_SYMLINK_NOFOLLOW) {
		return fail(EINVAL);
	}

	if (path != nullptr && is_device(path)) {
		return stat_special(S_IFCHR, *status);
	}

	Path file;

	if (!translate(directory, path, file)) {
		return -1;
	}

	const Handle handle = open_named(file, 0, flags);

	if (!handle) {
		return fail_path(file);
	}

	if (is_device_name(file)) {
		return stat_special(S_IFCHR, *status);
	}

	return stat_handle(handle.get(), *status);
}

int px4_posix_lstat(const char *path, struct stat *status)
{
	return px4_posix_stat(AT_FDCWD, path, status, AT_SYMLINK_NOFOLLOW);
}

int px4_posix_fstat(int fd, struct stat *status)
{
	const Reference<Object> object = find(fd);

	if (!object) {
		return -1;
	}

	switch (object->kind) {
	case Kind::file:
	case Kind::directory:
		return GetFileType(object->handle()) == FILE_TYPE_CHAR ? stat_special(S_IFCHR, *status) : stat_handle(object->handle(), *status);

	case Kind::pipe:
		return stat_special(S_IFIFO, *status);

	case Kind::socket:
		return stat_special(S_IFSOCK, *status);

	default:
		return stat_special(S_IFCHR, *status);
	}
}

int px4_posix_mkdir(int directory, const char *path, mode_t mode)
{
	(void)mode; // see px4_posix/files.h
	Path name;

	if (!translate(directory, path, name, Purpose::create)) {
		return -1;
	}

	if (CreateDirectoryW(name.name.c_str(), nullptr)) {
		return 0;
	}

	// For the root directory of a drive Windows reports something else than that it exists
	const DWORD error = GetLastError();
	return GetFileAttributesW(name.name.c_str()) != INVALID_FILE_ATTRIBUTES ? fail(EEXIST) : fail_path(name.name, error);
}

static int change_mode(HANDLE handle, mode_t mode)
{
	Attributes attributes;

	if (!read_attributes(handle, attributes)) {
		return fail_windows();
	}

	if (attributes.type == S_IFDIR || attributes.type == S_IFLNK) {
		// Windows ignores the read-only attribute of a directory
		return attributes.type == S_IFDIR && (mode & S_IWUSR) ? 0 : fail(ENOTSUP);
	}

	FILE_BASIC_INFO information{}; // times of 0 stay as they are
	information.FileAttributes = attributes.attributes & ~static_cast<DWORD>(FILE_ATTRIBUTE_READONLY);
	information.FileAttributes |= mode & S_IWUSR ? FILE_ATTRIBUTE_NORMAL : FILE_ATTRIBUTE_READONLY;
	return SetFileInformationByHandle(handle, FileBasicInfo, &information, sizeof(information)) ? 0 : fail_windows();
}

int px4_posix_chmod(int directory, const char *path, mode_t mode, int flags)
{
	Path file;

	if (flags & ~AT_SYMLINK_NOFOLLOW) {
		return fail(EINVAL);
	}

	if (!translate(directory, path, file)) {
		return -1;
	}

	const Handle handle = open_named(file, FILE_WRITE_ATTRIBUTES, flags);
	return handle ? change_mode(handle.get(), mode) : fail_path(file);
}

/** A second handle of an open file with the right to change its attributes. The descriptor may be read-only. */
static Handle reopen_for_attributes(int fd)
{
	const Reference<Object> object = find(fd);

	if (!object) {
		return Handle();
	}

	if (object->kind != Kind::file && object->kind != Kind::directory) {
		errno = EINVAL;
		return Handle();
	}

	Handle handle = reopen(object->handle(), FILE_READ_ATTRIBUTES | FILE_WRITE_ATTRIBUTES);

	if (!handle) {
		fail_windows();
	}

	return handle;
}

int px4_posix_fchmod(int fd, mode_t mode)
{
	const Handle handle = reopen_for_attributes(fd);
	return handle ? change_mode(handle.get(), mode) : -1;
}

mode_t px4_posix_umask(mode_t mask) { return creation_mask.exchange(mask & 0777); }

static int change_times(HANDLE handle, const struct timespec times[2])
{
	FILETIME values[2];
	const FILETIME *given[2] {};

	for (int i = 0; i < 2; i++) {
		if (times == nullptr || times[i].tv_nsec == UTIME_NOW) {
			GetSystemTimePreciseAsFileTime(&values[i]);

		} else if (times[i].tv_nsec == UTIME_OMIT) {
			continue;

		} else {
			const int64_t value = to_filetime(times[i]);

			if (times[i].tv_nsec < 0 || times[i].tv_nsec > 999999999 || value <= 0) {
				return fail(EINVAL);
			}

			values[i].dwLowDateTime = static_cast<DWORD>(value);
			values[i].dwHighDateTime = static_cast<DWORD>(value >> 32);
		}

		given[i] = &values[i];
	}

	return SetFileTime(handle, nullptr, given[0], given[1]) ? 0 : fail_windows();
}

int px4_posix_utimensat(int directory, const char *path, const struct timespec times[2], int flags)
{
	Path file;

	if (flags & ~AT_SYMLINK_NOFOLLOW) {
		return fail(EINVAL);
	}

	if (!translate(directory, path, file)) {
		return -1;
	}

	const Handle handle = open_named(file, FILE_WRITE_ATTRIBUTES, flags);
	return handle ? change_times(handle.get(), times) : fail_path(file);
}

int px4_posix_futimens(int fd, const struct timespec times[2])
{
	const Handle handle = reopen_for_attributes(fd);
	return handle ? change_times(handle.get(), times) : -1;
}

/** There are no other owners than the caller, as far as stat() can tell. */
static int check_owner(uid_t owner, gid_t group)
{
	const bool is_same = (owner == static_cast<uid_t>(-1) || owner == geteuid()) && (group == static_cast<gid_t>(-1) || group == getegid());
	return is_same ? 0 : fail(EPERM);
}

int px4_posix_chown(int directory, const char *path, uid_t owner, gid_t group, int flags)
{
	struct stat status;
	return px4_posix_stat(directory, path, &status, flags) == 0 ? check_owner(owner, group) : -1;
}

int px4_posix_fchown(int fd, uid_t owner, gid_t group)
{
	return find(fd) ? check_owner(owner, group) : -1;
}

int px4_posix_link(int directory, const char *path, int new_directory, const char *new_path, int flags)
{
	Path file;
	Path name;

	if (flags & ~AT_SYMLINK_FOLLOW) {
		return fail(EINVAL);
	}

	if (!translate(directory, path, file) || !translate(new_directory, new_path, name, Purpose::create)) {
		return -1;
	}

	const Handle handle = open_named(file, 0, flags & AT_SYMLINK_FOLLOW ? 0 : AT_SYMLINK_NOFOLLOW);
	Attributes attributes;

	if (!handle || !read_attributes(handle.get(), attributes)) {
		return fail_path(file);
	}

	if (attributes.is_directory()) {
		return fail(EPERM);
	}

	if (file.is_directory || name.is_directory) {
		return fail(ENOTDIR);
	}

	if (GetFileAttributesW(name.name.c_str()) != INVALID_FILE_ATTRIBUTES) {
		return fail(EEXIST); // a server can be content with a name that the file has already
	}

	const std::wstring real_name = flags & AT_SYMLINK_FOLLOW ? final_name(handle.get()) : file.name;

	if (CreateHardLinkW(name.name.c_str(), real_name.c_str(), nullptr)) {
		return 0;
	}

	if (!is_unsupported(GetLastError())) {
		return fail_path(name);
	}

	// A file system without links, or a path that leads through a file
	const DWORD parent = GetFileAttributesW(name.name.substr(0, name.name.rfind(L'\\')).c_str());
	return fail(parent != INVALID_FILE_ATTRIBUTES && !(parent & FILE_ATTRIBUTE_DIRECTORY) ? ENOTDIR : EPERM);
}

int px4_posix_symlink(const char *target, int directory, const char *path)
{
	Path link;

	if (target == nullptr || *target == '\0') {
		return fail(target ? ENOENT : EFAULT);
	}

	if (!translate(directory, path, link, Purpose::create)) {
		return -1;
	}

	if (GetFileAttributesW(link.name.c_str()) != INVALID_FILE_ATTRIBUTES) {
		return fail(EEXIST);
	}

	if (link.is_directory) {
		return fail(ENOENT);
	}

	if (strchr(target, '\\') != nullptr && !is_windows_path(target)) {
		return fail(EILSEQ); // the link would separate names there
	}

	const bool is_rooted = target[0] == '/' || target[0] == '\\';
	const bool is_relative = !is_rooted && target[1] != ':';
	const std::string start = to_posix(link.name.substr(0, link.name.rfind(L'\\') + 1));
	Path to;
	const bool has_name = translate(AT_FDCWD, ((is_relative ? start : "") + target).c_str(), to);

	if (!has_name && (is_rooted || errno != ENOENT)) {
		return -1; // a rooted target gets its text from there
	}

	// The text of the link. "/tmp" and the like mean something to this layer only
	std::wstring text;

	if (!to_wide(is_rooted ? to_posix(to.name).c_str() : target, text)) {
		return -1;
	}

	std::replace(text.begin(), text.end(), L'/', L'\\');

	if (has_name && !is_relative && plain_name(to.name) != without_prefix(to.name)) {
		text = to.name; // of any other text Windows would make the name of another file, or of none
	}

	const DWORD attributes = GetFileAttributesW(to.name.c_str());
	const bool is_directory = attributes != INVALID_FILE_ATTRIBUTES && (attributes & FILE_ATTRIBUTE_DIRECTORY);
	const DWORD type = is_directory ? SYMBOLIC_LINK_FLAG_DIRECTORY : 0;

	DWORD error = 0;

	if (is_directory && is_relative && is_wine()) {
		error = ERROR_NOT_SUPPORTED; // Wine 11 does not find a target that starts with "..". A junction has the absolute path

	} else if (!CreateSymbolicLinkW(link.name.c_str(), text.c_str(), type | SYMBOLIC_LINK_FLAG_ALLOW_UNPRIVILEGED_CREATE)) {
		error = GetLastError();

	} else if (GetFileAttributesW(link.name.c_str()) != INVALID_FILE_ATTRIBUTES) {
		return 0;

	} else {
		error = ERROR_NOT_SUPPORTED; // Wine before version 10 only pretends
	}

	if (error != ERROR_PRIVILEGE_NOT_HELD && !is_unsupported(error)) {
		return fail_path(link.name, error);
	}

	if (!is_directory || !CreateDirectoryW(link.name.c_str(), nullptr)) {
		return fail(EPERM);
	}

	if (!make_junction(link.name, to.name, text)) {
		RemoveDirectoryW(link.name.c_str());
		return fail(EPERM);
	}

	return 0;
}

ssize_t px4_posix_readlink(int directory, const char *path, char *buffer, size_t size)
{
	Path link;

	if (!translate(directory, path, link)) {
		return -1;
	}

	const Handle handle = open_named(link, 0, AT_SYMLINK_NOFOLLOW);
	std::string target;

	if (!handle) {
		return fail_path(link);
	}

	if (size == 0 || !link_target(handle.get(), target)) {
		return fail(EINVAL);
	}

	size = std::min(size, target.size());
	memcpy(buffer, target.data(), size);
	return static_cast<ssize_t>(size);
}

int px4_posix_unlink(int directory, const char *path, int flags)
{
	Path file;

	if (flags & ~AT_REMOVEDIR) {
		return fail(EINVAL);
	}

	if (!translate(directory, path, file)) {
		return -1;
	}

	if ((flags & AT_REMOVEDIR) && is_dot_or_dot_dot(path)) {
		return fail(EINVAL);
	}

	const Handle handle = open_existing(file.name, DELETE | FILE_READ_ATTRIBUTES, false);
	Attributes attributes;

	if (!handle || !read_attributes(handle.get(), attributes)) {
		return fail_path(file);
	}

	if (!attributes.is_directory() && ((flags & AT_REMOVEDIR) || file.is_directory)) {
		return fail(ENOTDIR);
	}

	if (attributes.is_directory() && !(flags & AT_REMOVEDIR)) {
		return fail(EPERM);
	}

	if (remove_name(handle.get())) {
		return 0;
	}

	// The right to delete the file is there, so it is a program that runs or a file that is mapped
	return GetLastError() == ERROR_ACCESS_DENIED ? fail(EBUSY) : fail_windows();
}

int px4_posix_rmdir(const char *path) { return px4_posix_unlink(AT_FDCWD, path, AT_REMOVEDIR); }

int px4_posix_remove(const char *path)
{
	return px4_posix_unlink(AT_FDCWD, path, 0) == 0 ? 0 : errno == EPERM ? px4_posix_rmdir(path) : -1;
}

int px4_posix_rename(int directory, const char *path, int new_directory, const char *new_path)
{
	Path file;
	Path name;

	if (!translate(directory, path, file) || !translate(new_directory, new_path, name, Purpose::create)) {
		return -1;
	}

	if (is_dot_or_dot_dot(path) || is_dot_or_dot_dot(new_path)) {
		return fail(EINVAL);
	}

	const Handle handle = open_existing(file.name, DELETE | FILE_READ_ATTRIBUTES, false);
	Attributes attributes;
	Attributes old_attributes{};

	if (!handle || !read_attributes(handle.get(), attributes)) {
		return fail_path(file);
	}

	if (!attributes.is_directory() && (file.is_directory || name.is_directory)) {
		return fail(ENOTDIR);
	}

	if (attributes.is_directory() && name.name.size() > file.name.size() && name.name[file.name.size()] == L'\\'
	    && _wcsnicmp(name.name.c_str(), file.name.c_str(), file.name.size()) == 0) {
		return fail(EINVAL); // into itself
	}

	bool is_onto_file = false;
	bool is_onto_directory = false;
	{
		const Handle old_handle = open_existing(name.name, DELETE | FILE_READ_ATTRIBUTES, false);

		if (!old_handle) {
			if (GetLastError() != ERROR_FILE_NOT_FOUND) {
				return fail_path(name);
			}

		} else if (!read_attributes(old_handle.get(), old_attributes)) {
			return fail_windows();

		} else if (attributes.is_same_file(old_attributes)) {
			if (attributes.links > 1) {
				return 0; // two names of one file: POSIX leaves both
			}

			// Otherwise only the spelling of the name may change. Wine sees that there is nothing to do
			if (is_wine()) {
				rename_to(handle.get(), name.name.substr(0, name.name.rfind(L'\\') + 1) + unique_name());
			}

		} else if (attributes.is_directory() != old_attributes.is_directory()) {
			return fail(attributes.is_directory() ? ENOTDIR : EISDIR);

		} else if (!old_attributes.is_directory()) {
			is_onto_file = true;

		} else if (!remove_name(old_handle.get())) {
			return fail_windows(); // the directory is not empty

		} else {
			is_onto_directory = true;
		}
	}

	// Wine 11 leaves both files if one is a link: it has another name for a link in the file system of the host
	const bool is_misled = is_onto_file && attributes.type != old_attributes.type && is_wine();

	if (is_misled ? rename_onto_open_file(handle.get(), name.name) : rename_to(handle.get(), name.name)) {
		return 0;
	}

	// NTFS replaces a file that is open, but not every file system does. Most programs close it soon
	for (int attempt = 0; is_onto_file && GetLastError() == ERROR_ACCESS_DENIED && attempt < 100; attempt++) {
		Sleep(attempt < 90 ? 0 : 1); // 0 only lets others run

		if (rename_to(handle.get(), name.name)) {
			return 0;
		}
	}

	if (is_onto_file && GetLastError() == ERROR_ACCESS_DENIED && rename_onto_open_file(handle.get(), name.name)) {
		return 0;
	}

	const DWORD error = GetLastError();

	if (is_onto_directory) {
		CreateDirectoryW(name.name.c_str(), nullptr); // as it was
	}

	// Windows does not move a directory in which a file is open
	return attributes.is_directory() && error == ERROR_ACCESS_DENIED ? fail(EBUSY) : fail_path(name.name, error);
}

/** Sizes of the volume on which a file is. */
static int volume_status(HANDLE handle, struct statvfs &status)
{
	const std::wstring name = final_name(handle);
	std::wstring root(name.size() + MAX_PATH, L'\0');
	ULARGE_INTEGER available;
	ULARGE_INTEGER total;
	ULARGE_INTEGER free;
	BY_HANDLE_FILE_INFORMATION information;
	DWORD sectors;
	DWORD sector_size;
	DWORD unused;
	DWORD flags = 0; // Wine cannot tell them for every directory of the host

	if (!GetVolumePathNameW(name.c_str(), &root[0], static_cast<DWORD>(root.size()))
	    || !GetDiskFreeSpaceExW(root.c_str(), &available, &total, &free)
	    || !GetDiskFreeSpaceW(root.c_str(), &sectors, &sector_size, &unused, &unused)
	    || !GetFileInformationByHandle(handle, &information)) {
		return fail_windows();
	}

	GetVolumeInformationByHandleW(handle, nullptr, 0, nullptr, nullptr, &flags, nullptr, 0);

	status = {};
	status.f_frsize = sectors * sector_size;
	status.f_bsize = status.f_frsize;
	status.f_blocks = total.QuadPart / status.f_frsize;
	status.f_bfree = free.QuadPart / status.f_frsize;
	status.f_bavail = available.QuadPart / status.f_frsize;
	status.f_fsid = information.dwVolumeSerialNumber;
	status.f_flag = ST_NOSUID | (flags & FILE_READ_ONLY_VOLUME ? ST_RDONLY : 0);
	status.f_namemax = NAME_MAX;
	return 0;
}

int px4_posix_statvfs(const char *path, struct statvfs *status)
{
	Path file;

	if (!translate(AT_FDCWD, path, file)) {
		return -1;
	}

	const Handle handle = open_named(file, 0, 0);

	if (!handle) {
		return fail_path(file);
	}

	return volume_status(handle.get(), *status);
}

int px4_posix_fstatvfs(int fd, struct statvfs *status)
{
	const Reference<Object> object = find(fd);

	if (!object) {
		return -1;
	}

	if (object->kind != Kind::file && object->kind != Kind::directory) {
		return fail(EINVAL);
	}

	return volume_status(object->handle(), *status);
}
