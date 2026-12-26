/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file directory.cpp
 *
 * <dirent.h>: the entries of a directory.
 */

#include "file.h"
#include "filesystem.h"

#include <px4_posix/files.h>

#include <dirent.h>
#include <fcntl.h>
#include <stddef.h>
#include <stdlib.h>
#include <string.h>

#include <algorithm>
#include <memory>

namespace px4_posix
{

namespace
{

/** DT_REG and so on. They are the type bits of st_mode, moved to the right. */
constexpr unsigned char to_entry_type(mode_t type) { return static_cast<unsigned char>(type >> 12); }

static_assert(to_entry_type(S_IFREG) == DT_REG &&to_entry_type(S_IFDIR) == DT_DIR &&to_entry_type(S_IFLNK) == DT_LNK
	      &&to_entry_type(S_IFSOCK) == DT_SOCK &&to_entry_type(S_IFIFO) == DT_FIFO, "as on every UNIX");

/** Room for the largest entry several times over. */
union Block {
	FILE_ID_BOTH_DIR_INFO first;
	char bytes[32768];
};

} // namespace

bool Directory::read_entries()
{
	// Wine lists what was in the directory when the handle was used for that for the first time
	const Handle fresh = is_wine() ? reopen(handle(), GENERIC_READ) : Handle();
	const HANDLE directory = fresh ? fresh.get() : handle();
	const auto block = std::make_unique<Block>();
	const std::wstring prefix = final_name(directory) + L'\\';
	FILE_INFO_BY_HANDLE_CLASS request = FileIdBothDirectoryRestartInfo;
	_entries.clear();

	while (GetFileInformationByHandleEx(directory, request, block.get(), sizeof(Block))) {
		const FILE_ID_BOTH_DIR_INFO *information = &block->first;
		request = FileIdBothDirectoryInfo;

		for (bool is_last = false; !is_last;) {
			const std::wstring name(information->FileName, information->FileNameLength / sizeof(wchar_t));
			mode_t type = file_type(information->FileAttributes, information->EaSize); // the tag of a reparse point

			// A link can also be a volume that is mounted here, and Wine does not tell which one it is. A file of
			// the system can be the name of a socket
			if ((information->FileAttributes & FILE_ATTRIBUTE_SYSTEM) || type == S_IFLNK
			    || ((information->FileAttributes & FILE_ATTRIBUTE_REPARSE_POINT) && is_wine())) {
				const Handle file = open_existing(prefix + name, FILE_READ_ATTRIBUTES, false);
				type = file ? file_type(file.get()) : type;
			}

			_entries.push_back({static_cast<uint64_t>(information->FileId.QuadPart), to_entry_type(type), to_utf8(name)});
			is_last = information->NextEntryOffset == 0;
			information = reinterpret_cast<const FILE_ID_BOTH_DIR_INFO *>(reinterpret_cast<const char *>(information)
					+ information->NextEntryOffset);
		}
	}

	const DWORD error = GetLastError();
	_is_read = error == ERROR_NO_MORE_FILES || error == ERROR_FILE_NOT_FOUND; // the second one for an empty directory
	return _is_read || fail_windows(error) == 0;
}

bool Directory::for_next(const std::function<bool(const Entry &)> &take)
{
	const LockGuard guard(_lock);
	const bool is_read = _is_read || read_entries();

	while (is_read && _next < _entries.size() && take(_entries[_next])) { _next++; }

	return is_read;
}

long Directory::position()
{
	const SharedLockGuard guard(_lock);
	return static_cast<long>(_next);
}

void Directory::set_position(long position)
{
	const LockGuard guard(_lock);
	_next = static_cast<size_t>(std::max(position, 0L));
}

void Directory::rewind()
{
	const LockGuard guard(_lock);
	_is_read = false;
	_next = 0;
}

} // namespace px4_posix

using namespace px4_posix;

struct px4_posix_directory_stream {
	const int fd;
	const Reference<Directory> directory;
	struct dirent entry; ///< what readdir() has returned
};

DIR *px4_posix_fdopendir(int fd)
{
	Reference<Directory> directory = find<Directory>(fd, ENOTDIR);
	return directory ? new DIR{fd, std::move(directory), {}} : nullptr;
}

DIR *px4_posix_opendir(const char *path)
{
	const int fd = px4_posix_open(AT_FDCWD, path, O_RDONLY | O_DIRECTORY | O_CLOEXEC, 0);
	return fd != -1 ? px4_posix_fdopendir(fd) : nullptr;
}

int px4_posix_closedir(DIR *stream)
{
	const int fd = stream->fd;
	delete stream;
	return px4_posix_close(fd);
}

int px4_posix_dirfd(DIR *stream) { return stream->fd; }

int px4_posix_readdir_r(DIR *stream, struct dirent *entry, struct dirent **result)
{
	const int error = errno;
	bool is_found = false;
	const bool is_read = stream->directory->for_next([&](const Entry & next) {
		if (is_found) {
			return false;
		}

		entry->d_ino = next.number;
		entry->d_type = next.type;
		entry->d_reclen = sizeof(*entry);
		strlcpy(entry->d_name, next.name.c_str(), sizeof(entry->d_name));
		return is_found = true;
	});
	const int reason = errno;
	errno = error;
	*result = is_found ? entry : nullptr;
	return is_read ? 0 : reason;
}

struct dirent *px4_posix_readdir(DIR *stream)
{
	struct dirent *result;
	const int error = px4_posix_readdir_r(stream, &stream->entry, &result);

	if (error != 0) {
		errno = error; // and nothing changes at the end of the directory
	}

	return result;
}

void px4_posix_rewinddir(DIR *stream) { stream->directory->rewind(); }

long px4_posix_telldir(DIR *stream) { return stream->directory->position(); }

void px4_posix_seekdir(DIR *stream, long position) { stream->directory->set_position(position); }

ssize_t px4_posix_getdents(int fd, void *buffer, size_t size, int flags)
{
	const Reference<Directory> directory = find<Directory>(fd, ENOTDIR);
	char *const begin = static_cast<char *>(buffer);
	size_t used = 0;
	bool is_too_small = false;

	if (!directory) {
		return -1;
	}

	if (flags != 0) {
		return fail(EINVAL);
	}

	const bool is_read = directory->for_next([&](const Entry & next) {
		constexpr size_t ALIGNMENT = alignof(struct posix_dent);
		const size_t length = offsetof(struct posix_dent, d_name) + next.name.size() + 1;
		const size_t padded = (length + ALIGNMENT - 1) / ALIGNMENT * ALIGNMENT;

		if (padded > size - used) {
			is_too_small = used == 0;
			return false;
		}

		struct posix_dent *const entry = reinterpret_cast<struct posix_dent *>(begin + used);

		entry->d_ino = next.number;

		entry->d_type = next.type;

		entry->d_reclen = static_cast<reclen_t>(padded);

		memcpy(entry->d_name, next.name.c_str(), next.name.size() + 1);

		used += padded;

		return true;
	});
	return !is_read ? -1 : is_too_small ? fail(EINVAL) : static_cast<ssize_t>(used);
}

int px4_posix_scandir(const char *path, struct dirent ***list, int (*filter)(const struct dirent *),
		      int (*compare)(const struct dirent **, const struct dirent **))
{
	DIR *const stream = px4_posix_opendir(path);
	std::vector<struct dirent *> entries;

	if (stream == nullptr) {
		return -1;
	}

	errno = 0;

	while (struct dirent *entry = px4_posix_readdir(stream)) {
		if (filter == nullptr || filter(entry)) {
			struct dirent *const copy = static_cast<struct dirent *>(malloc(sizeof(*entry)));

			if (copy == nullptr) {
				break; // with errno ENOMEM
			}

			*copy = *entry;
			entries.push_back(copy);
		}

		errno = 0;
	}

	const int error = errno;
	px4_posix_closedir(stream);

	// One more, so that an empty list is not a null pointer either
	struct dirent **result = error == 0 ? static_cast<struct dirent **>(malloc((entries.size() + 1) * sizeof(*result))) : nullptr;

	if (result == nullptr) {
		std::for_each(entries.begin(), entries.end(), free);
		return fail(error != 0 ? error : ENOMEM);
	}

	if (compare != nullptr) {
		std::sort(entries.begin(), entries.end(), [compare](const struct dirent * a, const struct dirent * b) {
			return compare(&a, &b) < 0;
		});
	}

	std::copy(entries.begin(), entries.end(), result);
	*list = result;
	return static_cast<int>(entries.size());
}

int px4_posix_alphasort(const struct dirent **a, const struct dirent **b) { return strcoll((*a)->d_name, (*b)->d_name); }

/** The order of strcmp(), but numbers inside the names count as numbers: "log9" is before "log10". One with a zero in front counts as a fraction, as in glibc: "log01" is before "log1". */
int px4_posix_versionsort(const struct dirent **a, const struct dirent **b)
{
	const char *left = (*a)->d_name;
	const char *right = (*b)->d_name;
	const auto is_digit = [](char character) { return character >= '0' && character <= '9'; };

	while (*left != '\0' && *left == *right) {
		left++;
		right++;
	}

	// The names differ here. If that is inside of a number, the whole number counts
	const char *start = left;

	while (start > (*a)->d_name && is_digit(start[-1])) { start--; }

	const size_t common = static_cast<size_t>(left - start);
	const size_t left_digits = strspn(left, "0123456789");
	const size_t right_digits = strspn(right, "0123456789");
	const bool is_fraction = common > 0 ? *start == '0' : *left == '0' || *right == '0';

	if (is_fraction && strspn(start, "0") >= common && (left_digits == 0) != (right_digits == 0) && common > 0) {
		return left_digits == 0 ? 1 : -1; // only zeros in common: more of them, or other digits behind them, come first
	}

	if (!is_fraction && left_digits != right_digits && (common > 0 || (left_digits > 0 && right_digits > 0))) {
		return left_digits < right_digits ? -1 : 1;
	}

	return static_cast<unsigned char>(*left) - static_cast<unsigned char>(*right);
}
