/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file mman.cpp
 *
 * mmap() and its relatives.
 *
 * Windows takes back a mapping only as a whole, POSIX page by page. So the layer remembers which pages
 * of a mapping are still in use, and gives it back with the last one.
 */

#include "file.h"
#include "filesystem.h"

#include <px4_posix/files.h>

#include <fcntl.h>
#include <glob.h>
#include <stdio.h>
#include <string.h>
#include <sys/mman.h>

#include <algorithm>
#include <map>

namespace px4_posix
{

namespace
{

constexpr size_t PAGE = 4096; ///< on x86 and on Arm

struct Mapping {
	size_t size;             ///< a multiple of PAGE
	bool is_view;            ///< of a file. Otherwise it is anonymous memory
	bool is_copy;            ///< MAP_PRIVATE
	Handle file;             ///< of a shared view, for msync()
	std::vector<bool> pages; ///< which are in use
};

SRWLOCK lock = SRWLOCK_INIT;
std::map<char *, Mapping> mappings;

size_t round_up(size_t size) { return (size + PAGE - 1) / PAGE * PAGE; }

DWORD page_protection(int protection, bool is_copy)
{
	const bool executes = protection & PROT_EXEC;

	if (protection & PROT_WRITE) {
		return is_copy ? PAGE_WRITECOPY : executes ? PAGE_EXECUTE_READWRITE : PAGE_READWRITE;
	}

	if (protection & PROT_READ) {
		return executes ? PAGE_EXECUTE_READ : PAGE_READONLY;
	}

	return executes ? PAGE_EXECUTE : PAGE_NOACCESS;
}

bool is_range(const void *address, size_t length)
{
	return reinterpret_cast<uintptr_t>(address) % PAGE == 0 && length != 0 && length <= SIZE_MAX - PAGE;
}

/** Calls a function for every part of a range that a mapping has: function(base, mapping, first page, page behind the last). */
template<typename Function>
void for_each_part(char *begin, char *end, Function function)
{
	auto next = mappings.upper_bound(begin);

	if (next != mappings.begin()) {
		--next;
	}

	while (next != mappings.end() && next->first < end) {
		const auto present = next++; // the function may remove it
		char *const base = present->first;
		char *const from = std::max(base, begin);
		char *const to = std::min(base + present->second.size, end);

		if (from < to) {
			function(base, present->second, static_cast<size_t>(from - base) / PAGE, static_cast<size_t>(to - base) / PAGE);
		}
	}
}

/** Whether every page of a range is in use, by any part of the program. */
bool is_mapped(char *begin, char *end)
{
	MEMORY_BASIC_INFORMATION region;

	for (char *next = begin; next < end; next = static_cast<char *>(region.BaseAddress) + region.RegionSize) {
		if (VirtualQuery(next, &region, sizeof(region)) == 0 || region.State != MEM_COMMIT) {
			return false;
		}
	}

	bool result = true;
	for_each_part(begin, end, [&](char *, const Mapping & mapping, size_t first, size_t last) {
		result &= std::find(mapping.pages.begin() + first, mapping.pages.begin() + last, false) == mapping.pages.begin() + last;
	});
	return result;
}

/** Sets the protection of pages that belong to one or more mappings, or to other memory of the program. */
bool protect(char *begin, char *end, int protection)
{
	MEMORY_BASIC_INFORMATION region;

	for (char *next = begin; next < end; next = static_cast<char *>(region.BaseAddress) + region.RegionSize) {
		const auto after = mappings.upper_bound(next);
		const bool is_copy = after != mappings.begin() && std::prev(after)->second.is_view && std::prev(after)->second.is_copy
				     && next < std::prev(after)->first + std::prev(after)->second.size;
		DWORD previous;

		if (VirtualQuery(next, &region, sizeof(region)) == 0) {
			return false;
		}

		char *const region_end = std::min(static_cast<char *>(region.BaseAddress) + region.RegionSize, end);

		if (!VirtualProtect(next, static_cast<size_t>(region_end - next), page_protection(protection, is_copy), &previous)) {
			return false;
		}
	}

	return true;
}

/** Puts anonymous memory into a range that is anonymous already. False if it is not. */
bool renew(char *begin, char *end)
{
	size_t found = 0;
	bool is_anonymous = true;
	for_each_part(begin, end, [&](char *, const Mapping & mapping, size_t first, size_t last) {
		found += (last - first) * PAGE;
		is_anonymous &= !mapping.is_view;
	});

	if (!is_anonymous || found != static_cast<size_t>(end - begin)) {
		return false;
	}

	for_each_part(begin, end, [&](char *base, Mapping & mapping, size_t first, size_t last) {
		// Memory that is given back and taken again is empty
		VirtualFree(base + first * PAGE, (last - first) * PAGE, MEM_DECOMMIT);
		VirtualAlloc(base + first * PAGE, (last - first) * PAGE, MEM_COMMIT, PAGE_READWRITE);
		std::fill(mapping.pages.begin() + first, mapping.pages.begin() + last, true);
	});
	return true;
}

void *fail_to_map(int error)
{
	errno = error;
	return MAP_FAILED;
}

void *map_memory(char *address, size_t size, int protection, int flags)
{
	const LockGuard guard(lock);

	if (flags & MAP_FIXED) {
		return renew(address, address + size) && protect(address, address + size, protection) ? address : fail_to_map(EINVAL);
	}

	char *const base = static_cast<char *>(VirtualAlloc(nullptr, size, MEM_RESERVE | MEM_COMMIT, page_protection(protection, false)));

	if (base == nullptr) {
		return fail_to_map(ENOMEM);
	}

	mappings.insert({base, Mapping{size, false, true, Handle(), std::vector<bool>(size / PAGE, true)}});
	return base;
}

/** Reads a part of a file into anonymous memory. What a private mapping shows of later changes to the file is open in POSIX. */
void *copy_file(char *address, size_t size, int protection, File &file, off_t offset)
{
	const LockGuard guard(lock);

	if (!renew(address, address + size)) {
		return fail_to_map(EINVAL);
	}

	for (size_t done = 0; done < size;) {
		const ssize_t length = file.read_at(address + done, std::min<size_t>(size - done, INT32_MAX), offset + static_cast<off_t>(done));

		if (length <= 0) {
			break;
		}

		done += static_cast<size_t>(length);
	}

	return protect(address, address + size, protection) ? address : fail_to_map(EACCES);
}

void *map_file(size_t size, int protection, bool is_copy, File &file, off_t offset)
{
	SYSTEM_INFO system;
	GetSystemInfo(&system);
	const off_t skipped = offset % system.dwAllocationGranularity; // a view starts at a multiple of this, 64 KiB
	const off_t start = offset - skipped;
	const bool can_write = !is_copy && (file.flags & O_ACCMODE) == O_RDWR; // also if it is not wanted yet, for mprotect()
	const Handle section(CreateFileMappingW(file.handle(), nullptr, is_copy ? PAGE_WRITECOPY : can_write ? PAGE_READWRITE : PAGE_READONLY, 0, 0,
						nullptr));

	if (!section) {
		return fail_to_map(errno_from_windows(GetLastError()));
	}

	const LockGuard guard(lock);
	char *const base = static_cast<char *>(MapViewOfFile(section.get(), is_copy ? FILE_MAP_COPY : can_write ? FILE_MAP_WRITE : FILE_MAP_READ,
					       static_cast<DWORD>(start >> 32), static_cast<DWORD>(start), 0));

	if (base == nullptr) {
		return fail_to_map(ENOMEM);
	}

	HANDLE own = nullptr;

	if (can_write) {
		DuplicateHandle(GetCurrentProcess(), file.handle(), GetCurrentProcess(), &own, 0, FALSE, DUPLICATE_SAME_ACCESS);
	}

	const size_t whole = static_cast<size_t>(skipped) + size;
	std::vector<bool> pages(whole / PAGE, true);
	std::fill_n(pages.begin(), static_cast<size_t>(skipped) / PAGE, false);
	mappings.insert({base, Mapping{whole, true, is_copy, Handle(own), std::move(pages)}});
	protect(base + skipped, base + whole, protection);
	return base + skipped;
}

} // namespace

} // namespace px4_posix

using namespace px4_posix;

void *px4_posix_mmap(void *address, size_t length, int protection, int flags, int fd, off_t offset)
{
	const int sharing = flags & (MAP_SHARED | MAP_PRIVATE);
	const size_t size = round_up(length);

	if (!is_range(flags & MAP_FIXED ? address : nullptr, length) || offset < 0 || offset % PAGE != 0
	    || (sharing != MAP_SHARED && sharing != MAP_PRIVATE)) {
		return fail_to_map(EINVAL);
	}

	if (flags & MAP_ANONYMOUS) {
		return map_memory(static_cast<char *>(address), size, protection, flags); // no other process can share it, because there is no fork()
	}

	const Reference<File> file = find<File>(fd, ENODEV);

	if (!file) {
		return MAP_FAILED;
	}

	const int access = file->flags & O_ACCMODE;

	if (access == O_WRONLY || (sharing == MAP_SHARED && (protection & PROT_WRITE) && access == O_RDONLY)) {
		return fail_to_map(EACCES);
	}

	if (protection & PROT_EXEC) {
		return fail_to_map(ENOTSUP);
	}

	LARGE_INTEGER file_size{};
	GetFileSizeEx(file->handle(), &file_size);

	if (static_cast<uint64_t>(offset) + size > round_up(static_cast<size_t>(file_size.QuadPart))) {
		return fail_to_map(ENXIO);
	}

	if (flags & MAP_FIXED) {
		return sharing == MAP_PRIVATE ? copy_file(static_cast<char *>(address), size, protection, *file, offset) : fail_to_map(EINVAL);
	}

	return map_file(size, protection, sharing == MAP_PRIVATE, *file, offset);
}

int px4_posix_munmap(void *address, size_t length)
{
	if (!is_range(address, length)) {
		return fail(EINVAL);
	}

	char *const begin = static_cast<char *>(address);
	const LockGuard guard(lock);
	for_each_part(begin, begin + round_up(length), [](char *base, Mapping & mapping, size_t first, size_t last) {
		std::fill(mapping.pages.begin() + first, mapping.pages.begin() + last, false);

		if (std::find(mapping.pages.begin(), mapping.pages.end(), true) == mapping.pages.end()) {
			mapping.is_view ? UnmapViewOfFile(base) : VirtualFree(base, 0, MEM_RELEASE);
			mappings.erase(base);

		} else if (mapping.is_view) {
			DWORD previous;
			VirtualProtect(base + first * PAGE, (last - first) * PAGE, PAGE_NOACCESS, &previous);

		} else {
			VirtualFree(base + first * PAGE, (last - first) * PAGE, MEM_DECOMMIT);
		}
	});
	return 0;
}

int px4_posix_mprotect(void *address, size_t length, int protection)
{
	if (length == 0 || !is_range(address, length)) {
		return length == 0 && is_range(address, 1) ? 0 : fail(EINVAL);
	}

	char *const begin = static_cast<char *>(address);
	char *const end = begin + round_up(length);
	const LockGuard guard(lock);
	return !is_mapped(begin, end) ? fail(ENOMEM) : protect(begin, end, protection) ? 0 : fail(EACCES);
}

int px4_posix_msync(void *address, size_t length, int flags)
{
	if (!is_range(address, 1) || (flags & ~(MS_ASYNC | MS_SYNC | MS_INVALIDATE)) || (flags & (MS_ASYNC | MS_SYNC)) == (MS_ASYNC | MS_SYNC)) {
		return fail(EINVAL);
	}

	char *const begin = static_cast<char *>(address);
	char *const end = begin + round_up(length);
	const LockGuard guard(lock);
	bool is_done = true;

	if (!is_mapped(begin, end)) {
		return fail(ENOMEM);
	}

	for_each_part(begin, end, [&](char *base, const Mapping & mapping, size_t first, size_t last) {
		if (mapping.file) { // others are not written anywhere
			is_done = is_done && FlushViewOfFile(base + first * PAGE, (last - first) * PAGE)
				  && (!(flags & MS_SYNC) || FlushFileBuffers(mapping.file.get()));
		}
	});
	return is_done ? 0 : fail(EIO);
}

int px4_posix_mlock(const void *address, size_t length)
{
	SIZE_T least, most;

	if (length == 0 || VirtualLock(const_cast<void *>(address), length)) {
		return 0;
	}

	if (GetLastError() != ERROR_WORKING_SET_QUOTA || !GetProcessWorkingSetSize(GetCurrentProcess(), &least, &most)) {
		return fail(ENOMEM);
	}

	// A process may lock a little less than the memory it is guaranteed to have. So it needs more of that
	const SIZE_T more = round_up(length) + 2 * PAGE;
	return SetProcessWorkingSetSize(GetCurrentProcess(), least + more, std::max(most, least) + more)
	       && VirtualLock(const_cast<void *>(address), length) ? 0 : fail(ENOMEM);
}

int px4_posix_munlock(const void *address, size_t length)
{
	const uintptr_t first = reinterpret_cast<uintptr_t>(address) / PAGE * PAGE;
	const uintptr_t last = round_up(reinterpret_cast<uintptr_t>(address) + length);
	const LockGuard guard(lock);

	if (!is_mapped(reinterpret_cast<char *>(first), reinterpret_cast<char *>(last))) {
		return fail(ENOMEM);
	}

	VirtualUnlock(const_cast<void *>(address), length); // fails if a page is not locked, which is no error in POSIX
	return 0;
}

int px4_posix_madvise(void *address, size_t length, int advice)
{
	if (advice < POSIX_MADV_NORMAL || advice > POSIX_MADV_DONTNEED || !is_range(address, 1)) {
		return EINVAL;
	}

	const LockGuard guard(lock);

	if (!is_mapped(static_cast<char *>(address), static_cast<char *>(address) + round_up(length))) {
		return ENOMEM;
	}

	if (advice == POSIX_MADV_WILLNEED && length > 0) { // the only one that Windows has a function for
		WIN32_MEMORY_RANGE_ENTRY range{address, length};
		PrefetchVirtualMemory(GetCurrentProcess(), 1, &range, 0);
	}

	return 0;
}

/** The file for a shared memory object. Empty with errno if the name is not valid. */
static std::string object_path(const char *name)
{
	name += *name == '/';

	if (*name == '\0' || strchr(name, '/') != nullptr) {
		errno = EINVAL;
		return "";
	}

	return std::string("/tmp/shm-") + name;
}

int px4_posix_shm_open(const char *name, int flags, mode_t mode)
{
	const std::string path = object_path(name);
	return path.empty() ? -1 : px4_posix_open(AT_FDCWD, path.c_str(), flags | O_CLOEXEC, mode);
}

int px4_posix_shm_unlink(const char *name)
{
	const std::string path = object_path(name);
	glob_t removed;

	// What an earlier call could not remove, and no program has mapped any more
	if (px4_posix_glob("/tmp/removed-shm-*", 0, nullptr, &removed) == 0) {
		for (size_t i = 0; i < removed.gl_pathc; i++) { px4_posix_unlink(AT_FDCWD, removed.gl_pathv[i], 0); }

		px4_posix_globfree(&removed);
	}

	if (path.empty()) {
		return -1;
	}

	const int result = px4_posix_unlink(AT_FDCWD, path.c_str(), 0);

	if (result == 0 || errno != EBUSY) {
		return result;
	}

	// Windows does not remove a file that is mapped, but it can have another name
	const std::string other = "/tmp/removed-shm-" + to_utf8(unique_name());
	return px4_posix_rename(AT_FDCWD, path.c_str(), AT_FDCWD, other.c_str());
}
