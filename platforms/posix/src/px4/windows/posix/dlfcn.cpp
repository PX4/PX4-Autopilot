/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file dlfcn.cpp
 *
 * <dlfcn.h>.
 */

#include "lock.h"
#include "path.h"

#include <px4_posix/files.h>

#include <dlfcn.h>
#include <fcntl.h>
#include <stdio.h>
#include <string.h>

#include <set>
#include <vector>

#include <psapi.h>

using namespace px4_posix;

namespace
{

// Like errno, each thread has its own
thread_local char message[512];
thread_local bool has_message = false;

/** Keeps the text of the last Windows error for dlerror(). */
void set_error(const char *name)
{
	wchar_t text[256] {};
	const DWORD error = GetLastError();
	DWORD length = FormatMessageW(FORMAT_MESSAGE_FROM_SYSTEM | FORMAT_MESSAGE_IGNORE_INSERTS | FORMAT_MESSAGE_MAX_WIDTH_MASK, nullptr, error, 0,
				      text, sizeof(text) / sizeof(text[0]), nullptr);

	while (length > 0 && text[length - 1] == L' ') { length--; } // where the line would end

	snprintf(message, sizeof(message), "%s: %s (Windows error %lu)", name, to_utf8(text, length).c_str(), error);
	has_message = true;
}

HMODULE program() { return GetModuleHandleW(nullptr); }

std::vector<HMODULE> loaded_modules()
{
	std::vector<HMODULE> modules;
	DWORD size = 0;

	do { // until no other thread loads one meanwhile
		modules.resize(size / sizeof(HMODULE));
	} while (K32EnumProcessModules(GetCurrentProcess(), modules.data(), static_cast<DWORD>(modules.size() * sizeof(HMODULE)), &size)
		 && size > modules.size() * sizeof(HMODULE));

	modules.resize(size / sizeof(HMODULE));
	return modules;
}

/** The last exported symbol of a module that starts at or before an address. */
void find_symbol(const char *base, const char *address, Dl_info &information)
{
	const auto *const dos = reinterpret_cast<const IMAGE_DOS_HEADER *>(base);
	const auto *const headers = reinterpret_cast<const IMAGE_NT_HEADERS *>(base + dos->e_lfanew);
	const IMAGE_DATA_DIRECTORY &directory = headers->OptionalHeader.DataDirectory[IMAGE_DIRECTORY_ENTRY_EXPORT];

	if (directory.Size == 0) {
		return;
	}

	const auto *const exports = reinterpret_cast<const IMAGE_EXPORT_DIRECTORY *>(base + directory.VirtualAddress);
	const DWORD *const names = reinterpret_cast<const DWORD *>(base + exports->AddressOfNames);
	const WORD *const indices = reinterpret_cast<const WORD *>(base + exports->AddressOfNameOrdinals);
	const DWORD *const addresses = reinterpret_cast<const DWORD *>(base + exports->AddressOfFunctions);

	for (DWORD i = 0; i < exports->NumberOfNames; i++) {
		const char *const symbol = base + addresses[indices[i]];

		if (symbol <= address && symbol > information.dli_saddr) {
			information.dli_sname = base + names[i];
			information.dli_saddr = const_cast<char *>(symbol);
		}
	}
}

} // namespace

void *px4_posix_dlopen(const char *path, int flags)
{
	(void)flags;

	if (path == nullptr) {
		return program();
	}

	std::wstring name;
	DWORD how = LOAD_LIBRARY_SEARCH_DEFAULT_DIRS; // a name alone: the directory of the program and that of Windows

	if (strpbrk(path, "/\\") != nullptr) {
		Path file;

		if (!translate(AT_FDCWD, path, file)) {
			SetLastError(ERROR_PATH_NOT_FOUND);
			set_error(path);
			return nullptr;
		}

		name = without_prefix(file.name);
		name = name.size() < MAX_PATH ? name : file.name;
		how = LOAD_WITH_ALTERED_SEARCH_PATH; // its directory comes first for the libraries that it needs

	} else if (!to_wide(path, name)) {
		SetLastError(ERROR_INVALID_NAME);
		set_error(path);
		return nullptr;
	}

	if (name.find(L'.', name.rfind(L'\\') + 1) == std::wstring::npos) {
		name += L'.'; // or Windows adds ".dll"
	}

	const HMODULE library = LoadLibraryExW(name.c_str(), nullptr, how);

	if (library == nullptr) {
		set_error(path);
	}

	return library;
}

int px4_posix_dlclose(void *library)
{
	if (library == program()) {
		return 0;
	}

	if (library == nullptr || !FreeLibrary(static_cast<HMODULE>(library))) {
		SetLastError(library == nullptr ? ERROR_INVALID_HANDLE : GetLastError());
		set_error("dlclose()");
		return -1;
	}

	return 0;
}

char *px4_posix_dlerror(void)
{
	const bool has = has_message;
	has_message = false;
	return has ? message : nullptr;
}

void *px4_posix_dlsym(void *library, const char *name)
{
	const bool is_anywhere = library == RTLD_DEFAULT || library == program();
	const std::vector<HMODULE> modules = is_anywhere ? loaded_modules() : std::vector<HMODULE> {static_cast<HMODULE>(library)};

	for (const HMODULE module : modules) {
		if (const FARPROC symbol = GetProcAddress(module, name)) {
			return reinterpret_cast<void *>(symbol);
		}
	}

	set_error(name);
	return nullptr;
}

int px4_posix_dladdr(const void *address, Dl_info *information)
{
	static SRWLOCK lock = SRWLOCK_INIT;
	static std::set<std::string> names; // what a program has got stays valid
	HMODULE module = nullptr;
	std::wstring name(PATH_MAX, L'\0');

	if (!GetModuleHandleExW(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS | GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT,
				static_cast<const wchar_t *>(address), &module)) {
		return 0;
	}

	name.resize(GetModuleFileNameW(module, &name[0], PATH_MAX));
	{
		const LockGuard guard(lock);
		*information = {names.insert(to_posix(name)).first->c_str(), module, nullptr, nullptr};
	}
	find_symbol(reinterpret_cast<const char *>(module), static_cast<const char *>(address), *information);
	return 1;
}
