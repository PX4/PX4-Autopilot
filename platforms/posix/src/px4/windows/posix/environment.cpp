/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file environment.cpp
 *
 * The variables of the environment, in UTF-8.
 *
 * The C runtime has them too, but in the code page of the system, and it cannot give one an empty
 * value: _putenv("NAME=") removes the variable. So the layer has a list of its own, which `environ`
 * points to. It tells the runtime and Windows about every change, for the libraries that ask them.
 *
 * Two things are different from other systems:
 *
 *  - Upper and lower case letters are the same in a name. Windows calls it "Path".
 *  - The directories of PATH are separated by ";". A program for POSIX systems puts a ":" between
 *    them, as PX4 does when it adds the directory of its commands. The variable keeps that, but
 *    Windows and child processes get a ";" there.
 */

#include "path.h"
#include "environment.h"
#include "lock.h"

#include <px4_posix/files.h>

#include <ctype.h>
#include <stdlib.h>
#include <string.h>

#include <algorithm>

char **environ = nullptr;

namespace px4_posix
{

namespace
{

SRWLOCK lock = SRWLOCK_INIT; ///< for the list

std::vector<char *> *table = nullptr; ///< with a null pointer at the end

/** The value if a string "NAME=value" is the variable of this name, otherwise null. */
char *value_of(char *variable, const char *name, size_t length)
{
	return _strnicmp(variable, name, length) == 0 && variable[length] == '=' ? variable + length + 1 : nullptr;
}

/** Memory that is never freed, because the result of getenv() can point to it. */
char *make_variable(const char *name, const char *value)
{
	const size_t length = strlen(name) + strlen(value) + 2;
	char *const variable = static_cast<char *>(malloc(length));

	if (variable != nullptr) {
		snprintf(variable, length, "%s=%s", name, value);
	}

	return variable;
}

/** Makes the list when it is needed for the first time, or after the program has set `environ`. */
void load()
{
	if (table != nullptr && environ == table->data()) {
		return;
	}

	const bool is_set = table != nullptr || environ != nullptr; // by the program. Null then means that there are no variables
	table = new std::vector<char *>; // the old one stays, because the program can set `environ` back to it
	std::vector<char *> &variables = *table;

	if (is_set) {
		for (char **variable = environ; variable != nullptr && *variable != nullptr; variable++) { variables.push_back(*variable); }

	} else {
		const LPWCH block = GetEnvironmentStringsW();
		const wchar_t *home = L"";
		bool has_home = false;

		for (const wchar_t *next = block; *next != L'\0'; next += wcslen(next) + 1) {
			if (*next != L'=') { // not a variable, but the directory of cmd.exe on a drive
				variables.push_back(strdup(to_utf8(next, wcslen(next)).c_str()));
				has_home |= _wcsnicmp(next, L"HOME=", 5) == 0;
				home = _wcsnicmp(next, L"USERPROFILE=", 12) == 0 ? next + 12 : home;
			}
		}

		if (!has_home) { // POSIX has the variable for every user
			variables.push_back(make_variable("HOME", to_posix(home).c_str()));
		}

		FreeEnvironmentStringsW(block);
	}

	variables.push_back(nullptr);
	environ = variables.data();
}

const bool is_loaded_before_main = [] { // for programs that look at `environ`
	const LockGuard guard(lock);
	load();
	return true;
}();

bool is_path(const char *name) { return _stricmp(name, "PATH") == 0; }

/** A list of directories as Windows needs it. */
std::string to_windows_list(std::string list)
{
	size_t start = 0; // of the present directory

	for (size_t i = 0; i < list.size(); i++) {
		const bool is_drive = i == start + 1 && isalpha(static_cast<unsigned char>(list[start]))
				      && (list[i + 1] == '/' || list[i + 1] == '\\');

		if (list[i] == ';' || (list[i] == ':' && !is_drive)) {
			list[i] = ';';
			start = i + 1;

		} else if (list[i] == '/') {
			list[i] = '\\';
		}
	}

	return list;
}

/** Tells the C runtime and Windows about a variable. A null pointer stands for one that is removed. */
bool mirror(const char *name, const char *value)
{
	std::wstring wide_name, wide_value;

	if (!to_wide(name, wide_name) || !to_wide(value == nullptr ? "" : is_path(name) ? to_windows_list(value).c_str() : value, wide_value)) {
		return false; // with errno EILSEQ
	}

	// The runtime removes a variable with an empty value, also for Windows. That is why it comes first
	_wputenv_s(wide_name.c_str(), wide_value.c_str());

	if (!SetEnvironmentVariableW(wide_name.c_str(), value != nullptr ? wide_value.c_str() : nullptr) && value != nullptr) {
		errno = ENOMEM;
		return false;
	}

	return true;
}

/** Removes a variable, or puts a new string in its place. The caller has the lock. */
void replace(const char *name, size_t length, char *variable)
{
	std::vector<char *> &variables = *table;
	const auto is_same = [&](char *other) { return other != nullptr && value_of(other, name, length) != nullptr; };
	const auto first = std::find_if(variables.begin(), variables.end(), is_same);

	if (variable != nullptr && first != variables.end()) {
		*first = variable;

	} else if (variable != nullptr) {
		variables.insert(variables.end() - 1, variable);

	} else {
		variables.erase(std::remove_if(first, variables.end(), is_same), variables.end());
	}

	environ = variables.data();
}

bool is_name(const char *name) { return name != nullptr && *name != '\0' && strchr(name, '=') == nullptr; }

} // namespace

std::wstring environment_block(char *const variables[])
{
	std::vector<std::wstring> entries;
	bool has_root = false;

	for (; *variables != nullptr; variables++) {
		const std::string variable = _strnicmp(*variables, "PATH=", 5) == 0 ? "PATH=" + to_windows_list(*variables + 5) : *variables;
		std::wstring entry;

		if (strchr(variable.c_str(), '=') != nullptr && to_wide(variable.c_str(), entry)) {
			has_root |= _wcsnicmp(entry.c_str(), L"SystemRoot=", 11) == 0;
			entries.push_back(entry);
		}
	}

	if (!has_root) { // without it Windows cannot load what sockets and random numbers need
		wchar_t root[MAX_PATH] {};
		GetEnvironmentVariableW(L"SystemRoot", root, MAX_PATH);
		entries.push_back(L"SystemRoot=" + std::wstring(root));
	}

	std::sort(entries.begin(), entries.end(), [](const std::wstring & a, const std::wstring & b) { return _wcsicmp(a.c_str(), b.c_str()) < 0; });
	std::wstring block;

	for (const std::wstring &entry : entries) { block += entry + L'\0'; }

	return block + L'\0';
}

std::vector<std::string> search_path()
{
	const char *const variable = px4_posix_getenv("PATH");
	char usual[MAX_PATH] {}; // where the programs of the system are, if there is no such variable
	px4_posix_confstr(_CS_PATH, usual, sizeof(usual));
	std::string list = to_windows_list(variable != nullptr ? variable : usual);
	std::replace(list.begin(), list.end(), '\\', '/'); // see path.h: a relative path has no backslashes
	std::vector<std::string> directories;

	for (size_t start = 0, end; start <= list.size(); start = end + 1) {
		end = std::min(list.find(';', start), list.size());
		directories.push_back(end > start ? list.substr(start, end - start) : "."); // an empty one is the working directory
	}

	return directories;
}

} // namespace px4_posix

using namespace px4_posix;

char *px4_posix_getenv(const char *name)
{
	const LockGuard guard(lock);
	load();
	const size_t length = strlen(name);

	for (char **variable = environ; *variable != nullptr; variable++) {
		if (char *value = value_of(*variable, name, length)) {
			return value;
		}
	}

	return nullptr;
}

int px4_posix_setenv(const char *name, const char *value, int overwrite)
{
	if (!is_name(name)) {
		return fail(EINVAL);
	}

	if (!overwrite && px4_posix_getenv(name) != nullptr) {
		return 0;
	}

	char *const variable = make_variable(name, value);

	if (variable == nullptr) {
		return fail(ENOMEM);
	}

	const LockGuard guard(lock);
	load();

	if (!mirror(name, value)) {
		return -1;
	}

	replace(name, strlen(name), variable);
	return 0;
}

int px4_posix_unsetenv(const char *name)
{
	if (!is_name(name)) {
		return fail(EINVAL);
	}

	const LockGuard guard(lock);
	load();
	mirror(name, nullptr);
	replace(name, strlen(name), nullptr);
	return 0;
}

int px4_posix_putenv(char *text)
{
	const char *const end = strchr(text, '=');

	if (end == nullptr || end == text) {
		return fail(EINVAL);
	}

	const std::string name(text, static_cast<size_t>(end - text));
	const LockGuard guard(lock);
	load();

	if (!mirror(name.c_str(), end + 1)) {
		return -1;
	}

	replace(name.c_str(), name.size(), text); // the string itself, which the program may change later
	return 0;
}
