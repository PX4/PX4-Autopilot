/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file fnmatch.cpp
 *
 * <fnmatch.h> and <glob.h>.
 */

#include "error.h"

#include <px4_posix/files.h>

#include <ctype.h>
#include <dirent.h>
#include <fnmatch.h>
#include <glob.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <wctype.h>

#include <algorithm>
#include <string>
#include <vector>

namespace
{

/** The next character of a UTF-8 text. A byte that does not belong there counts as one. */
int next_character(const char *&text)
{
	const unsigned char first = static_cast<unsigned char>(*text++);
	const int more = first >= 0xf0 ? 3 : first >= 0xe0 ? 2 : first >= 0xc0 ? 1 : 0;
	int character = more == 0 ? first : first & (0x3f >> more);

	for (int i = 0; i < more; i++) {
		if ((text[i] & 0xc0) != 0x80) {
			return first;
		}

		character = character << 6 | (text[i] & 0x3f);
	}

	text += more;
	return character;
}

int folded(int character, int flags)
{
	return (flags & FNM_CASEFOLD) && character <= int{WCHAR_MAX} ? towlower(static_cast<wint_t>(character)) : character;
}

bool is_in_class(const std::string &name, int character)
{
	return character <= int{WCHAR_MAX} &&iswctype(static_cast<wint_t>(character), wctype(name.c_str()));
}

/** Takes a character, [.a.] or [=a=] from a bracket expression, or the name of a class, [:alpha:]. */
int take_element(const char *&pattern, int flags, std::string &class_name)
{
	const char kind = pattern[0] == '[' ? pattern[1] : '\0';

	if (kind == ':' || kind == '.' || kind == '=') {
		const char closing[] {kind, ']', '\0'};

		if (const char *const end = strstr(pattern + 2, closing)) {
			const std::string name(pattern + 2, end);
			const char *text = name.c_str();
			class_name = kind == ':' ? name : "";
			pattern = end + 2;
			return next_character(text);
		}
	}

	pattern += *pattern == '\\' && !(flags & FNM_NOESCAPE) && pattern[1] != '\0';
	return next_character(pattern);
}

/**
 * Compares a character with a bracket expression.
 *
 * @param pattern behind the "[". Moves behind the "]"
 * @return -1 if the expression has no end, so that the "[" is an ordinary character
 */
int match_bracket(const char *&pattern, int character, int flags)
{
	const int other_case = (flags & FNM_CASEFOLD) && character <= int{WCHAR_MAX} ? towupper(static_cast<wint_t>(character)) : character;
	const char *next = pattern;
	const bool is_inverted = *next == '!' || *next == '^';
	bool is_match = false;
	next += is_inverted;

	for (const char *const first = next; *next != ']' || next == first;) {
		if (*next == '\0' || (*next == '/' && (flags & FNM_PATHNAME))) {
			return -1;
		}

		std::string class_name;
		const int from = take_element(next, flags, class_name);
		int to = from;

		if (*next == '-' && next[1] != ']' && next[1] != '\0') {
			next++;
			to = take_element(next, flags, class_name);
		}

		for (const int candidate : {character, other_case}) {
			is_match |= class_name.empty() ? candidate >= from && candidate <= to : is_in_class(class_name, candidate);
		}
	}

	pattern = next + 1;
	return is_match != is_inverted;
}

/** Compares one character with the part of the pattern for it. If they fit, both move on. */
bool match_character(const char *&pattern, const char *&text, int flags, bool &is_start)
{
	const char *next = pattern;
	const char *next_text = text;
	const int character = folded(next_character(next_text), flags);
	const bool is_slash = character == '/' && (flags & FNM_PATHNAME);
	const bool is_first_dot = character == '.' && is_start && (flags & FNM_PERIOD);
	const bool only_itself = is_slash || is_first_dot;
	bool is_match;

	if (*text == '\0' || *pattern == '\0') {
		return false;
	}

	if (*next == '?') {
		next++;
		is_match = !only_itself;

	} else if (*next == '[') {
		const int result = match_bracket(++next, character, flags);
		is_match = result == -1 ? character == '[' : result == 1 && !only_itself;

	} else {
		next += *next == '\\' && !(flags & FNM_NOESCAPE) && next[1] != '\0';
		is_match = folded(next_character(next), flags) == character;
	}

	if (is_match) {
		pattern = next;
		text = next_text;
		is_start = is_slash;
	}

	return is_match;
}

} // namespace

int px4_posix_fnmatch(const char *pattern, const char *text, int flags)
{
	const char *behind_star = nullptr; // the pattern behind the last "*", which takes as little as possible
	const char *beyond_star = nullptr; // the first character that it has not taken
	bool is_start = true;

	while (*pattern != '\0' || *text != '\0') {
		if (*pattern == '*' && !(*text == '.' && is_start && (flags & FNM_PERIOD))) {
			behind_star = ++pattern;
			beyond_star = text;

		} else if (!match_character(pattern, text, flags, is_start)) {
			if (behind_star == nullptr || *beyond_star == '\0' || (*beyond_star == '/' && (flags & FNM_PATHNAME))) {
				return FNM_NOMATCH;
			}

			next_character(beyond_star);
			pattern = behind_star;
			text = beyond_star;
			is_start = false;
		}
	}

	return 0;
}

namespace
{

class Search
{
public:
	Search(int flags, int (*on_error)(const char *, int)) : _flags(flags), _on_error(on_error) {}

	/**
	 * Adds the names that fit.
	 *
	 * @param path what is found already, with a slash at the end if there is one
	 * @param pattern the rest
	 * @return false if an error ends the search
	 */
	bool find(const std::string &path, const char *pattern);

	std::vector<std::string> names;

private:
	bool has_wildcard(const std::string &part) const
	{
		return part.find_first_of("*?[") != std::string::npos;
	}

	std::string without_escapes(const std::string &part) const
	{
		std::string result;

		for (size_t i = 0; i < part.size(); i++) {
			i += part[i] == '\\' && !(_flags & GLOB_NOESCAPE) && i + 1 < part.size();
			result += part[i];
		}

		return result;
	}

	const int _flags;
	int (*const _on_error)(const char *, int);
};

bool Search::find(const std::string &path, const char *pattern)
{
	if (*pattern == '\0') {
		struct stat status;

		if (lstat(path.c_str(), &status) == 0) {
			const bool is_directory = (_flags & GLOB_MARK) && path.back() != '/' && stat(path.c_str(), &status) == 0 && S_ISDIR(status.st_mode);
			names.push_back(is_directory ? path + '/' : path);
		}

		return true;
	}

	const size_t length = strcspn(pattern, "/");
	const size_t slashes = strspn(pattern + length, "/");
	const std::string part(pattern, length);
	const std::string separator(pattern + length, slashes);
	const char *const rest = pattern + length + slashes;

	if (!has_wildcard(part)) {
		return find(path + without_escapes(part) + separator, rest);
	}

	DIR *const directory = opendir(path.empty() ? "." : path.c_str());

	if (directory == nullptr) {
		const int error = errno;
		return error == ENOENT || error == ENOTDIR || !((_on_error != nullptr && _on_error(path.c_str(), error)) || (_flags & GLOB_ERR));
	}

	bool goes_on = true;

	while (const struct dirent *entry = goes_on ? readdir(directory) : nullptr) {
		if (fnmatch(part.c_str(), entry->d_name, FNM_PERIOD | (_flags & GLOB_NOESCAPE ? FNM_NOESCAPE : 0)) == 0) {
			goes_on = find(path + entry->d_name + separator, rest);
		}
	}

	closedir(directory);
	return goes_on;
}

} // namespace

int px4_posix_glob(const char *pattern, int flags, int (*on_error)(const char *path, int error), glob_t *result)
{
	const size_t offset = flags & GLOB_DOOFFS ? result->gl_offs : 0;

	if (!(flags & GLOB_APPEND)) {
		result->gl_pathc = 0;
		result->gl_pathv = nullptr;
	}

	Search search(flags, on_error);
	const bool is_complete = search.find("", pattern);
	std::vector<std::string> &names = search.names;

	if (names.empty() && is_complete && (flags & GLOB_NOCHECK)) {
		names.push_back(pattern);
	}

	if (names.empty()) {
		return is_complete ? GLOB_NOMATCH : GLOB_ABORTED;
	}

	if (!(flags & GLOB_NOSORT)) {
		std::sort(names.begin(), names.end(), [](const std::string & a, const std::string & b) { return strcoll(a.c_str(), b.c_str()) < 0; });
	}

	const size_t before = offset + result->gl_pathc;
	char **const list = static_cast<char **>(realloc(result->gl_pathv, (before + names.size() + 1) * sizeof(char *)));

	if (list == nullptr) {
		return GLOB_NOSPACE;
	}

	if (result->gl_pathc == 0) {
		std::fill_n(list, offset, nullptr);
	}

	std::transform(names.begin(), names.end(), list + before, [](const std::string & name) { return strdup(name.c_str()); });
	list[before + names.size()] = nullptr;
	result->gl_pathv = list;
	result->gl_offs = offset; // for globfree()
	result->gl_pathc += names.size();
	return is_complete ? 0 : GLOB_ABORTED;
}

void px4_posix_globfree(glob_t *result)
{
	for (size_t i = 0; i < result->gl_pathc; i++) { free(result->gl_pathv[result->gl_offs + i]); }

	free(result->gl_pathv);
	result->gl_pathv = nullptr;
	result->gl_pathc = 0;
}
