/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file expansion.cpp
 */

#include "expansion.h"

#include <algorithm>
#include <dirent.h>
#include <fnmatch.h>
#include <sys/stat.h>

namespace px4_shell
{

namespace
{

constexpr char EMPTY_QUOTES{'\0'}; // keeps a field like "" that has no characters. No other text contains it

bool is_one_of(char c, const std::string &characters) { return characters.find(c) != std::string::npos; }

class Expansion
{
public:
	Expansion(Interpreter &shell, bool splits, bool assignment)
		: _shell(shell), _splits(splits), _assignment(assignment) {}

	/** Expands all parts of a word. `inner` is for the word in ${name-word}, which is itself the result of an expansion. */
	void add(const Word &word, bool inner = false);

	std::vector<Field> fields{1};

private:
	void add_text(const Word &word, size_t index, Origin origin);
	void add_parameter(const Part &part);
	void add_positional_parameters(const Part &part);
	void add_result(const std::string &text, bool quoted);

	Interpreter &_shell;
	const bool _splits;     ///< field splitting follows
	const bool _assignment; ///< a tilde is special after a colon too
};

void Expansion::add(const Word &word, bool inner)
{
	for (size_t i = 0; i < word.size() && _shell.flow == Interpreter::Flow::Next; ++i) {
		const Part &part = word[i];
		int64_t number = 0;

		switch (part.type) {
		case Part::Type::Text:
			add_text(word, i, inner ? Result : Written);
			break;

		case Part::Type::Parameter:
			add_parameter(part);
			break;

		case Part::Type::Command:
			add_result(_shell.capture(part.command), part.quoted);
			break;

		case Part::Type::Arithmetic:
			if (calculate(_shell, expand_text(_shell, part.word), number)) {
				add_result(std::to_string(number), part.quoted);
			}

			break;
		}
	}
}

/** Adds text of the script, with tilde expansion (XCU 2.6.1). */
void Expansion::add_text(const Word &word, size_t index, Origin origin)
{
	const std::string &text = word[index].text;

	if (word[index].quoted) {
		add_result(text, true);
		return;
	}

	bool prefix = index == 0; // a tilde here is special

	for (size_t i = 0; i < text.size();) {
		const size_t end = std::min(text.find_first_of(_assignment ? "/:" : "/", i), text.size());
		std::string home;

		if (prefix && text[i] == '~' && (end < text.size() || index + 1 == word.size())) {
			if (end - i > 1) { _shell.unsupported(text.substr(i, end - i)); }

			if (_shell.get("HOME", home)) {
				add_result(home, true);
				i = end;
				prefix = false;
				continue;
			}
		}

		prefix = _assignment && text[i] == ':';
		fields.back().add(text.substr(i++, 1), origin);
	}
}

void Expansion::add_result(const std::string &text, bool quoted)
{
	fields.back().add(quoted && text.empty() ? std::string(1, EMPTY_QUOTES) : text, quoted ? Quoted : Result);
}

/** Parameter expansion (XCU 2.6.2) */
void Expansion::add_parameter(const Part &part)
{
	if (part.operation == '!') {
		_shell.fatal("bad substitution");
		return;
	}

	if (part.text == "@" || part.text == "*") {
		if (part.operation != '\0') { _shell.unsupported("an operator on $" + part.text); }

		add_positional_parameters(part);
		return;
	}

	std::string value;
	const bool is_set = _shell.get(part.text, value);
	const bool is_missing = !is_set || (part.variant && value.empty());

	switch (part.operation) {
	case '-':
	case '+':
		if (is_missing == (part.operation == '-')) {
			add(part.word, true);

			if (part.word.empty()) { add_result("", part.quoted); }

			return;
		}

		if (is_missing) { value.clear(); }

		break;

	case '=':
		if (is_missing) {
			value = expand_text(_shell, part.word);

			if (_shell.flow == Interpreter::Flow::Next) { _shell.assign(part.text, value); }
		}

		break;

	case '?':
		if (is_missing) {
			const std::string message = expand_text(_shell, part.word);
			_shell.fatal(part.text + ": " + (part.word.empty() ? "parameter not set" : message));
		}

		break;

	default:
		if (!is_set && _shell.option('u')) { _shell.fatal(part.text + ": parameter not set"); }

		if (part.operation == 'l') {
			value = std::to_string(value.size());

		} else if (part.operation != '\0' && is_set) {
			const std::string pattern = expand_pattern(_shell, part.word);
			const size_t size = value.size();

			// From the shortest part of the value to the longest, or the other way round
			for (size_t i = 0; i <= size; ++i) {
				const size_t length = part.variant ? size - i : i;
				const size_t start = part.operation == '#' ? 0 : size - length;

				if (matches(pattern, value.substr(start, length))) {
					value.erase(start, length);
					break;
				}
			}
		}
	}

	add_result(value, part.quoted);
}

/** $@ and $* (XCU 2.5.2) */
void Expansion::add_positional_parameters(const Part &part)
{
	const Words &parameters = _shell.environment.parameters;
	const bool separate = _splits && (part.text == "@" || !part.quoted);
	std::string separator = " ";
	std::string joined;
	_shell.get("IFS", separator);

	for (size_t i = 0; i < parameters.size(); ++i) {
		if (separate) {
			if (i > 0) { fields.emplace_back(); }

			add_result(parameters[i], part.quoted);

		} else {
			joined += (i > 0 ? separator.substr(0, 1) : "") + parameters[i];
		}
	}

	if (!separate) { add_result(joined, part.quoted); }
}

/** Quote removal (XCU 2.6.7) */
std::string remove_quotes(const Field &field)
{
	std::string result = field.text;
	result.erase(std::remove(result.begin(), result.end(), EMPTY_QUOTES), result.end());
	return result;
}

/** A pattern for fnmatch(), in which a backslash protects what was in quotes. */
std::string make_pattern(Interpreter &shell, const Field &field)
{
	std::string result;

	for (size_t i = 0; i < field.text.size(); ++i) {
		const char c = field.text[i];

		if (c == EMPTY_QUOTES) { continue; }

		if (field.origins[i] == Quoted) {
			if (is_one_of(c, "*?[]\\!-^:=.")) { result += '\\'; }

		} else if (c == '^' && !result.empty() && result.back() == '[') {
			// Not in the standard, and shells do not agree
			shell.unsupported("[^...] in a pattern, use [!...],");

		} else if (c == '[' && field.text.find(']', i + (field.text.compare(i + 1, 1, "!") == 0 ? 3 : 2)) == std::string::npos) {
			result += '\\'; // no bracket closes it, so it stands for itself. The fnmatch() of macOS does not know that
		}

		result += c;
	}

	return result;
}

bool is_pattern(const Field &field)
{
	for (size_t i = 0; i < field.text.size(); ++i) {
		if (field.origins[i] != Quoted && is_one_of(field.text[i], "*?[")) { return true; }
	}

	return false;
}

/** The files that a pattern matches. Its slashes stay as they are. */
Words find_files(Interpreter &shell, const Field &pattern)
{
	const size_t size = pattern.text.size();
	Words paths{""};

	for (size_t start = 0, next = 0; start < size; start = next) {
		// The next name in the pattern and the slashes behind it
		const size_t end = std::min(pattern.text.find('/', start), size);
		next = std::min(pattern.text.find_first_not_of('/', end), size);
		const Field name{pattern.text.substr(start, end - start), pattern.origins.substr(start, end - start)};
		const std::string slashes = pattern.text.substr(end, next - end);
		const std::string expression = make_pattern(shell, name);
		Words longer;

		for (const std::string &path : paths) {
			if (!is_pattern(name)) {
				longer.push_back(path + remove_quotes(name) + slashes);

			} else if (DIR *const directory = opendir(shell.path(path.empty() ? "." : path).c_str())) {
				while (const dirent *const entry = readdir(directory)) {
					const bool found = fnmatch(expression.c_str(), entry->d_name, FNM_PERIOD) == 0;

					if (found) { longer.push_back(path + entry->d_name + slashes); }
				}

				closedir(directory);
			}
		}

		paths = std::move(longer);
	}

	Words result;
	struct stat status {};

	for (const std::string &path : paths) {
		if (lstat(shell.path(path).c_str(), &status) == 0) { result.push_back(path); }
	}

	std::sort(result.begin(), result.end());
	return result;
}

/** Pathname expansion (XCU 2.6.6) and quote removal. */
void expand_pathname(Interpreter &shell, const Field &field, Words &result)
{
	const Words files = is_pattern(field) && !shell.option('f') ? find_files(shell, field) : Words();
	result.insert(result.end(), files.begin(), files.end());

	if (files.empty()) { result.push_back(remove_quotes(field)); }
}

} // namespace

std::vector<Field> split(Interpreter &shell, const Field &field, size_t maximum)
{
	std::string separators = " \t\n";
	shell.get("IFS", separators);

	const auto is_separator = [&](size_t i) {
		return i < field.text.size() && field.origins[i] == Result && is_one_of(field.text[i], separators);
	};
	const auto is_space = [&](size_t i) { return is_separator(i) && is_one_of(field.text[i], " \t\n"); };

	/** Skips a separator: white space, with at most one other character. Returns whether there was one. */
	const auto skip = [&](size_t &i) {
		while (is_space(i)) { ++i; }

		const bool found = is_separator(i);
		i += found;
		return found;
	};

	std::vector<Field> result;
	Field current;

	for (size_t i = 0; i < field.text.size();) {
		if (result.size() + 1 == maximum && current.text.empty()) {
			// The last field of the read utility: the rest without white space around it, and without the separator
			// after it if there is only one field in it
			size_t end = field.text.size();

			while (is_space(i)) { ++i; }

			while (end > i && is_space(end - 1)) { --end; }

			size_t first_end = i;

			while (first_end < end && !is_separator(first_end)) { ++first_end; }

			size_t next = first_end;
			skip(next);
			current.add(field.text.substr(i, (next >= end ? first_end : end) - i), Result);
			break;
		}

		if (!is_separator(i)) {
			current.add(field.text.substr(i, 1), Origin(field.origins[i]));
			++i;

		} else if (skip(i) || !current.text.empty()) {
			result.push_back(current);
			current = Field();
		}
	}

	if (!current.text.empty()) { result.push_back(current); }

	return result;
}

void expand_fields(Interpreter &shell, const Word &word, Words &result)
{
	Expansion expansion(shell, true, false);
	expansion.add(word);

	for (const Field &field : expansion.fields) {
		for (const Field &part : split(shell, field)) { expand_pathname(shell, part, result); }
	}
}

std::string expand_text(Interpreter &shell, const Word &word, bool assignment)
{
	Expansion expansion(shell, false, assignment);
	expansion.add(word);
	return remove_quotes(expansion.fields[0]);
}

std::string expand_pattern(Interpreter &shell, const Word &word)
{
	Expansion expansion(shell, false, false);
	expansion.add(word);
	return make_pattern(shell, expansion.fields[0]);
}

bool matches(const std::string &pattern, const std::string &text)
{
	return fnmatch(pattern.c_str(), text.c_str(), 0) == 0;
}

} // namespace px4_shell
