/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file programs.cpp
 *
 * The programs that PX4's scripts use, in the forms in which they use them. Everything else ends the script.
 */

#include "utilities.h"

#include <algorithm>
#include <bitset>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <dirent.h>
#include <fcntl.h>
#include <locale>
#include <sstream>
#include <sys/stat.h>
#include <unistd.h>

namespace px4_shell
{

namespace
{

using Flow = Interpreter::Flow;

class Lines
{
public:
	Lines(Interpreter &shell, int descriptor) : _shell(shell), _descriptor(descriptor) {}

	/** Leaves the rest of the file to the next command that reads it (XCU 1.11). */
	~Lines() { lseek(_descriptor, -off_t(_buffer.size()), SEEK_CUR); }

	/** Reads the next line. Returns false at the end of the file. */
	bool next()
	{
		size_t end = 0;

		while ((end = _buffer.find('\n')) == std::string::npos) {
			char data[4096];
			const ssize_t count = _shell.read(_descriptor, data, sizeof(data));

			if (count <= 0) { break; }

			_buffer.append(data, size_t(count));
		}

		text = _buffer.substr(0, end);
		newline = end != std::string::npos ? "\n" : "";
		_buffer.erase(0, text.size() + newline.size());
		return !text.empty() || !newline.empty();
	}

	std::string text;
	std::string newline;    ///< empty if the file ends without one

private:
	Interpreter &_shell;
	const int _descriptor;
	std::string _buffer;
};

/** Whether a program would read what it writes, and never end. */
bool is_output(Interpreter &shell, int descriptor)
{
	struct stat input {};
	struct stat output {};
	return fstat(descriptor, &input) == 0 && fstat(shell.descriptor(1), &output) == 0 && S_ISREG(input.st_mode)
	       && input.st_dev == output.st_dev && input.st_ino == output.st_ino && lseek(descriptor, 0, SEEK_CUR) < input.st_size;
}

/**
 * Calls a function for each file, or for standard input.
 *
 * @param failure  the exit status if a file cannot be read
 * @param copies   whether the function writes while it reads
 */
int for_each_file(Interpreter &shell, const Words &names, int failure, bool copies,
		  const std::function<void(int descriptor)> &function)
{
	int status = 0;

	for (const std::string &name : names.empty() ? Words{"-"} : names) {
		const bool is_input = name == "-";
		const File file(is_input ? shell.descriptor(0) : open(shell.path(name).c_str(), O_RDONLY | O_CLOEXEC), !is_input);

		if (!is_input && file.descriptor < 0) {
			status = shell.error(name + ": " + strerror(errno), failure);

		} else if (copies && is_output(shell, file.descriptor)) {
			status = shell.error(name + ": the input is also the output", failure);

		} else {
			function(file.descriptor);
		}
	}

	return status;
}

/**
 * A basic regular expression (XBD 9.3) of characters, . [ ] * ^ $ and \( \). The standard asks for the longest match. That
 * is the first one of a greedy search as long as no group is repeated. (std::regex does not match a$b in the text a$b.)
 */
class Expression
{
public:
	Expression(Interpreter &shell, const std::string &text) : _at_start(text[0] == '^')
	{
		bool can_repeat = false; // if not, an asterisk stands for itself

		for (size_t i = _at_start; i < text.size();) {
			std::bitset<256> characters;

			if (text[i] == '*' && can_repeat) {
				_elements.back().is_repeated = true;
				++i;

			} else if (text[i] == '$' && i + 1 == text.size()) {
				_at_end = true;
				++i;

			} else if (text.compare(i, 2, "\\(") == 0 && text[i + 2] != '^' && !has_open_group()) {
				_groups.push_back({_elements.size(), OPEN});
				can_repeat = false;
				i += 2;

			} else if (text.compare(i, 2, "\\)") == 0 && text[i + 2] != '*' && has_open_group()) {
				_groups.back().end = _elements.size();
				can_repeat = false;
				i += 2;

			} else if (_elements.size() < MAX_ELEMENTS && read_characters(text, i, characters)) {
				_elements.push_back({characters, false});
				can_repeat = true;

			} else {
				shell.unsupported("the expression " + text.substr(0, 100));
				return;
			}
		}

		if (has_open_group()) { shell.unsupported("the expression " + text); }
	}

	/** Finds the first match that starts at a position or after it. */
	bool search(const std::string &text, size_t position)
	{
		std::vector<bool> failed((_elements.size() + 1) * (text.size() + 1));
		_positions.assign(_elements.size() + 1, 0);

		for (; position <= text.size() && (position == 0 || !_at_start); ++position) {
			_positions[0] = position;

			if (match(text, 0, failed)) { return true; }
		}

		return false;
	}

	size_t start() const { return _positions.front(); }
	size_t end() const { return _positions.back(); }

	/** What a group has matched: 0 is all of the expression. */
	std::string group(const std::string &text, size_t number) const
	{
		const Group group = number == 0 ? Group{0, _elements.size()} : _groups[number - 1];
		return text.substr(_positions[group.first], _positions[group.end] - _positions[group.first]);
	}

	size_t groups() const { return _groups.size(); }

private:
	static constexpr size_t OPEN{std::string::npos};
	static constexpr size_t MAX_ELEMENTS{500}; // because match() calls itself for each

	struct Element {
		std::bitset<256> characters;    ///< any of them matches
		bool is_repeated;
	};

	/** The numbers of the first element and of the one after the last. */
	struct Group {
		size_t first;
		size_t end;
	};

	bool has_open_group() const { return !_groups.empty() && _groups.back().end == OPEN; }

	/** Reads what matches one character. Returns false if this class does not know it or the standard does not define it. */
	static bool read_characters(const std::string &text, size_t &i, std::bitset<256> &characters)
	{
		const char c = text[i++];

		if (c == '[') {
			const bool is_inverted = text[i] == '^';
			i += is_inverted;
			const size_t end = text.find(']', i + 1); // a bracket that comes first is one of the characters

			for (; i < end && end != std::string::npos; ++i) {
				if (text[i] == '[' && strchr(":.=", text[i + 1]) != nullptr) { return false; }

				const auto low = static_cast<unsigned char>(text[i]);
				i += text[i + 1] == '-' && i + 2 < end ? 2 : 0;
				const auto high = static_cast<unsigned char>(text[i]);

				if (low > high) { return false; }

				for (size_t character = low; character <= high; ++character) { characters.set(character); }
			}

			if (is_inverted) { characters.flip(); }

			++i;
			return end != std::string::npos;
		}

		if (c == '\\') {
			const char escaped = text[i]; // the null character at the end
			characters.set(static_cast<unsigned char>(escaped));
			++i;
			return escaped != '\0' && strchr("\\.*[]^$", escaped) != nullptr;
		}

		if (c == '.') {
			characters.set();

		} else {
			characters.set(static_cast<unsigned char>(c));
		}

		return c != '$' || text.compare(i, 2, "\\)") != 0; // maybe the end of the text, maybe a character
	}

	/** Matches the elements from this one on. `failed` keeps what is known to fail, so that the time stays short. */
	bool match(const std::string &text, size_t element, std::vector<bool> &failed)
	{
		const size_t start = _positions[element];

		if (element == _elements.size()) { return !_at_end || start == text.size(); }

		if (failed[element * (text.size() + 1) + start]) { return false; }

		const Element &current = _elements[element];
		size_t count = 0;

		while (start + count < text.size() && (count == 0 || current.is_repeated)
		       && current.characters[static_cast<unsigned char>(text[start + count])]) { ++count; }

		for (size_t shortest = current.is_repeated ? 0 : 1; count >= shortest; --count) {
			_positions[element + 1] = start + count;

			if (match(text, element + 1, failed)) { return true; }

			if (count == 0) { break; }
		}

		failed[element * (text.size() + 1) + start] = true;
		return false;
	}

	std::vector<Element> _elements;
	std::vector<Group> _groups;
	std::vector<size_t> _positions; ///< in the text, where each element starts and the last one ends
	const bool _at_start;
	bool _at_end{false};
};

/** The s command of sed. */
struct Substitution {
	Expression expression;
	std::string replacement;
	bool is_global;
	bool prints;
};

/** Reads the text up to a delimiter. A backslash in front of the delimiter makes it an ordinary character. */
bool read_delimited(const std::string &script, size_t &i, char delimiter, std::string &result)
{
	for (; i < script.size() && script[i] != delimiter; ++i) {
		if (script[i] == '\\' && i + 1 < script.size()) {
			++i;
			result += script[i] == delimiter ? "" : "\\";
		}

		result += script[i];
	}

	return i++ < script.size();
}

/** Reads the commands of a sed script. Returns fewer after one that is not known. */
std::vector<Substitution> parse_sed(Interpreter &shell, const std::string &script)
{
	std::vector<Substitution> result;

	for (size_t i = 0; (i = script.find_first_not_of(" \t\n;", i)) != std::string::npos;) {
		const char delimiter = script[i + 1];
		const size_t start = i;
		std::string expression;
		std::string replacement;
		i += 2;

		const bool is_complete = script[start] == 's' && strchr("\\\n", delimiter) == nullptr
					 && read_delimited(script, i, delimiter, expression) && !expression.empty()
					 && read_delimited(script, i, delimiter, replacement);
		const size_t end = std::min(script.find_first_of(" \t\n;", i), script.size());
		const std::string flags = is_complete ? script.substr(i, end - i) : "";
		result.push_back({Expression(shell, expression), replacement, flags.find('g') != std::string::npos,
				  flags.find('p') != std::string::npos});

		// After a backslash, a replacement has a character that is special without it, or the number of a group
		bool is_known = is_complete && flags.find_first_not_of("gp") == std::string::npos;

		for (size_t j = 0; (j = replacement.find('\\', j)) != std::string::npos; j += 2) {
			const char c = replacement[j + 1];
			is_known = is_known && (c == '\\' || c == '&' || (c > '0' && c <= '0' + int(result.back().expression.groups())));
		}

		if (!is_known) {
			shell.unsupported("sed " + script.substr(start));
			break;
		}

		i = end;
	}

	return result;
}

/** Replaces the matches in a line. Returns whether there was one. */
bool substitute(Substitution &command, std::string &line)
{
	std::string result;
	size_t position = 0;
	size_t last_end = std::string::npos;

	while (position <= line.size() && command.expression.search(line, position)) {
		const size_t start = command.expression.start();
		const size_t end = command.expression.end();
		result += line.substr(position, start - position);

		// There is no empty match directly after another one
		for (size_t i = start == end && start == last_end ? std::string::npos : 0; i < command.replacement.size(); ++i) {
			const char c = command.replacement[i];
			const char next = c == '\\' ? command.replacement[++i] : '\0';

			if (c == '&' || (next >= '1' && next <= '9')) {
				result += command.expression.group(line, c == '&' ? 0 : size_t(next - '0'));

			} else {
				result += c == '\\' ? next : c;
			}
		}

		position = last_end = end;

		if (start == end) { result += line.substr(position++, 1); }

		if (!command.is_global) { break; }
	}

	if (last_end != std::string::npos) { line = result + line.substr(std::min(position, line.size())); }

	return last_end != std::string::npos;
}

/** Numbers as awk reads and writes them. printf() and strtod() depend on the locale of the process, streams do not. */
double to_number(const std::string &text)
{
	std::istringstream stream(text);
	double value = 0.;
	stream.imbue(std::locale::classic());
	stream >> value;
	return value;
}

std::string to_text(double value)
{
	std::ostringstream stream;
	stream.imbue(std::locale::classic());

	if (std::fabs(value) < 1e15 && std::fabs(value - std::trunc(value)) <= 0.) {
		stream << static_cast<long long>(value);

	} else {
		stream << value;
	}

	return stream.str();
}

/** What awk calls $number in a line. */
std::string find_field(const std::string &line, const std::string &separator, unsigned number)
{
	if (number == 0) { return line; }

	const bool is_space = separator == " "; // stands for any white space, also in front of the first field
	const std::string separators = is_space ? " \t" : separator;
	size_t start = is_space ? line.find_first_not_of(separators) : 0;

	for (; number > 1 && start != std::string::npos; --number) {
		const size_t end = line.find_first_of(separators, start);
		start = end == std::string::npos ? end : is_space ? line.find_first_not_of(separators, end) : end + 1;
	}

	return start == std::string::npos ? "" : line.substr(start, line.find_first_of(separators, start) - start);
}

/** Reads a number from an argument of head, sleep and so on. Returns false and ends the script if it is something else. */
bool read_number(Interpreter &shell, const Words &words, const std::string &text, double &number, bool has_fraction = false)
{
	const auto points = std::count(text.begin(), text.end(), '.');

	if (text.empty() || text.find_first_not_of("0123456789.") != std::string::npos || points > (has_fraction ? 1 : 0)) {
		shell.unsupported(words[0] + " " + text);
		return false;
	}

	number = to_number(text);
	return true;
}

/** The expressions or scripts of grep and sed: the arguments of -e, or else the first operand. */
Words take_scripts(Options &options)
{
	if (options.has('e') || options.operands.empty()) { return options.arguments['e']; }

	const std::string first = options.operands[0];
	options.operands.erase(options.operands.begin());
	return {first};
}

/** Ends the script if a program does not have the number of operands for which it is made. */
bool has_operands(Interpreter &shell, const Words &words, const Options &options, size_t minimum, size_t maximum)
{
	if (options.valid && (options.operands.size() < minimum || options.operands.size() > maximum)) {
		shell.unsupported(words[0] + " with " + std::to_string(options.operands.size()) + " operands");
	}

	return shell.flow == Flow::Next;
}

/** Prints a field of each line, {print $2}, or the product of a variable and a number, BEGIN{print name * 2.5}. */
int run_awk(Interpreter &shell, const Words &words)
{
	const Options options(shell, words, "F:v:");

	if (!options.valid) { return 2; }

	const std::string program = options.operands.empty() ? "" : options.operands[0];
	const std::string separator = options.argument('F', " ");
	const std::string variable = options.argument('v', "");
	char name[64] {};
	char factor[64] {};
	unsigned number = 0;
	int end = 0;

	if (sscanf(program.c_str(), " { print $%5u } %n", &number, &end) == 1 && size_t(end) == program.size()
	    && separator.size() == 1 && isalnum(static_cast<unsigned char>(separator[0])) == 0) {
		return for_each_file(shell, Words(options.operands.begin() + 1, options.operands.end()), 2, true, [&](int descriptor) {
			Lines lines(shell, descriptor);

			while (lines.next()) { shell.print(find_field(lines.text, separator, number) + "\n"); }
		});
	}

	if (sscanf(program.c_str(), " BEGIN { print %63[A-Za-z_] * %63[0-9.] } %n", name, factor, &end) == 2
	    && size_t(end) == program.size() && variable.compare(0, strlen(name) + 1, std::string(name) + "=") == 0) {
		shell.print(to_text(to_number(variable.substr(strlen(name) + 1)) * to_number(factor)) + "\n");
		return 0;
	}

	return shell.unsupported("awk '" + program + "'");
}

int run_basename(Interpreter &shell, const Words &words)
{
	const Options options(shell, words, "");

	if (!has_operands(shell, words, options, 1, 2)) { return 2; }

	std::string name = options.operands[0];
	const std::string suffix = options.operands.size() > 1 ? options.operands[1] : "";

	while (name.size() > 1 && name.back() == '/') { name.pop_back(); }

	if (name != "/") { name.erase(0, name.rfind('/') + 1); }

	if (name.size() > suffix.size() && name.compare(name.size() - suffix.size(), suffix.size(), suffix) == 0) {
		name.erase(name.size() - suffix.size());
	}

	shell.print(name + "\n");
	return 0;
}

int run_cat(Interpreter &shell, const Words &words)
{
	const Options options(shell, words, "u");

	return for_each_file(shell, options.operands, 1, true, [&](int descriptor) {
		char data[4096];
		ssize_t count = 0;

		while (shell.flow == Flow::Next && (count = shell.read(descriptor, data, sizeof(data))) > 0) {
			shell.print(std::string(data, size_t(count)));
		}
	});
}

int run_cp(Interpreter &shell, const Words &words)
{
	const Options options(shell, words, "");

	if (!has_operands(shell, words, options, 2, 2)) { return 2; }

	const std::string source = shell.path(options.operands[0]);
	std::string target = shell.path(options.operands[1]);
	struct stat from {};
	struct stat to {};

	if (stat(target.c_str(), &to) == 0 && S_ISDIR(to.st_mode)) { target += source.substr(source.rfind('/') + 1).insert(0, "/"); }

	const File input(open(source.c_str(), O_RDONLY | O_CLOEXEC));

	if (input.descriptor < 0 || fstat(input.descriptor, &from) != 0 || S_ISDIR(from.st_mode)) {
		return shell.error("cp: cannot read " + options.operands[0], 1);
	}

	if (stat(target.c_str(), &to) == 0 && from.st_dev == to.st_dev && from.st_ino == to.st_ino) {
		return shell.error("cp: this is the same file: " + options.operands[0] + ", " + options.operands[1], 1);
	}

	const File output(open(target.c_str(), O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, from.st_mode & 0777));
	char data[4096];
	ssize_t count = output.descriptor < 0 ? -1 : 0;

	while (count >= 0 && (count = read(input.descriptor, data, sizeof(data))) > 0) {
		if (write(output.descriptor, data, size_t(count)) != count) { count = -1; }
	}

	return count == 0 ? 0 : shell.error("cp: " + options.operands[1] + ": " + strerror(errno), 1);
}

int run_env(Interpreter &shell, const Words &words)
{
	if (!has_operands(shell, words, Options(shell, words, ""), 0, 0)) { return 2; }

	for (const auto &variable : shell.environment.variables) {
		if (variable.second.is_set && variable.second.exported) {
			shell.print(variable.first + "=" + variable.second.value + "\n");
		}
	}

	return 0;
}

int run_grep(Interpreter &shell, const Words &words)
{
	Options options(shell, words, "ce:m:qv");
	std::vector<Expression> expressions;
	double maximum = 0;

	for (const std::string &text : take_scripts(options)) { expressions.emplace_back(shell, text); }

	if (!has_operands(shell, words, options, 0, 1)
	    || !read_number(shell, words, options.argument('m', "1000000000"), maximum)) { return 2; }

	if (expressions.empty()) { return shell.error("grep: missing expression"); }

	int count = 0;
	const bool prints_lines = !options.has('c') && !options.has('q');
	const int status = for_each_file(shell, options.operands, 2, prints_lines, [&](int descriptor) {
		Lines lines(shell, descriptor);

		while (count < maximum && !(options.has('q') && count > 0) && shell.flow == Flow::Next && lines.next()) {
			bool matches = false;

			for (Expression &expression : expressions) { matches = matches || expression.search(lines.text, 0); }

			if (matches != options.has('v')) {
				++count;

				if (prints_lines) { shell.print(lines.text + "\n"); }
			}
		}
	});

	if (options.has('c') && !options.has('q') && status == 0) { shell.print(std::to_string(count) + "\n"); }

	return status != 0 ? status : count == 0;
}

int run_head(Interpreter &shell, const Words &words)
{
	const Options options(shell, words, "n:");
	double count = 0;

	if (!has_operands(shell, words, options, 0, 1) || !read_number(shell, words, options.argument('n', "10"), count)) { return 2; }

	return for_each_file(shell, options.operands, 1, false, [&](int descriptor) {
		Lines lines(shell, descriptor);

		for (double i = 0; i < count && shell.flow == Flow::Next && lines.next(); ++i) { shell.print(lines.text + lines.newline); }
	});
}

int run_ls(Interpreter &shell, const Words &words)
{
	const Options options(shell, words, "");

	if (!has_operands(shell, words, options, 0, 1)) { return 2; }

	const std::string name = options.operands.empty() ? "." : options.operands[0];
	const std::string path = shell.path(name);
	struct stat status {};
	const bool exists = stat(path.c_str(), &status) == 0;
	const bool is_directory = exists && S_ISDIR(status.st_mode);
	DIR *const directory = is_directory ? opendir(path.c_str()) : nullptr;
	Words names;

	if (!exists || (is_directory && directory == nullptr)) { return shell.error("ls: " + name + ": " + strerror(errno)); }

	if (!is_directory) { names.push_back(name); }

	while (const dirent *const entry = is_directory ? readdir(directory) : nullptr) {
		if (entry->d_name[0] != '.') { names.emplace_back(entry->d_name); }
	}

	if (is_directory) { closedir(directory); }

	std::sort(names.begin(), names.end());

	for (const std::string &entry : names) { shell.print(entry + "\n"); }

	return 0;
}

int run_sed(Interpreter &shell, const Words &words)
{
	Options options(shell, words, "e:n");
	std::string script;

	for (const std::string &text : take_scripts(options)) { script += text + "\n"; }

	std::vector<Substitution> commands = parse_sed(shell, script);

	if (shell.flow != Flow::Next) { return 2; }

	return for_each_file(shell, options.operands, 2, true, [&](int descriptor) {
		Lines lines(shell, descriptor);

		while (shell.flow == Flow::Next && lines.next()) {
			for (Substitution &command : commands) {
				if (substitute(command, lines.text) && command.prints) { shell.print(lines.text + lines.newline); }
			}

			if (!options.has('n')) { shell.print(lines.text + lines.newline); }
		}
	});
}

int run_sleep(Interpreter &shell, const Words &words)
{
	const Options options(shell, words, "");
	double seconds = 0.;

	if (!has_operands(shell, words, options, 1, 1) || !read_number(shell, words, options.operands[0], seconds, true)) {
		return 2;
	}

	shell.sleep(seconds);
	return 0;
}

/** Sorts version numbers. */
int run_sort(Interpreter &shell, const Words &words)
{
	const Options options(shell, words, "V");
	std::vector<std::pair<std::vector<double>, std::string>> lines; // the numbers, and the text for those that are equal

	if (options.valid && !options.has('V')) { return shell.unsupported("sort without -V"); }

	const int status = for_each_file(shell, options.operands, 2, false, [&](int descriptor) {
		Lines line(shell, descriptor);

		while (line.next() && shell.flow == Flow::Next) {
			lines.push_back({{}, line.text});

			for (size_t start = 0, end = 0; end != std::string::npos; start = end + 1) {
				double number = 0;
				end = line.text.find('.', start);
				read_number(shell, words, line.text.substr(start, end - start), number);
				lines.back().first.push_back(number);
			}
		}
	});

	std::sort(lines.begin(), lines.end());

	for (size_t i = 0; i < lines.size() && status == 0; ++i) { shell.print(lines[i].second + "\n"); }

	return status;
}

int run_tr(Interpreter &shell, const Words &words)
{
	const Options options(shell, words, "d");

	if (!has_operands(shell, words, options, 1, 1)) { return 2; }

	const std::string &characters = options.operands[0];

	// Without ranges, classes and escape sequences, the operand is a list of characters
	if (!options.has('d') || characters.find_first_of("-[\\") != std::string::npos) { return shell.unsupported("tr " + characters); }

	return for_each_file(shell, {}, 1, true, [&](int descriptor) {
		char data[4096];
		ssize_t count = 0;

		while (shell.flow == Flow::Next && (count = shell.read(descriptor, data, sizeof(data))) > 0) {
			char *const end = std::remove_if(data, data + count, [&](char c) { return characters.find(c) != std::string::npos; });
			shell.print(std::string(data, end));
		}
	});
}

} // namespace

Utility find_program_utility(const std::string &name)
{
	static const std::map<std::string, Utility> programs{
		{"awk", run_awk}, {"basename", run_basename}, {"cat", run_cat}, {"cp", run_cp}, {"env", run_env}, {"grep", run_grep},
		{"head", run_head}, {"ls", run_ls}, {"sed", run_sed}, {"sleep", run_sleep}, {"sort", run_sort}, {"tr", run_tr},
	};

	const auto program = programs.find(name);
	return program == programs.end() ? nullptr : program->second;
}

} // namespace px4_shell
