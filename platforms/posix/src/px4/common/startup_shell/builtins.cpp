/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file builtins.cpp
 *
 * Built-in commands. Where the standard leaves a choice, they do what they do in dash.
 */

#include "expansion.h"
#include "utilities.h"

#include <algorithm>
#include <cerrno>
#include <cstdarg>
#include <cstdlib>
#include <cstring>
#include <sys/stat.h>
#include <unistd.h>

namespace px4_shell
{

namespace
{

using Flow = Interpreter::Flow;

/** Text that a shell reads back as one word. */
std::string quote(const std::string &text)
{
	std::string result = "'";

	for (const char c : text) { result += c == '\'' ? "'\"'\"'" : std::string(1, c); }

	return result + "'";
}

/** The number in an operand of break, exit and so on, or another one if there is no operand. */
bool read_count(Interpreter &shell, const Words &words, int &count)
{
	int64_t value = count;

	if (words.size() > 1 && (words[1].find_first_not_of("0123456789") != std::string::npos
				 || !parse_integer(words[1], 10, value) || value > INT32_MAX)) {
		shell.fatal(words[0] + ": " + words[1] + " is not a number");
		return false;
	}

	count = int(value);
	return true;
}

int run_true(Interpreter &, const Words &) { return 0; }
int run_false(Interpreter &, const Words &) { return 1; }

int run_dot(Interpreter &shell, const Words &words)
{
	const Options options(shell, words, "");

	if (!options.valid || options.operands.empty()) { return 0; }

	const std::string &name = options.operands[0];
	const bool is_path = name.find('/') != std::string::npos;
	const std::string path = is_path ? shell.path(name) : shell.find_in_path(name, R_OK);
	int status = 0;

	if (path.empty()) { return shell.fatal(name + ": not found"); }

	if (!shell.run_file(path, name, status)) { return shell.fatal("cannot open " + name + ": " + strerror(errno)); }

	if (shell.flow == Flow::Return) { shell.flow = Flow::Next; }

	return status;
}

int run_alias(Interpreter &shell, const Words &words)
{
	Aliases &aliases = shell.environment.aliases;
	int status = 0;

	if (words.size() == 1) {
		for (const auto &alias : aliases) { shell.print(alias.first + "=" + quote(alias.second) + "\n"); }
	}

	for (size_t i = 1; i < words.size(); ++i) {
		const size_t equals = words[i].find('=', 1);
		const std::string name = words[i].substr(0, equals);

		if (equals != std::string::npos) {
			aliases[name] = words[i].substr(equals + 1);

		} else if (aliases.find(name) != aliases.end()) {
			shell.print(name + "=" + quote(aliases[name]) + "\n");

		} else {
			status = shell.error("alias: " + name + " not found", 1);
		}
	}

	return status;
}

/** break and continue */
int run_break(Interpreter &shell, const Words &words)
{
	int levels = 1;

	if (!read_count(shell, words, levels)) { return 2; }

	if (levels == 0) { return shell.fatal(words[0] + ": 0 loops"); }

	shell.levels = std::min(levels, shell.environment.loops);

	if (shell.levels > 0) { shell.flow = words[0] == "break" ? Flow::Break : Flow::Continue; }

	return 0;
}

/** Takes "." and ".." out of an absolute path by its text, as "cd -L" does. */
std::string normalize(const std::string &path)
{
	// Two slashes at the start can have a meaning of their own (XBD 4.16): //server is a computer for Windows
	const bool has_two = path.compare(0, 2, "//") == 0 && path.compare(2, 1, "/") != 0;
	const size_t root = has_two ? 2 : path.find('/') + 1; // after "/" or, on Windows, "C:/"
	std::string result = path.substr(0, root);

	for (size_t start = root, end = 0; start < path.size(); start = end + 1) {
		end = std::min(path.find('/', start), path.size());
		const std::string name = path.substr(start, end - start);

		if (name == "..") {
			result.erase(std::max(root, result.rfind('/')));

		} else if (!name.empty() && name != ".") {
			result += (result.size() > root ? "/" : "") + name;
		}
	}

	return result;
}

/** Changes the working directory of the shell. The one of the process stays, because all of PX4 uses it. */
int run_cd(Interpreter &shell, const Words &words)
{
	const Options options(shell, words, "L");
	Environment &environment = shell.environment;
	const std::string operand = options.operands.empty() ? "" : options.operands[0];
	const bool goes_back = operand == "-";
	std::string target = goes_back ? "" : operand;
	std::string list;

	if (options.operands.empty() || goes_back) { shell.get(goes_back ? "OLDPWD" : "HOME", target); }

	if (shell.get("CDPATH", list) && !list.empty()) { return shell.unsupported("CDPATH"); }

	const std::string directory = normalize(is_absolute(target) ? target : join_path(environment.directory, target));

	if (access(join_path(directory, ".").c_str(), X_OK) != 0) { return shell.error("cd: cannot change to " + target); }

	environment.variables["OLDPWD"] = {environment.directory, true, true};
	environment.variables["PWD"] = {directory, true, true};
	environment.directory = directory;
	environment.directory_changed = true;

	if (goes_back) { shell.print(directory + "\n"); }

	return 0;
}

int run_pwd(Interpreter &shell, const Words &words)
{
	if (Options(shell, words, "L").valid) { shell.print(shell.environment.directory + "\n"); }

	return 0;
}

bool is_octal(char c) { return c >= '0' && c <= '7'; }

/** Adds what the escape sequence at `i` stands for, and moves `i` to the last character of it. */
void add_escape(const std::string &text, size_t &i, size_t maximum_digits, std::string &result)
{
	static const std::string letters = "abefnrtv\\"; // \e is not in the standard, but in dash
	const char next = i + 1 < text.size() ? text[i + 1] : '\0';
	const size_t letter = letters.find(next);

	if (next != '\0' && letter != std::string::npos) {
		result += "\a\b\033\f\n\r\t\v\\"[letter];
		++i;

	} else if (is_octal(next)) {
		int value = 0;

		for (size_t digits = 0; digits < maximum_digits && i + 1 < text.size() && is_octal(text[i + 1]); ++digits) {
			value = value * 8 + (text[++i] - '0');
		}

		result += char(value);

	} else {
		result += '\\';
	}
}

/** Adds an argument of echo or of printf's %b. Returns false if \c in it ends the output. */
bool add_escaped(const std::string &text, std::string &result)
{
	for (size_t i = 0; i < text.size(); ++i) {
		if (text.compare(i, 2, "\\c") == 0) { return false; }

		if (text[i] == '\\') {
			add_escape(text, i, text.compare(i, 2, "\\0") == 0 ? 4 : 3, result); // a zero can come before 3 digits

		} else {
			result += text[i];
		}
	}

	return true;
}

int run_echo(Interpreter &shell, const Words &words)
{
	const bool has_newline = words.size() == 1 || words[1] != "-n";
	std::string text;
	bool goes_on = true;

	for (size_t i = has_newline ? 1 : 2; i < words.size() && goes_on; ++i) {
		goes_on = add_escaped(words[i], text);

		if (goes_on && i + 1 < words.size()) { text += ' '; }
	}

	shell.print(goes_on && has_newline ? text + "\n" : text);
	return 0;
}

class Printf
{
public:
	Printf(Interpreter &shell, const Words &operands) : _shell(shell), _operands(operands) {}

	int run()
	{
		const std::string &format = _operands[0];
		size_t first = 0;

		// The format is used again as long as there are arguments for it
		do {
			first = _next;

			for (size_t i = 0; i < format.size() && _goes_on; ++i) {
				if (format[i] == '\\') {
					add_escape(format, i, 3, _output);

				} else if (format[i] == '%') {
					convert(format, ++i);

				} else {
					_output += format[i];
				}
			}
		} while (_goes_on && _next > first && _next < _operands.size());

		_shell.print(_output);
		return _status;
	}

private:
	std::string argument() { return _next < _operands.size() ? _operands[_next++] : ""; }

	/** Reads an argument with strtoll(), strtoull() or strtod(). */
	template <typename Number>
	Number number(Number(*read)(const char *text, char **end))
	{
		const std::string text = argument();

		// 'a is the code of a
		if (text[0] == '\'' || text[0] == '"') { return Number(static_cast<unsigned char>(text[1])); }

		char *end = nullptr;
		errno = 0;
		const Number value = read(text.c_str(), &end);

		if (*end != '\0' || errno == ERANGE) { _status = _shell.error("printf: " + text + " is not a number", 1); }

		return value;
	}

	static long long read_signed(const char *text, char **end) { return strtoll(text, end, 0); }
	static unsigned long long read_unsigned(const char *text, char **end) { return strtoull(text, end, 0); }

	/** Adds a value in the format of a conversion, such as "%5d". */
	template <typename Value>
	void add(const std::string &conversion, Value value)
	{
		std::vector<char> buffer(size_t(std::max(snprintf(nullptr, 0, conversion.c_str(), value), 0)) + 1);
		snprintf(buffer.data(), buffer.size(), conversion.c_str(), value);
		_output.append(buffer.data(), buffer.size() - 1);
	}

	/** Moves characters of the format to a conversion. */
	static void move(const std::string &format, size_t &i, const char *characters, std::string &conversion)
	{
		while (i < format.size() && strchr(characters, format[i]) != nullptr) { conversion += format[i++]; }
	}

	/** Reads a field width or precision. A * stands for the next argument, a negative precision for none. */
	void read_size(const std::string &format, size_t &i, std::string &conversion)
	{
		if (format[i] == '*') {
			const long long size = number(read_signed);
			const bool is_none = size < 0 && conversion.back() == '.';
			conversion = is_none ? conversion.substr(0, conversion.size() - 1) : conversion + std::to_string(size);
			++i;
		}

		move(format, i, "0123456789", conversion);
	}

	/** Runs the conversion that starts after a % sign, and moves `i` to its end. */
	void convert(const std::string &format, size_t &i)
	{
		std::string conversion = "%";
		move(format, i, "#-+ 0", conversion);
		read_size(format, i, conversion);

		if (format[i] == '.') {
			conversion += format[i++];
			read_size(format, i, conversion);
		}

		const char type = format[i];
		std::string text;

		if (type == '%') {
			_output += type;

		} else if (type == 'd' || type == 'i') {
			add(conversion + "ll" + type, number(read_signed));

		} else if (type != '\0' && strchr("ouxX", type) != nullptr) {
			add(conversion + "ll" + type, number(read_unsigned));

		} else if (type != '\0' && strchr("aAeEfFgG", type) != nullptr) {
			add(conversion + type, number(strtod));

		} else if (type == 'c') {
			add(conversion + type, int(argument()[0]));

		} else if (type == 's' || type == 'b') {
			const std::string value = argument();
			_goes_on = type == 's' || add_escaped(value, text);
			text = type == 's' ? value : text;

			// \0 can add a null character, so printf() formats another text of the same size
			const size_t start = _output.size();
			add(conversion + "s", std::string(text.size(), 'X').c_str());
			const size_t first = std::min(_output.find('X', start), _output.size());
			const size_t size = size_t(std::count(_output.begin() + std::ptrdiff_t(first), _output.end(), 'X'));
			_output.replace(first, size, text, 0, size);

		} else {
			_status = _shell.error("printf: " + format + ": unknown conversion");
			_goes_on = false;
		}
	}

	Interpreter &_shell;
	const Words &_operands;
	size_t _next{1};
	std::string _output;
	bool _goes_on{true};
	int _status{0};
};

int run_printf(Interpreter &shell, const Words &words)
{
	const Options options(shell, words, "");

	if (!options.valid) { return 2; }

	return options.operands.empty() ? shell.error("printf: missing format") : Printf(shell, options.operands).run();
}

int run_eval(Interpreter &shell, const Words &words)
{
	std::string text;

	for (size_t i = 1; i < words.size(); ++i) { text += (i > 1 ? " " : "") + words[i]; }

	return shell.run_text(text);
}

/** exit and return */
int run_exit(Interpreter &shell, const Words &words)
{
	if (!read_count(shell, words, shell.environment.status)) { return 2; }

	shell.flow = words[0] == "exit" ? Flow::Exit : Flow::Return;
	return shell.environment.status;
}

int run_export(Interpreter &shell, const Words &words)
{
	const Options options(shell, words, "p");

	if (options.valid && options.operands.empty()) {
		for (const auto &variable : shell.environment.variables) {
			if (variable.second.exported) {
				shell.print("export " + variable.first
					    + (variable.second.is_set ? "=" + quote(variable.second.value) : "") + "\n");
			}
		}
	}

	for (const std::string &operand : options.operands) {
		const size_t equals = operand.find('=');
		const std::string name = operand.substr(0, equals);

		if (!is_name(name)) { return shell.fatal("export: " + name + " cannot be the name of a variable"); }

		if (equals != std::string::npos) { shell.assign(name, operand.substr(equals + 1)); }

		shell.environment.variables[name].exported = true;
	}

	return 0;
}

int run_unset(Interpreter &shell, const Words &words)
{
	const Options options(shell, words, "fv");

	for (const std::string &name : options.operands) {
		if (options.has('f')) {
			shell.environment.functions.erase(name);

		} else if (!is_name(name)) {
			return shell.fatal("unset: " + name + " cannot be the name of a variable");

		} else {
			shell.environment.variables.erase(name);
		}
	}

	return 0;
}

int run_shift(Interpreter &shell, const Words &words)
{
	Words &parameters = shell.environment.parameters;
	int count = 1;

	if (!read_count(shell, words, count)) { return 2; }

	if (size_t(count) > parameters.size()) { return shell.fatal("shift: there are not that many parameters"); }

	parameters.erase(parameters.begin(), parameters.begin() + count);
	return 0;
}

int run_set(Interpreter &shell, const Words &words)
{
	static const std::string known = "uaxfe"; // in the order of $-
	static const std::map<std::string, std::string> names{
		{"allexport", "a"}, {"errexit", "e"}, {"noglob", "f"}, {"nounset", "u"}, {"xtrace", "x"}
	};

	Environment &environment = shell.environment;
	size_t i = 1;

	if (words.size() == 1) {
		for (const auto &variable : environment.variables) {
			if (variable.second.is_set) { shell.print(variable.first + "=" + quote(variable.second.value) + "\n"); }
		}
	}

	for (; i < words.size() && (words[i][0] == '-' || words[i][0] == '+'); ++i) {
		if (words[i] == "--") {
			environment.parameters.assign(words.begin() + std::ptrdiff_t(i) + 1, words.end());
			return 0;
		}

		const bool is_on = words[i][0] == '-';
		std::string letters = words[i].substr(1);

		if (letters == "o" && i + 1 < words.size() && names.count(words[i + 1]) > 0) { letters = names.at(words[++i]); }

		if (letters.empty() || letters.find_first_not_of(known) != std::string::npos) {
			return shell.unsupported("set " + words[i]);
		}

		std::string options;

		for (const char letter : known) {
			if (letters.find(letter) != std::string::npos ? is_on : shell.option(letter)) { options += letter; }
		}

		environment.options = options;
	}

	if (i < words.size()) { environment.parameters.assign(words.begin() + std::ptrdiff_t(i), words.end()); }

	return 0;
}

int run_read(Interpreter &shell, const Words &words)
{
	const Options options(shell, words, "r");

	if (!options.valid) { return 2; }

	for (const std::string &name : options.operands) {
		if (!is_name(name)) { return shell.error("read: " + name + " cannot be the name of a variable"); }
	}

	if (options.operands.empty()) { return shell.error("read: missing name"); }

	Field line;
	bool is_escaped = false;
	int status = 1; // no newline before the end of the file
	char c = '\0';

	// One character at a time, because the rest is for the commands that read next
	for (bool is_first = true; shell.read(shell.descriptor(0), &c, 1, is_first) == 1; is_first = false) {
		if (is_escaped) {
			is_escaped = false;

			if (c != '\n') { line.add(std::string(1, c), Quoted); }

		} else if (c == '\\' && !options.has('r')) {
			is_escaped = true;

		} else if (c == '\n') {
			status = 0;
			break;

		} else if (c != '\0') {
			line.add(std::string(1, c), Result);
		}
	}

	const std::vector<Field> fields = split(shell, line, options.operands.size());

	for (size_t i = 0; i < options.operands.size(); ++i) {
		shell.assign(options.operands[i], i < fields.size() ? fields[i].text : "");
	}

	return status;
}

/** test and [. The standard defines up to 4 arguments by their number. With more, this is the grammar of other shells. */
class Test
{
public:
	Test(Interpreter &shell, const Words &arguments) : _shell(shell), _arguments(arguments) {}

	int run()
	{
		const size_t count = _arguments.size();
		bool result = false;

		if (count == 3 && _arguments[0] == "(" && _arguments[2] == ")" && !is_binary(1)) {
			result = !_arguments[1].empty();

		} else if (count > 0) {
			result = either();

			if (_next < count) { fail("unexpected " + _arguments[_next]); }
		}

		return _failed ? 2 : !result;
	}

private:
	size_t rest() const { return _arguments.size() - _next; }

	bool is_binary(size_t i) const
	{
		static const Words operators{"=", "!=", "<", ">", "-eq", "-ne", "-gt", "-ge", "-lt", "-le", "-nt", "-ot", "-ef"};
		return std::count(operators.begin(), operators.end(), _arguments[i]) > 0;
	}

	bool accept(const char *text)
	{
		const bool found = rest() > 0 && _arguments[_next] == text;
		_next += found;
		return found;
	}

	bool fail(const std::string &message)
	{
		if (!_failed) { _shell.error("test: " + message); }

		_failed = true;
		_next = _arguments.size();
		return false;
	}

	bool either()
	{
		bool result = both();

		while (accept("-o")) { result = both() || result; }

		return result;
	}

	bool both()
	{
		bool result = negation();

		while (accept("-a")) { result = negation() && result; }

		return result;
	}

	bool negation()
	{
		const bool is_operand = rest() < 2 || (_arguments.size() == 3 && is_binary(1));
		return !is_operand && accept("!") ? !negation() : primary();
	}

	bool primary()
	{
		if (rest() == 0) { return fail("missing argument"); }

		const std::string &first = _arguments[_next++];

		if (rest() > 1 && is_binary(_next)) {
			_next += 2;
			return compare(first, _arguments[_next - 2], _arguments[_next - 1]);
		}

		if (first == "(" && rest() > 0) {
			const bool result = either();
			return accept(")") ? result : fail("missing )");
		}

		if (rest() > 0 && first.size() == 2 && first[0] == '-' && strchr("bcdefgGhkLnOprsStuwxz", first[1]) != nullptr) {
			return check(first[1], _arguments[_next++]);
		}

		return !first.empty();
	}

	int64_t number(const std::string &text)
	{
		int64_t value = 0;

		if (!parse_integer(text, 10, value)) { fail(text + " is not a number"); }

		return value;
	}

	/** Operators with one operand. */
	bool check(char operation, const std::string &operand)
	{
		static const std::map<char, int> modes{{'r', R_OK}, {'w', W_OK}, {'x', X_OK}};
		static const std::map<char, mode_t> types{
			{'b', S_IFBLK}, {'c', S_IFCHR}, {'d', S_IFDIR}, {'f', S_IFREG}, {'h', S_IFLNK}, {'L', S_IFLNK}, {'p', S_IFIFO},
			{'S', S_IFSOCK}
		};
		const std::string path = _shell.path(operand);
		const auto type = types.find(operation);
		struct stat status {};

		if (operation == 'n' || operation == 'z') { return operand.empty() == (operation == 'z'); }

		if (operation == 't') { return isatty(_shell.descriptor(int(number(operand)))) != 0; }

		if (modes.count(operation) > 0) { return access(path.c_str(), modes.at(operation)) == 0; }

		if (strchr("GOk", operation) != nullptr) { _shell.unsupported(std::string("test -") + operation); }

		const bool is_link = operation == 'h' || operation == 'L';

		if ((is_link ? lstat(path.c_str(), &status) : stat(path.c_str(), &status)) != 0) { return false; }

		if (type != types.end()) { return (status.st_mode & S_IFMT) == type->second; }

		if (operation == 'g' || operation == 'u') { return (status.st_mode & (operation == 'g' ? S_ISGID : S_ISUID)) != 0; }

		return operation == 'e' || status.st_size > 0;
	}

	/** Operators with two operands. */
	bool compare(const std::string &left, const std::string &operation, const std::string &right)
	{
		int order = left.compare(right);

		if (operation == "-nt" || operation == "-ot" || operation == "-ef") { _shell.unsupported("test " + operation); }

		if (operation[0] == '-' && _shell.flow == Flow::Next) {
			const int64_t a = number(left);
			const int64_t b = number(right);
			order = a < b ? -1 : a > b;
		}

		return operation == "=" || operation == "-eq" ? order == 0
		       : operation == "!=" || operation == "-ne" ? order != 0
		       : operation == "<" || operation == "-lt" ? order < 0
		       : operation == ">" || operation == "-gt" ? order > 0
		       : operation == "-le" ? order <= 0
		       : order >= 0;
	}

	Interpreter &_shell;
	const Words _arguments;
	size_t _next{0};
	bool _failed{false};
};

int run_test(Interpreter &shell, const Words &words)
{
	Words arguments(words.begin() + 1, words.end());

	if (words[0] == "[") {
		if (arguments.empty() || arguments.back() != "]") { return shell.error("[: missing ]"); }

		arguments.pop_back();
	}

	return Test(shell, arguments).run();
}

int run_wait(Interpreter &shell, const Words &words)
{
	if (words.size() > 1) { return shell.unsupported("wait with an operand"); }

	shell.wait_for_background();
	return 0;
}

} // namespace

Options::Options(Interpreter &shell, const Words &words, const std::string &known)
{
	size_t i = 1;

	for (; i < words.size() && words[i].size() > 1 && words[i][0] == '-'; ++i) {
		if (words[i] == "--") {
			++i;
			break;
		}

		for (size_t position = 1; position < words[i].size(); ++position) {
			const char option = words[i][position];
			const size_t found = known.find(option);
			const bool has_argument = found != std::string::npos && known.compare(found + 1, 1, ":") == 0;
			std::string argument = has_argument ? words[i].substr(position + 1) : "";
			const bool takes_next = has_argument && argument.empty();

			if (option == ':' || found == std::string::npos || (takes_next && i + 1 == words.size())) {
				shell.unsupported(words[0] + " " + words[i]);
				valid = false;
				return;
			}

			if (takes_next) { argument = words[++i]; }

			arguments[option].push_back(argument);

			if (has_argument) { break; }
		}
	}

	operands.assign(words.begin() + std::ptrdiff_t(i), words.end());
}

Utility find_utility(const std::string &name)
{
	static const std::map<std::string, Utility> utilities{
		{".", run_dot}, {":", run_true}, {"[", run_test}, {"alias", run_alias}, {"break", run_break}, {"cd", run_cd},
		{"continue", run_break}, {"echo", run_echo}, {"eval", run_eval}, {"exit", run_exit}, {"export", run_export},
		{"false", run_false}, {"printf", run_printf}, {"pwd", run_pwd}, {"read", run_read}, {"return", run_exit},
		{"set", run_set}, {"shift", run_shift}, {"test", run_test}, {"true", run_true}, {"unset", run_unset}, {"wait", run_wait},
	};

	const auto utility = utilities.find(name);
	return utility == utilities.end() ? find_program_utility(name) : utility->second;
}

bool is_special_utility(const std::string &name)
{
	static const Words names{
		".", ":", "break", "continue", "eval", "exec", "exit", "export", "readonly", "return", "set", "shift", "times", "trap",
		"unset"
	};

	return std::count(names.begin(), names.end(), name) > 0;
}

bool is_standard_utility(const std::string &name)
{
	// XCU 2.15 and 3 without the names in find_utility() and without development tools. logger is a command of PX4.
	// local is not in the standard, but in every shell
	static const std::string names =
		" exec readonly times trap local "
		"at batch bc bg cal chgrp chmod chown cksum cmp comm command compress crontab csplit cut date dd df diff dirname "
		"du ed ex expand expr fc fg file find fold fuser getconf getopts getent hash iconv id ipcrm ipcs jobs join kill "
		"link ln locale localedef logname lp m4 mailx man mesg mkdir mkfifo more mv newgrp nice nl nohup od paste patch "
		"pathchk pax pr ps readlink realpath renice rm rmdir sh split stty tabs tail talk tee time timeout touch tput "
		"tsort tty type ulimit umask unalias uname uncompress unexpand uniq unlink uudecode uuencode vi wc who write "
		"xargs zcat ";

	return names.find(" " + name + " ") != std::string::npos;
}

} // namespace px4_shell
