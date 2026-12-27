/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file interpreter.cpp
 */

#include "interpreter.h"
#include "expansion.h"
#include "utilities.h"

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <climits>
#include <csignal>
#include <cstring>
#include <ctime>
#include <fcntl.h>
#include <poll.h>
#include <spawn.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <thread>
#include <unistd.h>
#include <utility>

#ifdef __APPLE__
#include <TargetConditionals.h>
#endif

namespace px4_shell
{

namespace
{

constexpr int MAX_DEPTH{200}; // of commands in each other. A function that calls itself uses two or more levels

constexpr int CANNOT_WRITE{128 + 13}; // the exit status of a command that SIGPIPE has ended

bool write_all(int descriptor, const std::string &text)
{
	size_t written = 0;

	while (written < text.size()) {
		const ssize_t count = write(descriptor, text.data() + written, text.size() - written);

		if (count >= 0) {
			written += size_t(count);

		} else if (errno != EINTR) {
			return false;
		}
	}

	return true;
}

void *run_function(void *argument)
{
	const std::unique_ptr<std::function<void()>> function(static_cast<std::function<void()> *>(argument));
	(*function)();
	return nullptr;
}

/** An array of strings for posix_spawn(). */
std::vector<char *> make_array(const Words &texts)
{
	std::vector<char *> result;

	for (const std::string &text : texts) { result.push_back(const_cast<char *>(text.c_str())); }

	result.push_back(nullptr);
	return result;
}

/** pipe2() with O_CLOEXEC */
bool make_pipe(int (&descriptors)[2])
{
#ifdef __APPLE__ // does not have it
	return pipe(descriptors) == 0 && fcntl(descriptors[0], F_SETFD, FD_CLOEXEC) == 0
	       && fcntl(descriptors[1], F_SETFD, FD_CLOEXEC) == 0;
#else
	return pipe2(descriptors, O_CLOEXEC) == 0;
#endif
}

} // namespace

bool is_absolute(const std::string &path, bool windows)
{
	return path[0] == '/' || (windows && (path[0] == '\\' || (path.size() > 1 && path[1] == ':')));
}

std::string join_path(const std::string &directory, const std::string &name)
{
	return directory + (directory.back() == '/' ? "" : "/") + name;
}

Words split_path(const std::string &list, bool windows)
{
	Words result(1);

	for (size_t i = 0; i < list.size(); ++i) {
		const bool is_drive = windows && result.back().size() == 1 && (list.compare(i, 2, ":/") == 0 || list.compare(i, 2, ":\\") == 0);

		if ((list[i] == ':' && !is_drive) || (list[i] == ';' && windows)) {
			result.emplace_back();

		} else {
			result.back() += list[i];
		}
	}

	return result;
}

std::string native_path(const std::string &list, bool windows)
{
	std::string result;

	for (const std::string &directory : split_path(list, windows)) { result += directory + (windows ? ";" : ":"); }

	return result.substr(0, result.size() - 1);
}

std::string script_text(std::string text, bool windows)
{
	for (size_t end = 0; windows && (end = text.find("\r\n", end)) != std::string::npos;) { text.erase(end, 1); }

	return text;
}

File::~File()
{
	if (_owned && descriptor >= 0) { close(descriptor); }
}

bool Thread::start(std::function<void()> function)
{
	auto *const argument = new std::function<void()>(std::move(function));
	_started = pthread_create(&_thread, nullptr, run_function, argument) == 0;

	if (!_started) { delete argument; }

	return _started;
}

void Thread::join()
{
	const std::lock_guard<std::mutex> lock(_mutex);

	if (_started) { pthread_join(_thread, nullptr); }

	_started = false;
}

Session::~Session()
{
	std::unique_lock<std::mutex> lock(_mutex);

	while (!_threads.empty()) {
		const std::shared_ptr<Thread> thread = std::move(_threads.back());
		_threads.pop_back();
		lock.unlock(); // the thread can keep another one
		thread->join();
		lock.lock();
	}
}

void Session::keep(std::shared_ptr<Thread> thread)
{
	const std::lock_guard<std::mutex> lock(_mutex);
	_threads.push_back(std::move(thread));
}

bool Interpreter::run_file(const std::string &path, const std::string &name, int &status)
{
	const File file(open(path.c_str(), O_RDONLY | O_CLOEXEC));
	std::string text;
	char buffer[4096];
	ssize_t count = 0;

	if (file.descriptor < 0) { return false; }

	while ((count = ::read(file.descriptor, buffer, sizeof(buffer))) > 0) { text.append(buffer, size_t(count)); }

	if (count < 0) { return false; }

	// A condition around the command that reads the file does not apply to the commands in it, as in dash
	std::string former_file = std::exchange(_file, name);
	const int former_line = std::exchange(_line, 1);
	const int former_tested = std::exchange(_tested, 0);
	status = run_text(script_text(std::move(text)));
	_file = former_file;
	_line = former_line;
	_tested = former_tested;
	return true;
}

int Interpreter::run_text(const std::string &text)
{
	Parser parser(text, environment.aliases, _line);
	int status = 0;

	while (flow == Flow::Next) {
		const CommandPointer command = parser.next_command();

		if (const Problem *const problem = parser.problem()) {
			_line = problem->line;
			return problem->unsupported ? unsupported(problem->message) : fatal(problem->message);
		}

		if (!command) { break; }

		status = execute(*command);
	}

	return status;
}

int Interpreter::execute(const Command &command)
{
	const Nesting nesting(_depth);

	if (_depth > MAX_DEPTH) { return unsupported("more than " + std::to_string(MAX_DEPTH) + " commands in each other"); }

	if (!goes_on()) { return environment.status; }

	_line = command.line;
	const bool is_simple = command.type == Command::Type::Simple; // redirects after the expansion of its words
	const Files files = command.redirections.empty() ? Files() : environment.files;
	int status = 2;
	bool can_end_shell = true; // with set -e. Most compound commands leave that to the commands in them

	if (is_simple || redirect(command.redirections)) {
		status = dispatch(command);
		can_end_shell = is_simple || command.type == Command::Type::Pipeline || command.type == Command::Type::Subshell;
	}

	if (!command.redirections.empty()) { environment.files = files; }

	// Commands that return or exit have set the status
	if (flow != Flow::Return && flow != Flow::Exit) { environment.status = status; }

	if (can_end_shell && environment.status != 0 && option('e') && _tested == 0) { flow = Flow::Exit; }

	return environment.status;
}

/** Whether the next command can run. The script can have to end while it waits for something. */
bool Interpreter::goes_on()
{
	if (_session.has_to_end()) {
		flow = Flow::Exit;
		environment.status = STOPPED;
	}

	return flow == Flow::Next;
}

/** Runs a command whose failure the script handles, so that it does not end a shell with set -e. */
int Interpreter::execute_tested(const Command &command)
{
	const Nesting tested(_tested);
	return execute(command);
}

/** Runs a command whose redirections are done, except for a simple one. */
int Interpreter::dispatch(const Command &command)
{
	const std::vector<CommandPointer> &commands = command.commands;
	int status = environment.status;

	switch (command.type) {
	case Command::Type::Simple:
		return simple_command(command);

	case Command::Type::Pipeline:
		return pipeline(commands);

	case Command::Type::Not:
		return execute_tested(*commands[0]) == 0;

	case Command::Type::AndOr:
		for (size_t i = 0; i < commands.size() && flow == Flow::Next; ++i) {
			if (i == 0 || (status == 0) == (command.operators[i - 1] == '&')) {
				status = i + 1 < commands.size() ? execute_tested(*commands[i]) : execute(*commands[i]);
			}
		}

		break;

	case Command::Type::Background:
		return background(commands[0]);

	case Command::Type::List:
		for (size_t i = 0; i < commands.size() && flow == Flow::Next; ++i) { status = execute(*commands[i]); }

		break;

	case Command::Type::Subshell:
		return subshell()->execute(*commands[0]) & 0xff;

	case Command::Type::If:
		return if_clause(commands);

	case Command::Type::While:
	case Command::Type::Until:
		return while_clause(command);

	case Command::Type::For:
		return for_clause(command);

	case Command::Type::Case:
		return case_clause(command);

	case Command::Type::Function:
		if (is_special_utility(command.name)) { return fatal(command.name + " cannot be the name of a function"); }

		environment.functions[command.name] = {commands[0], _file};
		return 0;
	}

	return status;
}

/** A subshell environment (XCU 2.13). It runs in the same thread, or in a new one if its nesting starts at 0. */
std::shared_ptr<Interpreter> Interpreter::subshell() const
{
	const auto result = std::make_shared<Interpreter>(*this);
	result->_in_subshell = true;
	result->_job = nullptr;
	result->_jobs.clear();
	return result;
}

/** Each command runs in a subshell, and all but the last one in a new thread (XCU 2.9.2). */
int Interpreter::pipeline(const std::vector<CommandPointer> &commands)
{
	std::vector<Thread> threads(commands.size() - 1);
	FilePointer input;
	int status = 0;

	for (size_t i = 0; i < commands.size() && flow == Flow::Next; ++i) {
		std::shared_ptr<Interpreter> child = subshell();

		if (i > 0) { child->environment.files[0] = std::exchange(input, nullptr); }

		if (i == threads.size()) {
			status = child->execute(*commands[i]) & 0xff;

		} else if (open_pipe(child->environment.files[1], input)) {
			child->_depth = 0;
			start(threads[i], [child, command = commands[i]] { child->execute(*command); });
		}
	}

	return status;
}

/** Runs a command without waiting for it (XCU 2.9.3.1). */
int Interpreter::background(const CommandPointer &command)
{
	const std::shared_ptr<Interpreter> child = subshell();
	const auto job = std::make_shared<Job>();
	child->environment.files[0] = std::make_shared<File>(open("/dev/null", O_RDONLY | O_CLOEXEC));
	child->_depth = 0;
	child->_tested = 0;

	// The thread does not wait for the end of a program that is all there is to do
	if (command->type == Command::Type::Simple) { child->_job = job; }

	job->thread = std::make_shared<Thread>();
	_jobs.push_back(job);
	_session.keep(job->thread);
	start(*job->thread, [child, command] { child->execute(*command); });
	return 0;
}

int Interpreter::if_clause(const std::vector<CommandPointer> &commands)
{
	size_t i = 0;

	for (; i + 1 < commands.size(); i += 2) {
		const int condition = execute_tested(*commands[i]);

		if (flow != Flow::Next) { return condition; }

		if (condition == 0) { return execute(*commands[i + 1]); }
	}

	return i < commands.size() ? execute(*commands[i]) : 0;
}

int Interpreter::while_clause(const Command &command)
{
	const Nesting loops(environment.loops);
	int status = 0;

	do {
		const int condition = execute_tested(*command.commands[0]);

		if (flow == Flow::Next) {
			if ((condition == 0) != (command.type == Command::Type::While)) { break; }

			status = execute(*command.commands[1]);
		}
	} while (next_round());

	return status;
}

int Interpreter::for_clause(const Command &command)
{
	Words items;

	for (const Word &word : command.words) { expand_fields(*this, word, items); }

	const Nesting loops(environment.loops);
	int status = 0;

	for (const std::string &item : items) {
		if (flow == Flow::Next && assign(command.name, item)) { status = execute(*command.commands[0]); }

		if (!next_round()) { break; }
	}

	return status;
}

/** Whether a loop goes on after its commands have run. */
bool Interpreter::next_round()
{
	if (flow == Flow::Break || flow == Flow::Continue) {
		if (--levels > 0) { return false; }

		const bool goes_on = flow == Flow::Continue;
		flow = Flow::Next;
		return goes_on;
	}

	return flow == Flow::Next;
}

int Interpreter::case_clause(const Command &command)
{
	const std::string text = expand_text(*this, command.words[0]);
	bool found = false;
	int status = 0;

	for (const CaseItem &item : command.items) {
		for (const Word &pattern : item.patterns) {
			found = found || (flow == Flow::Next && matches(expand_pattern(*this, pattern), text));
		}

		if (found && flow == Flow::Next && item.commands) { status = execute(*item.commands); }

		if ((found && !item.falls_through) || flow != Flow::Next) { break; }
	}

	return status;
}

/** Expands the words of a simple command. */
Words Interpreter::expand(const std::vector<Word> &words)
{
	Words result;

	for (const Word &word : words) {
		// The arguments of these commands are assignments, not lists of fields
		const bool declares = !result.empty() && (result[0] == "export" || result[0] == "alias");
		Word value = word;
		std::string name;

		if (declares && split_assignment(value, name)) {
			result.push_back(name + "=" + expand_text(*this, value, true));

		} else {
			expand_fields(*this, word, result);
		}
	}

	return result;
}

/** XCU 2.9.1 */
int Interpreter::simple_command(const Command &command)
{
	_substitution_status = 0;
	const Words words = expand(command.words);

	if (!goes_on()) { return environment.status; }

	const bool is_special = !words.empty() && is_special_utility(words[0]);
	Files files = environment.files;

	if (!redirect(command.redirections)) {
		environment.files = files;

		if (is_special) {
			flow = Flow::Exit;
			environment.status = 2;
		}

		return 2;
	}

	std::vector<std::pair<std::string, Variable>> former; // of variables that change only for this command
	std::string text;

	for (const Assignment &assignment : command.assignments) {
		const std::string value = expand_text(*this, assignment.value, true);

		if (flow != Flow::Next) { break; }

		if (!words.empty() && !is_special) {
			Variable &variable = environment.variables[assignment.name];
			former.emplace_back(assignment.name, variable);
			variable = {value, true, true};

		} else {
			assign(assignment.name, value);
		}

		text += (text.empty() ? "" : " ") + assignment.name + "=" + value;
	}

	int status = _substitution_status;

	if (option('x') && flow == Flow::Next) {
		for (const std::string &word : words) { text += (text.empty() ? "" : " ") + word; }

		std::swap(environment.files, files);
		trace(text);
		std::swap(environment.files, files);
	}

	if (!words.empty() && goes_on()) { status = run(words); }

	for (auto variable = former.rbegin(); variable != former.rend(); ++variable) {
		environment.variables[variable->first] = variable->second;
	}

	environment.files = files;
	return status;
}

/** Prints a command before it runs, for set -x. */
void Interpreter::trace(const std::string &text)
{
	std::string prompt;
	get("PS4", prompt);
	write_all(descriptor(2), expand_text(*this, Parser(prompt, environment.aliases).read_document()) + text + "\n");
}

/** Command search and execution (XCU 2.9.1.4) */
int Interpreter::run(const Words &words)
{
	const std::string &name = words[0];
	const std::shared_ptr<Job> job = std::move(_job); // not for the commands of a function
	const auto function = environment.functions.find(name);

	if (function != environment.functions.end()) { return call(Function(function->second), words); }

	if (const Utility utility = find_utility(name)) {
		_io_error = 0;
		const int status = utility(*this, words);
		return _io_error != 0 && flow == Flow::Next ? error(name + ": " + strerror(_io_error), 1) : status;
	}

	int status = 0;

	if (_session.host.run_command && _session.host.run_command(words, descriptor(1), status)) { return status & 0xff; }

	if (is_standard_utility(name)) { return unsupported(name); }

	return start_program(find_program(name), words, job.get());
}

int Interpreter::call(const Function &function, const Words &words)
{
	Words parameters(words.begin() + 1, words.end());
	std::string file = function.file;
	int loops = 0;

	const auto exchange = [&] {
		std::swap(environment.parameters, parameters);
		std::swap(environment.loops, loops);
		std::swap(_file, file);
	};

	exchange();
	execute(*function.body);
	exchange();

	if (flow == Flow::Return) { flow = Flow::Next; }

	return environment.status;
}

/** The path of a program, which is empty if there is none in PATH. */
std::string Interpreter::find_program(const std::string &name)
{
	const bool is_path = name.find_first_of(ON_WINDOWS ? "/\\" : "/") != std::string::npos;
	const std::string program = is_path ? path(name) : find_in_path(name, X_OK);
	const bool can_have_suffix = ON_WINDOWS && name.find(".exe") == std::string::npos;
	return can_have_suffix && access(program.c_str(), X_OK) != 0 ? find_program(name + ".exe") : program;
}

/** The path of a file from PATH that can be used in this way (R_OK, X_OK), or an empty one if there is none. */
std::string Interpreter::find_in_path(const std::string &name, int mode)
{
	std::string directories;
	get("PATH", directories);

	for (const std::string &directory : split_path(directories)) {
		const std::string candidate = path(directory.empty() ? name : directory + "/" + name);
		struct stat status {};

		if (stat(candidate.c_str(), &status) == 0 && S_ISREG(status.st_mode) && access(candidate.c_str(), mode) == 0) {
			return candidate;
		}
	}

	return "";
}

/** Runs a program in its own process (XCU 2.9.1.6). */
int Interpreter::start_program(const std::string &program, const Words &words, Job *job)
{
	if (program.empty()) { return error(words[0] + ": not found", 127); }

	Words variables = _session.other_variables;

	for (const auto &variable : environment.variables) {
		const std::string &value = variable.second.value;

		if (variable.second.is_set && variable.second.exported) {
			variables.push_back(variable.first + "=" + (variable.first == "PATH" ? native_path(value) : value));
		}
	}

	posix_spawn_file_actions_t actions;
	posix_spawn_file_actions_init(&actions);
	std::vector<FilePointer> copies;

	for (int number = 0; number < 10; ++number) {
		// A copy, because the program can get another file with the number of the original
		const int copy = fcntl(descriptor(number), F_DUPFD_CLOEXEC, 10);

		if (copy >= 0) {
			copies.push_back(std::make_shared<File>(copy));
			posix_spawn_file_actions_adddup2(&actions, copy, number);

		} else if (number < 3) {
			posix_spawn_file_actions_addclose(&actions, number);
		}
	}

	if (environment.directory_changed) {
#if defined(_WIN32) || __MAC_OS_X_VERSION_MIN_REQUIRED >= 260000
		posix_spawn_file_actions_addchdir(&actions, environment.directory.c_str());
#elif !defined(__ANDROID__) && !TARGET_OS_IPHONE // an app runs no other programs. glibc and macOS before 26 have the older name
		posix_spawn_file_actions_addchdir_np(&actions, environment.directory.c_str());
#endif
	}

	pid_t process = -1;
	const int result = posix_spawn(&process, program.c_str(), &actions, nullptr, make_array(words).data(),
				       make_array(variables).data());
	posix_spawn_file_actions_destroy(&actions);

	if (result == ENOEXEC) { return unsupported("a script as a command (" + words[0] + ")"); }

	if (result != 0) { return error(words[0] + ": " + strerror(result), result == ENOENT ? 127 : 126); }

	if (job != nullptr) {
		job->process = process;
		return 0;
	}

	return wait_for(process);
}

int Interpreter::wait_for(pid_t process)
{
	std::chrono::microseconds pause(100);
	bool has_signal = false;
	int status = 0;
	pid_t result = 0;

	while ((result = waitpid(process, &status, WNOHANG)) == 0) {
		if (_session.has_to_end() && !has_signal) { has_signal = kill(process, SIGTERM) == 0; }

		std::this_thread::sleep_for(pause);
		pause = std::min(pause * 2, std::chrono::microseconds(20000));
	}

	if (result < 0) { return error(std::string("cannot wait for a program: ") + strerror(errno), 127); }

	return WIFSIGNALED(status) ? 128 + WTERMSIG(status) : WEXITSTATUS(status);
}

/** Redirections (XCU 2.7). They change the files of the shell, not those of the process. */
bool Interpreter::redirect(const std::vector<Redirection> &redirections)
{
	return std::all_of(redirections.begin(), redirections.end(), [this](const Redirection & redirection) { return redirect(redirection); });
}

bool Interpreter::redirect(const Redirection &redirection)
{
	Files &files = environment.files;
	const std::string &operation = redirection.operation;
	const std::string target = expand_text(*this, *redirection.target);

	if (!goes_on()) {
		// An error in a here-document counts as one of the redirection, as in other shells
		if (operation == "<<" && !_session.has_to_end()) { flow = Flow::Next; }

		return false;
	}

	if (operation == "<<") { return open_document(target, files[redirection.descriptor]); }

	if (operation == "<&" || operation == ">&") {
		if (target == "-") {
			files.erase(redirection.descriptor);
			return true;
		}

		if (target.size() != 1 || target[0] < '0' || target[0] > '9') {
			fatal("\"" + target + "\" is not a descriptor");
			return false;
		}

		const auto original = files.find(target[0] - '0');

		if (original == files.end()) {
			error("descriptor " + target + " is not open");
			return false;
		}

		files[redirection.descriptor] = original->second;
		return true;
	}

	const int flags = operation == "<" ? O_RDONLY
			  : operation == "<>" ? O_RDWR | O_CREAT
			  : operation == ">>" ? O_WRONLY | O_CREAT | O_APPEND
			  : O_WRONLY | O_CREAT | O_TRUNC;
	const int descriptor = open(path(target).c_str(), flags | O_CLOEXEC, 0666);

	if (descriptor < 0) {
		error("cannot open " + target + ": " + strerror(errno));
		return false;
	}

	files[redirection.descriptor] = std::make_shared<File>(descriptor);
	return true;
}

/** Makes a file from which a here-document can be read. */
bool Interpreter::open_document(const std::string &text, FilePointer &file)
{
	FilePointer output;

	if (!open_pipe(output, file)) { return false; }

	// Any empty pipe can take this much
	if (text.size() <= _POSIX_PIPE_BUF) { return write_all(output->descriptor, text); }

	const auto thread = std::make_shared<Thread>();
	_session.keep(thread);
	return start(*thread, [output, text] { write_all(output->descriptor, text); });
}

bool Interpreter::open_pipe(FilePointer &output, FilePointer &input)
{
	int descriptors[2] {-1, -1};

	if (!make_pipe(descriptors)) {
		fatal(std::string("cannot make a pipe: ") + strerror(errno));
		return false;
	}

	input = std::make_shared<File>(descriptors[0]);
	output = std::make_shared<File>(descriptors[1]);
	return true;
}

bool Interpreter::start(Thread &thread, std::function<void()> function)
{
	const bool started = thread.start(std::move(function));

	if (!started) { fatal("cannot start a thread"); }

	return started;
}

/** Command substitution (XCU 2.6.3) */
std::string Interpreter::capture(const CommandPointer &commands)
{
	std::string output;

	if (!commands) { return output; }

	if (commands->type == Command::Type::Simple && commands->words.empty() && commands->assignments.empty()) {
		unsupported("$(<file)");
		return output;
	}

	FilePointer writing;
	FilePointer reading;
	Thread reader;
	const auto read_all = [this, &output, &reading] {
		char buffer[4096];
		ssize_t count = 0;

		while ((count = read(reading->descriptor, buffer, sizeof(buffer))) > 0) { output.append(buffer, size_t(count)); }
	};

	if (open_pipe(writing, reading) && start(reader, read_all)) {
		const std::shared_ptr<Interpreter> child = subshell();
		child->_tested = 0;
		child->environment.files[1] = std::move(writing);
		_substitution_status = child->execute(*commands) & 0xff;
	}

	reader.join();
	output.erase(std::remove(output.begin(), output.end(), '\0'), output.end());
	output.erase(output.find_last_not_of('\n') + 1);
	return output;
}

bool Interpreter::get(const std::string &name, std::string &value)
{
	if (is_name(name)) {
		const auto variable = environment.variables.find(name);
		const bool is_set = variable != environment.variables.end() && variable->second.is_set;

		if (is_set) {
			value = variable->second.value;

		} else if (name == "LINENO") {
			unsupported("$LINENO");
		}

		return is_set;
	}

	const size_t number = strtoul(name.c_str(), nullptr, 10);

	switch (name[0]) {
	case '#':
		value = std::to_string(environment.parameters.size());
		return true;

	case '?':
		value = std::to_string(environment.status);
		return true;

	case '$':
		value = std::to_string(getpid());
		return true;

	case '-':
		value = environment.options;
		return true;

	case '!':

		// A command in the background is a thread
		if (!_jobs.empty()) { unsupported("$!"); }

		return false;

	default:
		if (number > environment.parameters.size()) { return false; }

		value = number == 0 ? environment.script : environment.parameters[number - 1];
		return true;
	}
}

bool Interpreter::assign(const std::string &name, const std::string &value)
{
	if (!is_name(name)) {
		fatal(name + " cannot be the name of a variable");
		return false;
	}

	Variable &variable = environment.variables[name];
	variable.value = value;
	variable.is_set = true;
	variable.exported = variable.exported || option('a');
	return true;
}

std::string Interpreter::path(const std::string &name) const
{
	return name.empty() || is_absolute(name) || !environment.directory_changed ? name : join_path(environment.directory, name);
}

int Interpreter::descriptor(int number) const
{
	const auto file = environment.files.find(number);
	return file == environment.files.end() ? -1 : file->second->descriptor;
}

/** Returns -1 as well when the script has to end. Without `wait`, the data should be there already. */
ssize_t Interpreter::read(int descriptor, char *buffer, size_t size, bool wait)
{
	while (!_session.has_to_end()) {
		pollfd request{descriptor, POLLIN, 0};

		if (!wait || descriptor < 0 || poll(&request, 1, 100) != 0) {
			const ssize_t count = ::read(descriptor, buffer, size);

			if (count >= 0) { return count; }

			if (errno != EINTR) {
				_io_error = errno;
				break;
			}
		}
	}

	return -1;
}

void Interpreter::print(const std::string &text)
{
	if (write_all(descriptor(1), text)) { return; }

	_io_error = errno;

	if (errno == EPIPE && _in_subshell) {
		// What the signal does to a process
		flow = Flow::Exit;
		environment.status = CANNOT_WRITE;
	}
}

bool Interpreter::sleep(double seconds)
{
	// Not steady_clock: with some versions of GCC for Windows it is the time of day, which can be set
	const auto now = [] {
		struct timespec time {};
		clock_gettime(CLOCK_MONOTONIC, &time);
		return static_cast<double>(time.tv_sec) + static_cast<double>(time.tv_nsec) * 1e-9;
	};
	const double end = now() + seconds;

	while (!_session.has_to_end()) {
		const double rest = end - now();

		if (rest <= 0) { return true; }

		std::this_thread::sleep_for(std::chrono::duration<double>(std::min(rest, 0.05)));
	}

	return false;
}

void Interpreter::wait_for_background()
{
	for (const std::shared_ptr<Job> &job : _jobs) {
		job->thread->join();

		if (job->process >= 0) { wait_for(job->process); }
	}

	_jobs.clear();
}

int Interpreter::error(const std::string &message, int status)
{
	write_all(descriptor(2), _file + ":" + std::to_string(_line) + ": " + message + "\n");
	return status;
}

int Interpreter::fatal(const std::string &message)
{
	flow = Flow::Exit;
	return environment.status = error(message);
}

int Interpreter::unsupported(const std::string &what)
{
	flow = Flow::Exit;
	environment.status = 2;

	// Not to the standard error of the command, which can be /dev/null, and only once
	if (!_session.abandoned.exchange(true)) {
		write_all(_session.streams.error, _file + ":" + std::to_string(_line) + ": " + what
			  + ": not supported, set PX4_SH to use an external shell\n");
	}

	return environment.status;
}

} // namespace px4_shell
