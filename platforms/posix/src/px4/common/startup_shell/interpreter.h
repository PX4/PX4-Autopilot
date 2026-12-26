/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file interpreter.h
 *
 * Runs the commands of a syntax tree (XCU 2.7 to 2.9) in an execution environment (XCU 2.13).
 */

#pragma once

#include "parser.h"
#include "shell.h"

#include <atomic>
#include <mutex>
#include <pthread.h>
#include <sys/types.h>

namespace px4_shell
{

/** A descriptor of the process. It is closed when no execution environment uses it any more. */
class File
{
public:
	explicit File(int number, bool owned = true) : descriptor(number), _owned(owned) {}
	~File();

	File(const File &) = delete;
	File &operator=(const File &) = delete;

	const int descriptor;

private:
	const bool _owned;
};

using FilePointer = std::shared_ptr<const File>;
using Files = std::map<int, FilePointer>; // by the numbers that the script uses

/** A thread that ends before the object does. */
class Thread
{
public:
	~Thread() { join(); }

	bool start(std::function<void()> function);
	void join();

private:
	std::mutex _mutex;
	pthread_t _thread{};
	bool _started{false};
};

/** What all execution environments of a script have in common. */
class Session
{
public:
	Session(const Host &the_host, const Streams &the_streams) : host(the_host), streams(the_streams) {}

	/** Waits for the threads that can run longer than the script. */
	~Session();

	void keep(std::shared_ptr<Thread> thread);

	bool has_to_end() const { return abandoned || (host.stop && host.stop()); }

	const Host host;
	const Streams streams;
	Words other_variables;              ///< for programs: those of the environment that have no name for a script
	std::atomic<bool> abandoned{false}; ///< a part of the script cannot run, so nothing after it must run

private:
	std::mutex _mutex;
	std::vector<std::shared_ptr<Thread>> _threads;
};

struct Variable {
	std::string value;
	bool is_set{false};
	bool exported{false};
};

struct Function {
	CommandPointer body;
	std::string file;
};

/** An execution environment. A subshell gets a copy. */
struct Environment {
	std::map<std::string, Variable> variables;
	std::map<std::string, Function> functions;
	Aliases aliases;
	Files files;
	std::string directory;          ///< the working directory
	bool directory_changed{false};  ///< it is not the one of the process
	std::string script;             ///< $0
	Words parameters;               ///< $1, $2 and so on
	std::string options;            ///< the letters of those that are on
	int status{0};                  ///< $?
	int loops{0};                   ///< that break and continue can act on
};

/** A command in the background. */
struct Job {
	std::shared_ptr<Thread> thread;
	pid_t process{-1};      ///< the program that the thread has left running
};

class Interpreter
{
public:
	/** Where the shell goes on after a command. */
	enum class Flow {
		Next,
		Break,
		Continue,
		Return,
		Exit,
	};

	Interpreter(Session &session, const std::string &file) : _session(session), _file(file) {}

	/** Runs the commands in a file. Returns false if it cannot be read. `name` is for messages. */
	bool run_file(const std::string &path, const std::string &name, int &status);

	/** Runs the commands in a text that belongs to the current command. */
	int run_text(const std::string &text);

	int execute(const Command &command);

	/**
	 * Runs a program.
	 *
	 * @param program  its path, empty if it does not exist
	 * @param words    its name and arguments
	 * @param job      gets the process, if nothing has to wait for it
	 */
	int start_program(const std::string &program, const Words &words, Job *job = nullptr);

	std::string find_program(const std::string &name);
	std::string find_in_path(const std::string &name, int mode);

	/** Returns false if a variable, a positional or a special parameter is not set. */
	bool get(const std::string &name, std::string &value);
	bool assign(const std::string &name, const std::string &value);
	bool option(char letter) const { return environment.options.find(letter) != std::string::npos; }

	/** Runs commands in a subshell and returns what they write to standard output, without the newlines at its end. */
	std::string capture(const CommandPointer &commands);

	/** The path for the system of a file with this name in the script. */
	std::string path(const std::string &name) const;

	int descriptor(int number) const;

	/** Reads as read() does, or writes to standard output. An error becomes the one of the utility that calls this. */
	ssize_t read(int descriptor, char *buffer, size_t size, bool wait = true);
	void print(const std::string &text);

	/** Waits for a time. Returns false if the script has to end earlier. */
	bool sleep(double seconds);
	void wait_for_background();

	/** Prints a message. The script goes on. */
	int error(const std::string &message, int status = 2);

	/** Prints a message and ends the shell or subshell. */
	int fatal(const std::string &message);

	/** Prints what this shell cannot do and ends the whole script. */
	int unsupported(const std::string &what);

	Environment environment;
	Flow flow{Flow::Next};
	int levels{0};                          ///< the loops that Flow::Break or Flow::Continue still has to leave

private:
	bool goes_on();
	int execute_tested(const Command &command);
	int dispatch(const Command &command);
	int pipeline(const std::vector<CommandPointer> &commands);
	int background(const CommandPointer &command);
	int if_clause(const std::vector<CommandPointer> &commands);
	int while_clause(const Command &command);
	int for_clause(const Command &command);
	int case_clause(const Command &command);
	bool next_round();
	int simple_command(const Command &command);
	Words expand(const std::vector<Word> &words);
	void trace(const std::string &text);
	int run(const Words &words);
	int call(const Function &function, const Words &words);
	int wait_for(pid_t process);

	std::shared_ptr<Interpreter> subshell() const;
	bool redirect(const std::vector<Redirection> &redirections);
	bool redirect(const Redirection &redirection);
	bool open_document(const std::string &text, FilePointer &file);
	bool open_pipe(FilePointer &output, FilePointer &input);
	bool start(Thread &thread, std::function<void()> function);

	Session &_session;
	std::string _file;                      ///< that the current command comes from
	int _line{0};
	int _depth{0};
	int _tested{0};                         ///< conditions around the current command, in which set -e does not apply
	int _substitution_status{0};            ///< of the last command substitution of the current command
	bool _in_subshell{false};
	int _io_error{0};                       ///< the first one of the current utility
	std::shared_ptr<Job> _job;              ///< of which the next command is all
	std::vector<std::shared_ptr<Job>> _jobs; ///< that this environment has started
};

constexpr int STOPPED = 128 + 2; // the exit status of a shell that SIGINT has ended

#ifdef _WIN32
constexpr bool ON_WINDOWS = true;
#else
constexpr bool ON_WINDOWS = false;
#endif

/** On Windows, paths can start with a drive ("C:/") and names can be separated by a backslash. */
bool is_absolute(const std::string &path, bool windows = ON_WINDOWS);

/** The path of a name in a directory. */
std::string join_path(const std::string &directory, const std::string &name);

/** The directories in PATH. On Windows, a semicolon separates them too, and a colon can belong to a drive. */
Words split_path(const std::string &list, bool windows = ON_WINDOWS);

/** PATH as programs expect it: on Windows with semicolons only. */
std::string native_path(const std::string &list, bool windows = ON_WINDOWS);

/** The text of a file. On Windows, Git and editors can put a carriage return at the end of each line. */
std::string script_text(std::string text, bool windows = ON_WINDOWS);

} // namespace px4_shell
