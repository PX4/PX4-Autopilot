/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file process.cpp
 *
 * Starting other programs and waiting for their end.
 *
 * A program of Windows gets its arguments as one line of text and takes that apart itself, by the
 * rules of the C runtime. It gets descriptors in a block of memory that the runtimes of Microsoft
 * have always passed on. A child of this layer therefore finds its files and pipes under the numbers
 * that they have here.
 */

#include "file.h"
#include "environment.h"
#include "stream.h"

#include <px4_posix/descriptors.h>
#include <px4_posix/files.h>

#include <fcntl.h>
#include <limits.h>
#include <pthread.h>
#include <signal.h>
#include <spawn.h>
#include <stdlib.h>
#include <string.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <iterator>
#include <map>
#include <memory>

#include <winternl.h>

using namespace px4_posix;

struct px4_posix_spawn_actions {
	enum class Kind { open, close, dup2, chdir, fchdir };

	struct Action {
		Kind kind;
		int fd;
		int wanted;
		std::string path;
		int flags;
		mode_t mode;
	};

	std::vector<Action> list;
};

namespace px4_posix
{

namespace
{

// The descriptors of a child

/** What the runtime of a child learns about a descriptor: <corecrt_internal_lowio.h> has these values. */
constexpr unsigned char OPEN_FLAG = 0x01;
constexpr unsigned char PIPE_FLAG = 0x08;
constexpr unsigned char APPEND_FLAG = 0x20;
constexpr unsigned char DEVICE_FLAG = 0x40;

class Descriptors
{
public:
	Descriptors()
	{
		const int count = static_cast<int>(px4_posix_sysconf(_SC_OPEN_MAX));

		for (int fd = 0; fd < count; fd++) {
			Reference<Object> object = find(fd);

			if (object) {
				_entries[fd] = {std::shared_ptr<Object>(object.take(), release), is_inherited(fd), nullptr};
			}
		}
	}

	/** Does what the program has asked for between fork() and exec(). Returns an error number. */
	int apply(const px4_posix_spawn_actions::Action &action, int &directory);

	/** Makes handles that the child inherits. */
	bool prepare();

	/** The handle for a number, or INVALID_HANDLE_VALUE if the child does not get one. */
	HANDLE handle(int fd) const
	{
		const auto found = _entries.find(fd);
		return found != _entries.end() && found->second.is_inherited ? found->second.duplicate->get() : INVALID_HANDLE_VALUE;
	}

	/** The block of memory for the runtime of the child: how many there are, a byte with flags for each, and the handles. */
	std::vector<char> block() const;

	std::vector<HANDLE> handles() const
	{
		std::vector<HANDLE> result;

		for (const auto &entry : _entries) {
			if (entry.second.is_inherited) {
				result.push_back(entry.second.duplicate->get());
			}
		}

		return result;
	}

private:
	struct Entry {
		std::shared_ptr<Object> object;
		bool is_inherited;
		std::shared_ptr<Handle> duplicate;
	};

	static void release(Object *object) { Reference<Object> last(object); }

	int add(int fd, int opened);

	std::map<int, Entry> _entries;
};

/** Takes an open descriptor of this process for the child and closes it here. Returns an error number. */
int Descriptors::add(int fd, int opened)
{
	if (opened == -1) {
		return errno;
	}

	_entries[fd] = {std::shared_ptr<Object>(find(opened).take(), release), true, nullptr};
	px4_posix_close(opened);
	return 0;
}

/** fchdir must see the child's copy of a descriptor after earlier open, close or dup2 actions. */
int copy_directory(const Object &object)
{
	if (object.kind != Kind::directory) {
		return fail(ENOTDIR);
	}

	const auto &source = static_cast<const Directory &>(object);
	HANDLE handle;

	if (!DuplicateHandle(GetCurrentProcess(), source.handle(), GetCurrentProcess(), &handle, 0, FALSE, DUPLICATE_SAME_ACCESS)) {
		return fail_windows();
	}

	Handle copy(handle);
	auto *directory = new (std::nothrow) Directory(copy.take(), O_RDONLY, source.path());
	return directory ? install(directory, O_CLOEXEC) : fail(ENOMEM);
}

int Descriptors::apply(const px4_posix_spawn_actions::Action &action, int &directory)
{
	using Kind = px4_posix_spawn_actions::Kind;
	const auto found = _entries.find(action.fd);
	const bool is_open = found != _entries.end();

	switch (action.kind) {
	case Kind::open:
		return add(action.fd, px4_posix_open(directory, action.path.c_str(), action.flags | O_CLOEXEC, action.mode));

	case Kind::close:
		_entries.erase(action.fd);
		return 0;

	case Kind::dup2:
		if (is_open) {
			_entries[action.wanted] = {found->second.object, true, nullptr};
		}

		return is_open ? 0 : EBADF;

	default:
		if (action.kind == Kind::fchdir && !is_open) {
			return EBADF;
		}

		const int next = action.kind == Kind::chdir ? px4_posix_open(directory, action.path.c_str(), O_RDONLY | O_DIRECTORY | O_CLOEXEC, 0)
				 : copy_directory(*found->second.object);

		if (next == -1) {
			return errno;
		}

		if (directory != AT_FDCWD) {
			px4_posix_close(directory);
		}

		directory = next;
		return 0;
	}
}

bool Descriptors::prepare()
{
	for (auto &item : _entries) {
		Entry &entry = item.second;
		Object &object = *entry.object;

		// A program of Windows can use a socket as its input or output, and nothing else
		const HANDLE handle = item.first <= STDERR_FILENO ? object.handle() : object.runtime_handle();
		entry.is_inherited = entry.is_inherited && handle != nullptr;

		if (!entry.is_inherited) {
			continue;
		}

		// Windows itself appends what is written through a handle that has no other right to write
		const bool appends = object.kind == Kind::file && (object.flags & O_APPEND);
		const DWORD access = SYNCHRONIZE | FILE_APPEND_DATA | FILE_READ_ATTRIBUTES | FILE_WRITE_ATTRIBUTES
				     | ((object.flags & O_ACCMODE) == O_RDWR ? FILE_READ_DATA : 0);
		HANDLE duplicate;

		if (!DuplicateHandle(GetCurrentProcess(), handle, GetCurrentProcess(), &duplicate, appends ? access : 0, TRUE,
				     appends ? 0 : DUPLICATE_SAME_ACCESS)) {
			return fail_windows() == 0;
		}

		entry.duplicate = std::make_shared<Handle>(duplicate);
	}

	return true;
}

std::vector<char> Descriptors::block() const
{
	const auto last = std::find_if(_entries.rbegin(), _entries.rend(), [](const std::pair<const int, Entry> &item) { return item.second.is_inherited; });
	const int count = last != _entries.rend() ? last->first + 1 : 0;
	std::vector<char> result(sizeof(count) + static_cast<size_t>(count) * (1 + sizeof(HANDLE)));
	char *const flags = result.data() + sizeof(count);
	memcpy(result.data(), &count, sizeof(count));

	for (int fd = 0; fd < count; fd++) {
		const HANDLE value = handle(fd);
		memcpy(flags + count + static_cast<size_t>(fd) * sizeof(HANDLE), &value, sizeof(HANDLE));

		if (value != INVALID_HANDLE_VALUE) {
			const DWORD type = GetFileType(value);
			flags[fd] = static_cast<char>(OPEN_FLAG | (type == FILE_TYPE_PIPE ? PIPE_FLAG : type == FILE_TYPE_CHAR ? DEVICE_FLAG : 0)
						      | (_entries.at(fd).object->flags & O_APPEND ? APPEND_FLAG : 0));
		}
	}

	return result;
}

// Children

struct Child {
	pid_t pid;
	Handle process;
};

SRWLOCK children_lock = SRWLOCK_INIT;
std::vector<std::shared_ptr<Child>> children;

/** The arguments of CreateProcessW(). */
struct Program {
	const char *name{nullptr}; ///< name given to spawn, or null if prepare_shell() already set path
	bool searches{false};
	std::wstring path;
	std::wstring command_line;

	int resolve(int directory);
};

/** Starts a program. Returns an error number. */
int start(Program &program, char *const variables[], Descriptors &descriptors, const std::vector<px4_posix_spawn_actions::Action> &actions,
	  pid_t &pid)
{
	int directory = AT_FDCWD;
	int error = 0;

	for (const px4_posix_spawn_actions::Action &action : actions) {
		error = error != 0 ? error : descriptors.apply(action, directory);
	}

	// A relative executable or PATH entry starts in the child's directory after all file actions.
	if (error == 0 && program.name != nullptr) {
		error = program.resolve(directory);
	}

	Path directory_path;

	if (error == 0 && !(descriptors.prepare() && translate(directory, ".", directory_path))) {
		error = errno;
	}

	if (directory != AT_FDCWD) {
		px4_posix_close(directory);
	}

	if (error != 0) {
		return error;
	}

	// A handle that nothing refers to any more would keep a file open, so the child gets only these
	std::vector<HANDLE> handles = descriptors.handles();
	std::vector<char> block = descriptors.block();
	std::vector<char> list(128); // more than an attribute list with one entry needs
	SIZE_T list_size = list.size();
	STARTUPINFOEXW startup{};
	startup.StartupInfo.cb = sizeof(startup);
	startup.StartupInfo.dwFlags = STARTF_USESTDHANDLES;
	startup.StartupInfo.hStdInput = descriptors.handle(STDIN_FILENO);
	startup.StartupInfo.hStdOutput = descriptors.handle(STDOUT_FILENO);
	startup.StartupInfo.hStdError = descriptors.handle(STDERR_FILENO);
	startup.StartupInfo.cbReserved2 = static_cast<WORD>(std::min<size_t>(block.size(), UINT16_MAX));
	startup.StartupInfo.lpReserved2 = reinterpret_cast<BYTE *>(block.data());
	startup.lpAttributeList = reinterpret_cast<LPPROC_THREAD_ATTRIBUTE_LIST>(list.data());

	if (!InitializeProcThreadAttributeList(startup.lpAttributeList, 1, 0, &list_size)
	    || (!handles.empty() && !UpdateProcThreadAttribute(startup.lpAttributeList, 0, PROC_THREAD_ATTRIBUTE_HANDLE_LIST, handles.data(),
			    handles.size() * sizeof(HANDLE), nullptr, nullptr))) {
		return errno_from_windows(GetLastError());
	}

	// Without a console here, for example in a service, a child would open a window for its own.
	// Wine then opens a stream that the child has to find closed, and shows no window anyway
	const bool hides_window = GetConsoleWindow() == nullptr && !is_wine();
	const DWORD flags = EXTENDED_STARTUPINFO_PRESENT | CREATE_UNICODE_ENVIRONMENT | (hides_window ? CREATE_NO_WINDOW : 0);
	const std::wstring working_directory = working_directory_name(directory_path.name);

	if (working_directory.empty()) {
		return errno;
	}

	std::wstring environment = environment_block(variables);
	PROCESS_INFORMATION information{};

	if (!CreateProcessW(program.path.c_str(), &program.command_line[0], nullptr, nullptr, !handles.empty(), flags, &environment[0],
			    working_directory.c_str(), &startup.StartupInfo, &information)) {
		return errno_from_windows(GetLastError());
	}

	CloseHandle(information.hThread);
	pid = static_cast<pid_t>(information.dwProcessId);
	const LockGuard guard(children_lock);
	children.push_back(std::shared_ptr<Child>(new Child{pid, Handle(information.hProcess)}));
	return 0;
}

/** Adds an argument to a command line so that the C runtime of the other program gets back the same text. */
bool add_argument(std::wstring &line, const char *text)
{
	std::wstring argument;

	if (!to_wide(text, argument)) {
		return false;
	}

	if (!line.empty()) {
		line += L' ';
	}

	// Quotes also keep a runtime from replacing "*" by the names of files
	if (!argument.empty()
	    && argument.find_first_not_of(L"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789_-+=./:,@\\") == std::wstring::npos) {
		line += argument;
		return true;
	}

	size_t backslashes = 0; // in front of the present character. Before a quote each of them counts twice
	line += L'"';

	for (const wchar_t character : argument) {
		if (character == L'"') {
			line.append(backslashes + 1, L'\\');
		}

		backslashes = character == L'\\' ? backslashes + 1 : 0;
		line += character;
	}

	line.append(backslashes, L'\\');
	line += L'"';
	return true;
}

/** Looks for a program under its name and with ".exe". Returns an error number. */
int find_file(int directory, const std::string &path, std::wstring &result)
{
	Path file;

	if (!translate(directory, path.c_str(), file)) {
		return errno;
	}

	DWORD error = 0;

	for (const wchar_t *extension : {L"", L".exe"}) {
		const std::wstring name = file.name + extension;
		const DWORD attributes = GetFileAttributesW(name.c_str());

		if (attributes == INVALID_FILE_ATTRIBUTES) {
			error = error == ERROR_ACCESS_DENIED ? error : GetLastError(); // a file that one may not see is there all the same
			continue;
		}

		if (attributes & FILE_ATTRIBUTE_DIRECTORY) {
			return EACCES;
		}

		if (file.is_directory) {
			return ENOTDIR; // a slash behind the name of a program
		}

		const std::wstring end = name.substr(name.size() - 4);

		if (_wcsicmp(end.c_str(), L".bat") == 0 || _wcsicmp(end.c_str(), L".cmd") == 0) {
			return ENOEXEC; // Windows would start cmd.exe, which takes the arguments for commands
		}

		result = plain_name(name); // many programs do not understand the prefix
		return result.empty() ? ENOEXEC : 0;
	}

	fail_path(file.name, error);
	return errno;
}

int search(int directory, const std::string &name, std::wstring &result)
{
	int error = ENOENT;

	for (const std::string &entry : search_path()) {
		const int reason = find_file(directory, entry + '/' + name, result);

		if (reason == 0 || reason == ENOEXEC) {
			return reason;
		}

		error = reason == EACCES ? reason : error;
	}

	return error;
}

/** What runs the commands of system() and popen(). */
struct Shell {
	std::wstring path;
	bool is_posix; ///< or it is cmd.exe
};

Shell find_shell(int directory)
{
	Shell shell{L"", true};

	if (search(directory, "sh", shell.path) == 0) {
		return shell;
	}

	wchar_t git[MAX_PATH] {}; // Git for Windows brings one, but does not put it on PATH
	DWORD size = sizeof(git);

	for (const HKEY root : {HKEY_CURRENT_USER, HKEY_LOCAL_MACHINE}) {
		if (RegGetValueW(root, L"SOFTWARE\\GitForWindows", L"InstallPath", RRF_RT_REG_SZ, nullptr, git, &size) == ERROR_SUCCESS
		    && find_file(directory, to_posix(git) + "/bin/sh", shell.path) == 0) {
			return shell;
		}

		size = sizeof(git);
	}

	wchar_t system[MAX_PATH] {};
	GetSystemDirectoryW(system, MAX_PATH);
	return {std::wstring(system) + L"\\cmd.exe", false};
}

int Program::resolve(int directory)
{
	if (strcmp(name, "/bin/sh") == 0) {
		const Shell shell = find_shell(directory);
		path = shell.path;
		return shell.is_posix ? 0 : ENOENT;
	}

	return searches && *name != '\0' && strpbrk(name, "/\\:") == nullptr ? search(directory, name, path) : find_file(directory, name, path);
}

/** Prepares a shell with a command. Returns an error number. */
int prepare_shell(const char *command, Program &program)
{
	const Shell shell = find_shell(AT_FDCWD);
	program.path = shell.path;

	if (shell.is_posix) {
		return add_argument(program.command_line, "sh") && add_argument(program.command_line, "-c")
		       && add_argument(program.command_line, command) ? 0 : EILSEQ;
	}

	std::wstring text;

	if (!to_wide(command, text)) {
		return EILSEQ;
	}

	program.command_line = L"cmd.exe /d /s /c \"" + text + L"\""; // /s removes these two quotes and no others
	return 0;
}

/** The status of a child for its exit code. */
int to_status(DWORD code)
{
	if (code >= EXIT_BY_SIGNAL && code < EXIT_BY_SIGNAL + NSIG_MAX) {
		return static_cast<int>(code - EXIT_BY_SIGNAL);
	}

	switch (code) {
	case STATUS_ACCESS_VIOLATION:
	case STATUS_STACK_OVERFLOW:
	case STATUS_ARRAY_BOUNDS_EXCEEDED:
		return SIGSEGV;

	case STATUS_IN_PAGE_ERROR:
	case STATUS_DATATYPE_MISALIGNMENT:
		return SIGBUS;

	case STATUS_ILLEGAL_INSTRUCTION:
	case STATUS_PRIVILEGED_INSTRUCTION:
		return SIGILL;

	case STATUS_INTEGER_DIVIDE_BY_ZERO:
	case STATUS_INTEGER_OVERFLOW:
	case STATUS_FLOAT_DENORMAL_OPERAND:
	case STATUS_FLOAT_DIVIDE_BY_ZERO:
	case STATUS_FLOAT_INEXACT_RESULT:
	case STATUS_FLOAT_INVALID_OPERATION:
	case STATUS_FLOAT_OVERFLOW:
	case STATUS_FLOAT_STACK_CHECK:
	case STATUS_FLOAT_UNDERFLOW:
		return SIGFPE;

	case STATUS_BREAKPOINT:
		return SIGTRAP;

	case STATUS_CONTROL_C_EXIT:
		return SIGINT;

	case STATUS_STACK_BUFFER_OVERRUN: // also abort() of Microsoft's runtime
		return SIGABRT;

	default:
		// POSIX keeps the lower eight bits. An error number of Windows that ends in 00 must not look like success
		return static_cast<int>((code > UINT16_MAX && (code & 0xff) == 0 ? 0xff : code & 0xff) << 8);
	}
}

/**
 * Waits for the end of a child and takes it off the list, unless `options` has WNOWAIT.
 *
 * @param pid -1 for any child
 * @return 1, 0 if none has ended and `options` has WNOHANG, -1 with errno, or INTERRUPTED
 */
int wait_for_end(pid_t pid, int options, std::shared_ptr<Child> &ended)
{
	while (true) {
		std::vector<std::shared_ptr<Child>> candidates;
		{
			const SharedLockGuard guard(children_lock);
			std::copy_if(children.begin(), children.end(), std::back_inserter(candidates), [pid](const std::shared_ptr<Child> &child) {
				return pid == -1 || child->pid == pid;
			});
		}

		if (candidates.empty()) {
			return fail(ECHILD);
		}

		// Another thread can start a child meanwhile, and one wait has room for 63
		const Deadline deadline = options & WNOHANG ? deadline_after(0) : pid == -1 ? deadline_after(100000000) : NEVER;

		for (size_t first = 0; first < candidates.size(); first += WAIT_OBJECTS_MAX) {
			const DWORD count = static_cast<DWORD>(std::min<size_t>(candidates.size() - first, WAIT_OBJECTS_MAX));
			HANDLE handles[WAIT_OBJECTS_MAX];
			std::transform(candidates.begin() + first, candidates.begin() + first + count, handles,
			[](const std::shared_ptr<Child> &child) { return child->process.get(); });

			const bool is_last = first + count == candidates.size();
			const int index = is_last && !(options & WNOHANG) ? wait_for(handles, count, deadline, Restart::allowed)
					  : static_cast<int>(WaitForMultipleObjects(count, handles, FALSE, 0));

			if (index == WAIT_INTERRUPTED) {
				return INTERRUPTED;
			}

			if (index < 0 || index >= static_cast<int>(count)) {
				continue;
			}

			ended = candidates[first + static_cast<size_t>(index)];

			if (options & WNOWAIT) {
				return 1;
			}

			{
				const LockGuard guard(children_lock);
				const auto place = std::find(children.begin(), children.end(), ended);

				if (place == children.end()) {
					continue; // another thread has waited for it too
				}

				children.erase(place);
			}

			add_child_time(ended->process.get());
			return 1;
		}

		if (options & WNOHANG) {
			return 0;
		}
	}
}

int status_of(const Child &child)
{
	DWORD code = 0;
	GetExitCodeProcess(child.process.get(), &code);
	return to_status(code);
}

/** waitpid() for a function of the layer that has started the child itself. Goes on after a signal. */
int status_at_end(pid_t pid)
{
	int status = -1;

	while (px4_posix_waitpid(pid, &status, 0) == -1) {
		if (errno != EINTR) {
			return -1;
		}
	}

	return status;
}

} // namespace

} // namespace px4_posix

int px4_posix_spawn(pid_t *pid, const char *path, int searches, const posix_spawn_file_actions_t *actions, char *const argv[],
		    char *const envp[])
{
	const int saved = errno; // these functions return an error number and leave errno alone
	Program program;
	program.name = path;
	program.searches = searches != 0;
	pid_t child = -1;
	int error = 0;

	for (char *const *argument = argv; error == 0 && *argument != nullptr; argument++) {
		error = add_argument(program.command_line, *argument) ? 0 : EILSEQ;
	}

	if (error == 0) {
		Descriptors descriptors;
		error = start(program, envp != nullptr ? envp : environ, descriptors,
			      actions != nullptr ? actions->actions->list : std::vector<px4_posix_spawn_actions::Action>(), child);
	}

	if (error == 0 && pid != nullptr) {
		*pid = child;
	}

	errno = saved;
	return error;
}

int px4_posix_spawn_actions_init(posix_spawn_file_actions_t *actions)
{
	actions->actions = new (std::nothrow) px4_posix_spawn_actions;
	return actions->actions != nullptr ? 0 : ENOMEM;
}

int px4_posix_spawn_actions_destroy(posix_spawn_file_actions_t *actions)
{
	delete actions->actions;
	actions->actions = nullptr;
	return 0;
}

static int add_action(posix_spawn_file_actions_t *actions, const px4_posix_spawn_actions::Action &action)
{
	if (action.fd < 0 || action.wanted < 0 || std::max(action.fd, action.wanted) >= px4_posix_sysconf(_SC_OPEN_MAX)) {
		return EBADF;
	}

	actions->actions->list.push_back(action);
	return 0;
}

int px4_posix_spawn_add_open(posix_spawn_file_actions_t *actions, int fd, const char *path, int flags, mode_t mode)
{
	return add_action(actions, {px4_posix_spawn_actions::Kind::open, fd, 0, path, flags, mode});
}

int px4_posix_spawn_add_close(posix_spawn_file_actions_t *actions, int fd)
{
	return add_action(actions, {px4_posix_spawn_actions::Kind::close, fd, 0, "", 0, 0});
}

int px4_posix_spawn_add_dup2(posix_spawn_file_actions_t *actions, int fd, int wanted)
{
	return add_action(actions, {px4_posix_spawn_actions::Kind::dup2, fd, wanted, "", 0, 0});
}

int px4_posix_spawn_add_chdir(posix_spawn_file_actions_t *actions, const char *path)
{
	return add_action(actions, {px4_posix_spawn_actions::Kind::chdir, 0, 0, path, 0, 0});
}

int px4_posix_spawn_add_fchdir(posix_spawn_file_actions_t *actions, int fd)
{
	return add_action(actions, {px4_posix_spawn_actions::Kind::fchdir, fd, 0, "", 0, 0});
}

pid_t px4_posix_waitpid(pid_t pid, int *status, int options)
{
	pthread_testcancel();
	int result;
	{
		std::shared_ptr<Child> child;

		if (options & ~(WNOHANG | WUNTRACED | WCONTINUED)) {
			return fail(EINVAL);
		}

		result = pid < -1 ? fail(ECHILD) : wait_for_end(pid == 0 ? -1 : pid, options, child); // there are no process groups

		if (result == 1) {
			result = child->pid;

			if (status != nullptr) {
				*status = status_of(*child);
			}
		}
	}
	return result == INTERRUPTED ? interrupted() : result;
}

int px4_posix_waitid(int kind, id_t id, siginfo_t *information, int options)
{
	pthread_testcancel();
	int result;
	{
		std::shared_ptr<Child> child;

		if (!(options & WEXITED) || (options & ~(WEXITED | WSTOPPED | WCONTINUED | WNOHANG | WNOWAIT)) || (kind != P_ALL && kind != P_PID)) {
			return fail(EINVAL); // children never stop, so there is nothing to wait for
		}

		result = wait_for_end(kind == P_ALL ? -1 : static_cast<pid_t>(id), options, child);

		if (result >= 0 && information != nullptr) {
			*information = {};
		}

		if (result == 1 && information != nullptr) {
			const int status = status_of(*child);
			information->si_signo = SIGCHLD;
			information->si_code = WIFEXITED(status) ? CLD_EXITED : CLD_KILLED;
			information->si_pid = child->pid;
			information->si_uid = getuid();
			information->si_status = WIFEXITED(status) ? WEXITSTATUS(status) : WTERMSIG(status);
		}
	}
	return result == INTERRUPTED ? interrupted() : result == -1 ? -1 : 0;
}

int px4_posix_system(const char *command)
{
	pthread_testcancel();

	if (command == nullptr) {
		return 1;
	}

	struct sigaction ignore {};

	struct sigaction interrupt, quit;

	ignore.sa_handler = SIG_IGN;

	sigaction(SIGINT, &ignore, &interrupt); // Ctrl-C is for the command

	sigaction(SIGQUIT, &ignore, &quit);

	Program program;

	Descriptors descriptors;

	pid_t pid = -1;

	int error = prepare_shell(command, program);

	error = error != 0 ? error : start(program, environ, descriptors, {}, pid);
	const int status = error == 0 ? status_at_end(pid) : 127 << 8; // as if the shell had said that it cannot run

	sigaction(SIGINT, &interrupt, nullptr);
	sigaction(SIGQUIT, &quit, nullptr);
	return status;
}

FILE *px4_posix_popen(const char *command, const char *mode)
{
	const bool reads = mode[0] == 'r';
	int fds[2];

	if ((!reads && mode[0] != 'w') || (mode[1] != '\0' && strcmp(mode + 1, "e") != 0)) {
		errno = EINVAL;
		return nullptr;
	}

	if (px4_posix_pipe(fds, O_CLOEXEC) == -1) {
		return nullptr;
	}

	const int own = fds[reads ? 0 : 1];
	const int other = fds[reads ? 1 : 0];
	Program program;
	pid_t pid = -1;
	int error = prepare_shell(command, program);

	if (error == 0) {
		Descriptors descriptors;
		error = start(program, environ, descriptors, {{px4_posix_spawn_actions::Kind::dup2, other, reads ? STDOUT_FILENO : STDIN_FILENO, "", 0, 0}},
		pid);
	}

	px4_posix_close(other);
	Stream *const stream = error == 0 ? open_stream(own, reads ? O_RDONLY : O_WRONLY) : nullptr;

	if (stream == nullptr) {
		px4_posix_close(own);
		errno = error != 0 ? error : ENOMEM;
		return nullptr;
	}

	if (mode[1] != 'e') {
		px4_posix_fcntl(own, F_SETFD, 0);
	}

	stream->child = pid;
	return reinterpret_cast<FILE *>(stream);
}

int px4_posix_pclose(FILE *file)
{
	pid_t child = 0;
	{
		const Access access(file);

		if (access.stream() != nullptr) {
			child = access.stream()->child;
		}
	}

	if (child == 0) {
		return fail(ECHILD);
	}

	px4_posix_fclose(file);
	return status_at_end(child);
}

pid_t px4_posix_getpid(void) { return static_cast<pid_t>(GetCurrentProcessId()); }

pid_t px4_posix_getppid(void)
{
	ULONG_PTR information[6] {}; // PROCESS_BASIC_INFORMATION, of which <winternl.h> hides the last member
	NtQueryInformationProcess(GetCurrentProcess(), ProcessBasicInformation, information, sizeof(information), nullptr);
	const DWORD parent = static_cast<DWORD>(information[5]);

	// If the parent is gone, another program can have its number. That one is younger than this process
	const Handle process(OpenProcess(PROCESS_QUERY_LIMITED_INFORMATION, FALSE, parent));
	const bool is_hidden = !process && GetLastError() == ERROR_ACCESS_DENIED; // it has more rights, but it is there
	FILETIME theirs{}, ours{}, ignored;
	DWORD code = 0;
	const bool is_parent = process && GetExitCodeProcess(process.get(), &code) && code == STILL_ACTIVE
			       && GetProcessTimes(process.get(), &theirs, &ignored, &ignored, &ignored)
			       && GetProcessTimes(GetCurrentProcess(), &ours, &ignored, &ignored, &ignored) && CompareFileTime(&theirs, &ours) <= 0;
	return is_parent || is_hidden ? static_cast<pid_t>(parent) : 1; // the number of init, which adopts orphans
}
