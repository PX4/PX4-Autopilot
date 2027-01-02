/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file libc.cpp
 *
 * Functions of the C library that the runtimes of Windows do not have.
 */

#include "lock.h"
#include "path.h"

#include <px4_posix/files.h>
#include <px4_posix/threads.h>

#include <ctype.h>
#include <fcntl.h>
#include <getopt.h>
#include <libgen.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <syslog.h>

#include <algorithm>
#include <atomic>
#include <iterator>
#include <string>
#include <vector>

using namespace px4_posix;

// <string.h>

void *px4_posix_memmem(const void *text, size_t text_size, const void *part, size_t part_size)
{
	const char *begin = static_cast<const char *>(text);
	const char *end = begin + text_size;
	const char *found = std::search(begin, end, static_cast<const char *>(part), static_cast<const char *>(part) + part_size);
	return found != end || part_size == 0 ? const_cast<char *>(found) : nullptr;
}

size_t px4_posix_strlcpy(char *to, const char *from, size_t size)
{
	const size_t length = strlen(from);

	if (size > 0) {
		const size_t copied = std::min(length, size - 1);
		memcpy(to, from, copied);
		to[copied] = '\0';
	}

	return length;
}

size_t px4_posix_strlcat(char *to, const char *from, size_t size)
{
	const size_t used = strnlen(to, size);
	return used + px4_posix_strlcpy(to + used, from, size - used);
}

char *px4_posix_strdup(const char *text)
{
	return px4_posix_strndup(text, strlen(text));
}

char *px4_posix_strndup(const char *text, size_t size)
{
	const size_t length = strnlen(text, size);
	char *copy = static_cast<char *>(malloc(length + 1));

	if (copy != nullptr) {
		memcpy(copy, text, length);
		copy[length] = '\0';
	}

	return copy;
}

char *px4_posix_strsep(char **text, const char *separators)
{
	char *start = *text;

	if (start != nullptr) {
		char *end = start + strcspn(start, separators);
		*text = *end != '\0' ? end + 1 : nullptr;
		*end = '\0';
	}

	return start;
}

int px4_posix_ffsll(unsigned long long value)
{
	int position = 1;

	if (value == 0) {
		return 0;
	}

	while ((value & 1) == 0) {
		value >>= 1;
		position++;
	}

	return position;
}

namespace
{

struct Text {
	int number;
	const char *text;
};

/** The errors that ISO C and msvcrt.dll do not know. */
constexpr Text ERRORS[] = {
	{EADDRINUSE, "Address already in use"},
	{EADDRNOTAVAIL, "Cannot assign requested address"},
	{EAFNOSUPPORT, "Address family not supported"},
	{EALREADY, "Operation already in progress"},
	{EBADMSG, "Bad message"},
	{ECANCELED, "Operation canceled"},
	{ECONNABORTED, "Connection aborted"},
	{ECONNREFUSED, "Connection refused"},
	{ECONNRESET, "Connection reset by peer"},
	{EDESTADDRREQ, "Destination address required"},
	{EDQUOT, "Disk quota exceeded"},
	{EHOSTDOWN, "Host is down"},
	{EHOSTUNREACH, "No route to host"},
	{EIDRM, "Identifier removed"},
	{EINPROGRESS, "Operation in progress"},
	{EISCONN, "Socket is already connected"},
	{ELOOP, "Too many levels of symbolic links"},
	{EMSGSIZE, "Message too long"},
	{EMULTIHOP, "Multihop attempted"},
	{ENETDOWN, "Network is down"},
	{ENETRESET, "Connection dropped by the network"},
	{ENETUNREACH, "Network is unreachable"},
	{ENOBUFS, "No buffer space available"},
	{ENODATA, "No data available"},
	{ENOLINK, "Link has been severed"},
	{ENOMSG, "No message of the desired type"},
	{ENOPROTOOPT, "Protocol option not available"},
	{ENOSR, "Out of streams resources"},
	{ENOSTR, "Device not a stream"},
	{ENOTCONN, "Socket is not connected"},
	{ENOTRECOVERABLE, "State not recoverable"},
	{ENOTSOCK, "Socket operation on something else than a socket"},
	{ENOTSUP, "Operation not supported"},
	{EOPNOTSUPP, "Operation not supported on a socket"},
	{EOVERFLOW, "Value too large for the data type"},
	{EOWNERDEAD, "Owner died"},
	{EPFNOSUPPORT, "Protocol family not supported"},
	{EPROTO, "Protocol error"},
	{EPROTONOSUPPORT, "Protocol not supported"},
	{EPROTOTYPE, "Protocol wrong type for the socket"},
	{ESHUTDOWN, "Cannot send after the socket is shut down"},
	{ESOCKTNOSUPPORT, "Socket type not supported"},
	{ESTALE, "Stale file handle"},
	{ETIME, "Timer expired"},
	{ETIMEDOUT, "Connection timed out"},
	{ETOOMANYREFS, "Too many references"},
	{ETXTBSY, "Text file busy"},
};

constexpr Text SIGNALS[] = {
	{SIGABRT, "Aborted"},
	{SIGFPE, "Floating point exception"},
	{SIGILL, "Illegal instruction"},
	{SIGINT, "Interrupt"},
	{SIGSEGV, "Segmentation fault"},
	{SIGTERM, "Terminated"},
	{SIGALRM, "Alarm clock"},
	{SIGBUS, "Bus error"},
	{SIGCHLD, "Child exited"},
	{SIGCONT, "Continued"},
	{SIGHUP, "Hangup"},
	{SIGKILL, "Killed"},
	{SIGPIPE, "Broken pipe"},
	{SIGQUIT, "Quit"},
	{SIGSTOP, "Stopped"},
	{SIGTRAP, "Trace trap"},
	{SIGTSTP, "Stopped by the terminal"},
	{SIGTTIN, "Stopped by terminal input"},
	{SIGTTOU, "Stopped by terminal output"},
	{SIGURG, "Urgent data on a socket"},
	{SIGUSR1, "User defined signal 1"},
	{SIGUSR2, "User defined signal 2"},
};

template<size_t N>
const char *find_text(const Text(&texts)[N], int number)
{
	const Text *found = std::find_if(std::begin(texts), std::end(texts), [number](const Text & entry) { return entry.number == number; });
	return found != std::end(texts) ? found->text : nullptr;
}

/** A text with a number for what has no text of its own. Later calls of the same thread overwrite it. */
char *numbered(const char *kind, int number)
{
	thread_local char text[48];
	snprintf(text, sizeof(text), "Unknown %s %d", kind, number);
	return text;
}

} // namespace

char *px4_posix_strerror(int error)
{
	const char *text = find_text(ERRORS, error);

	if (text != nullptr) {
		return const_cast<char *>(text);
	}

	// The runtime has the errors of ISO C and of UNIX before 1990
	constexpr int LAST_OF_RUNTIME = EILSEQ;
	return error >= 0 && error <= LAST_OF_RUNTIME ? _sys_errlist[error] : numbered("error", error);
}

int px4_posix_strerror_r(int error, char *buffer, size_t size)
{
	return px4_posix_strlcpy(buffer, px4_posix_strerror(error), size) < size ? 0 : ERANGE;
}

char *px4_posix_strsignal(int signal)
{
	const char *text = find_text(SIGNALS, signal);
	return text != nullptr ? const_cast<char *>(text) : numbered("signal", signal);
}

// <libgen.h>

namespace
{

bool is_separator(const char *path, size_t index) { return path[index] == '/' || (path[index] == '\\' && is_windows_path(path)); }

/** The length of "/" or "C:/" at the start of a path. */
size_t root_length(const char *path)
{
	const bool has_drive = isalpha(static_cast<unsigned char>(path[0])) && path[1] == ':';
	const size_t length = has_drive ? 2 : 0;
	return is_separator(path, length) ? length + 1 : length;
}

/** The end of a path without the slashes at its end. */
size_t end_of(const char *path, size_t end)
{
	const size_t root = root_length(path);

	while (end > root && is_separator(path, end - 1)) { end--; }

	return end;
}

/** Where the last name of a path begins that ends at `end`. */
size_t start_of_name(const char *path, size_t end)
{
	const size_t root = root_length(path);

	while (end > root && !is_separator(path, end - 1)) { end--; }

	return end;
}

} // namespace

char *px4_posix_basename(char *path)
{
	static char dot[] = ".";

	if (path == nullptr || *path == '\0') {
		return dot;
	}

	const size_t end = end_of(path, strlen(path));
	path[end] = '\0';
	return end > root_length(path) ? path + start_of_name(path, end) : path;
}

char *px4_posix_dirname(char *path)
{
	static char dot[] = ".";
	const size_t end = path != nullptr ? end_of(path, start_of_name(path, end_of(path, strlen(path)))) : 0;

	if (end == 0) {
		return dot;
	}

	path[end] = '\0';
	return path;
}

// <stdlib.h>

/**
 * What _exit() and _Exit() do. Those of the runtime wait for another thread that is in exit(), that loads a library, or
 * that is at its end, for example in the destructor of a thread_local object.
 */
void px4_posix_exit_at_once(int status)
{
	TerminateProcess(GetCurrentProcess(), static_cast<UINT>(status));
	px4_posix_abort(); // not reached
}

#ifdef __MINGW32__
/**
 * With the one of msvcrt.dll, a program ends like one that has returned 3. The headers of mingw-w64 do not
 * let another header hide it, so this one takes its place in the linker. The same holds for the other two.
 */
extern "C" void abort(void) { px4_posix_abort(); }
extern "C" void _exit(int status) { px4_posix_exit_at_once(status); }
extern "C" void exit_of_iso_c(int status) __asm__("_Exit"); // the header has an inline one, and C++ allows no second
extern "C" void exit_of_iso_c(int status) { px4_posix_exit_at_once(status); }
#endif

/** What quick_exit() calls. ISO C wants room for 32. */
static void (*quick_exit_functions[32])(void);
static std::atomic<size_t> quick_exit_count{0};

int px4_posix_at_quick_exit(void (*function)(void))
{
	const size_t index = quick_exit_count++;

	if (index >= std::size(quick_exit_functions)) {
		quick_exit_count--;
		return -1;
	}

	quick_exit_functions[index] = function;
	return 0;
}

void px4_posix_quick_exit(int status)
{
	for (size_t count = quick_exit_count; count > 0; count--) { quick_exit_functions[count - 1](); }

	_exit(status);
}

int px4_posix_getsubopt(char **options, char *const tokens[], char **value)
{
	char *option = *options;
	char *end = option + strcspn(option, ",");
	*options = *end != '\0' ? end + 1 : end;
	*end = '\0';

	char *equals = strchr(option, '=');
	const size_t length = equals != nullptr ? static_cast<size_t>(equals - option) : strlen(option);

	for (int i = 0; tokens[i] != nullptr; i++) {
		if (strncmp(tokens[i], option, length) == 0 && tokens[i][length] == '\0') {
			*value = equals != nullptr ? equals + 1 : nullptr;
			return i;
		}
	}

	*value = option; // for the message of the caller
	return -1;
}

void px4_posix_qsort_r(void *base, size_t count, size_t size, int (*compare)(const void *, const void *, void *), void *argument)
{
	struct Context {
		int (*compare)(const void *, const void *, void *);
		void *argument;
	} context{compare, argument};

	qsort_s(base, count, size, [](void *context_argument, const void *a, const void *b) {
		const Context *given = static_cast<const Context *>(context_argument);
		return given->compare(a, b, given->argument);
	}, &context);
}

/** Puts random characters in place of the six X at the end of a name. False with EINVAL if there are none. */
static bool randomize(char *name)
{
	const size_t length = strlen(name);
	char *end = name + length;

	if (length < 6 || strspn(end - 6, "X") != 6) {
		errno = EINVAL;
		return false;
	}

	unsigned char bytes[6];

	if (px4_posix_getentropy(bytes, sizeof(bytes)) != 0) {
		return false;
	}

	for (int i = 0; i < 6; i++) {
		end[i - 6] = "abcdefghijklmnopqrstuvwxyz012345"[bytes[i] % 32]; // Windows does not tell A from a
	}

	return true;
}

/** Tries names until one is new. `create` returns -1 with EEXIST if it is not. */
template<typename Create>
static int create_unique(char *name, Create create)
{
	const std::string original(name);

	for (int attempt = 1; ; attempt++) {
		px4_posix_strlcpy(name, original.c_str(), original.size() + 1);

		if (!randomize(name)) {
			return -1;
		}

		const int result = create();

		if (result != -1 || errno != EEXIST || attempt == 100) {
			return result;
		}
	}
}

int px4_posix_mkostemp(char *name, int flags)
{
	return create_unique(name, [name, flags] { return px4_posix_open(AT_FDCWD, name, O_RDWR | O_CREAT | O_EXCL | flags, 0600); });
}

char *px4_posix_mkdtemp(char *name)
{
	return create_unique(name, [name] { return px4_posix_mkdir(AT_FDCWD, name, 0700); }) == 0 ? name : nullptr;
}

namespace
{

/**
 * The additive feedback generator of 4.3BSD with 31 words, x[n] = x[n - 3] + x[n - 31]. With the same
 * seed random() returns the same numbers as on Linux.
 */
class Random
{
public:
	Random() { seed(1); }

	void seed(unsigned int value)
	{
		_words[0] = value != 0 ? value : 1;

		for (int i = 1; i < WORDS; i++) {
			// 16807 * x modulo 2^31 - 1, for a signed x as in the original
			const int64_t next = 16807 * static_cast<int64_t>(static_cast<int32_t>(_words[i - 1])) % 2147483647;
			_words[i] = static_cast<uint32_t>(next < 0 ? next + 2147483647 : next);
		}

		_next = 3;

		for (int i = 0; i < 10 * WORDS; i++) {
			next();
		}
	}

	long next()
	{
		_words[_next] += _words[(_next + WORDS - 3) % WORDS];
		const uint32_t value = _words[_next];
		_next = (_next + 1) % WORDS;
		return static_cast<long>(value >> 1);
	}

private:
	static constexpr int WORDS = 31;
	uint32_t _words[WORDS];
	int _next{3};
};

SRWLOCK random_lock = SRWLOCK_INIT;

Random &generator()
{
	static Random instance;
	return instance;
}

} // namespace

long px4_posix_random(void)
{
	const LockGuard guard(random_lock);
	return generator().next();
}

void px4_posix_srandom(unsigned int seed)
{
	const LockGuard guard(random_lock);
	generator().seed(seed);
}

int px4_posix_rand_r(unsigned int *seed)
{
	*seed = *seed * 1103515245 + 12345; // the example of ISO C
	return static_cast<int>(*seed / 65536 % (RAND_MAX + 1u));
}

// <unistd.h> and <getopt.h>

void px4_posix_swab(const void *from, void *to, ssize_t count)
{
	const char *source = static_cast<const char *>(from);
	char *target = static_cast<char *>(to);

	for (ssize_t i = 0; i + 1 < count; i += 2) {
		const char first = source[i];
		target[i] = source[i + 1];
		target[i + 1] = first;
	}
}

char *optarg;
int opterr = 1;
int optind = 1;
int optopt;

namespace
{

/** One call of getopt() or getopt_long(). */
class OptionParser
{
public:
	OptionParser(int argc, char *const argv[], const char *options, const option *long_options, int *index)
		: _argc(argc), _argv(const_cast<char **>(argv)), _options(options), _long_options(long_options), _index(index)
	{
		_is_moving = long_options != nullptr && *_options != '+';
		_options += *_options == '+';
		_is_silent = *_options == ':';
	}

	int next(bool is_long_only)
	{
		static int expected = 1;
		optarg = nullptr;

		if (optind != expected || optind == 0) {
			optind = std::max(optind, 1); // the caller starts over
			group = nullptr;
		}

		const int result = group != nullptr ? short_option() : next_argument(is_long_only);
		expected = optind;
		return result;
	}

private:
	static bool is_option(const char *argument) { return argument[0] == '-' && argument[1] != '\0'; }

	int next_argument(bool is_long_only)
	{
		int position = optind;

		while (_is_moving && position < _argc && !is_option(_argv[position])) { position++; }

		if (position >= _argc || !is_option(_argv[position])) {
			return -1;
		}

		// In front of the arguments that are not options
		_skipped = position - optind;
		std::rotate(_argv + optind, _argv + position, _argv + position + 1);
		char *argument = _argv[optind];

		if (strcmp(argument, "--") == 0) {
			optind++;
			return -1;
		}

		if (_long_options != nullptr && argument[1] == '-') {
			return long_option(argument + 2);
		}

		if (_long_options != nullptr && is_long_only && find_long(argument + 1, nullptr) != nullptr) {
			return long_option(argument + 1);
		}

		group = argument + 1;
		return short_option();
	}

	int short_option()
	{
		const char letter = *group++;
		const char *found = letter != ':' ? strchr(_options, letter) : nullptr;
		const bool is_last = *group == '\0';
		char *rest = group;

		if (is_last) {
			group = nullptr;
			optind++;
		}

		if (found == nullptr) {
			return refuse(letter, "unknown option", std::string(1, letter));
		}

		if (found[1] != ':') {
			return letter;
		}

		if (!is_last) {
			optarg = rest;
			group = nullptr;
			optind++;

		} else if (found[2] != ':' && !take_argument()) { // "x::" is GNU's way to say that it is optional
			const int result = refuse(letter, "missing argument for option", std::string(1, letter));
			return _is_silent ? ':' : result;
		}

		return letter;
	}

	/** The argument of an option in the next element of argv. */
	bool take_argument()
	{
		const int position = optind + _skipped;

		if (position >= _argc) {
			return false;
		}

		std::rotate(_argv + optind, _argv + position, _argv + position + 1);
		optarg = _argv[optind++];
		return true;
	}

	/** The option with this name or the only one that starts with it. */
	const option *find_long(const char *name, bool *is_ambiguous) const
	{
		const size_t length = strcspn(name, "=");
		const option *found = nullptr;

		for (const option *candidate = _long_options; candidate->name != nullptr; candidate++) {
			if (strncmp(candidate->name, name, length) != 0) {
				continue;
			}

			if (candidate->name[length] == '\0') {
				return candidate;
			}

			if (found != nullptr && is_ambiguous != nullptr) {
				*is_ambiguous = true;
			}

			found = candidate;
		}

		return found;
	}

	int long_option(char *name)
	{
		bool is_ambiguous = false;
		const option *found = find_long(name, &is_ambiguous);
		char *value = strchr(name, '=');
		optind++;

		if (found == nullptr || (is_ambiguous && strlen(found->name) != strcspn(name, "="))) {
			return refuse(0, found == nullptr ? "unknown option" : "ambiguous option", name);
		}

		if (value != nullptr && found->has_arg == no_argument) {
			return refuse(found->flag == nullptr ? found->val : 0, "option takes no argument", found->name);
		}

		if (value != nullptr) {
			optarg = value + 1;

		} else if (found->has_arg == required_argument && !take_argument()) {
			const int result = refuse(found->flag == nullptr ? found->val : 0, "missing argument for option", found->name);
			return _is_silent ? ':' : result;
		}

		if (_index != nullptr) {
			*_index = static_cast<int>(found - _long_options);
		}

		if (found->flag != nullptr) {
			*found->flag = found->val;
			return 0;
		}

		return found->val;
	}

	int refuse(int letter, const char *reason, const std::string &name) const
	{
		optopt = letter;

		if (opterr != 0 && !_is_silent) {
			fprintf(stderr, "%s: %s -- %s\n", _argv[0], reason, name.c_str());
		}

		return '?';
	}

	static char *group; ///< what is left of several options in one argument, as in "-abc"

	int _argc;
	char **_argv;
	const char *_options;
	const option *_long_options;
	int *_index;
	int _skipped{0};
	bool _is_moving;
	bool _is_silent;
};

char *OptionParser::group;

} // namespace

int px4_posix_getopt(int argc, char *const argv[], const char *options)
{
	return OptionParser(argc, argv, options, nullptr, nullptr).next(false);
}

int px4_posix_getopt_long(int argc, char *const argv[], const char *options, const struct option *long_options, int *index,
			  int is_long_only)
{
	return OptionParser(argc, argv, options, long_options, index).next(is_long_only != 0);
}

// <syslog.h>

namespace
{

SRWLOCK log_lock = SRWLOCK_INIT; ///< guards these
std::string log_name;
int log_options;
int log_mask = LOG_UPTO(LOG_DEBUG);

} // namespace

void px4_posix_openlog(const char *name, int options, int facility)
{
	(void)facility; // the messages are not sorted by it
	const LockGuard guard(log_lock);
	log_name = name != nullptr ? name : "";
	log_options = options;
}

void px4_posix_closelog(void) { px4_posix_openlog(nullptr, 0, 0); }

int px4_posix_setlogmask(int mask)
{
	const LockGuard guard(log_lock);
	const int old_mask = log_mask;
	log_mask = mask != 0 ? mask : log_mask;
	return old_mask;
}

void px4_posix_vsyslog(int priority, const char *format, va_list arguments)
{
	const int error = errno;
	std::string full_format;

	for (const char *next = format; *next != '\0'; next++) {
		if (next[0] == '%' && next[1] == 'm') {
			full_format += px4_posix_strerror(error); // none of them has a % in it
			next++;

		} else {
			full_format += *next;

			if (next[0] == '%' && next[1] != '\0') {
				full_format += *++next;
			}
		}
	}

	char text[1024];
	vsnprintf(text, sizeof(text), full_format.c_str(), arguments);

	bool is_wanted;
	bool is_printed;
	std::string line;
	{
		const SharedLockGuard guard(log_lock);
		is_wanted = (log_mask & LOG_MASK(LOG_PRI(priority))) != 0;
		is_printed = (log_options & LOG_PERROR) != 0;
		line = log_name;

		if (log_options & LOG_PID) {
			line += '[' + std::to_string(GetCurrentProcessId()) + ']';
		}
	}
	line += (line.empty() ? "" : ": ") + std::string(text) + '\n';

	if (is_wanted) {
		std::wstring wide;
		to_wide(line.c_str(), wide);
		OutputDebugStringW(wide.c_str());
	}

	if (is_wanted && is_printed) {
		fputs(line.c_str(), stderr);
	}

	errno = error;
}
