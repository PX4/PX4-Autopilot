/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file test_windows_descriptors.cpp
 *
 * What the layer promises for descriptors where POSIX says nothing, and what only exists on Windows: the console as a
 * terminal, descriptors that the C runtime closes, the handles behind them, and the pipes behind a socket with a name.
 */

#include "files.h"
#include "processes.h"
#include "signals.h"
#include "sockets.h"
#include "threads.h"

#include <fcntl.h>
#include <poll.h>
#include <signal.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/stat.h>
#include <sys/uio.h>
#include <sys/un.h>
#include <sys/wait.h>
#include <termios.h>
#include <time.h>

#include <algorithm>
#include <atomic>
#include <thread>
#include <vector>

#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#include <io.h>
#include <sddl.h>

using conformance::Fd;
using conformance::Stopwatch;
using conformance::wine_version;

namespace
{

/** What a child finds wrong. It has no streams for the output of GoogleTest, so it reports with its exit code. */
class Findings
{
public:
	void expect(bool condition, int line)
	{
		if (!condition && _count++ == 0) {
			_first_line = line;
		}
	}

	/** 0, or the line of the first check that failed. */
	int result() const { return _first_line; }

private:
	int _count{0};
	int _first_line{0};
};

#define CHECK_IN_CHILD(condition) findings.expect(condition, __LINE__)

/** Runs a child in a console that only the test can see, and types when the child asks for it. */
class PseudoConsole
{
public:
	struct Step {
		const char *prompt;
		std::string keys; ///< nothing: the window becomes larger, or closes
		bool closes = false;
	};

	PseudoConsole()
	{
		const HMODULE kernel = GetModuleHandleW(L"kernel32.dll");
		_create = reinterpret_cast<Create>(reinterpret_cast<void *>(GetProcAddress(kernel, "CreatePseudoConsole")));
		_resize = reinterpret_cast<Resize>(reinterpret_cast<void *>(GetProcAddress(kernel, "ResizePseudoConsole")));
		_close = reinterpret_cast<Close>(reinterpret_cast<void *>(GetProcAddress(kernel, "ClosePseudoConsole")));
		HANDLE input = nullptr, printed = nullptr;

		if (_create && CreatePipe(&input, &_keyboard, nullptr, 0) && CreatePipe(&_screen, &printed, nullptr, 0)) {
			_create(COORD{100, 30}, input, printed, 0, &_console);
			CloseHandle(input);
			CloseHandle(printed); // so that the reader sees the end
		}

		_reader = std::thread([this] {
			char block[4096];
			DWORD length;

			while (ReadFile(_screen, block, sizeof(block), &length, nullptr) && length)
			{
				const std::lock_guard<std::mutex> lock(_mutex);
				_output.append(block, length);
			}
		});
	}

	~PseudoConsole()
	{
		close();
		_reader.join();
		CloseHandle(_keyboard);
		CloseHandle(_screen);
	}

	bool available() const { return _console != nullptr; }

	std::string output()
	{
		const std::lock_guard<std::mutex> lock(_mutex);
		return _output;
	}

	/** Returns the exit code of the child, or -1 if it does not end. */
	int run(const std::string &child, const std::vector<Step> &steps)
	{
		SIZE_T size = 0;
		InitializeProcThreadAttributeList(nullptr, 1, 0, &size);
		std::vector<char> room(size);
		STARTUPINFOEXA start{};
		start.StartupInfo.cb = sizeof(start);
		start.StartupInfo.dwFlags = STARTF_USESTDHANDLES; // null handles: the child takes the console and not our streams
		start.lpAttributeList = reinterpret_cast<LPPROC_THREAD_ATTRIBUTE_LIST>(room.data());
		constexpr DWORD_PTR kPseudoConsole = 0x00020016; // PROC_THREAD_ATTRIBUTE_PSEUDOCONSOLE
		InitializeProcThreadAttributeList(start.lpAttributeList, 1, 0, &size);
		UpdateProcThreadAttribute(start.lpAttributeList, 0, kPseudoConsole, _console, sizeof(_console), nullptr, nullptr);
		std::string line = "\"" + conformance::program() + "\" --child " + child;
		PROCESS_INFORMATION process{};

		if (!CreateProcessA(nullptr, line.data(), nullptr, nullptr, FALSE, EXTENDED_STARTUPINFO_PRESENT, nullptr, nullptr, &start.StartupInfo,
				    &process)) {
			ADD_FAILURE() << "error " << GetLastError() << " of " << line;
			return -1;
		}

		const Stopwatch time;
		size_t step = 0, seen = 0;

		while (WaitForSingleObject(process.hProcess, 20) == WAIT_TIMEOUT && time.seconds() < 40) {
			const size_t at = step < steps.size() ? output().find(steps[step].prompt, seen) : std::string::npos;

			if (at == std::string::npos) {
				continue;
			}

			seen = at + strlen(steps[step].prompt);
			Sleep(200); // the child is in its read() by then
			DWORD written;

			if (steps[step].closes) {
				close();

			} else if (steps[step].keys.empty()) {
				_resize(_console, COORD{120, 40});

			} else {
				WriteFile(_keyboard, steps[step].keys.data(), static_cast<DWORD>(steps[step].keys.size()), &written, nullptr);
			}

			step++;
		}

		DWORD code = 0;
		GetExitCodeProcess(process.hProcess, &code);

		if (code == STILL_ACTIVE) {
			TerminateProcess(process.hProcess, 99);
			WaitForSingleObject(process.hProcess, 5000);
		}

		CloseHandle(process.hThread);
		CloseHandle(process.hProcess);
		return code == STILL_ACTIVE ? -1 : static_cast<int>(code);
	}

private:
	void close()
	{
		if (_console) {
			_close(_console);
			_console = nullptr;
		}
	}

	using Create = HRESULT(WINAPI *)(COORD, HANDLE, HANDLE, DWORD, void **);
	using Resize = HRESULT(WINAPI *)(void *, COORD);
	using Close = void (WINAPI *)(void *);

	Create _create;
	Resize _resize;
	Close _close;
	void *_console{nullptr};
	HANDLE _keyboard{nullptr};
	HANDLE _screen{nullptr};
	std::mutex _mutex;
	std::string _output;
	std::thread _reader;
};

/** Runs a child without a console and without streams, as a service can. Returns its exit code. */
DWORD run_detached(const std::string &child)
{
	std::string line = "\"" + conformance::program() + "\" --child " + child;
	STARTUPINFOA start{};
	start.cb = sizeof(start);
	PROCESS_INFORMATION process{};
	DWORD code = STILL_ACTIVE;

	if (!CreateProcessA(nullptr, line.data(), nullptr, nullptr, FALSE, DETACHED_PROCESS, nullptr, nullptr, &start, &process)) {
		ADD_FAILURE() << "error " << GetLastError() << " of " << line;
		return code;
	}

	EXPECT_EQ(WaitForSingleObject(process.hProcess, 30000), WAIT_OBJECT_0);
	EXPECT_TRUE(GetExitCodeProcess(process.hProcess, &code));
	CloseHandle(process.hThread);
	CloseHandle(process.hProcess);
	return code;
}

void say(const std::string &text) { EXPECT_EQ(write(STDOUT_FILENO, text.data(), text.size()), static_cast<ssize_t>(text.size())); }

/** One read() of the standard input. */
std::string typed(size_t size = 256)
{
	std::string text(size, '\0');
	const ssize_t length = read(STDIN_FILENO, text.data(), size);
	text.resize(length > 0 ? length : 0);
	return text;
}

volatile sig_atomic_t console_signal;

/** The keys of the mode of pxh, up to a q. */
std::string typed_keys()
{
	std::string keys, key;

	while (!(key = typed(1)).empty() && key != "q") {
		keys += key;
	}

	return keys;
}

const std::string kKeys("a\x1b[A\x1b[B\x1b[C\x1b[D\x1b[H\x1b[F\x1b[3~\x7f\tz\n\x04\xc3\xa9\x1bOP\x1b[15~\x1bx\0\xf0\x9f\x98\x80", 45);

} // namespace

/** What a shell does with its terminal, in a console with 30 lines of 100 columns. */
CHILD(console_lines_and_keys)
{
	Findings findings;
	char name[64];
	winsize size{};
	termios first, settings;
	CHECK_IN_CHILD(isatty(STDIN_FILENO) && isatty(STDOUT_FILENO) && isatty(STDERR_FILENO));
	CHECK_IN_CHILD(ttyname_r(STDIN_FILENO, name, sizeof(name)) == 0);
	CHECK_IN_CHILD(ioctl(STDOUT_FILENO, TIOCGWINSZ, &size) == 0 && size.ws_row == 30 && size.ws_col == 100);
	CHECK_IN_CHILD(tcgetattr(STDIN_FILENO, &first) == 0);
	CHECK_IN_CHILD((first.c_lflag & (ICANON | ECHO | ISIG)) == (ICANON | ECHO | ISIG));

	// WHEN: lines are typed, with mistakes
	say("line> ");
	CHECK_IN_CHILD(typed() == "hello w\xc3\xb6rld\n");
	say("end> ");
	CHECK_IN_CHILD(typed().empty());
	say("edit> ");
	CHECK_IN_CHILD(typed() == "four\n");
	say("umlaut> ");
	CHECK_IN_CHILD(typed() == "o\n");
	say("two lines> ");
	CHECK_IN_CHILD(typed(4) == "aaaa");
	CHECK_IN_CHILD(typed() == "bb\n");
	CHECK_IN_CHILD(typed() == "cc\n");

	// WHEN: every key is to arrive at once, and a part of a line is typed already
	int available = 0;
	settings = first;
	settings.c_lflag &= ~(ICANON | ECHO);
	say("part> ");
	usleep(500000);
	CHECK_IN_CHILD(ioctl(STDIN_FILENO, FIONREAD, &available) == 0 && available == 0);
	CHECK_IN_CHILD(tcsetattr(STDIN_FILENO, TCSANOW, &settings) == 0);
	CHECK_IN_CHILD(typed() == "par");
	say("raw> ");
	CHECK_IN_CHILD(typed_keys() == kKeys);
	pollfd entry{STDIN_FILENO, POLLIN, 0};
	CHECK_IN_CHILD(poll(&entry, 1, 50) == 0);

	// WHEN: the Enter key is to be changed, or not
	constexpr struct { tcflag_t flags; const char *keys; } CHANGES[] {{ICRNL, "\n\nq"}, {0, "\r\nq"}, {IGNCR, "\nq"}, {INLCR, "\r\rq"}};

	for (const auto &change : CHANGES) {
		termios changed = settings;
		changed.c_iflag = (changed.c_iflag & ~static_cast<tcflag_t>(ICRNL)) | change.flags;
		changed.c_lflag |= ECHO;
		CHECK_IN_CHILD(tcsetattr(STDIN_FILENO, TCSANOW, &changed) == 0);
		say("enter> ");
		std::string keys;

		while (keys.empty() || keys.back() != 'q') {
			keys += typed();
		}

		CHECK_IN_CHILD(keys == change.keys);
	}

	CHECK_IN_CHILD(tcsetattr(STDIN_FILENO, TCSANOW, &settings) == 0);

	// WHEN: Ctrl+\ is pressed
	struct sigaction action {};
	action.sa_handler = [](int number) { console_signal = number; };
	CHECK_IN_CHILD(sigaction(SIGQUIT, &action, nullptr) == 0);
	say("quit> ");
	errno = 0;
	CHECK_IN_CHILD(read(STDIN_FILENO, name, 1) == -1 && errno == EINTR && console_signal == SIGQUIT);

	// WHEN: requests come that mean nothing or little for a console
	CHECK_IN_CHILD(tcsendbreak(STDOUT_FILENO, 0) == 0);
	CHECK_IN_CHILD(ioctl(STDOUT_FILENO, 0x7777, &available) == -1 && errno == ENOTTY);
	CHECK_IN_CHILD(ioctl(STDOUT_FILENO, TIOCSWINSZ, &size) == 0 || errno == EINVAL);

	// WHEN: keys are typed before the program looks
	say("ahead> ");
	CHECK_IN_CHILD(poll(&entry, 1, 10000) == 1);
	usleep(200000);
	CHECK_IN_CHILD(ioctl(STDIN_FILENO, FIONREAD, &available) == 0 && available == 3);
	CHECK_IN_CHILD(tcflush(STDIN_FILENO, TCIFLUSH) == 0);
	CHECK_IN_CHILD(ioctl(STDIN_FILENO, FIONREAD, &available) == 0 && available == 0);

	// WHEN: a read ends after a time
	termios timed = settings;
	timed.c_cc[VMIN] = 0;
	timed.c_cc[VTIME] = 1;
	CHECK_IN_CHILD(tcsetattr(STDIN_FILENO, TCSANOW, &timed) == 0);
	CHECK_IN_CHILD(typed().empty());
	CHECK_IN_CHILD(tcsetattr(STDIN_FILENO, TCSADRAIN, &settings) == 0);

	// WHEN: the output is suspended for a while
	CHECK_IN_CHILD(tcflow(STDOUT_FILENO, TCOOFF) == 0);
	std::thread resume([] {
		usleep(50000);
		tcflow(STDOUT_FILENO, TCOON);
	});
	const Stopwatch time;
	say("held\n");
	CHECK_IN_CHILD(time.ms() >= 40);
	resume.join();
	CHECK_IN_CHILD(tcdrain(STDOUT_FILENO) == 0);

	// WHEN: the console is opened by its name, and a character is written in pieces
	const Fd terminal{open("/dev/tty", O_RDWR)};
	CHECK_IN_CHILD(terminal >= 0 && isatty(terminal));
	CHECK_IN_CHILD(write(terminal, "\xc3", 1) == 1);
	CHECK_IN_CHILD(write(terminal, "\xa9\n", 2) == 2);
	CHECK_IN_CHILD(tcsetattr(STDIN_FILENO, TCSANOW, &first) == 0);
	return findings.result();
}

CHILD(console_signals)
{
	Findings findings;
	termios first;
	char data[8];
	struct sigaction action {};
	action.sa_handler = [](int signal) { console_signal = signal; };
	CHECK_IN_CHILD(sigaction(SIGINT, &action, nullptr) == 0);
	CHECK_IN_CHILD(tcgetattr(STDIN_FILENO, &first) == 0);

	// WHEN: Ctrl+C is pressed in the middle of a line. THEN: the line is gone, unless the program wants to keep it
	for (tcflag_t keep : {tcflag_t{0}, tcflag_t{NOFLSH}}) {
		termios settings = first;
		settings.c_lflag |= keep;
		CHECK_IN_CHILD(tcsetattr(STDIN_FILENO, TCSANOW, &settings) == 0);
		console_signal = 0;
		say(keep ? "keep> " : "drop> ");
		errno = 0;
		CHECK_IN_CHILD(read(STDIN_FILENO, data, sizeof(data)) == -1 && errno == EINTR);
		CHECK_IN_CHILD(console_signal == SIGINT);
		say("rest> ");
		CHECK_IN_CHILD(typed() == (keep ? "abcd\n" : "cd\n"));
	}

	// WHEN: Ctrl+C is a key like the others
	termios settings = first;
	settings.c_lflag &= ~(ICANON | ISIG);
	CHECK_IN_CHILD(tcsetattr(STDIN_FILENO, TCSANOW, &settings) == 0);
	console_signal = 0;
	say("key> ");
	CHECK_IN_CHILD(typed(1) == "\x03" && console_signal == 0);
	CHECK_IN_CHILD(tcsetattr(STDIN_FILENO, TCSANOW, &first) == 0);

	// WHEN: the window changes
	winsize size{};
	say("resize> ");

	for (int i = 0; i < 200 && ioctl(STDOUT_FILENO, TIOCGWINSZ, &size) == 0 && size.ws_col == 100; i++) {
		usleep(20000);
	}

	CHECK_IN_CHILD(size.ws_row == 40 && size.ws_col == 120);
	return findings.result();
}

TEST(WindowsConsole, CarriesLinesAndKeys)
{
	PseudoConsole console;

	if (!console.available() || wine_version() == 9) {
		GTEST_SKIP() << "no pseudo console. That of Wine 9 does not start programs in it";
	}

	const std::string keys("a\x1b[A\x1b[B\x1b[C\x1b[D\x1b[H\x1b[F\x1b[3~\x7f\tz\r\x04\xc3\xa9\x1bOP\x1b[15~\x1bx\0\xf0\x9f\x98\x80q", 46);
	EXPECT_EQ(console.run("console_lines_and_keys", {{"line>", "helo\x7flo w\xc3\xb6rld\r"}, {"end>", "\x04"}, {"edit>", "one two\x15" "four\r"},
		{"umlaut>", "\xc3\xb6\x7fo\r"}, {"two lines>", "aaaabb\rcc\r"}, {"part>", "par"}, {"raw>", keys},
		{"enter>", "\r\nq"}, {"enter>", "\r\nq"}, {"enter>", "\r\nq"}, {"enter>", "\r\nq"}, {"quit>", "\x1c"}, {"ahead>", "xyz"}
	}), 0) << "is the line of the first check that failed\n" << console.output();
}

TEST(WindowsConsole, MakesSignalsAndChangesItsSize)
{
	PseudoConsole console;

	if (!console.available() || wine_version() > 0) {
		GTEST_SKIP() << "the pseudo console of Wine ends when it reads Ctrl+C";
	}

	EXPECT_EQ(console.run("console_signals", {{"drop>", "ab\x03"}, {"rest>", "cd\r"}, {"keep>", "ab\x03"}, {"rest>", "cd\r"}, {"key>", "\x03"}, {"resize>", ""}}),
	0)
			<< "is the line of the first check that failed\n" << console.output();
}

CHILD(console_closes)
{
	// GIVEN: a program that sets its terminal back before it ends, as the shell of px4 does
	Findings findings;
	termios first;
	struct sigaction action {};
	action.sa_handler = [](int signal) { console_signal = signal; };
	CHECK_IN_CHILD(sigaction(SIGHUP, &action, nullptr) == 0);
	CHECK_IN_CHILD(tcgetattr(STDIN_FILENO, &first) == 0);
	termios settings = first;
	settings.c_lflag &= ~(ICANON | ECHO);
	CHECK_IN_CHILD(tcsetattr(STDIN_FILENO, TCSANOW, &settings) == 0);

	// WHEN: the window closes
	say("pxh> ");
	errno = 0;
	char key;
	CHECK_IN_CHILD(read(STDIN_FILENO, &key, 1) == -1 && errno == EINTR && console_signal == SIGHUP);
	tcsetattr(STDIN_FILENO, TCSANOW, &first); // fails if the console is gone already
	return findings.result();
}

TEST(WindowsConsole, LetsAProgramEndWhenItsWindowCloses)
{
	PseudoConsole console;

	if (!console.available() || wine_version() == 9) {
		GTEST_SKIP() << "no pseudo console. That of Wine 9 does not start programs in it";
	}

	// THEN: the program ends by itself. Windows ends it after five seconds with 0xc000013a
	EXPECT_EQ(console.run("console_closes", {{"pxh>", "", true}}), 0) << "is the line of the first check that failed, or a code of Windows";
}

CHILD(without_console)
{
	Findings findings;
	CHECK_IN_CHILD(GetConsoleWindow() == nullptr);
	CHECK_IN_CHILD(open("/dev/tty", O_RDWR) == -1 && errno == ENXIO);
	CHECK_IN_CHILD(!isatty(STDIN_FILENO));
	return findings.result();
}

CHILD(without_streams)
{
	// WHEN: it opens files and prints something
	Findings findings;
	std::vector<Fd> files;
	files.reserve(3);

	for (const char *name : {"one", "two", "three"}) {
		files.emplace_back(open((args.at(0) + "/" + name).c_str(), O_CREAT | O_RDWR, 0600));
	}

	printf("PX4 starting.\n");
	fprintf(stderr, "ERROR\n");
	fflush(stdout);

	// THEN: the files have other numbers than the streams, and the text is in none of them
	for (const Fd &file : files) {
		struct stat status {};
		CHECK_IN_CHILD(file > STDERR_FILENO);
		CHECK_IN_CHILD(fstat(file, &status) == 0 && status.st_size == 0);
	}

	char data;
	CHECK_IN_CHILD(read(STDIN_FILENO, &data, 1) == 0);
	return findings.result();
}

TEST(WindowsConsole, NeedNotExist)
{
	EXPECT_EQ(run_detached("without_console"), 0u) << "is the line of the first check that failed";
}

using WindowsStreams = conformance::TempDirectory;

TEST_F(WindowsStreams, NeedNotExist)
{
	EXPECT_EQ(run_detached("without_streams \"" + directory() + "\""), 0u) << "is the line of the first check that failed";
}

TEST(WindowsSerial, APortThatDoesNotExistIsAFileThatDoesNotExist)
{
	for (const char *name : {"COM4000", "\\\\.\\COM4000", "//./COM4000", "/dev/ttyS3999"}) {
		EXPECT_ERRNO(open(name, O_RDWR | O_NOCTTY), {ENOENT, ENXIO});
	}
}

/**
 * A serial port of Windows with nothing connected to it, such as COM2 of the runners of GitHub. Its name is in the
 * environment variable CONFORMANCE_PORT. The tests do not choose a port themselves, because it may lead to a vehicle.
 */
class WindowsPort : public testing::Test
{
protected:
	void SetUp() override
	{
		if (name == nullptr || access(name, F_OK) != 0) {
			GTEST_SKIP() << "CONFORMANCE_PORT names no serial port";
		}

		port.reset(open(name, O_RDWR | O_NOCTTY));
		ASSERT_GE(port, 0) << strerror(errno);
	}

	const char *const name = getenv("CONFORMANCE_PORT");
	Fd port;
};

TEST_F(WindowsPort, StartsAsANewTerminal)
{
	// GIVEN: a port that another program has left with 7 bits, even parity and flow control
	port.reset();
	const HANDLE other = CreateFileA(("\\\\.\\" + std::string(name)).c_str(), GENERIC_READ | GENERIC_WRITE, 0, nullptr, OPEN_EXISTING, 0,
					 nullptr);
	ASSERT_NE(other, INVALID_HANDLE_VALUE) << GetLastError();
	DCB settings{};
	settings.DCBlength = sizeof(settings);
	EXPECT_TRUE(GetCommState(other, &settings));
	settings.ByteSize = 7;
	settings.Parity = EVENPARITY;
	settings.fParity = TRUE;
	settings.fOutxCtsFlow = TRUE;
	settings.fOutX = TRUE;
	settings.fInX = TRUE;
	EXPECT_TRUE(SetCommState(other, &settings)) << GetLastError();
	CloseHandle(other);

	// WHEN: it is opened, as by mavlink, which then sets the speed only
	port.reset(open(name, O_RDWR | O_NOCTTY));
	termios state{};
	EXPECT_EQ(tcgetattr(port, &state), 0);

	// THEN: each byte arrives as it is
	EXPECT_EQ(state.c_cflag & static_cast<tcflag_t>(CSIZE | PARENB | CSTOPB | CRTSCTS), static_cast<tcflag_t>(CS8));
	EXPECT_EQ(state.c_iflag & static_cast<tcflag_t>(IXON | IXOFF), 0u);
}

TEST_F(WindowsPort, HasRoomAgainWhenTheOutputIsSent)
{
	// GIVEN: a port that takes no more for the moment
	EXPECT_EQ(fcntl(port, F_SETFL, O_NONBLOCK), 0);
	const std::string message(280, '.'); // one of MAVLink
	ssize_t length;

	for (int i = 0; i < 1000 && (length = write(port, message.data(), message.size())) > 0; i++) {}

	// WHEN: it has time to send
	pollfd entry{port, POLLOUT, 0};
	EXPECT_EQ(poll(&entry, 1, 10000), 1);

	// THEN: it takes more
	EXPECT_EQ(write(port, "x", 1), 1);
}

TEST_F(WindowsPort, NobodyWaitsForOutputThatIsSent)
{
	// GIVEN: a thread that has written something and computes since then
	std::atomic<bool> written{false}, stop{false};
	const Stopwatch time;
	conformance::Thread busy([&] {
		EXPECT_EQ(write(port, "0123456789", 10), 10);
		written = true;

		while (!stop && time.seconds() < 20) {}
	});

	while (!written) {
		usleep(1000);
	}

	usleep(100000);

	// WHEN: others want to know whether it is sent
	const Stopwatch waiting;
	EXPECT_EQ(tcdrain(port), 0);
	port.reset(); // close() waits for the output too

	// THEN: they hear of it at once
	EXPECT_LT(waiting.seconds(), 2);
	stop = true;
}

TEST_F(WindowsPort, CloseEndsAReadInAnotherThread)
{
	// GIVEN: one processor for this program, and a reader that gets it before the thread that closes the port, or after
	// it. So the reader goes on in the middle of close(), or when close() has done everything
	DWORD_PTR processors = 0, others = 0;
	EXPECT_TRUE(GetProcessAffinityMask(GetCurrentProcess(), &processors, &others));
	EXPECT_TRUE(SetProcessAffinityMask(GetCurrentProcess(), processors & (~processors + 1)));

	for (int i = 0; i < 40; i++) {
		const int priority = i % 2 ? THREAD_PRIORITY_LOWEST : THREAD_PRIORITY_HIGHEST;
		std::atomic<bool> begins{false};
		std::atomic<int> error{0};
		conformance::Thread reader([&begins, &error, priority, fd = static_cast<int>(port)] {
			SetThreadPriority(GetCurrentThread(), priority);
			char data;
			begins = true;
			error = read(fd, &data, 1) == -1 ? errno : -1;
		});

		while (!begins) {
			usleep(1000);
		}

		// WHEN: the port is closed while the other thread reads
		port.reset();
		reader.join();

		// THEN: for that thread it is no end of the data, and the port can be opened again at once
		EXPECT_EQ(error, EBADF);
		port.reset(open(name, O_RDWR | O_NOCTTY));
		EXPECT_GE(port, 0) << strerror(errno);
	}

	EXPECT_TRUE(SetProcessAffinityMask(GetCurrentProcess(), processors));
}

TEST_F(WindowsPort, CanBeInheritedWhileSomebodyReads)
{
	// GIVEN: a handle of another program, and a thread that waits in a read with it
	port.reset();
	const HANDLE handle = CreateFileA(("\\\\.\\" + std::string(name)).c_str(), GENERIC_READ | GENERIC_WRITE, 0, nullptr, OPEN_EXISTING, 0,
					  nullptr);
	ASSERT_NE(handle, INVALID_HANDLE_VALUE) << GetLastError();
	COMMTIMEOUTS none{};
	EXPECT_TRUE(SetCommTimeouts(handle, &none));
	std::atomic<DWORD> id{0};
	std::atomic<bool> ended{false};
	std::thread reader([&] {
		char data;
		DWORD count;
		id = GetCurrentThreadId();
		ReadFile(handle, &data, 1, &count, nullptr);
		ended = true;
	});

	while (id == 0) {
		usleep(1000);
	}

	const HANDLE thread = OpenThread(THREAD_TERMINATE | THREAD_QUERY_INFORMATION, FALSE, id);
	BOOL waits = FALSE;

	while (!waits && !ended && GetThreadIOPendingFlag(thread, &waits)) {
		usleep(1000);
	}

	// WHEN: the layer meets the handle for the first time
	const Fd fd{_open_osfhandle(reinterpret_cast<intptr_t>(handle), 0)};
	EXPECT_EQ(fcntl(fd, F_GETFL), O_RDWR);

	// THEN: it does not wait for the end of the read, as an answer of the port would. That would never come
	EXPECT_FALSE(ended);

	while (!ended) {
		CancelSynchronousIo(thread);
		usleep(1000);
	}

	CloseHandle(thread);
	reader.join();
}

TEST(WindowsDescriptor, ASignalEndsASendThatFindsNoRoom)
{
	// GIVEN: a pair with room for some bytes, but not for another message, and a handler that takes longer than the pause
	// after which the layer tries again
	const conformance::UnixPair pair{SOCK_DGRAM};
	std::vector<char> message(6000), received(6000);
	EXPECT_EQ(fcntl(pair.first, F_SETFL, O_NONBLOCK), 0);

	while (send(pair.first, message.data(), message.size(), 0) != -1) {}

	EXPECT_EQ(errno, EAGAIN);
	EXPECT_EQ(fcntl(pair.first, F_SETFL, 0), 0);
	static std::atomic<int> handled;
	handled = 0;
	const conformance::Handler handler(SIGUSR1, 0, [](int) { usleep(5000); ++handled; });
	std::atomic<int> result{-1};
	const conformance::Thread sender([&] { result = send(pair.first, message.data(), message.size(), 0) == -1 ? errno : 0; });

	// WHEN: signals come until the call returns, one after the other. The first one may come before it has begun
	const Stopwatch time;

	for (int sent = 0; result == -1 && time.seconds() < 20; usleep(20000)) {
		if (handled == sent) { // on a busy computer they could come faster than the handler ends
			pthread_kill(sender.id(), SIGUSR1);
			++sent;
		}
	}

	// THEN: the call says why it has ended. It does not try again and again
	EXPECT_EQ(result, EINTR);
	EXPECT_EQ(recv(pair.second, received.data(), received.size(), 0), 6000); // so that it ends in any case
}

TEST(WindowsDescriptor, TheRuntimeCanBeAskedAboutAClosedNumber)
{
	// THEN: neither the functions of the layer nor those of the runtime end the program
	EXPECT_EQ(_get_osfhandle(4000), -1);
	EXPECT_EQ(_close(4000), -1);
	EXPECT_ERRNO(fcntl(4000, F_GETFD), EBADF);
}

TEST(WindowsDescriptor, TheRuntimeCanCloseADescriptor)
{
	const int fd = open("/dev/null", O_RDWR);
	ASSERT_GE(fd, 0);

	// WHEN: code that knows nothing of the layer closes it
	EXPECT_EQ(_close(fd), 0);

	// THEN: the layer sees that, and the number can be used again
	char data;
	EXPECT_ERRNO(read(fd, &data, 1), EBADF);
	const conformance::UnixPair pair;
	EXPECT_EQ(pair.first, fd);
	EXPECT_EQ(write(pair.second, "x", 1), 1);
	EXPECT_EQ(read(pair.first, &data, 1), 1);

	// WHEN: a stream of the runtime is closed that the layer has not made
	const int second = open("/dev/null", O_RDWR);
	FILE *const stream = _fdopen(second, "r");
	ASSERT_NE(stream, nullptr);
	EXPECT_EQ(fclose(stream), 0);
	EXPECT_ERRNO(fcntl(second, F_GETFD), EBADF);
}

/** Waits for its input like the shell of px4, and writes down what it has seen. */
CHILD(listens)
{
	const std::string &file = args.at(0);
	Findings findings;
	pollfd entry{STDIN_FILENO, POLLIN, 0};
	int waiting = -1;
	CHECK_IN_CHILD(poll(&entry, 1, 50) == 0);
	CHECK_IN_CHILD(ioctl(STDIN_FILENO, FIONREAD, &waiting) == 0 && waiting == 0);
	conformance::write_file(file + ".ready", "");
	CHECK_IN_CHILD(poll(&entry, 1, 20000) == 1 && entry.revents & POLLIN);
	char line[80] {};
	CHECK_IN_CHILD(fgets(line, sizeof(line), stdin) != nullptr && strcmp(line, "shutdown\n") == 0);
	CHECK_IN_CHILD(getchar() == EOF && feof(stdin));
	conformance::write_file(file + ".new", std::to_string(findings.result()));
	return rename((file + ".new").c_str(), file.c_str());
}

/** Files in a directory of the test. */
class WineInput : public conformance::TempDirectory
{
};

TEST_F(WineInput, CanBeAPipeOfTheHost)
{
	const char *const loader = getenv("WINELOADER");

	if (wine_version() == 0 || loader == nullptr) {
		GTEST_SKIP() << "Windows has only pipes of its own";
	}

	// GIVEN: a shell of Linux that runs `(...; echo shutdown) | wine program`. Wine starts it, but gives no handle of it
	const auto host_path = [](std::string path) {
		std::replace(path.begin(), path.end(), '\\', '/');
		return path.substr(path.find(":/") + 1); // Z:/ is the root directory, and Wine writes its own path as \??\Z:\...
	};
	const std::string file = host_path(path("result"));
	std::string line = "sh -c \"(while [ ! -e '" + file + ".ready' ]; do sleep 0.01; done; echo shutdown) | '" + host_path(loader) + "' '"
			   + conformance::program() + "' --child listens '" + file + "'\"";
	STARTUPINFOA start{};
	start.cb = sizeof(start);
	PROCESS_INFORMATION process{};
	ASSERT_TRUE(CreateProcessA("Z:\\bin\\sh", line.data(), nullptr, nullptr, FALSE, 0, nullptr, nullptr, &start, &process)) << GetLastError();

	// WHEN: the program has waited for the line and has read it
	const Stopwatch time;

	while (!conformance::exists(path("result")) && time.seconds() < 30) {
		usleep(10000);
	}

	// THEN: it has seen nothing before, then the line, and then the end of the input
	ASSERT_TRUE(conformance::exists(path("result")));
	EXPECT_EQ(conformance::read_file(path("result")), "0") << "is the line of the first check that failed";
}

TEST(WindowsDescriptor, CloseEndsTheCallsOfOtherThreads)
{
	// GIVEN: descriptors on which a call waits. POSIX leaves open what close() does to it, and Linux lets it wait
	conformance::Pipe empty, full;
	conformance::TcpPair tcp;
	conformance::UnixPair local;
	Fd listener = conformance::listening_socket();
	conformance::fill(full.writer);
	EXPECT_EQ(fcntl(full.writer, F_SETFL, 0), 0);
	const auto read_byte = [](int fd) { char data; return static_cast<int>(read(fd, &data, 1)); };
	const auto write_byte = [](int fd) { return static_cast<int>(write(fd, "x", 1)); };
	const auto accept_one = [](int fd) { return accept(fd, nullptr, nullptr); };

	struct {
		const char *name;
		Fd &fd;
		int (*call)(int fd);
	} cases[] {{"read() of a pipe", empty.reader, read_byte}, {"write() to a pipe", full.writer, write_byte},
		{"read() of TCP", tcp.first, read_byte}, {"read() of AF_UNIX", local.first, read_byte}, {"accept()", listener, accept_one}
	};

	// Runs a call in a thread and returns when it waits. If the computer is so busy that it does not yet, the call finds
	// what is there after the change
	std::atomic<int> error{0};
	const auto start = [&error](int (*call)(int fd), int fd) {
		std::atomic<bool> begins{false};
		conformance::Thread caller([&begins, &error, call, fd] { begins = true; error = call(fd) == -1 ? errno : -1; });

		while (!begins) {
			usleep(1000);
		}

		usleep(50000);
		return caller;
	};

	for (auto &c : cases) {
		conformance::Thread caller = start(c.call, c.fd);

		// WHEN: another thread closes it
		const Stopwatch time;
		c.fd.reset();
		caller.join();

		// THEN: the call says that at once
		EXPECT_EQ(error, EBADF) << c.name;
		EXPECT_LT(time.seconds(), 5) << c.name;
	}

	// WHEN: dup2() puts another file in the place of the descriptor. A call that comes too late reads that one
	const Fd null{open("/dev/null", O_RDONLY)};
	error = -1;

	for (int i = 0; i < 20 && error == -1; i++) {
		conformance::Pipe target;
		conformance::Thread caller = start(read_byte, target.reader);
		EXPECT_EQ(dup2(null, target.reader), static_cast<int>(target.reader));
		caller.join();
	}

	EXPECT_EQ(error, EBADF);
}

TEST(WindowsDescriptor, TheLastNumberIsThatOfTheRuntime)
{
	// THEN: msvcrt.dll has 2048 numbers and the Universal C Runtime 8192
	const Fd fd{open("/dev/null", O_RDONLY)};
	const Fd high{dup2(fd, 8000)};
	EXPECT_TRUE(high == 8000 || errno == EBADF) << strerror(errno);
	EXPECT_ERRNO(dup2(fd, 8192), EBADF);
	EXPECT_NE(fcntl(fd, F_GETFD), -1);
}

CHILD(has_no_output) { return write(STDOUT_FILENO, "x", 1) == -1 && errno == EBADF ? 0 : 1; }

TEST(WindowsDescriptor, WhatWindowsCannotDoIsAnError)
{
	// WHEN: descriptors are to go to another process
	const conformance::UnixPair pair;
	char data[64] {};
	iovec part{data, 1};
	msghdr message{};
	message.msg_iov = &part;
	message.msg_iovlen = 1;
	message.msg_control = data;
	message.msg_controllen = sizeof(data);
	EXPECT_ERRNO(sendmsg(pair.first, &message, 0), EOPNOTSUPP);

	// WHEN: a program is to write to a pair of pipes. THEN: it has no output
	posix_spawn_file_actions_t actions;
	EXPECT_EQ(posix_spawn_file_actions_init(&actions), 0);
	EXPECT_EQ(posix_spawn_file_actions_adddup2(&actions, pair.first, STDOUT_FILENO), 0);
	const pid_t child = conformance::spawn("has_no_output", {}, &actions);
	EXPECT_EQ(posix_spawn_file_actions_destroy(&actions), 0);
	EXPECT_EQ(conformance::exit_code(conformance::status_of_child(child)), 0);

	// WHEN: a transfer needs more memory than there is
	part.iov_len = size_t{1} << 50; // more than a process can address
	EXPECT_ERRNO(readv(pair.first, &part, 1), ENOMEM);
}

/** Descriptors of every kind that needs handles of Windows. */
std::vector<int> open_everything()
{
	int fds[2] {-1, -1}, pair[2] {-1, -1};
	pipe(fds);
	socketpair(AF_UNIX, SOCK_STREAM, 0, pair);
	pollfd entry{pair[0], POLLIN, 0};
	poll(&entry, 1, 10); // needs an event for this thread
	return {fds[0], fds[1], pair[0], pair[1], socket(AF_INET, SOCK_DGRAM, 0), open("/dev/null", O_RDWR)};
}

/** Tries every number that a handle can have, because GetProcessHandleCount() of Wine returns 0. */
int open_handles()
{
	int count = 0;

	for (uintptr_t number = 4; number < 0x10000; number += 4) {
		DWORD flags;
		count += GetHandleInformation(reinterpret_cast<HANDLE>(number), &flags) != 0;
	}

	return count;
}

CHILD(opens_and_closes_everything)
{
	int handles = 0;

	for (int round = 0; round < 4; round++) {
		// WHEN: a thread uses descriptors of every kind, closes them, and ends
		conformance::Thread([] {
			for (int fd : open_everything())
			{
				EXPECT_EQ(close(fd), 0);
			}
		}).join();

		// THEN: Windows gets all handles back, also those of the thread. Some of its libraries keep a few from the first use on
		const int left = open_handles();

		if (round > 0) {
			EXPECT_LE(left, handles) << "in round " << round;
		}

		handles = left;
	}

	return testing::Test::HasFailure();
}

TEST(WindowsDescriptor, NoHandleIsLeftBehind)
{
	EXPECT_EQ(conformance::exit_code(conformance::status_of_child(conformance::spawn("opens_and_closes_everything"))), 0);
}

/** Sockets with a name in the file system. */
class WindowsSocket : public conformance::TempDirectory
{
protected:
	void SetUp() override
	{
		sockaddr_un address{};
		address.sun_family = AF_UNIX;
		const std::string name = directory().substr(directory().rfind('/') + 1) + "/server";
		strncpy(address.sun_path, name.c_str(), sizeof(address.sun_path) - 1);
		_address = address;
		_listener.reset(socket(AF_UNIX, SOCK_STREAM, 0));
		ASSERT_EQ(bind(_listener, reinterpret_cast<const sockaddr *>(&_address), sizeof(_address)), 0) << strerror(errno);
		ASSERT_EQ(listen(_listener, 5), 0);
	}

	/** The name of the pipes, which is in the file. */
	std::string pipes() const
	{
		const std::string content = conformance::read_file(path("server"));
		return content.substr(content.find("\\\\"));
	}

	sockaddr_un _address{};
	Fd _listener;
};

TEST_F(WindowsSocket, ItsNameIsOneOfWindows)
{
	const Fd fd{socket(AF_UNIX, SOCK_STREAM, 0)};
	sockaddr_un address{};
	address.sun_family = AF_UNIX;
	strcpy(address.sun_path, "what?");
	EXPECT_ERRNO(bind(fd, reinterpret_cast<const sockaddr *>(&address), sizeof(address)), EILSEQ);
}

TEST_F(WindowsSocket, OnlyItsUserMayOpenIt)
{
	// WHEN: the access list of the pipe is read
	const HANDLE pipe = CreateFileA((pipes() + "-to-server").c_str(), GENERIC_WRITE | READ_CONTROL, 0, nullptr, OPEN_EXISTING, 0, nullptr);
	ASSERT_NE(pipe, INVALID_HANDLE_VALUE) << GetLastError();
	char room[1024];
	DWORD size = 0;
	EXPECT_TRUE(GetKernelObjectSecurity(pipe, DACL_SECURITY_INFORMATION, room, sizeof(room), &size)) << GetLastError();
	BOOL is_there = FALSE, is_default = FALSE;
	ACL *list = nullptr;
	EXPECT_TRUE(GetSecurityDescriptorDacl(room, &is_there, &list, &is_default));
	ASSERT_TRUE(is_there && list);

	// THEN: it has one entry, for the user of this process
	EXPECT_EQ(list->AceCount, 1);
	ACCESS_ALLOWED_ACE *entry = nullptr;
	ASSERT_TRUE(GetAce(list, 0, reinterpret_cast<void **>(&entry)));
	HANDLE token = nullptr;
	alignas(TOKEN_USER) char user[sizeof(TOKEN_USER) + SECURITY_MAX_SID_SIZE];
	EXPECT_TRUE(OpenProcessToken(GetCurrentProcess(), TOKEN_QUERY, &token));
	EXPECT_TRUE(GetTokenInformation(token, TokenUser, user, sizeof(user), &size));
	EXPECT_TRUE(EqualSid(&entry->SidStart, reinterpret_cast<TOKEN_USER *>(user)->User.Sid));
	CloseHandle(token);
	CloseHandle(pipe);
}

TEST_F(WindowsSocket, AClientThatStopsHalfwayDoesNotBlockTheOthers)
{
	// GIVEN: a client that opens only one of the two pipes and ends
	const HANDLE half = CreateFileA((pipes() + "-to-server").c_str(), GENERIC_WRITE, 0, nullptr, OPEN_EXISTING, 0, nullptr);
	ASSERT_NE(half, INVALID_HANDLE_VALUE) << GetLastError();
	CloseHandle(half);

	// WHEN: another one connects
	const Fd client{socket(AF_UNIX, SOCK_STREAM, 0)};
	EXPECT_EQ(fcntl(_listener, F_SETFL, O_NONBLOCK), 0);
	EXPECT_ERRNO(accept(_listener, nullptr, nullptr), EAGAIN);
	EXPECT_EQ(connect(client, reinterpret_cast<const sockaddr *>(&_address), sizeof(_address)), 0) << strerror(errno);

	// THEN: it is accepted
	pollfd entry{_listener, POLLIN, 0};
	EXPECT_EQ(poll(&entry, 1, 5000), 1);
	const Fd server{accept(_listener, nullptr, nullptr)};
	ASSERT_GE(server, 0) << strerror(errno);
	char data = 0;
	EXPECT_EQ(write(client, "x", 1), 1);
	EXPECT_EQ(read(server, &data, 1), 1);
	EXPECT_EQ(data, 'x');
}
