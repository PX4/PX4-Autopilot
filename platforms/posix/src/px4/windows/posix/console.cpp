/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file console.cpp
 *
 * The console as a POSIX terminal: Windows Terminal, the older console window, and a terminal of Linux
 * under Wine.
 *
 * Windows reports keys. This file makes the bytes of them that a terminal sends, among them the
 * sequences of the arrow keys, and does what the line discipline of a POSIX system does: it collects
 * and edits a line in canonical mode, and echoes. The line input of Windows itself is not used,
 * because a thread that waits in it hears of no signal and cannot wait for anything else.
 *
 * Text is UTF-8 on the side of the program. Windows interprets the sequences for colours and the
 * cursor after it has been told to. When the program ends, the console gets back the modes it had.
 */

#include "path.h"
#include "terminal.h"

#include <fcntl.h>
#include <limits.h>
#include <signal.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <deque>
#include <string>

namespace px4_posix
{

namespace
{

/** The console of this process. All its descriptors share the attributes and the input. */
class ConsoleDevice
{
public:
	/** Never destroyed: threads may still write while the program ends. */
	static ConsoleDevice &get()
	{
		static ConsoleDevice &device = *new ConsoleDevice;
		return device;
	}

	/** Fails with ENXIO if the process has no console. */
	int prepare_output();
	int prepare_input();

	/** These return what read() and write() do, without waiting. */
	ssize_t read(void *buffer, size_t count);
	ssize_t write(const char *text, size_t length);

	/** Whether a read() that wants so many bytes has something to return, be it the end of the input. */
	bool is_readable(size_t bytes);
	size_t available_bytes();
	void discard_input();

	/** tcflow() */
	void stop_output(bool stop) { _output_is_stopped = stop; }
	bool output_is_stopped() const { return _output_is_stopped; }

	HANDLE input() const { return _input; }
	HANDLE output() const { return _output; }

	struct termios attributes();
	int set_attributes(const struct termios &attributes);

private:
	ConsoleDevice();

	static HANDLE open(const wchar_t *name);
	static void restore();

	void set_input_mode();
	void take_events();
	void on_key(const KEY_EVENT_RECORD &key);
	void accept(const std::string &text);
	bool send_signal(cc_t character);
	void edit_line(const std::string &text);
	void echo(const std::string &text);
	bool erase_last();
	size_t ready_bytes() const;
	ssize_t print(const std::string &text);

	SRWLOCK _input_lock = SRWLOCK_INIT; ///< guards the members below
	HANDLE _input{INVALID_HANDLE_VALUE};
	DWORD _first_input_mode{0};
	struct termios _attributes {};
	wchar_t _high_surrogate{0};
	std::string _line;               ///< canonical mode: what is typed since the last end of a line
	std::deque<std::string> _ready;  ///< what can be read. In canonical mode one line each, and an empty one is the end

	SRWLOCK _output_lock = SRWLOCK_INIT; ///< guards the members below
	HANDLE _output{INVALID_HANDLE_VALUE};
	DWORD _first_output_mode{0};
	UINT _first_code_page{0};
	std::string _incomplete; ///< the first bytes of a character whose rest comes with the next write()
	std::atomic<bool> _output_is_stopped{false};
};

ConsoleDevice::ConsoleDevice()
{
	_attributes.c_iflag = ICRNL;
	_attributes.c_oflag = OPOST | ONLCR;
	_attributes.c_cflag = CREAD | CS8;
	_attributes.c_lflag = ISIG | ICANON | IEXTEN | ECHO | ECHOE | ECHOK;
	_attributes.c_cc[VINTR] = 3;
	_attributes.c_cc[VEOF] = 4;
	_attributes.c_cc[VKILL] = 21;
	_attributes.c_cc[VQUIT] = 28;
	_attributes.c_cc[VERASE] = 127;
	_attributes.c_cc[VMIN] = 1;
	_attributes.c_ispeed = B38400;
	_attributes.c_ospeed = B38400;
}

HANDLE ConsoleDevice::open(const wchar_t *name)
{
	return CreateFileW(name, GENERIC_READ | GENERIC_WRITE, FILE_SHARE_READ | FILE_SHARE_WRITE, nullptr, OPEN_EXISTING, 0, nullptr);
}

/** The modes belong to the console and not to the program, so the shell would find them changed. */
void ConsoleDevice::restore()
{
	const ConsoleDevice &device = get();

	if (device._input != INVALID_HANDLE_VALUE) {
		SetConsoleMode(device._input, device._first_input_mode);
	}

	if (device._output != INVALID_HANDLE_VALUE) {
		SetConsoleMode(device._output, device._first_output_mode);
		SetConsoleOutputCP(device._first_code_page);
	}
}

int ConsoleDevice::prepare_output()
{
	const LockGuard guard(_output_lock);

	if (_output != INVALID_HANDLE_VALUE) {
		return 0;
	}

	const HANDLE output = open(L"CONOUT$");

	if (output == INVALID_HANDLE_VALUE) {
		return fail(ENXIO); // the console is gone
	}

	GetConsoleMode(output, &_first_output_mode);

	_output = output;
	_first_code_page = GetConsoleOutputCP();
	SetConsoleMode(output, _first_output_mode | ENABLE_PROCESSED_OUTPUT | ENABLE_WRAP_AT_EOL_OUTPUT | ENABLE_VIRTUAL_TERMINAL_PROCESSING);
	SetConsoleOutputCP(CP_UTF8); // for text that std::cout writes without the layer
	atexit(restore);
	return 0;
}

int ConsoleDevice::prepare_input()
{
	const LockGuard guard(_input_lock);

	if (_input != INVALID_HANDLE_VALUE) {
		return 0;
	}

	const HANDLE input = open(L"CONIN$");

	if (input == INVALID_HANDLE_VALUE) {
		return fail(ENXIO); // the console is gone
	}

	GetConsoleMode(input, &_first_input_mode);

	_input = input;
	set_input_mode();
	atexit(restore);
	return 0;
}

void ConsoleDevice::set_input_mode()
{
	constexpr DWORD OWN = ENABLE_LINE_INPUT | ENABLE_ECHO_INPUT | ENABLE_PROCESSED_INPUT | ENABLE_VIRTUAL_TERMINAL_INPUT
			      | ENABLE_MOUSE_INPUT | ENABLE_WINDOW_INPUT;

	// With ENABLE_PROCESSED_INPUT, Ctrl+C is a signal at once, also while no thread reads
	const bool ctrl_c = (_attributes.c_lflag & ISIG) && _attributes.c_cc[VINTR] == 3;
	SetConsoleMode(_input, (_first_input_mode & ~OWN) | (ctrl_c ? ENABLE_PROCESSED_INPUT : 0));
}

struct termios ConsoleDevice::attributes()
{
	const LockGuard guard(_input_lock);
	return _attributes;
}

int ConsoleDevice::set_attributes(const struct termios &attributes)
{
	constexpr tcflag_t INPUT_FLAGS = ICRNL | IGNCR | INLCR;
	constexpr tcflag_t OUTPUT_FLAGS = OPOST | ONLCR;
	constexpr tcflag_t LOCAL_FLAGS = ISIG | ICANON | ECHO | ECHOE | ECHOK | ECHONL | NOFLSH;

	if (prepare_input() != 0 || prepare_output() != 0) {
		return -1; // the console is gone
	}

	const LockGuard guard(_input_lock);

	if ((_attributes.c_lflag & ICANON) && !(attributes.c_lflag & ICANON) && !_line.empty()) {
		_ready.push_back(_line); // what is typed already can be read at once
		_line.clear();
	}

	_attributes.c_iflag = (_attributes.c_iflag & ~INPUT_FLAGS) | (attributes.c_iflag & INPUT_FLAGS);
	_attributes.c_oflag = (_attributes.c_oflag & ~OUTPUT_FLAGS) | (attributes.c_oflag & OUTPUT_FLAGS);
	_attributes.c_lflag = (_attributes.c_lflag & ~LOCAL_FLAGS) | (attributes.c_lflag & LOCAL_FLAGS);
	std::copy_n(attributes.c_cc, NCCS, _attributes.c_cc);

	// Windows cannot suspend a program, and no thread would read Ctrl+Q while the only reader is stopped
	_attributes.c_cc[VSUSP] = _attributes.c_cc[VSTART] = _attributes.c_cc[VSTOP] = _POSIX_VDISABLE;
	set_input_mode();

	// Without DISABLE_NEWLINE_AUTO_RETURN, Windows does for a line feed what ONLCR asks for
	const bool translates = (_attributes.c_oflag & (OPOST | ONLCR)) == (OPOST | ONLCR);
	DWORD mode;

	if (GetConsoleMode(_output, &mode)) {
		SetConsoleMode(_output, translates ? mode & ~DISABLE_NEWLINE_AUTO_RETURN : mode | DISABLE_NEWLINE_AUTO_RETURN);
	}

	return 0;
}

/** The number of bytes at the end of a text that are the start of a character. */
size_t incomplete_bytes(const std::string &text)
{
	for (size_t back = 1; back <= 3 && back <= text.size(); ++back) {
		const unsigned char byte = static_cast<unsigned char>(text[text.size() - back]);

		if (byte >= 0xc0) {
			const size_t needed = byte >= 0xf0 ? 4 : byte >= 0xe0 ? 3 : 2;
			return needed > back ? back : 0;
		}

		if (byte < 0x80) {
			break;
		}
	}

	return 0;
}

ssize_t ConsoleDevice::write(const char *text, size_t length)
{
	return output_is_stopped() ? fail(EAGAIN) : print(std::string(text, length));
}

ssize_t ConsoleDevice::print(const std::string &text)
{
	const LockGuard guard(_output_lock);
	std::string bytes = _incomplete + text;
	_incomplete = bytes.substr(bytes.size() - incomplete_bytes(bytes));
	bytes.resize(bytes.size() - _incomplete.size());

	const int size = MultiByteToWideChar(CP_UTF8, 0, bytes.data(), static_cast<int>(bytes.size()), nullptr, 0);
	std::wstring wide(size, L'\0');
	MultiByteToWideChar(CP_UTF8, 0, bytes.data(), static_cast<int>(bytes.size()), &wide[0], size);

	for (size_t done = 0; done < wide.size();) {
		DWORD written = 0;

		if (!WriteConsoleW(_output, wide.data() + done, static_cast<DWORD>(std::min<size_t>(wide.size() - done, 8192)), &written, nullptr)
		    || !written) {
			return fail(EIO); // the console is gone
		}

		done += written;
	}

	return static_cast<ssize_t>(text.size());
}

/** What a terminal sends for a key that is no character. Empty for keys that send nothing. */
std::string key_sequence(WORD key, DWORD state)
{
	static constexpr struct {
		WORD key;
		const char *number; ///< the sequence is ESC [ number ~, or ESC [ letter if there is none
		char letter;
	} KEYS[] {
		{VK_UP, nullptr, 'A'}, {VK_DOWN, nullptr, 'B'}, {VK_RIGHT, nullptr, 'C'}, {VK_LEFT, nullptr, 'D'},
		{VK_HOME, nullptr, 'H'}, {VK_END, nullptr, 'F'}, {VK_INSERT, "2", 0}, {VK_DELETE, "3", 0},
		{VK_PRIOR, "5", 0}, {VK_NEXT, "6", 0}, {VK_F1, nullptr, 'P'}, {VK_F2, nullptr, 'Q'}, {VK_F3, nullptr, 'R'},
		{VK_F4, nullptr, 'S'}, {VK_F5, "15", 0}, {VK_F6, "17", 0}, {VK_F7, "18", 0}, {VK_F8, "19", 0}, {VK_F9, "20", 0},
		{VK_F10, "21", 0}, {VK_F11, "23", 0}, {VK_F12, "24", 0},
	};

	const int modifier = 1 + ((state & SHIFT_PRESSED) ? 1 : 0) + ((state & (LEFT_ALT_PRESSED | RIGHT_ALT_PRESSED)) ? 2 : 0)
			     + ((state & (LEFT_CTRL_PRESSED | RIGHT_CTRL_PRESSED)) ? 4 : 0);

	for (const auto &entry : KEYS) {
		if (entry.key != key) {
			continue;
		}

		const std::string suffix = modifier > 1 ? ";" + std::to_string(modifier) : "";

		if (entry.number) {
			return std::string("\033[") + entry.number + suffix + "~";
		}

		if (key >= VK_F1 && key <= VK_F4 && modifier == 1) {
			return std::string("\033O") + entry.letter;
		}

		return "\033[" + (modifier > 1 ? "1" + suffix : "") + entry.letter;
	}

	return "";
}

void ConsoleDevice::on_key(const KEY_EVENT_RECORD &key)
{
	const wchar_t character = key.uChar.UnicodeChar;

	// A character that is typed as a number with the Alt key arrives when that key is released. Windows
	// reports those that the keyboard does not have in the same way
	if (!key.bKeyDown && !(key.wVirtualKeyCode == VK_MENU && character)) {
		return;
	}

	std::string text;

	if (character >= 0xd800 && character < 0xdc00) {
		_high_surrogate = character; // the next character is the other half. There may be keys in between
		return;
	}

	if (key.wVirtualKeyCode == VK_BACK) {
		text = (key.dwControlKeyState & (LEFT_CTRL_PRESSED | RIGHT_CTRL_PRESSED)) ? "\b" : "\177"; // as terminals do

	} else if (character) {
		const wchar_t pair[2] {_high_surrogate, character};
		text = _high_surrogate ? to_utf8(pair, 2) : to_utf8(&character, 1);
		_high_surrogate = 0;

	} else if (key.wVirtualKeyCode == '2' && (key.dwControlKeyState & (LEFT_CTRL_PRESSED | RIGHT_CTRL_PRESSED))) {
		text = std::string(1, '\0');

	} else {
		text = key_sequence(key.wVirtualKeyCode, key.dwControlKeyState);
	}

	// With Alt, a terminal sends an escape first. AltGr is Alt and Ctrl together and makes characters
	if (character && (key.dwControlKeyState & LEFT_ALT_PRESSED) && !(key.dwControlKeyState & LEFT_CTRL_PRESSED)) {
		text.insert(0, 1, '\033');
	}

	for (int i = 0; i < std::max<int>(key.wRepeatCount, 1) && !text.empty(); ++i) {
		accept(text);
	}
}

/** A control character shows as ^X. */
std::string shown_form(const std::string &text)
{
	const unsigned char first = static_cast<unsigned char>(text[0]);
	const bool is_control = text.size() == 1 && first < ' ' && first != '\n' && first != '\t';
	return is_control ? std::string("^") + static_cast<char>(first + '@') : text;
}

void ConsoleDevice::accept(const std::string &text)
{
	std::string input = text;

	if (input == "\r") {
		if (_attributes.c_iflag & IGNCR) {
			return;
		}

		if (_attributes.c_iflag & ICRNL) {
			input = "\n";
		}

	} else if (input == "\n" && (_attributes.c_iflag & INLCR)) {
		input = "\r";
	}

	if (input.size() == 1 && send_signal(static_cast<cc_t>(input[0]))) {
		return;
	}

	if (_attributes.c_lflag & ICANON) {
		edit_line(input);
		return;
	}

	if (_ready.empty()) {
		_ready.emplace_back();
	}

	_ready.back() += input;

	if (_attributes.c_lflag & ECHO) {
		echo(input);
	}
}

/**
 * Sends a signal to this process from another thread, as Windows does for Ctrl+C. If the thread that reads
 * the keys sent it, the handler would run before that thread waits, and nothing would interrupt its wait.
 */
void raise_from_elsewhere(int signal)
{
	const HANDLE thread = CreateThread(nullptr, 0, [](void *number) -> DWORD {
		sigset_t all;
		sigfillset(&all);
		pthread_sigmask(SIG_BLOCK, &all, nullptr); // the signal is for the threads of the program
		kill(getpid(), static_cast<int>(reinterpret_cast<intptr_t>(number)));
		return 0;
	}, reinterpret_cast<void *>(static_cast<intptr_t>(signal)), 0, nullptr);

	if (thread) {
		CloseHandle(thread);
	}
}

/** What ISIG says about the special characters. Ctrl+C comes here only if Windows does not take it. */
bool ConsoleDevice::send_signal(cc_t character)
{
	const cc_t *const special = _attributes.c_cc;
	const int signal = character == special[VINTR] ? SIGINT : character == special[VQUIT] ? SIGQUIT : 0;

	if (!(_attributes.c_lflag & ISIG) || character == _POSIX_VDISABLE || !signal) {
		return false;
	}

	if (!(_attributes.c_lflag & NOFLSH)) {
		_line.clear();
		_ready.clear();
	}

	raise_from_elsewhere(signal);
	return true;
}

void ConsoleDevice::edit_line(const std::string &text)
{
	const cc_t character = text.size() == 1 ? static_cast<cc_t>(text[0]) : 0;

	if (character && character == _attributes.c_cc[VERASE]) {
		erase_last();
		return;
	}

	if (character && character == _attributes.c_cc[VKILL]) {
		while (erase_last()) {}

		return;
	}

	const bool is_end = character && character == _attributes.c_cc[VEOF];

	if (!is_end) {
		_line += text;

		if ((_attributes.c_lflag & ECHO) || (character == '\n' && (_attributes.c_lflag & ECHONL))) {
			echo(text);
		}
	}

	if (is_end || character == '\n' || (character && character == _attributes.c_cc[VEOL])) {
		_ready.push_back(_line); // empty: the end of the input
		_line.clear();
	}
}

/** Removes the last character of the line that is being typed. */
bool ConsoleDevice::erase_last()
{
	if (_line.empty()) {
		return false;
	}

	while (_line.size() > 1 && (_line.back() & 0xc0) == 0x80) {
		_line.pop_back();
	}

	const std::string last = shown_form(_line.substr(_line.size() - 1));
	_line.pop_back();

	if (_attributes.c_lflag & ECHO) {
		echo(last.size() > 1 ? "\b \b\b \b" : "\b \b");
	}

	return true;
}

void ConsoleDevice::echo(const std::string &text)
{
	if (prepare_output() == 0) {
		print(shown_form(text));
	}
}

void ConsoleDevice::take_events()
{
	DWORD count;

	while (GetNumberOfConsoleInputEvents(_input, &count) && count) {
		INPUT_RECORD records[32];

		if (!ReadConsoleInputW(_input, records, std::min<DWORD>(count, 32), &count)) {
			break; // the console is gone
		}

		for (DWORD i = 0; i < count; ++i) {
			if (records[i].EventType == KEY_EVENT) {
				on_key(records[i].Event.KeyEvent);
			}
		}
	}
}

size_t ConsoleDevice::ready_bytes() const
{
	size_t bytes = 0;

	for (const std::string &text : _ready) {
		bytes += text.size();
	}

	return bytes;
}

size_t ConsoleDevice::available_bytes()
{
	const LockGuard guard(_input_lock);
	take_events();
	return ready_bytes();
}

bool ConsoleDevice::is_readable(size_t bytes)
{
	const LockGuard guard(_input_lock);
	take_events();
	const bool is_at_end = !_ready.empty() && _ready.front().empty();
	return is_at_end || ready_bytes() >= bytes;
}

ssize_t ConsoleDevice::read(void *buffer, size_t count)
{
	const LockGuard guard(_input_lock);
	take_events();

	if (_ready.empty()) {
		return fail(EAGAIN);
	}

	std::string &text = _ready.front();
	const size_t length = text.copy(static_cast<char *>(buffer), count);
	text.erase(0, length);

	if (text.empty()) {
		_ready.pop_front();
	}

	return static_cast<ssize_t>(length);
}

void ConsoleDevice::discard_input()
{
	const LockGuard guard(_input_lock);
	FlushConsoleInputBuffer(_input);
	_ready.clear();
	_line.clear();
}

} // namespace

void on_interrupt_key()
{
	ConsoleDevice &device = ConsoleDevice::get();

	if (!(device.attributes().c_lflag & NOFLSH)) {
		device.discard_input();
	}
}

class Console final : public Terminal
{
public:
	/** @param handle becomes that of the object */
	Console(HANDLE handle, int open_flags) : Terminal(Kind::console, open_flags), _handle(handle) {}
	~Console() override { CloseHandle(_handle); }

	std::string name() const override { return "/dev/tty"; }

	ssize_t read(void *buffer, size_t count) override
	{
		return _device.prepare_input() == 0 ? _device.read(buffer, count) : -1;
	}

	ssize_t write(const void *buffer, size_t count) override
	{
		return _device.prepare_output() == 0 ? _device.write(static_cast<const char *>(buffer), count) : -1;
	}

	int ioctl(unsigned long request, void *argument) override
	{
		if (request != FIONREAD) {
			return Terminal::ioctl(request, argument);
		}

		if (_device.prepare_input() != 0) {
			return -1; // the console is gone
		}

		*static_cast<int *>(argument) = static_cast<int>(std::min<size_t>(_device.available_bytes(), INT_MAX));
		return 0;
	}

	int get_attributes(struct termios &attributes) override
	{
		attributes = _device.attributes();
		return 0;
	}

	int set_attributes(const struct termios &attributes) override { return _device.set_attributes(attributes); }
	bool is_sending() override { return false; }

	int discard(bool input, bool) override
	{
		if (input) {
			if (_device.prepare_input() != 0) {
				return -1; // the console is gone
			}

			_device.discard_input();
		}

		return 0;
	}

	int flow(int action) override
	{
		// The console has no other side to which it could send TCIOFF and TCION
		if (action == TCOOFF || action == TCOON) {
			_device.stop_output(action == TCOOFF);
		}

		return 0;
	}

	int set_break(bool) override { return 0; } // POSIX: nothing happens if the terminal is no line

	int get_size(struct winsize &size) override
	{
		CONSOLE_SCREEN_BUFFER_INFO information;

		if (_device.prepare_output() != 0 || !GetConsoleScreenBufferInfo(_device.output(), &information)) {
			return fail(ENOTTY); // the console is gone
		}

		size = {};
		size.ws_row = static_cast<unsigned short>(information.srWindow.Bottom - information.srWindow.Top + 1);
		size.ws_col = static_cast<unsigned short>(information.srWindow.Right - information.srWindow.Left + 1);
		return 0;
	}

	int set_size(const struct winsize &size) override
	{
		if (_device.prepare_output() != 0) {
			return -1; // the console is gone
		}

		// The window must never be larger than the buffer behind it
		const SMALL_RECT smallest{0, 0, 0, 0};
		const COORD buffer{static_cast<SHORT>(size.ws_col), static_cast<SHORT>(size.ws_row)};
		const SMALL_RECT window{0, 0, static_cast<SHORT>(size.ws_col - 1), static_cast<SHORT>(size.ws_row - 1)};
		return SetConsoleWindowInfo(_device.output(), TRUE, &smallest) && SetConsoleScreenBufferSize(_device.output(), buffer)
		       && SetConsoleWindowInfo(_device.output(), TRUE, &window) ? 0 : fail(EINVAL);
	}

	short poll(short events) override
	{
		const short writable = _device.output_is_stopped() ? 0 : WRITABLE;

		if (!(events & READABLE) || _device.prepare_input() != 0) {
			return writable;
		}

		return static_cast<short>(writable | (_device.is_readable(static_cast<size_t>(readable_bytes())) ? READABLE : 0));
	}

	DWORD watch(Waiter &waiter, short events) override
	{
		constexpr DWORD UNTIL_RESUMED_MS = 20;

		if (events & READABLE) {
			waiter.handle = _device.input(); // is signalled while there are events
		}

		return (events & WRITABLE) && _device.output_is_stopped() ? UNTIL_RESUMED_MS : INFINITE;
	}

	void unwatch(Waiter &waiter) override { waiter.handle = nullptr; }

	HANDLE handle() const override { return _handle; }

private:
	ReadRules read_rules() const override
	{
		const struct termios attributes = _device.attributes();
		return (attributes.c_lflag & ICANON) ? ReadRules{1, 0} : ReadRules{attributes.c_cc[VMIN], attributes.c_cc[VTIME]};
	}

	ConsoleDevice &_device{ConsoleDevice::get()};
	const HANDLE _handle;
};

bool is_console(const char *path)
{
	return strcmp(path, "/dev/tty") == 0 || strcmp(path, "/dev/console") == 0;
}

Terminal *open_console(const char *path, int flags)
{
	if (!is_console(path)) {
		errno = 0;
		return nullptr;
	}

	const bool reads = (flags & O_ACCMODE) == O_RDONLY;
	const HANDLE handle = CreateFileW(reads ? L"CONIN$" : L"CONOUT$", GENERIC_READ | GENERIC_WRITE, FILE_SHARE_READ | FILE_SHARE_WRITE,
					  nullptr, OPEN_EXISTING, 0, nullptr);

	if (handle == INVALID_HANDLE_VALUE) {
		errno = ENXIO; // the process has no terminal
		return nullptr;
	}

	return new Console(handle, flags);
}

Object *adopt_console(HANDLE handle, int flags)
{
	const HANDLE process = GetCurrentProcess();
	HANDLE duplicate;
	DWORD mode;

	if (!GetConsoleMode(handle, &mode)) {
		errno = 0;
		return nullptr;
	}

	if (!DuplicateHandle(process, handle, process, &duplicate, 0, FALSE, DUPLICATE_SAME_ACCESS)) {
		fail_windows(); // Windows has no handles left
		return nullptr;
	}

	if (!GetNumberOfConsoleInputEvents(handle, &mode)) {
		ConsoleDevice::get().prepare_output(); // it is the output, which std::cout uses without the layer
	}

	return new Console(duplicate, flags);
}

} // namespace px4_posix
