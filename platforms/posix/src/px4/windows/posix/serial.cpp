/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file serial.cpp
 *
 * Serial ports as descriptors, for GPS receivers, telemetry radios and flight controllers.
 *
 * A port has the name that Windows gives it, COM3, or /dev/ttyS2 as on Cygwin and MSYS2.
 *
 * It is always in what POSIX calls non-canonical mode: Windows has no lines, no echo, no signals and no
 * translation of characters for a port, and its driver always receives. The flags for these stay as
 * they are, so tcsetattr() followed by tcgetattr() shows what is in effect.
 *
 * Only one descriptor can have a port open, and copies of it by dup(). open() fails with EBUSY otherwise.
 */

#include "guarded_handle.h"
#include "terminal.h"

#include <fcntl.h>
#include <string.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <time.h>

#include <algorithm>
#include <iterator>

namespace px4_posix
{

namespace
{

constexpr int MOST_PORTS = 4096; // Windows gives out no higher number

/** The number n of COMn, or 0 if the path is not that of a port. */
int port_number(const char *path)
{
	int first = 0; // of the names with a number

	for (const char *prefix : {"\\\\.\\", "//./"}) {
		if (strncmp(path, prefix, 4) == 0) {
			path += 4;
			break;
		}
	}

	if (_strnicmp(path, "COM", 3) == 0) {
		path += 3;

	} else if (strncmp(path, "/dev/ttyS", 9) == 0) {
		path += 9;
		first = 1; // ttyS0 is COM1

	} else {
		return 0;
	}

	int number = 0;
	int digits = 0;

	for (; *path >= '0' && *path <= '9' && digits < 4; ++path, ++digits) {
		number = number * 10 + (*path - '0');
	}

	number += first;
	return digits && !*path && number <= MOST_PORTS ? number : 0;
}

std::wstring device_name(int number)
{
	return L"COM" + std::to_wstring(number);
}

bool exists(int number)
{
	wchar_t target[MAX_PATH];
	return number && (QueryDosDeviceW(device_name(number).c_str(), target, MAX_PATH) || GetLastError() == ERROR_INSUFFICIENT_BUFFER);
}

/** The ports that this process has open. Windows refuses a second handle by itself, but Wine does not. */
std::atomic<bool> is_open[MOST_PORTS + 1];

/** An event for an operation, which puts nothing into the completion port. Windows looks at the lowest bit. */
HANDLE without_packet(HANDLE event)
{
	return reinterpret_cast<HANDLE>(reinterpret_cast<uintptr_t>(event) | 1);
}

constexpr int64_t NS_PER_MS = 1000000;

/** The parities of Windows, and their flags in c_cflag. */
constexpr struct {
	BYTE parity;
	tcflag_t flags;
} PARITIES[] {
	{NOPARITY, 0}, {EVENPARITY, PARENB}, {ODDPARITY, PARENB | PARODD},
	{SPACEPARITY, PARENB | CMSPAR}, {MARKPARITY, PARENB | CMSPAR | PARODD}
};

} // namespace

class SerialPort final : public Terminal
{
public:
	SerialPort(HANDLE port, int number, int open_flags);
	~SerialPort() override;

	std::string name() const override { return "COM" + std::to_string(_number); }

	ssize_t read(void *buffer, size_t count) override;
	ssize_t write(const void *buffer, size_t count) override;
	int ioctl(unsigned long request, void *argument) override;

	int get_attributes(struct termios &attributes) override;
	int set_attributes(const struct termios &attributes) override;
	bool is_sending() override;
	int discard(bool input, bool output) override;
	int flow(int action) override;
	int set_break(bool on) override;

	int get_size(struct winsize &size) override
	{
		size = {}; // unknown
		return 0;
	}

	int set_size(const struct winsize &) override { return fail(ENOTTY); }

	short poll(short events) override;
	DWORD watch(Waiter &waiter, short events) override;
	void unwatch(Waiter &waiter) override;

	void close() override;
	HANDLE handle() const override { return nullptr; }

	bool set_up();

private:
	using Use = GuardedHandle::Use;

	ReadRules read_rules() const override { return {_minimum, _time}; }

	/**
	 * Output that is on its way. write() returns when the bytes are in here, as a POSIX system
	 * returns when they are in the queue of the terminal. Windows sends the parts one after the other.
	 */
	struct Part {
		OVERLAPPED operation;
		char data[256];
	};

	static constexpr unsigned int PARTS = 16;

	/** Whether write() can use the next part. */
	bool has_room()
	{
		take_packets();
		return HasOverlappedIoCompleted(&_parts[_next].operation);
	}

	/** Whether Windows still has a part to send. */
	bool has_parts()
	{
		take_packets();
		return std::any_of(std::begin(_parts), std::end(_parts), [](const Part & part) { return !HasOverlappedIoCompleted(&part.operation); });
	}

	void take_packets();
	static int available(HANDLE port);

	/** The error of a call that has not reached the device: it is unplugged, or another thread has called close(). */
	static int no_device(HANDLE port) { return fail(port == INVALID_HANDLE_VALUE ? EBADF : EIO); }

	int set_lines(int lines, int mask);

	GuardedHandle _port;
	const int _number;

	/**
	 * What write() has taken has to go out, also if the calling thread ends. Windows cancels the operations
	 * of a thread when it ends, except for those that report to a completion port and have no event. So each
	 * part puts a packet in here when it is sent.
	 */
	const HANDLE _completion_port;

	Part _parts[PARTS] {};
	unsigned int _next{0}; ///< the part that is used next, and the oldest one

	std::atomic<unsigned int> _minimum{1}; ///< VMIN
	std::atomic<unsigned int> _time{0};    ///< VTIME, tenths of a second
	std::atomic<int> _lines{TIOCM_DTR | TIOCM_RTS};
	DWORD _events{0}; ///< written by Windows when a wait has ended
};

SerialPort::SerialPort(HANDLE port, int number, int open_flags) :
	Terminal(Kind::serial, open_flags),
	_port(port),
	_number(number),
	_completion_port(CreateIoCompletionPort(port, nullptr, 0, 1024)) // with less, a thread that is busy would keep others from the packets
{
}

SerialPort::~SerialPort()
{
	CloseHandle(_completion_port);
}

/** Sets what does not depend on tcsetattr(). */
bool SerialPort::set_up()
{
	const Use use(_port);
	DCB settings{};
	settings.DCBlength = sizeof(settings);

	if (!GetCommState(use.handle, &settings)) {
		return false; // it is no serial port
	}

	// A new terminal has 8 bits, no parity, one stop bit and no flow control, and MAVLink and uXRCE-DDS rely on that.
	// A port has what the last program has left, and at first the default of its driver, which can be 7 bits
	settings.ByteSize = 8;
	settings.Parity = NOPARITY;
	settings.fParity = FALSE;
	settings.StopBits = ONESTOPBIT;
	settings.fOutxCtsFlow = FALSE;
	settings.fRtsControl = RTS_CONTROL_ENABLE;
	settings.fOutX = FALSE;
	settings.fInX = FALSE;

	settings.fBinary = TRUE;
	settings.fAbortOnError = FALSE; // otherwise a byte with an error stops the port until ClearCommError()
	settings.fNull = FALSE;
	settings.fErrorChar = FALSE;
	settings.fOutxDsrFlow = FALSE;
	settings.fDsrSensitivity = FALSE;
	settings.fDtrControl = DTR_CONTROL_ENABLE;

	// ReadFile() returns at once with the bytes that are there, WriteFile() has no limit
	COMMTIMEOUTS timeouts{MAXDWORD, 0, 0, 0, 0};

	// Room for half a second at 921600 bit/s, because a simulation can keep a reader from its work
	SetupComm(use.handle, 65536, 4096);
	return SetCommState(use.handle, &settings) && SetCommTimeouts(use.handle, &timeouts) && SetCommMask(use.handle, EV_RXCHAR);
}

/** Bytes that can be read, or -1 if the port is gone. */
int SerialPort::available(HANDLE port)
{
	DWORD errors;
	COMSTAT status;
	return ClearCommError(port, &errors, &status) ? static_cast<int>(status.cbInQue) : -1;
}

ssize_t SerialPort::read(void *buffer, size_t count)
{
	const Use use(_port);
	const int bytes = available(use.handle);

	if (bytes < 0) {
		// An unplugged device is the end of the data, on other systems too
		return use.handle == INVALID_HANDLE_VALUE ? fail(EBADF) : 0;
	}

	if (bytes == 0) {
		return fail(EAGAIN); // Wine waits in ReadFile() for the first byte, whatever the timeouts say
	}

	OVERLAPPED operation{};
	operation.hEvent = without_packet(this_threads_event());
	DWORD transferred = 0;

	if (!ReadFile(use.handle, buffer, static_cast<DWORD>(std::min<size_t>(count, bytes)), &transferred, &operation)
	    && (GetLastError() != ERROR_IO_PENDING || !GetOverlappedResult(use.handle, &operation, &transferred, TRUE))) {
		return 0; // the device is unplugged
	}

	return transferred ? static_cast<ssize_t>(transferred) : fail(EAGAIN);
}

/**
 * Takes the packets of the parts that are sent out of the completion port. Only then does Windows write into the
 * OVERLAPPED of a part that it is sent (learn.microsoft.com/en-us/windows/win32/fileio/i-o-completion-ports). So this
 * comes before every look at one. Wine writes into it at once.
 */
void SerialPort::take_packets()
{
	DWORD size;
	ULONG_PTR key;
	OVERLAPPED *operation;

	do {
		operation = nullptr; // stays so if there is no packet
		GetQueuedCompletionStatus(_completion_port, &size, &key, &operation, 0);
	} while (operation);
}

ssize_t SerialPort::write(const void *buffer, size_t count)
{
	const Use use(_port);
	const char *const data = static_cast<const char *>(buffer);
	size_t written = 0;

	while (written < count && has_room()) {
		Part &part = _parts[_next];
		const size_t size = std::min(count - written, sizeof(part.data));
		std::copy_n(data + written, size, part.data);
		part.operation = OVERLAPPED{};

		if (!WriteFile(use.handle, part.data, static_cast<DWORD>(size), nullptr, &part.operation) && GetLastError() != ERROR_IO_PENDING) {
			part.operation.Internal = 0; // the device is unplugged. See operation_started()
			return written ? static_cast<ssize_t>(written) : no_device(use.handle);
		}

		written += size;
		_next = (_next + 1) % PARTS;
	}

	return written ? static_cast<ssize_t>(written) : fail(EAGAIN);
}

int SerialPort::set_lines(int lines, int mask)
{
	const Use use(_port);

	if (((mask & TIOCM_DTR) && !EscapeCommFunction(use.handle, (lines & TIOCM_DTR) ? SETDTR : CLRDTR))
	    || ((mask & TIOCM_RTS) && !EscapeCommFunction(use.handle, (lines & TIOCM_RTS) ? SETRTS : CLRRTS))) {
		return fail_windows();
	}

	_lines = (_lines & ~mask) | (lines & mask);
	return 0;
}

int SerialPort::ioctl(unsigned long request, void *argument)
{
	constexpr int OUTPUT_LINES = TIOCM_DTR | TIOCM_RTS;
	int *const value = static_cast<int *>(argument);

	switch (request) {
	case FIONREAD: {
			const Use use(_port);
			const int bytes = available(use.handle);
			*value = std::max(bytes, 0);
			return bytes < 0 ? no_device(use.handle) : 0;
		}

	case TIOCOUTQ: {
			const Use use(_port);
			DWORD errors;
			COMSTAT status;

			if (!ClearCommError(use.handle, &errors, &status)) {
				return no_device(use.handle);
			}

			*value = static_cast<int>(status.cbOutQue);
			return 0;
		}

	case TIOCMGET: {
			const Use use(_port);
			DWORD status;

			if (!GetCommModemStatus(use.handle, &status)) {
				return fail_windows();
			}

			*value = _lines | ((status & MS_CTS_ON) ? TIOCM_CTS : 0) | ((status & MS_DSR_ON) ? TIOCM_DSR : 0)
				 | ((status & MS_RLSD_ON) ? TIOCM_CD : 0) | ((status & MS_RING_ON) ? TIOCM_RI : 0);
			return 0;
		}

	case TIOCMSET:
		return set_lines(*value, OUTPUT_LINES);

	case TIOCMBIS:
		return set_lines(*value, *value & OUTPUT_LINES);

	case TIOCMBIC:
		return set_lines(0, *value & OUTPUT_LINES);

	case TIOCSBRK:
		return set_break(true);

	case TIOCCBRK:
		return set_break(false);

	case TIOCEXCL: // Windows opens a port only once
		return 0;

	default:
		return Terminal::ioctl(request, argument);
	}
}

int SerialPort::get_attributes(struct termios &attributes)
{
	const Use use(_port);
	DCB settings{};
	settings.DCBlength = sizeof(settings);

	if (!GetCommState(use.handle, &settings)) {
		return no_device(use.handle);
	}

	attributes = {};
	attributes.c_iflag = (settings.fParity ? INPCK : 0) | (settings.fOutX ? IXON : 0) | (settings.fInX ? IXOFF : 0);
	attributes.c_cflag = CREAD | CLOCAL | HUPCL | static_cast<tcflag_t>(settings.ByteSize - 5) << 4
			     | (settings.StopBits != ONESTOPBIT ? CSTOPB : 0)
			     | (settings.fRtsControl == RTS_CONTROL_HANDSHAKE ? CRTSCTS : 0);

	for (const auto &entry : PARITIES) {
		attributes.c_cflag |= entry.parity == settings.Parity ? entry.flags : 0;
	}

	attributes.c_cc[VMIN] = static_cast<cc_t>(_minimum);
	attributes.c_cc[VTIME] = static_cast<cc_t>(_time);
	attributes.c_cc[VSTART] = static_cast<cc_t>(settings.XonChar);
	attributes.c_cc[VSTOP] = static_cast<cc_t>(settings.XoffChar);
	attributes.c_ispeed = settings.BaudRate;
	attributes.c_ospeed = settings.BaudRate;
	return 0;
}

int SerialPort::set_attributes(const struct termios &attributes)
{
	if (attributes.c_ospeed == B0) {
		return set_lines(0, TIOCM_DTR); // POSIX: hang up
	}

	// Windows has one speed for both directions
	if (attributes.c_ispeed && attributes.c_ispeed != attributes.c_ospeed) {
		return fail(EINVAL);
	}

	const tcflag_t control = attributes.c_cflag;
	const Use use(_port);
	DCB settings{};
	settings.DCBlength = sizeof(settings);

	if (!GetCommState(use.handle, &settings)) {
		return no_device(use.handle);
	}

	const DCB previous = settings;
	settings.BaudRate = attributes.c_ospeed;
	settings.ByteSize = static_cast<BYTE>(5 + ((control & CSIZE) >> 4));
	settings.StopBits = !(control & CSTOPB) ? ONESTOPBIT : settings.ByteSize == 5 ? ONE5STOPBITS : TWOSTOPBITS;

	for (const auto &entry : PARITIES) {
		if (entry.flags == ((control & PARENB) ? control & (PARENB | PARODD | CMSPAR) : 0)) {
			settings.Parity = entry.parity;
		}
	}

	settings.fParity = (attributes.c_iflag & INPCK) != 0;
	settings.fErrorChar = settings.fParity; // POSIX: a byte with a wrong parity is read as 0
	settings.ErrorChar = 0;
	settings.fOutX = (attributes.c_iflag & IXON) != 0;
	settings.fInX = (attributes.c_iflag & IXOFF) != 0;
	settings.fOutxCtsFlow = (control & CRTSCTS) != 0;
	settings.fRtsControl = (control & CRTSCTS) ? RTS_CONTROL_HANDSHAKE : RTS_CONTROL_ENABLE;

	if (attributes.c_cc[VSTART] != attributes.c_cc[VSTOP]) { // Windows needs two different ones
		settings.XonChar = static_cast<char>(attributes.c_cc[VSTART]);
		settings.XoffChar = static_cast<char>(attributes.c_cc[VSTOP]);
	}

	// Setting the state again makes some drivers drop bytes or change the modem lines
	if (memcmp(&settings, &previous, sizeof(settings)) != 0 && !SetCommState(use.handle, &settings)) {
		return GetLastError() == ERROR_INVALID_PARAMETER ? fail(EINVAL) : no_device(use.handle);
	}

	_minimum = attributes.c_cc[VMIN];
	_time = attributes.c_cc[VTIME];
	return 0;
}

bool SerialPort::is_sending()
{
	const Use use(_port);
	DWORD errors;
	COMSTAT status;
	return has_parts() || (ClearCommError(use.handle, &errors, &status) && status.cbOutQue);
}

int SerialPort::discard(bool input, bool output)
{
	const Use use(_port);
	const DWORD what = (input ? PURGE_RXCLEAR : 0) | (output ? PURGE_TXCLEAR | PURGE_TXABORT : 0);
	return PurgeComm(use.handle, what) ? 0 : no_device(use.handle);
}

int SerialPort::flow(int action)
{
	const Use use(_port);
	DCB settings{};
	settings.DCBlength = sizeof(settings);
	BOOL done = GetCommState(use.handle, &settings);

	switch (action) {
	case TCOOFF:
		done = done && EscapeCommFunction(use.handle, SETXOFF);
		break;

	case TCOON:
		done = done && EscapeCommFunction(use.handle, SETXON);
		break;

	default:
		done = done && TransmitCommChar(use.handle, action == TCIOFF ? settings.XoffChar : settings.XonChar);
		break;
	}

	return done ? 0 : no_device(use.handle);
}

int SerialPort::set_break(bool on)
{
	const Use use(_port);
	return (on ? SetCommBreak(use.handle) : ClearCommBreak(use.handle)) ? 0 : no_device(use.handle);
}

short SerialPort::poll(short)
{
	const Use use(_port);
	const int bytes = available(use.handle);

	if (bytes < 0) {
		return READABLE | WRITABLE | BROKEN | HUNG_UP; // the device is unplugged
	}

	return static_cast<short>((bytes >= readable_bytes() ? READABLE : 0) | (has_room() ? WRITABLE : 0));
}

DWORD SerialPort::watch(Waiter &waiter, short events)
{
	const Use use(_port);
	waiter.operation = OVERLAPPED{};
	waiter.operation.hEvent = without_packet(waiter.operation_event);

	operation_started(waiter, WaitCommEvent(use.handle, &_events, &waiter.operation));

	// Windows does not say that there is room, and not every driver that the device is unplugged
	return (events & WRITABLE) ? 2 : 1000;
}

void SerialPort::unwatch(Waiter &waiter)
{
	const Use use(_port);
	end_operation(use.handle, waiter.operation);
}

/** As POSIX wants, close() lets the output go out first, but not longer than that can take. */
void SerialPort::close()
{
	struct termios attributes;

	if (is_sending() && get_attributes(attributes) == 0) {
		const int64_t bytes = sizeof(Part::data) * PARTS;
		const Deadline deadline = deadline_after(bytes * 11 * NS_PER_S / std::max(attributes.c_ospeed, 1u) + 500 * NS_PER_MS);

		while (is_sending() && clock_ns(CLOCK_MONOTONIC) < deadline.ns
		       && wait_for(nullptr, 0, deadline_after(NS_PER_MS), Restart::allowed) != WAIT_INTERRUPTED) {}
	}

	{
		const Use use(_port);

		for (Part &part : _parts) {
			CancelIoEx(use.handle, &part.operation); // has no effect on a part that is sent
		}

		while (has_parts()) {
			SwitchToThread(); // mostly it has ended already, as in end_operation()
		}

		// POSIX discards what has not been read. The driver of Windows does that by itself, but not Wine
		PurgeComm(use.handle, PURGE_RXCLEAR);
	}

	// An operation of a thread that waits would keep the port taken for a moment after this function
	send_away_waiters();
	_port.close();
	is_open[_number] = false;
}

bool is_serial_port(const char *path)
{
	return exists(port_number(path));
}

Terminal *open_serial_port(const char *path, int flags)
{
	const int number = port_number(path);

	if (!exists(number)) {
		errno = 0; // perhaps the name of a file
		return nullptr;
	}

	if (is_open[number].exchange(true)) {
		errno = EBUSY;
		return nullptr;
	}

	const std::wstring name = L"\\\\.\\" + device_name(number);
	const HANDLE port = CreateFileW(name.c_str(), GENERIC_READ | GENERIC_WRITE, 0, nullptr, OPEN_EXISTING, FILE_FLAG_OVERLAPPED, nullptr);

	if (port == INVALID_HANDLE_VALUE) {
		// Windows opens a port only once, and says that access is denied if it is open already
		const DWORD error = GetLastError();
		errno = error == ERROR_ACCESS_DENIED ? EBUSY : error == ERROR_FILE_NOT_FOUND ? ENXIO : errno_from_windows(error);
		is_open[number] = false;
		return nullptr;
	}

	SerialPort *const object = new SerialPort(port, number, flags);

	if (!object->set_up()) {
		fail_windows();
		const int error = errno;
		discard(object);
		errno = error;
		return nullptr;
	}

	return object;
}

} // namespace px4_posix
