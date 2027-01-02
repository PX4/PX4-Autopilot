/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file test_terminal.cpp
 *
 * Terminals and serial ports.
 */

#include "files.h"
#include "reference_gaps.h"
#include "terminals.h"

#include <poll.h>
#include <pthread.h>
#include <signal.h>
#include <sys/ioctl.h>

#include <numeric>
#include <thread>

using conformance::Fd;
using conformance::Stopwatch;

using NoTerminal = conformance::TempDirectory;

class Terminal : public testing::Test
{
protected:
	void SetUp() override
	{
		if (!_pair.available()) {
			GTEST_SKIP() << "no terminals: CONFORMANCE_TERMINALS=PORT,PORT names two that are connected";
		}

		_pair.make_raw();
	}

	const int &port() const { return _port; }

	/** Waits until all bytes have arrived. */
	static std::string receive(int fd, size_t size)
	{
		std::string data;

		while (data.size() < size) {
			pollfd entry{fd, POLLIN, 0};
			char block[256];

			if (poll(&entry, 1, 5000) != 1) {
				ADD_FAILURE() << "only " << data.size() << " bytes";
				break;
			}

			const ssize_t length = read(fd, block, std::min(sizeof(block), size - data.size()));

			if (length <= 0) {
				ADD_FAILURE() << strerror(errno);
				break;
			}

			data.append(block, length);
		}

		return data;
	}

	/** Reads until nothing comes for half a second. */
	static size_t count_what_arrives(int fd)
	{
		size_t count = 0;
		pollfd entry{fd, POLLIN, 0};

		while (poll(&entry, 1, 500) == 1) {
			char data[4096];
			const ssize_t length = read(fd, data, sizeof(data));

			if (length <= 0) {
				ADD_FAILURE() << strerror(errno);
				break;
			}

			count += length;
		}

		return count;
	}

	static termios settings_of(int fd)
	{
		termios settings{};
		EXPECT_EQ(tcgetattr(fd, &settings), 0);
		return settings;
	}

	conformance::TerminalPair _pair;
	const int _port{_pair.port};
	const int _peer{_pair.peer};
};

TEST_F(NoTerminal, EveryFunctionSaysSo)
{
	// GIVEN: a file, a pipe and a number that is no descriptor
	conformance::write_file(path("file"), "x");
	const Fd file{open(path("file").c_str(), O_RDWR)};
	const conformance::Pipe pipe;
	const int closed = Fd{dup(STDOUT_FILENO)};

	for (int fd : {static_cast<int>(file), static_cast<int>(pipe.reader), closed, -1}) {
		const int expected = fd == file || fd == pipe.reader ? ENOTTY : EBADF;
		termios settings{};
		winsize size{};
		char name[100];

		errno = 0;
		EXPECT_EQ(isatty(fd), 0);
		EXPECT_EQ(errno, expected);
		EXPECT_ERRNO(tcgetattr(fd, &settings), expected);
		EXPECT_ERRNO(tcsetattr(fd, TCSANOW, &settings), expected);
		EXPECT_ERRNO(tcdrain(fd), expected);
		EXPECT_ERRNO(tcflow(fd, TCOON), expected);
		EXPECT_ERRNO(tcflush(fd, TCIOFLUSH), expected);
		EXPECT_ERRNO(tcsendbreak(fd, 0), expected);
		EXPECT_ERRNO(ioctl(fd, TIOCGWINSZ, &size), expected);
		EXPECT_NULL_ERRNO(ttyname(fd), expected);
		EXPECT_EQ(ttyname_r(fd, name, sizeof(name)), expected);
#ifndef LACKS_TCGETWINSIZE
		EXPECT_ERRNO(tcgetwinsize(fd, &size), expected);
		EXPECT_ERRNO(tcsetwinsize(fd, &size), expected);
#endif
	}

	// THEN: the null device is a character device but no terminal
	errno = 0;
	EXPECT_EQ(isatty(Fd{open("/dev/null", O_RDWR)}), 0);
	EXPECT_NE(ctermid(nullptr), nullptr);
	char terminal[L_ctermid];
	EXPECT_EQ(ctermid(terminal), terminal);
	EXPECT_STRNE(terminal, "");
}

TEST_F(NoTerminal, SpeedsAreKeptInTheSettings)
{
	termios settings{};

	for (speed_t speed : {B0, B50, B9600, B19200, B38400, B57600, B115200, B230400}) {
		EXPECT_EQ(cfsetispeed(&settings, B9600), 0);
		EXPECT_EQ(cfsetospeed(&settings, speed), 0);
		EXPECT_EQ(cfgetospeed(&settings), speed);

		if (speed != B0) {
			EXPECT_EQ(cfsetispeed(&settings, speed), 0);
			EXPECT_EQ(cfgetispeed(&settings), speed);
		}

		EXPECT_EQ(cfsetspeed(&settings, speed), 0);
		EXPECT_EQ(cfgetospeed(&settings), speed);
	}
}

TEST_F(NoTerminal, RawModeSwitchesAllProcessingOff)
{
	termios settings;
	memset(&settings, 0xff, sizeof(settings));
	cfmakeraw(&settings);
	EXPECT_EQ(settings.c_iflag & (BRKINT | PARMRK | ISTRIP | INLCR | IGNCR | ICRNL | IXON), 0u);
	EXPECT_EQ(settings.c_oflag & OPOST, 0u);
	EXPECT_EQ(settings.c_lflag & (ECHO | ECHONL | ICANON | ISIG | IEXTEN), 0u);
	EXPECT_EQ(settings.c_cflag & (CSIZE | PARENB), static_cast<tcflag_t>(CS8));
}

TEST_F(Terminal, HasAName)
{
	EXPECT_EQ(isatty(port()), 1);
	char name[100];
	ASSERT_EQ(ttyname_r(port(), name, sizeof(name)), 0);
	EXPECT_EQ(name, _pair.name);
	EXPECT_STREQ(ttyname(port()), name);
	EXPECT_EQ(ttyname_r(port(), name, 2), ERANGE);

	struct stat status {};
	EXPECT_EQ(fstat(port(), &status), 0);
	EXPECT_TRUE(S_ISCHR(status.st_mode));
}

TEST_F(Terminal, KeepsItsSettings)
{
	// WHEN: speed, flow control, processing and the rules for reading are changed
	termios settings = settings_of(port());
	EXPECT_EQ(cfsetispeed(&settings, B57600), 0);
	EXPECT_EQ(cfsetospeed(&settings, B57600), 0);
	settings.c_cflag |= CSTOPB;
	settings.c_iflag |= IXON;
	settings.c_cc[VMIN] = 0;
	settings.c_cc[VTIME] = 2;
	EXPECT_EQ(tcsetattr(port(), TCSANOW, &settings), 0);

	// THEN: another descriptor of the same terminal sees them
	const Fd other{open(_pair.name.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK)};

	for (int fd : {port(), static_cast<int>(other >= 0 ? int(other) : port())}) {
		const termios seen = settings_of(fd);
		EXPECT_EQ(cfgetispeed(&seen), static_cast<speed_t>(B57600));
		EXPECT_EQ(cfgetospeed(&seen), static_cast<speed_t>(B57600));
		EXPECT_TRUE(seen.c_cflag & CSTOPB);
		EXPECT_TRUE(seen.c_iflag & IXON);
		EXPECT_EQ(seen.c_cc[VMIN], 0);
		EXPECT_EQ(seen.c_cc[VTIME], 2);
	}

	// THEN: each moment for the change is accepted, an unknown one is not
	settings.c_cflag &= ~CSTOPB;

	for (int action : {TCSANOW, TCSADRAIN, TCSAFLUSH}) {
		EXPECT_EQ(tcsetattr(port(), action, &settings), 0);
	}

	EXPECT_FALSE(settings_of(port()).c_cflag & CSTOPB);
	EXPECT_ERRNO(tcsetattr(port(), 77, &settings), EINVAL);
}

TEST_F(Terminal, CarriesEveryByteInBothDirections)
{
	// GIVEN: every value of a byte, among them the signs for interrupt, end of file and flow control
	std::string data(256, '\0');
	std::iota(data.begin(), data.end(), '\0');

	// WHEN: both sides write at the same time, as a link with telemetry and commands
	std::thread other([&] {
		for (int i = 0; i < 20; i++)
		{
			EXPECT_EQ(write(_peer, data.data(), data.size()), 256);
			EXPECT_EQ(receive(_peer, data.size()), data);
		}
	});

	for (int i = 0; i < 20; i++) {
		EXPECT_EQ(write(port(), data.data(), data.size()), 256);
		EXPECT_EQ(receive(port(), data.size()), data);
	}

	// THEN: everything arrives unchanged
	other.join();
}

TEST_F(Terminal, WorksLikeOtherDescriptorsInNonBlockingMode)
{
	EXPECT_EQ(fcntl(port(), F_SETFL, O_NONBLOCK), 0);
	EXPECT_TRUE(fcntl(port(), F_GETFL) & O_NONBLOCK);
	char data[8];
	EXPECT_ERRNO(read(port(), data, sizeof(data)), EAGAIN);
	pollfd entry{port(), POLLIN | POLLOUT, 0};
	EXPECT_EQ(poll(&entry, 1, 1000), 1);
	EXPECT_EQ(entry.revents, POLLOUT);

	// WHEN: bytes arrive while a thread waits for them
	const Stopwatch time;
	std::thread writer([&] {
		std::this_thread::sleep_for(std::chrono::milliseconds(30));
		EXPECT_EQ(write(_peer, "12345", 5), 5);
	});
	entry.events = POLLIN;
	EXPECT_EQ(poll(&entry, 1, 5000), 1);
	EXPECT_EQ(entry.revents, POLLIN);
	EXPECT_LT(time.ms(), 2000);
	writer.join();

	// THEN: their number can be asked for, also in the larger variable that PX4 uses
	ssize_t available = 0;

	while (available < 5 && time.ms() < 5000) {
		EXPECT_EQ(ioctl(port(), FIONREAD, &available), 0);
	}

	EXPECT_EQ(available, 5);
	EXPECT_EQ(read(port(), data, 3), 3);
	available = 0;
	EXPECT_EQ(ioctl(port(), FIONREAD, &available), 0);
	EXPECT_EQ(available, 2);
}

TEST_F(Terminal, ReadsFollowTheMinimumAndTheTime)
{
	// GIVEN: a read that waits a tenth of a second at most
	termios settings = settings_of(port());
	settings.c_cc[VMIN] = 0;
	settings.c_cc[VTIME] = 1;
	EXPECT_EQ(tcsetattr(port(), TCSANOW, &settings), 0);
	char data[16];

	// THEN: it returns nothing after the time, or a byte as soon as there is one
	const Stopwatch time;
	EXPECT_EQ(read(port(), data, sizeof(data)), 0);
	EXPECT_GE(time.ms(), 90);
	EXPECT_LT(time.ms(), 2000);
	EXPECT_EQ(write(_peer, "a", 1), 1);
	EXPECT_EQ(read(port(), data, sizeof(data)), 1);

	// WHEN: neither is set
	settings.c_cc[VTIME] = 0;
	EXPECT_EQ(tcsetattr(port(), TCSANOW, &settings), 0);
	EXPECT_EQ(read(port(), data, sizeof(data)), 0);

	// WHEN: a minimum of five bytes is set and they arrive in two parts
	settings.c_cc[VMIN] = 5;
	EXPECT_EQ(tcsetattr(port(), TCSANOW, &settings), 0);
	std::thread writer([&] {
		EXPECT_EQ(write(_peer, "123", 3), 3);
		std::this_thread::sleep_for(std::chrono::milliseconds(50));
		EXPECT_EQ(write(_peer, "45", 2), 2);
	});

	// THEN: the read waits for the second part
	EXPECT_EQ(read(port(), data, sizeof(data)), 5);
	EXPECT_EQ(std::string(data, 5), "12345");
	writer.join();
}

TEST_F(Terminal, PendingBytesCanBeDiscarded)
{
	for (int selector : {TCIFLUSH, TCIOFLUSH}) {
		// GIVEN: bytes that nobody has read
		EXPECT_EQ(write(_peer, "old", 3), 3);
		pollfd entry{port(), POLLIN, 0};
		EXPECT_EQ(poll(&entry, 1, 5000), 1);
		std::this_thread::sleep_for(std::chrono::milliseconds(20));

		// WHEN: the input is flushed
		EXPECT_EQ(tcflush(port(), selector), 0);

		// THEN: only what comes later is read
		EXPECT_EQ(write(_peer, "new", 3), 3);
		EXPECT_EQ(receive(port(), 3), "new");
	}

	EXPECT_EQ(tcflush(port(), TCOFLUSH), 0);
	EXPECT_ERRNO(tcflush(port(), 77), EINVAL);
}

TEST_F(Terminal, OutputCanBeDrainedAndSuspended)
{
	EXPECT_EQ(write(port(), "data", 4), 4);
	std::thread reader([&] { EXPECT_EQ(receive(_peer, 4), "data"); });
	EXPECT_EQ(tcdrain(port()), 0);
	reader.join();
	EXPECT_EQ(tcsendbreak(port(), 0), 0);

	EXPECT_EQ(tcflow(port(), TCOOFF), 0);
	EXPECT_EQ(tcflow(port(), TCOON), 0);
	EXPECT_EQ(write(port(), "more", 4), 4);
	EXPECT_EQ(receive(_peer, 4), "more");
	EXPECT_ERRNO(tcflow(port(), 77), EINVAL);
}

TEST_F(Terminal, ALineToAModemWorksOrDoesNotExist)
{
	// GIVEN: a serial port, or a pseudo terminal, which has no lines
	int lines = 0;
	const bool has_lines = ioctl(port(), TIOCMGET, &lines) == 0;

	for (unsigned long request : {static_cast<unsigned long>(TIOCMBIC), static_cast<unsigned long>(TIOCMBIS), static_cast<unsigned long>(TIOCMSET)}) {
		// WHEN: a line is switched. THEN: it can be read back
		int wanted = TIOCM_DTR;
		const int result = ioctl(port(), request, &wanted);

		if (has_lines) {
			EXPECT_EQ(result, 0) << strerror(errno);
			EXPECT_EQ(ioctl(port(), TIOCMGET, &lines), 0);
			EXPECT_EQ((lines & TIOCM_DTR) != 0, request != static_cast<unsigned long>(TIOCMBIC));
		}
	}

	// THEN: the other requests of a terminal are answered
	int waiting = -1;
	winsize size{};
	EXPECT_EQ(ioctl(port(), TIOCOUTQ, &waiting), 0);
	EXPECT_GE(waiting, 0);
	EXPECT_EQ(ioctl(port(), TIOCGWINSZ, &size), 0);
	EXPECT_TRUE(ioctl(port(), TIOCSWINSZ, &size) == 0 || errno == ENOTTY) << strerror(errno); // nobody knows what is connected
	EXPECT_EQ(ioctl(port(), TIOCEXCL, nullptr), 0);
	EXPECT_ERRNO(ioctl(port(), 0x7777, &waiting), {ENOTTY, EINVAL, ENXIO});

	// THEN: a break is sent, or nothing happens
	EXPECT_EQ(ioctl(port(), TIOCSBRK, nullptr), 0);
	EXPECT_EQ(ioctl(port(), TIOCCBRK, nullptr), 0);

#ifndef LACKS_TCFLOW_CHARACTERS
	// THEN: the other side can be asked to stop and to go on, with a character for each
	EXPECT_EQ(tcflow(port(), TCIOFF), 0);
	EXPECT_EQ(receive(_peer, 1).size(), 1u);
	EXPECT_EQ(tcflow(port(), TCION), 0);
	EXPECT_EQ(receive(_peer, 1).size(), 1u);
#endif
}

TEST_F(Terminal, TheFormOfAByteIsASetting)
{
	// WHEN: two stop bits, seven data bits, a parity and flow control by lines are wanted
	termios settings = settings_of(port());

	for (tcflag_t form : {
		     tcflag_t{CS8 | PARENB}, tcflag_t{CS7 | PARENB | PARODD}, tcflag_t{CS8 | CSTOPB | CRTSCTS},
#ifdef CMSPAR
		     tcflag_t {CS8 | PARENB | CMSPAR}, tcflag_t {CS8 | PARENB | CMSPAR | PARODD},
#endif
		     tcflag_t {CS8}
	     }) {
		settings.c_cflag = (settings.c_cflag & ~tcflag_t(CSIZE | PARENB | PARODD | CSTOPB | CRTSCTS)) | form;
		const int result = tcsetattr(port(), TCSANOW, &settings);

		// THEN: they are in effect, or the hardware refuses them, or a pseudo terminal keeps what it has
		EXPECT_TRUE(result == 0 || errno == EINVAL) << strerror(errno);
		EXPECT_TRUE(settings_of(port()).c_cflag & CREAD);
	}

	// WHEN: the speed is one that no table has
	if (cfsetospeed(&settings, 12345) == 0) {
		const int odd = tcsetattr(port(), TCSANOW, &settings);
		EXPECT_TRUE(odd == 0 || errno == EINVAL) << strerror(errno);
	}

	// WHEN: the line is hung up
	EXPECT_EQ(cfsetospeed(&settings, B0), 0);
	const int result = tcsetattr(port(), TCSANOW, &settings);
	EXPECT_TRUE(result == 0 || errno == ENOTTY || errno == EIO || errno == ENOTSUP) << strerror(errno); // a pseudo terminal has no line
	EXPECT_EQ(cfsetospeed(&settings, B115200), 0);
	EXPECT_EQ(cfsetispeed(&settings, B115200), 0);
	EXPECT_EQ(tcsetattr(port(), TCSANOW, &settings), 0);
}

TEST_F(Terminal, ASignalEndsAWaitForTheOutput)
{
	// GIVEN: output that nobody reads
	EXPECT_GT(conformance::fill(port()), 0u);
	struct sigaction action {}, saved;
	action.sa_handler = [](int) {};
	EXPECT_EQ(sigaction(SIGUSR1, &action, &saved), 0);
	const pthread_t self = pthread_self();
	const termios settings = settings_of(port());

	for (bool with_settings : {false, true}) {
		std::thread other([&] {
			std::this_thread::sleep_for(std::chrono::milliseconds(50));
			pthread_kill(self, SIGUSR1);
		});

		// THEN: the wait ends with the signal, or there is no wait because the system has the output
		const int result = with_settings ? tcsetattr(port(), TCSADRAIN, &settings) : tcdrain(port());
		EXPECT_TRUE(result == 0 || errno == EINTR) << strerror(errno);
		other.join();
	}

	EXPECT_EQ(sigaction(SIGUSR1, &saved, nullptr), 0);

	// WHEN: the other side reads
	std::thread reader([&] {
		char data[4096];
		pollfd entry{_peer, POLLIN, 0};

		while (poll(&entry, 1, 300) == 1 && read(_peer, data, sizeof(data)) > 0) {}
	});

	// THEN: the wait ends by itself
	EXPECT_EQ(tcdrain(port()), 0);
	reader.join();
}

TEST_F(Terminal, CloseEndsAlthoughNobodyReads)
{
	// GIVEN: a port that takes no more output, because the other side does not read
	termios settings = settings_of(port());
	EXPECT_EQ(cfsetospeed(&settings, B115200), 0);
	EXPECT_EQ(tcsetattr(port(), TCSANOW, &settings), 0);
	EXPECT_GT(conformance::fill(port()), 0u);

	// WHEN: it is closed. THEN: that takes a limited time, as with a cable that is pulled
	const Stopwatch time;
	_pair.port.reset();
	EXPECT_LT(time.seconds(), 10);
}

TEST_F(Terminal, WhatAThreadHasWrittenArrivesAfterItsEnd)
{
	// GIVEN: nothing is on the way from an earlier test
	count_what_arrives(_peer);

	// WHEN: a thread writes until the port takes no more, and ends before somebody reads
	size_t written = 0;
	std::thread([&] { written = conformance::fill(port()); }).join();
	std::this_thread::sleep_for(std::chrono::milliseconds(50));

	// THEN: everything arrives
	EXPECT_GT(written, 0u);
	EXPECT_EQ(count_what_arrives(_peer), written);
}
