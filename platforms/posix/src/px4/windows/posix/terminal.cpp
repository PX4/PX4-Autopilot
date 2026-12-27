/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file terminal.cpp
 *
 * <termios.h>, and the names of terminals.
 */

#include "terminal.h"

#include <errno.h>
#include <pthread.h>
#include <string.h>
#include <sys/ioctl.h>
#include <time.h>

#include <algorithm>

namespace px4_posix
{

int Terminal::ioctl(unsigned long request, void *argument)
{
	switch (request) {
	case TIOCGWINSZ:
		return get_size(*static_cast<struct winsize *>(argument));

	case TIOCSWINSZ:
		return set_size(*static_cast<const struct winsize *>(argument));

	default:
		return fail(ENOTTY);
	}
}

/** The rules of VMIN and VTIME. */
ssize_t Terminal::blocking_read(void *buffer, size_t count)
{
	const ReadRules rules = read_rules();
	const size_t minimum = std::min<size_t>(rules.minimum, count);
	const int64_t time = rules.time * INT64_C(100000000);
	size_t received = 0;
	ssize_t result;
	++_collecting;

	for (;;) {
		result = read(static_cast<char *>(buffer) + received, count - received);

		if (result > 0) {
			received += result;

		} else if (result == 0 || errno != EAGAIN) {
			break;
		}

		if (received ? received >= minimum : minimum == 0 && time == 0) {
			result = 0;
			break;
		}

		// With a minimum, the time runs between two bytes. Without one it is that of the whole call
		const bool limited = time && (received || minimum == 0);
		const int ready = wait_until_ready(*this, READABLE, limited ? deadline_after(time) : NEVER,
						   limited ? Restart::never : Restart::allowed);

		if (ready <= 0) {
			result = ready;
			break;
		}
	}

	--_collecting;
	return received ? static_cast<ssize_t>(received) : result;
}

int open_device(const char *path, int flags)
{
	Terminal *terminal = open_serial_port(path, flags);

	if (!terminal && errno == 0) {
		terminal = open_console(path, flags);
	}

	return terminal ? install(terminal, flags) : -1;
}

bool is_device(const char *path)
{
	return is_serial_port(path) || is_console(path);
}

namespace
{

/** The terminal of a descriptor. Empty with errno EBADF or ENOTTY. */
Reference<Terminal> find_terminal(int fd)
{
	Reference<Object> object = find(fd);

	if (object && object->kind != Kind::serial && object->kind != Kind::console) {
		errno = ENOTTY;
		return Reference<Terminal>();
	}

	return Reference<Terminal>(static_cast<Terminal *>(object.take()));
}

constexpr int64_t NS_PER_MS = 1000000;

/** Waits until all output is sent. Windows has no event for that. */
int drain(Terminal &terminal)
{
	while (terminal.is_sending()) {
		if (wait_for(nullptr, 0, deadline_after(NS_PER_MS), Restart::allowed) == WAIT_INTERRUPTED) {
			return INTERRUPTED;
		}
	}

	return 0;
}

int set_attributes(int fd, int action, const struct termios &attributes)
{
	const Reference<Terminal> terminal = find_terminal(fd);

	if (!terminal) {
		return -1;
	}

	if (action != TCSANOW && action != TCSADRAIN && action != TCSAFLUSH) {
		return fail(EINVAL);
	}

	if (action != TCSANOW) {
		const int result = drain(*terminal);

		if (result != 0) {
			return result;
		}
	}

	if (action == TCSAFLUSH) {
		terminal->discard(true, false);
	}

	return terminal->set_attributes(attributes);
}

int send_break(int fd)
{
	const Reference<Terminal> terminal = find_terminal(fd);

	if (!terminal || terminal->set_break(true) != 0) {
		return -1;
	}

	// POSIX: at least a quarter and at most half a second
	const int result = wait_for(nullptr, 0, deadline_after(300 * NS_PER_MS), Restart::never);
	terminal->set_break(false);
	return result == WAIT_INTERRUPTED ? INTERRUPTED : 0;
}

int finish(int result)
{
	return result == INTERRUPTED ? interrupted() : result;
}

} // namespace

} // namespace px4_posix

using namespace px4_posix;

int px4_posix_tcgetattr(int fd, struct termios *attributes)
{
	const Reference<Terminal> terminal = find_terminal(fd);
	return terminal ? terminal->get_attributes(*attributes) : -1;
}

int px4_posix_tcsetattr(int fd, int action, const struct termios *attributes)
{
	return finish(set_attributes(fd, action, *attributes));
}

int px4_posix_tcdrain(int fd)
{
	pthread_testcancel();
	int result;
	{
		const Reference<Terminal> terminal = find_terminal(fd);
		result = terminal ? drain(*terminal) : -1;
	}
	return finish(result);
}

int px4_posix_tcflow(int fd, int action)
{
	const Reference<Terminal> terminal = find_terminal(fd);

	if (!terminal) {
		return -1;
	}

	return action < TCOOFF || action > TCION ? fail(EINVAL) : terminal->flow(action);
}

int px4_posix_tcflush(int fd, int queue)
{
	const Reference<Terminal> terminal = find_terminal(fd);

	if (!terminal) {
		return -1;
	}

	if (queue != TCIFLUSH && queue != TCOFLUSH && queue != TCIOFLUSH) {
		return fail(EINVAL);
	}

	return terminal->discard(queue != TCOFLUSH, queue != TCIFLUSH);
}

int px4_posix_tcsendbreak(int fd, int)
{
	return finish(send_break(fd));
}

int px4_posix_tcgetwinsize(int fd, struct winsize *size)
{
	const Reference<Terminal> terminal = find_terminal(fd);
	return terminal ? terminal->get_size(*size) : -1;
}

int px4_posix_tcsetwinsize(int fd, const struct winsize *size)
{
	const Reference<Terminal> terminal = find_terminal(fd);
	return terminal ? terminal->set_size(*size) : -1;
}

int px4_posix_ttyname_r(int fd, char *name, size_t size)
{
	const Reference<Terminal> terminal = find_terminal(fd);

	if (!terminal) {
		return errno;
	}

	const std::string text = terminal->name();

	if (text.size() >= size) {
		return ERANGE;
	}

	name[text.copy(name, text.size())] = '\0';
	return 0;
}

char *px4_posix_ttyname(int fd)
{
	static thread_local char name[32];
	const int error = px4_posix_ttyname_r(fd, name, sizeof(name));

	if (error) {
		errno = error;
		return nullptr;
	}

	return name;
}
