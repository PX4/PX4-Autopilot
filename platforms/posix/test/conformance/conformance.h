/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file conformance.h
 *
 * What the conformance tests share: assertions on errno, a temporary directory, time and child processes.
 */

#pragma once

// These two come first, because GoogleTest's header uses names that they declare
#include <stdio.h>
#include <unistd.h>

#include <gtest/gtest.h>

#include <errno.h>
#include <sys/types.h>

#include <chrono>
#include <initializer_list>
#include <string>
#include <vector>

/** Expects that a call returns -1 and sets errno to one of the given values: a number or {EPERM, EACCES}. */
#define EXPECT_ERRNO(call, ...) \
	do { \
		errno = 0; \
		const conformance::Outcome outcome{static_cast<long long>(call), errno}; \
		EXPECT_TRUE(outcome.failed_with(__VA_ARGS__)) << #call; \
	} while (false)

/**
 * Expects the error of POSIX, or one of those that a reference system gives instead. The layer has to give that of
 * POSIX. Where POSIX allows several errors, EXPECT_ERRNO() lists them.
 */
#ifdef _WIN32
#define EXPECT_POSIX_ERRNO(call, posix, ...) EXPECT_ERRNO(call, posix)
#else
#define EXPECT_POSIX_ERRNO(call, posix, ...) EXPECT_ERRNO(call, {posix, __VA_ARGS__})
#endif

/** Like EXPECT_ERRNO(), for calls that return a null pointer. */
#define EXPECT_NULL_ERRNO(call, ...) \
	do { \
		errno = 0; \
		const conformance::Outcome outcome{(call) == nullptr ? -1 : 0, errno}; \
		EXPECT_TRUE(outcome.failed_with(__VA_ARGS__)) << #call; \
	} while (false)

/** Defines a function that a test runs in a process of its own with conformance::spawn(). */
#define CHILD(name) \
	static int child_##name(const std::vector<std::string> &args); \
	static const conformance::Child child_entry_##name{#name, child_##name}; \
	static int child_##name([[maybe_unused]] const std::vector<std::string> &args)

namespace conformance
{

/** The largest amount of memory that this process has used at once, in KiB. */
long memory_kb();

/** What a call returned and left in errno. The braces of the macros above guarantee the order. */
struct Outcome {
	long long result;
	int error;

	testing::AssertionResult failed_with(std::initializer_list<int> expected) const;
	testing::AssertionResult failed_with(int expected) const { return failed_with({expected}); }
};

/** A directory of its own for each test, removed with everything in it. */
class TempDirectory : public testing::Test
{
protected:
	TempDirectory();
	~TempDirectory() override;

	/** The path of a name inside the directory. */
	std::string path(const std::string &name) const { return _directory + "/" + name; }

	const std::string &directory() const { return _directory; }

private:
	std::string _directory;
};

/** Closes a descriptor at the end of the scope. */
class Fd
{
public:
	explicit Fd(int fd = -1) : _fd(fd) {}
	Fd(Fd &&other) noexcept : _fd(other.release()) {}
	Fd &operator=(Fd &&other) noexcept { reset(other.release()); return *this; }
	~Fd() { reset(); }

	operator int() const { return _fd; }

	int release()
	{
		const int fd = _fd;
		_fd = -1;
		return fd;
	}

	void reset(int fd = -1)
	{
		if (_fd >= 0) {
			close(_fd);
		}

		_fd = fd;
	}

private:
	int _fd;
};

struct Pipe {
	Pipe()
	{
		int fds[2] {-1, -1};
		EXPECT_EQ(pipe(fds), 0);
		reader.reset(fds[0]);
		writer.reset(fds[1]);
	}

	Fd reader;
	Fd writer;
};

/** The time of a clock that nobody sets. steady_clock of some versions of GCC for Windows is the time of day. */
long long steady_nanoseconds();

/** Time since the construction. */
class Stopwatch
{
public:
	double seconds() const { return static_cast<double>(nanoseconds()) / 1e9; }
	double ms() const { return static_cast<double>(nanoseconds()) / 1e6; }

private:
	long long nanoseconds() const { return steady_nanoseconds() - _start; }

	long long _start{steady_nanoseconds()};
};

/** Lets a time pass that is shorter than any sleep. */
inline void spin(double ms)
{
	for (const Stopwatch time; time.ms() < ms;) {}
}

using ChildFunction = int (*)(const std::vector<std::string> &args);

struct Child {
	Child(const char *name, ChildFunction function);
};

/** The major version of Wine, or 0 anywhere else. */
int wine_version();

/** The path of this program, to start it again. */
const std::string &program();

/** Writes to a pipe or socket until nothing more fits, and leaves it in non-blocking mode. */
size_t fill(int fd);

} // namespace conformance
