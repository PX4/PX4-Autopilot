/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file test_descriptor.cpp
 *
 * Descriptors as numbers: which one is given out, what closing and duplicating them means, and that every kind of
 * object is a descriptor like any other.
 */

#include "reference_gaps.h"
#include "sockets.h"

#include <fcntl.h>
#include <sys/mman.h>
#include <sys/resource.h>
#include <sys/stat.h>

#include <algorithm>
#include <atomic>
#include <functional>
#include <thread>

using conformance::Fd;
using conformance::Pipe;

using Descriptor = conformance::TempDirectory;

TEST_F(Descriptor, CloseReleasesTheNumberAndRefusesItAfterwards)
{
	// GIVEN: both ends of a pipe
	int fds[2];
	ASSERT_EQ(pipe(fds), 0);

	// WHEN: one end is closed
	EXPECT_EQ(close(fds[0]), 0);

	// THEN: closing it again fails, and so does a number that never was a descriptor. The process survives both
	EXPECT_ERRNO(close(fds[0]), EBADF);
	EXPECT_ERRNO(close(-1), EBADF);
	EXPECT_ERRNO(close(1000000), EBADF);
	EXPECT_EQ(close(fds[1]), 0);
}

#ifndef LACKS_POSIX_CLOSE
TEST_F(Descriptor, PosixCloseAlwaysReleasesTheNumber)
{
	for (int flag : {0, POSIX_CLOSE_RESTART}) {
		const int fd = open(".", O_RDONLY);
		ASSERT_NE(fd, -1);
		EXPECT_EQ(posix_close(fd, flag), 0);
		EXPECT_ERRNO(posix_close(fd, flag), EBADF);
	}

	// WHEN: the flag is unknown
	// THEN: that may be an error, but the descriptor is gone
	const int fd = open(".", O_RDONLY);
	ASSERT_NE(fd, -1);
	EXPECT_TRUE(posix_close(fd, 0x4000) == 0 || errno == EINVAL);
	EXPECT_ERRNO(close(fd), EBADF);
}
#endif

TEST_F(Descriptor, NewDescriptorsGetTheLowestFreeNumber)
{
	// GIVEN: seven numbers in a row, of which the first, third and fourth become free
	Fd fds[7];

	for (Fd &fd : fds) {
		fd.reset(dup(STDOUT_FILENO));
		ASSERT_GE(fd, 0);
	}

	const int first = fds[0], third = fds[2], fourth = fds[3];
	EXPECT_LT(first, third);
	EXPECT_LT(third, fourth);

	const std::function<int()> creators[] {
		[] { return dup(STDOUT_FILENO); },
		[this] { return open(path("file").c_str(), O_CREAT | O_RDWR, 0600); },
		[this] { return open(directory().c_str(), O_RDONLY | O_DIRECTORY); },
		[] { return open("/dev/null", O_RDWR); },
		[] { return socket(AF_INET, SOCK_DGRAM, 0); },
		[] { return socket(AF_INET, SOCK_STREAM, 0); },
	};

	for (const auto &create : creators) {
		fds[3].reset();
		fds[0].reset();
		fds[2].reset();

		// WHEN: three objects are created
		fds[0].reset(create());
		fds[2].reset(create());
		fds[3].reset(create());

		// THEN: they fill the gaps from below, whatever was closed last
		EXPECT_EQ(fds[0], first);
		EXPECT_EQ(fds[2], third);
		EXPECT_EQ(fds[3], fourth);
	}

	// THEN: a pipe and a pair of sockets take the two lowest numbers
	fds[2].reset();
	fds[0].reset();
	int pair[2];
	ASSERT_EQ(pipe(pair), 0);
	EXPECT_EQ(std::min(pair[0], pair[1]), first);
	EXPECT_EQ(std::max(pair[0], pair[1]), third);
	EXPECT_EQ(close(pair[0]), 0);
	EXPECT_EQ(close(pair[1]), 0);
	ASSERT_EQ(socketpair(AF_UNIX, SOCK_STREAM, 0, pair), 0);
	EXPECT_EQ(std::min(pair[0], pair[1]), first);
	EXPECT_EQ(std::max(pair[0], pair[1]), third);
	EXPECT_EQ(close(pair[0]), 0);
	EXPECT_EQ(close(pair[1]), 0);
}

TEST_F(Descriptor, AcceptTakesTheLowestFreeNumber)
{
	// GIVEN: a free number below the listening socket, and a connection that waits
	Fd gap{dup(STDOUT_FILENO)};
	const Fd listener = conformance::listening_socket();
	const Fd client{socket(AF_INET, SOCK_STREAM, 0)};
	ASSERT_EQ(conformance::connect_to(client, conformance::address_of(listener)), 0);
	const int lowest = gap;
	ASSERT_LT(lowest, listener);

	// WHEN: it is accepted
	gap.reset();
	const Fd server{accept(listener, nullptr, nullptr)};

	// THEN: the new descriptor fills the gap
	EXPECT_EQ(server, lowest);
}

TEST_F(Descriptor, TheStandardDescriptorsCanBeReopened)
{
	// GIVEN: a process whose standard input is closed. MAVLink looks for this case with F_GETFD when it starts
	const Fd saved{dup(STDIN_FILENO)};
	ASSERT_GE(saved, 0);
	ASSERT_EQ(close(STDIN_FILENO), 0);
	EXPECT_ERRNO(fcntl(STDIN_FILENO, F_GETFD), EBADF);

	// WHEN: something is opened
	const int fd = open("/dev/null", O_RDONLY);

	// THEN: it becomes the standard input
	EXPECT_EQ(fd, STDIN_FILENO);
	EXPECT_NE(fcntl(STDIN_FILENO, F_GETFD), -1);
	EXPECT_EQ(dup2(saved, STDIN_FILENO), STDIN_FILENO);
}

TEST_F(Descriptor, DupRefersToTheSameOpenFile)
{
	// GIVEN: a descriptor, its duplicate and a second open() of the same file
	const std::string name = path("file");
	Fd original{open(name.c_str(), O_CREAT | O_RDWR, 0600)};
	const Fd duplicate{dup(original)};
	const Fd other{open(name.c_str(), O_RDWR)};
	ASSERT_GE(duplicate, 0);
	ASSERT_GE(other, 0);

	// WHEN: one of them writes and sets a status flag
	EXPECT_EQ(write(original, "abcdef", 6), 6);
	EXPECT_EQ(fcntl(original, F_SETFL, O_APPEND), 0);

	// THEN: the duplicate has the same position and flag, the second open() has its own
	EXPECT_EQ(lseek(duplicate, 0, SEEK_CUR), 6);
	EXPECT_EQ(lseek(other, 0, SEEK_CUR), 0);
	EXPECT_TRUE(fcntl(duplicate, F_GETFL) & O_APPEND);
	EXPECT_FALSE(fcntl(other, F_GETFL) & O_APPEND);

	// THEN: the file stays open until the last duplicate is closed
	original.reset();
	EXPECT_EQ(write(duplicate, "g", 1), 1);
	EXPECT_EQ(lseek(duplicate, 0, SEEK_END), 7);

	EXPECT_ERRNO(dup(-1), EBADF);
	EXPECT_ERRNO(dup(1000000), EBADF);
}

TEST_F(Descriptor, Dup2ReplacesTheTarget)
{
	// GIVEN: a pipe and a file
	Pipe pipe;
	const Fd file{open(path("file").c_str(), O_CREAT | O_RDWR, 0600)};
	const int number = pipe.writer;

	// WHEN: the file takes the number of the writing end
	EXPECT_EQ(dup2(file, number), number);

	// THEN: the writing end is closed, so the reader sees the end of the stream, and the number is the file
	char c;
	EXPECT_EQ(read(pipe.reader, &c, 1), 0);
	EXPECT_EQ(write(number, "x", 1), 1);
	EXPECT_EQ(lseek(file, 0, SEEK_CUR), 1);
}

TEST_F(Descriptor, Dup2WithEqualOrInvalidNumbers)
{
	// GIVEN: a file and a second descriptor
	const Fd file{open(path("file").c_str(), O_CREAT | O_RDWR | O_CLOEXEC, 0600)};
	const Fd target{dup(file)};

	// WHEN: both numbers are the same
	// THEN: nothing changes, not even the flag of the descriptor
	EXPECT_EQ(dup2(file, file), file);
	EXPECT_EQ(fcntl(file, F_GETFD), FD_CLOEXEC);

	// WHEN: the source is no descriptor
	// THEN: the target stays open
	EXPECT_ERRNO(dup2(-1, target), EBADF);
	EXPECT_ERRNO(dup2(1000000, target), EBADF);
	EXPECT_NE(fcntl(target, F_GETFD), -1);
	EXPECT_ERRNO(dup2(-1, -1), EBADF);

	// THEN: a target that can never be a descriptor is refused
	EXPECT_ERRNO(dup2(file, -1), EBADF);
	EXPECT_ERRNO(dup2(file, 0x7fffffff), EBADF);
}

TEST_F(Descriptor, Dup2OntoAFreeNumber)
{
	// GIVEN: a number that is free and has free numbers below it
	const Fd file{open(path("file").c_str(), O_CREAT | O_RDWR, 0600)};
	const int number = file + 20;
	EXPECT_ERRNO(fcntl(number, F_GETFD), EBADF);

	// WHEN: the file gets that number
	const Fd target{dup2(file, number)};

	// THEN: it works like the original, and the numbers in between are still free
	EXPECT_EQ(target, number);
	EXPECT_EQ(write(target, "x", 1), 1);
	const Fd next{dup(file)};
	EXPECT_LT(next, number);
}

#ifndef LACKS_DUP3
TEST_F(Descriptor, Dup3SetsTheFlagOfTheNewDescriptor)
{
	const Fd file{open(path("file").c_str(), O_CREAT | O_RDWR, 0600)};
	const Fd target{dup(file)};

	// WHEN: a descriptor is replaced with and without the flag
	// THEN: the new descriptor has it or not
	EXPECT_EQ(dup3(file, target, O_CLOEXEC), target);
	EXPECT_EQ(fcntl(target, F_GETFD), FD_CLOEXEC);
	EXPECT_EQ(dup3(file, target, 0), target);
	EXPECT_EQ(fcntl(target, F_GETFD), 0);

	// THEN: unlike with dup2(), equal numbers are an error
	EXPECT_ERRNO(dup3(file, file, 0), EINVAL);
	EXPECT_ERRNO(dup3(-1, target, 0), EBADF);
	EXPECT_ERRNO(dup3(file, target, O_APPEND), EINVAL);
}
#endif

TEST_F(Descriptor, FcntlDuplicatesFromAMinimumOn)
{
	const Fd file{open(path("file").c_str(), O_CREAT | O_RDWR | O_CLOEXEC, 0600)};
	const int minimum = file + 10;

	// WHEN: two duplicates with a minimum are made
	const Fd first{fcntl(file, F_DUPFD, minimum)};
	const Fd second{fcntl(file, F_DUPFD_CLOEXEC, minimum)};

	// THEN: they are the lowest free numbers from there on, and the flag is off or on
	EXPECT_EQ(first, minimum);
	EXPECT_EQ(second, minimum + 1);
	EXPECT_EQ(fcntl(first, F_GETFD), 0);
	EXPECT_EQ(fcntl(second, F_GETFD), FD_CLOEXEC);

	EXPECT_ERRNO(fcntl(file, F_DUPFD, -1), EINVAL);
	EXPECT_ERRNO(fcntl(file, F_DUPFD, 0x7fffffff), EINVAL);
	EXPECT_ERRNO(fcntl(-1, F_DUPFD, 0), EBADF);
}

TEST_F(Descriptor, TheCloseOnExecFlagBelongsToTheDescriptor)
{
	// GIVEN: a descriptor with the flag
	const Fd file{open(path("file").c_str(), O_CREAT | O_RDWR | O_CLOEXEC, 0600)};
	EXPECT_EQ(fcntl(file, F_GETFD), FD_CLOEXEC);

	// WHEN: it is duplicated
	// THEN: the duplicate does not have it, and the flags change independently
	const Fd duplicate{dup(file)};
	EXPECT_EQ(fcntl(duplicate, F_GETFD), 0);
	EXPECT_EQ(fcntl(duplicate, F_SETFD, FD_CLOEXEC), 0);
	EXPECT_EQ(fcntl(file, F_SETFD, 0), 0);
	EXPECT_EQ(fcntl(duplicate, F_GETFD), FD_CLOEXEC);
	EXPECT_EQ(fcntl(file, F_GETFD), 0);

	// THEN: dup2() clears it
	EXPECT_EQ(dup2(file, duplicate), duplicate);
	EXPECT_EQ(fcntl(duplicate, F_GETFD), 0);
}

TEST_F(Descriptor, FcntlReportsHowAFileIsOpen)
{
	constexpr int kReported = O_ACCMODE | O_APPEND | O_NONBLOCK;
	const std::string name = path("file");

	// WHEN: a file is opened with every access mode and combination of status flags
	// THEN: exactly these come back, without the flags that matter only while opening
	for (int access : {O_RDONLY, O_WRONLY, O_RDWR}) {
		for (int status : {0, O_APPEND, O_NONBLOCK, O_APPEND | O_NONBLOCK}) {
			const Fd file{open(name.c_str(), access | status | O_CREAT | O_CLOEXEC, 0600)};
			ASSERT_GE(file, 0);
			EXPECT_EQ(fcntl(file, F_GETFL) & kReported, access | status);
			EXPECT_EQ(fcntl(file, F_GETFL) & (O_CREAT | O_EXCL | O_TRUNC), 0);
		}
	}

	// WHEN: status flags are set together with an access mode
	// THEN: the access mode is ignored
	const Fd file{open(name.c_str(), O_RDONLY)};
	EXPECT_EQ(fcntl(file, F_SETFL, O_WRONLY | O_NONBLOCK), 0);
	EXPECT_EQ(fcntl(file, F_GETFL) & kReported, O_RDONLY | O_NONBLOCK);
	EXPECT_ERRNO(write(file, "x", 1), EBADF);
	EXPECT_EQ(fcntl(file, F_SETFL, 0), 0);
	EXPECT_EQ(fcntl(file, F_GETFL) & kReported, O_RDONLY);
}

TEST_F(Descriptor, FcntlRefusesWhatItDoesNotKnow)
{
	for (int command : {F_GETFD, F_SETFD, F_GETFL, F_SETFL}) {
		EXPECT_ERRNO(fcntl(-1, command, 0), EBADF);
		EXPECT_ERRNO(fcntl(1000000, command, 0), EBADF);
	}

#ifndef LACKS_FCNTL_EINVAL
	EXPECT_ERRNO(fcntl(STDOUT_FILENO, 9999, 0), EINVAL);
#endif
}

TEST_F(Descriptor, RunningOutOfDescriptorsIsAnError)
{
	// GIVEN: a limit that is quick to reach
	rlimit saved{};
	ASSERT_EQ(getrlimit(RLIMIT_NOFILE, &saved), 0);
	rlimit low = saved;
	low.rlim_cur = 200;

	if (sysconf(_SC_OPEN_MAX) > 10000) {
		ASSERT_EQ(setrlimit(RLIMIT_NOFILE, &low), 0);
	}

	const long limit = sysconf(_SC_OPEN_MAX);
	ASSERT_GT(limit, 0);

	// GIVEN: two clients that wait at a port
	const Fd listener = conformance::listening_socket();
	const Fd clients[2] {Fd{socket(AF_INET, SOCK_STREAM, 0)}, Fd{socket(AF_INET, SOCK_STREAM, 0)}};
	EXPECT_EQ(conformance::connect_to(clients[0], conformance::address_of(listener)), 0);
	EXPECT_EQ(conformance::connect_to(clients[1], conformance::address_of(listener)), 0);

	// WHEN: descriptors are created until it fails
	std::vector<Fd> fds;
	int error = 0;

	while (error == 0 && static_cast<long>(fds.size()) <= limit) {
		errno = 0;
		const int fd = dup(STDOUT_FILENO);

		if (fd < 0) {
			error = errno;

		} else {
			fds.emplace_back(fd);
		}
	}

	// THEN: every function that needs one says so, and none takes half of a pair
	EXPECT_EQ(error, EMFILE);
	int pair[2];
	std::string temporary = path("XXXXXX");
	EXPECT_ERRNO(open("/dev/null", O_RDONLY), EMFILE);
	EXPECT_ERRNO(openat(AT_FDCWD, "/dev/null", O_RDONLY), EMFILE);
	EXPECT_ERRNO(creat(path("file").c_str(), 0644), EMFILE);
	EXPECT_ERRNO(mkstemp(temporary.data()), EMFILE);
	EXPECT_ERRNO(socket(AF_INET, SOCK_DGRAM, 0), EMFILE);
	EXPECT_ERRNO(accept(listener, nullptr, nullptr), EMFILE);
	EXPECT_ERRNO(pipe(pair), EMFILE);
	EXPECT_ERRNO(socketpair(AF_UNIX, SOCK_STREAM, 0, pair), EMFILE);
	EXPECT_ERRNO(fcntl(STDOUT_FILENO, F_DUPFD, 0), EMFILE);
	EXPECT_ERRNO(fcntl(STDOUT_FILENO, F_DUPFD_CLOEXEC, 0), EMFILE);
	EXPECT_ERRNO(shm_open("/conformance", O_CREAT | O_RDWR, 0600), EMFILE);
	EXPECT_NULL_ERRNO(fopen("/dev/null", "r"), EMFILE);
	EXPECT_NULL_ERRNO(tmpfile(), EMFILE);
	EXPECT_NULL_ERRNO(popen("exit 0", "r"), EMFILE);
#ifndef LACKS_PIPE2
	EXPECT_ERRNO(pipe2(pair, O_CLOEXEC), EMFILE);
#endif
#ifndef LACKS_ACCEPT4
	EXPECT_ERRNO(accept4(listener, nullptr, nullptr, 0), EMFILE);
#endif

	fds.pop_back();
	EXPECT_ERRNO(pipe(pair), EMFILE);

	// THEN: after a close there is room again
	const Fd again{open("/dev/null", O_RDONLY)};
	EXPECT_GE(again, 0);

	fds.clear();
	EXPECT_EQ(setrlimit(RLIMIT_NOFILE, &saved), 0);
}

namespace
{

struct Ends {
	Fd reader;
	Fd writer;
};

Ends make_file(const std::string &file)
{
	Fd writer{open(file.c_str(), O_CREAT | O_WRONLY, 0600)};
	return {Fd{open(file.c_str(), O_RDONLY)}, std::move(writer)};
}

Ends make_pipe(const std::string &)
{
	Pipe pipe;
	return {std::move(pipe.reader), std::move(pipe.writer)};
}

template<class Pair>
Ends make_pair(const std::string &)
{
	Pair pair;
	return {std::move(pair.first), std::move(pair.second)};
}

struct Kind {
	const char *name;
	mode_t type;
	Ends(*make)(const std::string &file);
};

const Kind kinds[] {
	{"RegularFile", S_IFREG, make_file},
	{"Pipe", S_IFIFO, make_pipe},
	{"UnixSocket", S_IFSOCK, make_pair<conformance::UnixPair>},
	{"TcpSocket", S_IFSOCK, make_pair<conformance::TcpPair>},
	{"UdpSocket", S_IFSOCK, make_pair<conformance::UdpPair>},
};

std::string kind_name(const testing::TestParamInfo<Kind> &kind)
{
	return kind.param.name;
}

} // namespace

class EveryKind : public conformance::TempDirectory, public testing::WithParamInterface<Kind>
{
};

TEST_P(EveryKind, WorksWithEveryFunctionForDescriptors)
{
	// GIVEN: something to read from and to write to
	Ends ends = GetParam().make(path("file"));
	ASSERT_GE(ends.reader, 0);
	ASSERT_GE(ends.writer, 0);

	// WHEN: data goes through duplicates while the originals are closed
	Fd reader{dup(ends.reader)};
	Fd writer{fcntl(ends.writer, F_DUPFD, 0)};
	ends.reader.reset();
	ends.writer.reset();
	EXPECT_EQ(write(writer, "12345", 5), 5);
	char data[8] {};
	EXPECT_EQ(read(reader, data, sizeof(data)), 5);

	// THEN: it arrives, and the object is what it is
	EXPECT_STREQ(data, "12345");
	struct stat status {};
	EXPECT_EQ(fstat(reader, &status), 0);
	EXPECT_EQ(status.st_mode & S_IFMT, GetParam().type);

	// THEN: the flags of the object and of the descriptor can be changed
	const int flags = fcntl(reader, F_GETFL);
	EXPECT_FALSE(flags & O_NONBLOCK);
	EXPECT_EQ(fcntl(reader, F_SETFL, flags | O_NONBLOCK), 0);
	EXPECT_TRUE(fcntl(reader, F_GETFL) & O_NONBLOCK);
	EXPECT_EQ(fcntl(reader, F_SETFL, flags), 0);
	EXPECT_FALSE(fcntl(reader, F_GETFL) & O_NONBLOCK);
	EXPECT_EQ(fcntl(reader, F_SETFD, FD_CLOEXEC), 0);
	EXPECT_EQ(fcntl(reader, F_GETFD), FD_CLOEXEC);

	// THEN: after closing the number means nothing to any function
	const int number = reader;
	EXPECT_EQ(close(reader.release()), 0);
	EXPECT_ERRNO(read(number, data, 1), EBADF);
	EXPECT_ERRNO(write(number, data, 1), EBADF);
	EXPECT_ERRNO(fstat(number, &status), EBADF);
	EXPECT_ERRNO(fcntl(number, F_GETFL), EBADF);
	EXPECT_ERRNO(dup(number), EBADF);
	EXPECT_ERRNO(close(number), EBADF);
}

INSTANTIATE_TEST_SUITE_P(Descriptor, EveryKind, testing::ValuesIn(kinds), kind_name);

TEST_F(Descriptor, ThousandsOfCyclesDoNotUseUpNumbers)
{
	// GIVEN: the lowest free number
	const int lowest = Fd{dup(STDOUT_FILENO)};

	// WHEN: descriptors of every kind come and go more often than there are numbers
	for (int i = 0; i < 2000; i++) {
		for (const Kind &kind : kinds) {
			if (i < 100 || kind.type == S_IFIFO) {
				const Ends ends = kind.make(path("file"));
				ASSERT_GE(ends.reader, 0) << kind.name << " " << i;
				ASSERT_GE(ends.writer, 0) << kind.name << " " << i;
			}
		}

		const Fd socket_only{socket(AF_INET, SOCK_DGRAM, 0)};
		ASSERT_EQ(socket_only, lowest) << i;
	}

	// THEN: the lowest free number is the same
	EXPECT_EQ(Fd{dup(STDOUT_FILENO)}, lowest);
}

TEST_F(Descriptor, ThreadsNeverShareANewDescriptor)
{
	// GIVEN: threads that create, use and close descriptors at the same time
	std::atomic<int> mixed_up{0};
	std::vector<std::thread> threads;
	threads.reserve(8);

	for (int t = 0; t < 8; t++) {
		threads.emplace_back([t, &mixed_up] {
			for (int i = 0; i < 300; i++)
			{
				// WHEN: each sends its own mark through a pipe of its own
				const Pipe pipe;
				const char mark = static_cast<char>(t);
				char received = -1;
				mixed_up += write(pipe.writer, &mark, 1) != 1;
				mixed_up += read(pipe.reader, &received, 1) != 1;
				mixed_up += received != mark;
			}
		});
	}

	for (std::thread &thread : threads) {
		thread.join();
	}

	// THEN: nobody reads the mark of another thread
	EXPECT_EQ(mixed_up, 0);
}

TEST_F(Descriptor, ANumberCanBeClosedWhileOthersUseIt)
{
	// GIVEN: a thread that uses a number over and over
	const int number = Fd{dup(STDOUT_FILENO)};
	std::atomic<bool> stop{false};
	std::atomic<int> unexpected{0};
	std::thread user([&] {
		while (!stop)
		{
			char c;
			errno = 0;
			const ssize_t result = read(number, &c, 1);
			unexpected += !(result == 0 || result == 1 || (result == -1 && (errno == EBADF || errno == EAGAIN)));
		}
	});

	// WHEN: the number is closed and given out again for other objects
	for (int i = 0; i < 500; i++) {
		int fds[2];
		ASSERT_EQ(pipe(fds), 0);
		EXPECT_EQ(fcntl(fds[0], F_SETFL, O_NONBLOCK), 0);
		EXPECT_EQ(write(fds[1], "x", 1), 1);
		EXPECT_EQ(close(fds[0]), 0);
		EXPECT_EQ(close(fds[1]), 0);
		const Fd null{open("/dev/null", O_RDONLY)};
		EXPECT_GE(null, 0);
	}

	stop = true;
	user.join();

	// THEN: every call works on the object of the moment or fails with EBADF
	EXPECT_EQ(unexpected, 0);
}
