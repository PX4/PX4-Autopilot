/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file test_pipe.cpp
 *
 * Pipes between threads: order, blocking, boundaries and the end of the stream.
 */

#include "conformance.h"
#include "reference_gaps.h"
#include "threads.h"

#include <fcntl.h>
#include <limits.h>
#include <signal.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/stat.h>

#include <atomic>
#include <numeric>
#include <thread>

using conformance::Fd;
using conformance::fill;
using conformance::Pipe;
using conformance::Stopwatch;

TEST(Pipe, HasAReadingAndAWritingEnd)
{
	const Pipe pipe;
	EXPECT_EQ(fcntl(pipe.reader, F_GETFL) & (O_ACCMODE | O_NONBLOCK), O_RDONLY);
	EXPECT_EQ(fcntl(pipe.writer, F_GETFL) & (O_ACCMODE | O_NONBLOCK), O_WRONLY);
	EXPECT_EQ(fcntl(pipe.reader, F_GETFD), 0);
	EXPECT_EQ(fcntl(pipe.writer, F_GETFD), 0);
	struct stat status {};
	EXPECT_EQ(fstat(pipe.reader, &status), 0);
	EXPECT_TRUE(S_ISFIFO(status.st_mode));

	char data[4];
	EXPECT_ERRNO(read(pipe.writer, data, 1), EBADF);
	EXPECT_ERRNO(write(pipe.reader, data, 1), EBADF);
	EXPECT_ERRNO(lseek(pipe.reader, 0, SEEK_SET), ESPIPE);
}

#ifndef LACKS_PIPE2
TEST(Pipe, CanGetItsFlagsAtCreation)
{
	for (int flags : {0, O_NONBLOCK, O_CLOEXEC, O_NONBLOCK | O_CLOEXEC}) {
		int fds[2] {-1, -1};
		ASSERT_EQ(pipe2(fds, flags), 0);

		for (int end : fds) {
			const Fd fd{end};
			EXPECT_EQ(fcntl(fd, F_GETFL) & O_NONBLOCK, flags & O_NONBLOCK);
			EXPECT_EQ(fcntl(fd, F_GETFD), flags & O_CLOEXEC ? FD_CLOEXEC : 0);
		}
	}

	int fds[2] {-1, -1};
	EXPECT_ERRNO(pipe2(fds, O_CREAT), EINVAL);
	EXPECT_EQ(fds[0], -1);
}
#endif

TEST(Pipe, ReadTakesWhatIsThere)
{
	const Pipe pipe;
	char data[16] {};
	EXPECT_EQ(write(pipe.writer, "abc", 3), 3);
	EXPECT_EQ(write(pipe.writer, "def", 3), 3);

	// THEN: a read returns up to its count and does not wait for more
	EXPECT_EQ(read(pipe.reader, data, 2), 2);
	EXPECT_EQ(read(pipe.reader, data + 2, sizeof(data) - 2), 4);
	EXPECT_STREQ(data, "abcdef");
	EXPECT_EQ(read(pipe.reader, data, 0), 0);
	EXPECT_EQ(write(pipe.writer, data, 0), 0);
}

TEST(Pipe, ReadBlocksUntilDataArrives)
{
	const Pipe pipe;
	const Stopwatch time;
	std::thread writer([&pipe] {
		std::this_thread::sleep_for(std::chrono::milliseconds(100));
		EXPECT_EQ(write(pipe.writer, "x", 1), 1);
	});
	char data[4];
	EXPECT_EQ(read(pipe.reader, data, sizeof(data)), 1);
	EXPECT_GE(time.ms(), 100);
	writer.join();
}

TEST(Pipe, NonBlockingReadsFailWhileItIsEmpty)
{
	const Pipe pipe;
	char data[4];
	EXPECT_EQ(fcntl(pipe.reader, F_SETFL, O_NONBLOCK), 0);
	EXPECT_ERRNO(read(pipe.reader, data, sizeof(data)), EAGAIN);
	EXPECT_EQ(write(pipe.writer, "x", 1), 1);
	EXPECT_EQ(read(pipe.reader, data, sizeof(data)), 1);
	EXPECT_ERRNO(read(pipe.reader, data, sizeof(data)), EAGAIN);

	// WHEN: the flag is taken back
	EXPECT_EQ(fcntl(pipe.reader, F_SETFL, 0), 0);
	std::thread writer([&pipe] {
		std::this_thread::sleep_for(std::chrono::milliseconds(50));
		EXPECT_EQ(write(pipe.writer, "y", 1), 1);
	});

	// THEN: a read waits again
	EXPECT_EQ(read(pipe.reader, data, sizeof(data)), 1);
	writer.join();
}

TEST(Pipe, NonBlockingWritesFailWhileItIsFull)
{
	const Pipe pipe;
	const size_t capacity = fill(pipe.writer);

	// THEN: it holds at least what POSIX guarantees to be written at once
	EXPECT_GE(capacity, static_cast<size_t>(PIPE_BUF));

	// WHEN: a little room is made, less than a short write needs
	char data[10];
	EXPECT_EQ(read(pipe.reader, data, sizeof(data)), 10);
	const std::string block(PIPE_BUF, 'y');
	errno = 0;
	const ssize_t length = write(pipe.writer, block.data(), block.size());

	// THEN: a write of up to PIPE_BUF bytes happens as a whole or not at all
	EXPECT_TRUE((length == -1 && errno == EAGAIN) || length == PIPE_BUF) << length;

	// WHEN: everything is read
	size_t total = sizeof(data);
	std::string rest(1 << 16, '\0');

	while (total < capacity) {
		const ssize_t part = read(pipe.reader, rest.data(), std::min(rest.size(), capacity - total));
		ASSERT_GT(part, 0);
		total += part;
	}

	// THEN: a longer write may be cut
	const std::string large(4 << 20, 'z');
	const ssize_t cut = write(pipe.writer, large.data(), large.size());
	EXPECT_GT(cut, 0);
	EXPECT_LT(cut, static_cast<ssize_t>(large.size()));
}

TEST(Pipe, WriteBlocksUntilThereIsRoom)
{
	// GIVEN: a full pipe in blocking mode
	const Pipe pipe;
	const size_t capacity = fill(pipe.writer);
	EXPECT_EQ(fcntl(pipe.writer, F_SETFL, 0), 0);
	std::atomic<bool> written{false};

	// WHEN: more is written
	std::thread writer([&] {
		const std::string block(100000, 'y');
		EXPECT_EQ(write(pipe.writer, block.data(), block.size()), static_cast<ssize_t>(block.size()));
		written = true;
	});
	std::this_thread::sleep_for(std::chrono::milliseconds(50));
	EXPECT_FALSE(written);

	// THEN: the call returns when all of it is in the pipe
	std::string data(1 << 16, '\0');
	size_t total = 0;

	while (total < capacity + 100000) {
		const ssize_t length = read(pipe.reader, data.data(), data.size());
		ASSERT_GT(length, 0);
		total += length;
	}

	writer.join();
	EXPECT_EQ(total, capacity + 100000);
}

TEST(Pipe, AReaderThatFindsNothingDoesNotHoldUpTheWriter)
{
	// GIVEN: a thread that asks an empty pipe for data over and over
	const Pipe pipe;
	EXPECT_EQ(fcntl(pipe.reader, F_SETFL, O_NONBLOCK), 0);
	std::atomic<bool> stop{false};
	std::atomic<int> received{0};
	const conformance::Thread reader([&] {
		char byte;

		while (!stop)
		{
			received += read(pipe.reader, &byte, 1) == 1;
		}
	});

	// WHEN: another one writes a byte each time that the pipe is empty again
	const Stopwatch time;

	for (int count = 1; count <= 100; count++) {
		EXPECT_EQ(write(pipe.writer, "x", 1), 1);

		while (received < count && time.seconds() < 20) {
			std::this_thread::yield();
		}
	}

	// THEN: it does not have to wait for a moment in which the reader does not look
	EXPECT_LT(time.seconds(), 2);
	EXPECT_EQ(received, 100);
	stop = true;
}

TEST(Pipe, TransfersMegabytesInOrder)
{
	std::vector<uint32_t> numbers(1 << 20);
	std::iota(numbers.begin(), numbers.end(), 7u);
	const ssize_t size = numbers.size() * sizeof(uint32_t);
	Pipe pipe;
	std::thread writer([&] {
		EXPECT_EQ(write(pipe.writer, numbers.data(), size), size);
		pipe.writer.reset();
	});

	std::vector<uint32_t> received(numbers.size());
	ssize_t total = 0, length;

	while ((length = read(pipe.reader, reinterpret_cast<char *>(received.data()) + total, size - total)) > 0) {
		total += length;
	}

	writer.join();
	EXPECT_EQ(total, size);
	EXPECT_TRUE(received == numbers);
}

TEST(Pipe, ShortWritesOfSeveralThreadsAreNotMixed)
{
	// GIVEN: eight threads that write lines, as the commands of the px4 shell do
	constexpr int kLines = 300;
	const Pipe pipe;
	std::vector<std::thread> threads;

	for (char mark = 'a'; mark < 'i'; mark++) {
		threads.emplace_back([&pipe, mark] {
			const std::string line = std::string(99, mark) + "\n";

			for (int i = 0; i < kLines; i++)
			{
				EXPECT_EQ(write(pipe.writer, line.data(), line.size()), 100);
			}
		});
	}

	// THEN: every line arrives in one piece
	int broken = 0;

	for (int i = 0; i < 8 * kLines; i++) {
		char line[100];
		size_t total = 0;

		while (total < sizeof(line)) {
			const ssize_t length = read(pipe.reader, line + total, sizeof(line) - total);
			ASSERT_GT(length, 0);
			total += length;
		}

		broken += std::string(line, 100) != std::string(99, line[0]) + "\n";
	}

	for (std::thread &thread : threads) {
		thread.join();
	}

	EXPECT_EQ(broken, 0);
}

TEST(Pipe, EndsWhenTheLastWriterCloses)
{
	Pipe pipe;
	Fd second{dup(pipe.writer)};
	EXPECT_EQ(write(pipe.writer, "ab", 2), 2);
	EXPECT_EQ(fcntl(pipe.reader, F_SETFL, O_NONBLOCK), 0);

	// WHEN: one of two writers closes
	pipe.writer.reset();
	char data[4];
	EXPECT_EQ(read(pipe.reader, data, sizeof(data)), 2);
	EXPECT_ERRNO(read(pipe.reader, data, sizeof(data)), EAGAIN);

	// WHEN: the last one closes
	// THEN: the end comes after the data, also in non-blocking mode, and stays
	EXPECT_EQ(write(second, "c", 1), 1);
	second.reset();
	EXPECT_EQ(read(pipe.reader, data, sizeof(data)), 1);
	EXPECT_EQ(read(pipe.reader, data, sizeof(data)), 0);
	EXPECT_EQ(read(pipe.reader, data, sizeof(data)), 0);
}

TEST(Pipe, TheEndWakesAReader)
{
	Pipe pipe;
	std::thread closer([&pipe] {
		std::this_thread::sleep_for(std::chrono::milliseconds(50));
		pipe.writer.reset();
	});
	char data[4];
	EXPECT_EQ(read(pipe.reader, data, sizeof(data)), 0);
	closer.join();
}

TEST(Pipe, WritingWithoutAReaderIsAnError)
{
	// GIVEN: a process that does not want to be ended by the signal
	const auto saved = signal(SIGPIPE, SIG_IGN);
	Pipe pipe;

	// WHEN: the reader goes away while a write is blocked
	fill(pipe.writer);
	EXPECT_EQ(fcntl(pipe.writer, F_SETFL, 0), 0);
	std::thread closer([&pipe] {
		std::this_thread::sleep_for(std::chrono::milliseconds(50));
		pipe.reader.reset();
	});
	EXPECT_ERRNO(write(pipe.writer, "x", 1), EPIPE);
	closer.join();

	// THEN: every later write fails too
	EXPECT_ERRNO(write(pipe.writer, "x", 1), EPIPE);
	EXPECT_EQ(fcntl(pipe.writer, F_SETFL, O_NONBLOCK), 0);
	EXPECT_ERRNO(write(pipe.writer, "x", 1), EPIPE);
	signal(SIGPIPE, saved);
}

TEST(Pipe, TellsHowMuchCanBeRead)
{
	const Pipe pipe;
	int available = -1;
	EXPECT_EQ(ioctl(pipe.reader, FIONREAD, &available), 0);
	EXPECT_EQ(available, 0);
	EXPECT_EQ(write(pipe.writer, "abcde", 5), 5);
	EXPECT_EQ(ioctl(pipe.reader, FIONREAD, &available), 0);
	EXPECT_EQ(available, 5);
	char data[2];
	EXPECT_EQ(read(pipe.reader, data, 2), 2);
	EXPECT_EQ(ioctl(pipe.reader, FIONREAD, &available), 0);
	EXPECT_EQ(available, 3);
}

TEST(Pipe, TwoReadersShareTheData)
{
	// GIVEN: two threads that read single bytes
	Pipe pipe;
	std::atomic<int> total{0};
	std::vector<std::thread> readers;
	readers.reserve(2);

	for (int i = 0; i < 2; i++) {
		readers.emplace_back([&] {
			char data;

			while (read(pipe.reader, &data, 1) == 1)
			{
				total += data;
			}
		});
	}

	// THEN: each byte is read once
	const std::string data(2000, '\1');
	EXPECT_EQ(write(pipe.writer, data.data(), data.size()), 2000);
	pipe.writer.reset();

	for (std::thread &reader : readers) {
		reader.join();
	}

	EXPECT_EQ(total, 2000);
}
