/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file test_file.cpp
 *
 * Regular files: opening, reading, writing, positions, sizes, attributes and names.
 */

#include "files.h"
#include "known_limits.h"
#include "reference_gaps.h"

#include <limits.h>
#include <sys/statvfs.h>
#include <sys/time.h>
#include <sys/uio.h>
#include <time.h>

#ifndef LACKS_STATFS
#include <sys/statfs.h>
#endif

#include <atomic>
#include <functional>
#include <numeric>
#include <set>
#include <thread>

using conformance::exists;
using conformance::Fd;
using conformance::permissions_apply;
using conformance::Pipe;
using conformance::read_file;
using conformance::size_of;
using conformance::status_of;
using conformance::write_file;

using File = conformance::TempDirectory;

namespace
{

constexpr off_t kGiB = off_t(1) << 30;

/** A name that no code page of Windows has: Latin, Japanese and a sign outside the first 65536. */
const char *const kForeignName = "\xc3\xa9\xe6\x97\xa5\xf0\x9f\x9a\x81.ulg";

std::string content_of(int fd)
{
	std::string content(100, '\0');
	const ssize_t length = pread(fd, content.data(), content.size(), 0);
	EXPECT_GE(length, 0);
	content.resize(length < 0 ? 0 : length);
	return content;
}

} // namespace

TEST_F(File, KeepsEveryByte)
{
	// GIVEN: every value of a byte, line ends of both kinds and the end-of-file sign of DOS in the middle
	std::string data(256, '\0');
	std::iota(data.begin(), data.end(), '\0');
	data += "\r\n\n\r\x1a after";

	// WHEN: it is written and read back
	write_file(path("data"), data);

	// THEN: nothing is translated, added or cut off
	EXPECT_EQ(size_of(path("data")), static_cast<off_t>(data.size()));
	EXPECT_EQ(read_file(path("data")), data);
}

TEST_F(File, ReadStopsAtTheEnd)
{
	write_file(path("data"), "abcde");
	const Fd fd{open(path("data").c_str(), O_RDONLY)};
	char data[8] {};
	EXPECT_EQ(read(fd, data, 0), 0);
	EXPECT_EQ(read(fd, data, 3), 3);
	EXPECT_EQ(read(fd, data, 8), 2);
	EXPECT_EQ(read(fd, data, 8), 0);
	EXPECT_ERRNO(write(fd, "x", 1), EBADF);

	const Fd writer{open(path("data").c_str(), O_WRONLY)};
	EXPECT_ERRNO(read(writer, data, 1), EBADF);
	EXPECT_EQ(write(writer, data, 0), 0);
}

#ifndef LACKS_LARGE_COUNTS
TEST_F(File, AcceptsCountsThatDoNotFitInto32Bits)
{
	// GIVEN: a short file and a buffer of more than 4 GiB, of which only the beginning is used
	write_file(path("data"), "0123456789");
	const Fd fd{open(path("data").c_str(), O_RDONLY)};
	constexpr size_t kSize = (size_t(1) << 32) + 5;
	const std::unique_ptr<char, decltype(&free)> buffer(static_cast<char *>(malloc(kSize)), free);

	if (!buffer) {
		GTEST_SKIP() << "this machine has no 4 GiB to spare";
	}

	// THEN: the whole file is read, not five bytes
	EXPECT_EQ(read(fd, buffer.get(), kSize), 10);
	EXPECT_EQ(std::string(buffer.get(), 10), "0123456789");
}
#endif

TEST_F(File, OpenCreatesTruncatesAndRefuses)
{
	const std::string name = path("data");
	EXPECT_ERRNO(open(name.c_str(), O_RDWR), ENOENT);
	EXPECT_ERRNO(open(name.c_str(), O_RDWR | O_TRUNC), ENOENT);

	// WHEN: the file is created exclusively
	EXPECT_GE(Fd{open(name.c_str(), O_CREAT | O_EXCL | O_WRONLY, 0644)}, 0);

	// THEN: it cannot be created again
	EXPECT_ERRNO(open(name.c_str(), O_CREAT | O_EXCL | O_WRONLY, 0644), EEXIST);

	// WHEN: an existing file is opened with O_CREAT alone
	write_file(name, "content");
	EXPECT_GE(Fd{open(name.c_str(), O_CREAT | O_WRONLY, 0644)}, 0);

	// THEN: it keeps its content, unless O_TRUNC is set
	EXPECT_EQ(read_file(name), "content");
	EXPECT_GE(Fd{open(name.c_str(), O_TRUNC | O_WRONLY)}, 0);
	EXPECT_EQ(size_of(name), 0);
	write_file(name, "content");
	EXPECT_GE(Fd{creat(name.c_str(), 0644)}, 0);
	EXPECT_EQ(size_of(name), 0);

	// WHEN: O_SYNC or O_DSYNC is set
	// THEN: the file is an ordinary one
	const Fd synchronous{open(name.c_str(), O_WRONLY | O_SYNC)};
	EXPECT_EQ(write(synchronous, "x", 1), 1);
	EXPECT_GE(Fd{open(name.c_str(), O_WRONLY | O_DSYNC)}, 0);
}

TEST_F(File, OpenKnowsDirectoriesFromFiles)
{
	write_file(path("file"), "x");
	EXPECT_ERRNO(open(path("file").c_str(), O_RDONLY | O_DIRECTORY), ENOTDIR);
	EXPECT_ERRNO(open(directory().c_str(), O_WRONLY), EISDIR);
	EXPECT_ERRNO(open(directory().c_str(), O_RDWR), EISDIR);
#ifndef LACKS_OPEN_CREAT_EISDIR
	EXPECT_ERRNO(open(directory().c_str(), O_RDONLY | O_CREAT, 0644), EISDIR);
#endif

	// THEN: a directory can be opened for reading, but its bytes cannot be read
	const Fd fd{open(directory().c_str(), O_RDONLY)};
	ASSERT_GE(fd, 0);
	char data[4];
	EXPECT_ERRNO(read(fd, data, sizeof(data)), EISDIR);
	EXPECT_ERRNO(pread(fd, data, sizeof(data), 0), EISDIR);
	EXPECT_ERRNO(openat(fd, ".", O_WRONLY), EISDIR);
}

TEST_F(File, AppendingWritesGoToTheEnd)
{
	const std::string name = path("log");
	write_file(name, "start\n");
	const Fd fd{open(name.c_str(), O_WRONLY | O_APPEND)};

	// WHEN: the position is somewhere else
	EXPECT_EQ(lseek(fd, 0, SEEK_SET), 0);
	EXPECT_EQ(write(fd, "one\n", 4), 4);

	// THEN: the write goes to the end and leaves the position there, also after another one has made the file longer
	EXPECT_EQ(lseek(fd, 0, SEEK_CUR), 10);
	const Fd other{open(name.c_str(), O_WRONLY | O_APPEND)};
	EXPECT_EQ(write(other, "two\n", 4), 4);
	EXPECT_EQ(write(fd, "three\n", 6), 6);
	EXPECT_EQ(read_file(name), "start\none\ntwo\nthree\n");
}

TEST_F(File, AppendingThreadsDoNotOverwriteEachOther)
{
	// GIVEN: four writers with descriptors of their own
	constexpr int kLines = 500;
	const std::string name = path("log");
	std::vector<std::thread> threads;

	for (char mark = 'a'; mark < 'e'; mark++) {
		threads.emplace_back([&name, mark] {
			const Fd fd{open(name.c_str(), O_CREAT | O_WRONLY | O_APPEND, 0644)};
			const std::string line = std::string(31, mark) + "\n";

			for (int i = 0; i < kLines; i++)
			{
				EXPECT_EQ(write(fd, line.data(), line.size()), 32);
			}
		});
	}

	for (std::thread &thread : threads) {
		thread.join();
	}

	// THEN: every line is there and whole
	const std::string content = read_file(name);
	EXPECT_EQ(content.size(), 4u * kLines * 32);
	int broken = 0;

	for (size_t i = 0; i + 32 <= content.size(); i += 32) {
		broken += content.substr(i, 32) != std::string(31, content[i]) + "\n";
	}

	EXPECT_EQ(broken, 0);
}

TEST_F(File, PositionsCanBeAnywhereFromZeroOn)
{
	write_file(path("data"), "0123456789");
	const Fd fd{open(path("data").c_str(), O_RDWR)};
	EXPECT_EQ(lseek(fd, 4, SEEK_SET), 4);
	EXPECT_EQ(lseek(fd, -1, SEEK_CUR), 3);
	EXPECT_EQ(lseek(fd, -2, SEEK_END), 8);

	// THEN: a position before the start is refused, and the old one stays
	EXPECT_ERRNO(lseek(fd, -1, SEEK_SET), EINVAL);
	EXPECT_ERRNO(lseek(fd, -9, SEEK_CUR), EINVAL);
	EXPECT_ERRNO(lseek(fd, 0, 77), EINVAL);
	EXPECT_EQ(lseek(fd, 0, SEEK_CUR), 8);

	// WHEN: something is written behind the end
	EXPECT_EQ(lseek(fd, 3, SEEK_END), 13);
	EXPECT_EQ(size_of(path("data")), 10);
	EXPECT_EQ(write(fd, "x", 1), 1);

	// THEN: the gap reads as zeros
	EXPECT_EQ(content_of(fd), std::string("0123456789\0\0\0x", 14));

	const Pipe pipe;
	EXPECT_ERRNO(lseek(pipe.reader, 0, SEEK_CUR), ESPIPE);
	EXPECT_ERRNO(lseek(-1, 0, SEEK_CUR), EBADF);
}

TEST_F(File, HolesAndDataCanBeFound)
{
	write_file(path("data"), "0123456789");
	const Fd fd{open(path("data").c_str(), O_RDWR)};

	// THEN: a file without holes is data up to a hole at its end
	EXPECT_EQ(lseek(fd, 3, SEEK_DATA), 3);
	EXPECT_EQ(lseek(fd, 3, SEEK_HOLE), 10);
	EXPECT_ERRNO(lseek(fd, 10, SEEK_DATA), ENXIO);
	EXPECT_ERRNO(lseek(fd, 10, SEEK_HOLE), ENXIO);
}

TEST_F(File, ReadsAndWritesAtAnOffsetLeaveThePosition)
{
	write_file(path("data"), "0123456789");
	const Fd fd{open(path("data").c_str(), O_RDWR)};
	EXPECT_EQ(lseek(fd, 5, SEEK_SET), 5);

	// WHEN: bytes are read and written elsewhere
	char data[4] {};
	EXPECT_EQ(pread(fd, data, 3, 1), 3);
	EXPECT_STREQ(data, "123");
	EXPECT_EQ(pwrite(fd, "ab", 2, 8), 2);

	// THEN: the position is what it was
	EXPECT_EQ(lseek(fd, 0, SEEK_CUR), 5);
	EXPECT_EQ(content_of(fd), "01234567ab");
	EXPECT_EQ(pread(fd, data, 3, 10), 0);
	EXPECT_EQ(pread(fd, data, 3, 9), 1);

	EXPECT_ERRNO(pread(fd, data, 1, -1), EINVAL);
	EXPECT_ERRNO(pwrite(fd, data, 1, -1), EINVAL);
	EXPECT_ERRNO(pread(-1, data, 1, 0), EBADF);
	EXPECT_ERRNO(pwrite(Fd{open(path("data").c_str(), O_RDONLY)}, data, 1, 0), EBADF);
	const Pipe pipe;
	EXPECT_ERRNO(pread(pipe.reader, data, 1, 0), ESPIPE);
	EXPECT_ERRNO(pwrite(pipe.writer, data, 1, 0), ESPIPE);
}

TEST_F(File, AnOffsetDoesNotDisturbOtherThreads)
{
	// GIVEN: a file of numbers, one thread that reads it in order and one that reads at offsets
	std::vector<int> numbers(20000);
	std::iota(numbers.begin(), numbers.end(), 0);
	write_file(path("data"), std::string(reinterpret_cast<const char *>(numbers.data()), numbers.size() * sizeof(int)));
	const Fd fd{open(path("data").c_str(), O_RDONLY)};
	std::atomic<bool> stop{false};
	std::atomic<int> wrong{0};
	std::thread random([&] {
		for (int i = 0; !stop; i = (i + 7919) % 20000)
		{
			int value = -1;
			wrong += pread(fd, &value, sizeof(value), i * off_t(sizeof(int))) != sizeof(value) || value != i;
		}
	});

	// THEN: neither gets a number of the other
	for (int i = 0; i < 20000; i++) {
		int value = -1;
		wrong += read(fd, &value, sizeof(value)) != sizeof(value) || value != i;
	}

	stop = true;
	random.join();
	EXPECT_EQ(wrong, 0);
}

#ifndef LACKS_PWRITE_BESIDE_APPEND
TEST_F(File, WritingAtAnOffsetIgnoresTheAppendFlag)
{
	write_file(path("data"), "0123456789");
	const Fd fd{open(path("data").c_str(), O_RDWR | O_APPEND)};
	EXPECT_EQ(pwrite(fd, "ab", 2, 2), 2);
	EXPECT_EQ(content_of(fd), "01ab456789");
}
#endif

TEST_F(File, SeveralBuffersAreReadAndWrittenInOrder)
{
	const Fd fd{open(path("data").c_str(), O_CREAT | O_RDWR, 0644)};
	char a[] = "one", b[] = "", c[] = "three";
	const iovec parts[] {{a, 3}, {b, 0}, {c, 5}};
	EXPECT_EQ(writev(fd, parts, 3), 8);
	EXPECT_EQ(lseek(fd, 0, SEEK_SET), 0);

	char first[2], second[4], third[8];
	const iovec buffers[] {{first, sizeof(first)}, {second, sizeof(second)}, {third, sizeof(third)}};
	EXPECT_EQ(readv(fd, buffers, 3), 8);
	EXPECT_EQ(std::string(first, 2) + std::string(second, 4) + std::string(third, 2), "onethree");
	EXPECT_EQ(readv(fd, buffers, 3), 0);

	std::vector<iovec> many(IOV_MAX + 1, iovec{a, 0});
	EXPECT_EQ(writev(fd, many.data(), IOV_MAX), 0);
	EXPECT_ERRNO(writev(fd, many.data(), IOV_MAX + 1), EINVAL);
	EXPECT_ERRNO(readv(fd, many.data(), IOV_MAX + 1), EINVAL);
	EXPECT_ERRNO(readv(-1, buffers, 1), EBADF);
}

TEST_F(File, TheLengthCanBeSet)
{
	const std::string name = path("data");
	write_file(name, "0123456789");
	const Fd fd{open(name.c_str(), O_RDWR)};
	EXPECT_EQ(lseek(fd, 7, SEEK_SET), 7);

	// WHEN: the file becomes shorter and longer again
	EXPECT_EQ(ftruncate(fd, 4), 0);
	EXPECT_EQ(truncate(name.c_str(), 6), 0);

	// THEN: the new part is zero, and the position does not move
	EXPECT_EQ(content_of(fd), std::string("0123\0\0", 6));
	EXPECT_EQ(lseek(fd, 0, SEEK_CUR), 7);

	EXPECT_ERRNO(ftruncate(fd, -1), EINVAL);
	EXPECT_ERRNO(truncate(name.c_str(), -1), EINVAL);
	EXPECT_ERRNO(ftruncate(Fd{open(name.c_str(), O_RDONLY)}, 1), {EBADF, EINVAL});
	EXPECT_ERRNO(ftruncate(-1, 1), {EBADF, EINVAL});
	EXPECT_ERRNO(ftruncate(Pipe().writer, 1), EINVAL);
	EXPECT_ERRNO(truncate(directory().c_str(), 1), EISDIR);
	EXPECT_EQ(size_of(name), 6);
}

TEST_F(File, CanBeLargerThanFourGiB)
{
	// WHEN: a file gets a length of 5 GiB without content
	const std::string name = path("large");
	const Fd fd{open(name.c_str(), O_CREAT | O_RDWR, 0644)};
	ASSERT_EQ(ftruncate(fd, 5 * kGiB), 0) << strerror(errno);

	// THEN: every function counts in 64 bits
	EXPECT_EQ(size_of(name), 5 * kGiB);
	struct stat status {};
	EXPECT_EQ(fstat(fd, &status), 0);
	EXPECT_EQ(status.st_size, 5 * kGiB);
	EXPECT_EQ(lseek(fd, -1, SEEK_END), 5 * kGiB - 1);
	EXPECT_EQ(lseek(fd, 0, SEEK_CUR), 5 * kGiB - 1);
	char data[4] {'x', 'x', 'x', 'x'};
	EXPECT_EQ(read(fd, data, 4), 1);
	EXPECT_EQ(data[0], '\0');
	EXPECT_EQ(pread(fd, data, 4, 5 * kGiB - 2), 2);
	EXPECT_EQ(pread(fd, data, 4, 5 * kGiB), 0);

	// WHEN: something is written above 4 GiB
	EXPECT_EQ(pwrite(fd, "far", 3, 5 * kGiB + 1), 3);
	EXPECT_EQ(lseek(fd, 5 * kGiB + 10, SEEK_SET), 5 * kGiB + 10);
	EXPECT_EQ(write(fd, "z", 1), 1);

	// THEN: it is there, and the beginning is untouched
	EXPECT_EQ(size_of(name), 5 * kGiB + 11);
	EXPECT_EQ(pread(fd, data, 3, 5 * kGiB + 1), 3);
	EXPECT_EQ(std::string(data, 3), "far");
	EXPECT_EQ(pread(fd, data, 4, 0), 4);
	EXPECT_EQ(std::string(data, 4), std::string(4, '\0'));
	EXPECT_EQ(truncate(name.c_str(), 3 * kGiB), 0);
	EXPECT_EQ(size_of(name), 3 * kGiB);
}

TEST_F(File, DataCanBeFlushed)
{
	write_file(path("data"), "x");
	const Fd writer{open(path("data").c_str(), O_WRONLY)};
	const Fd reader{open(path("data").c_str(), O_RDONLY)};
	const Pipe pipe;

	const std::function<int(int)> flushes[] {
		fsync,
#ifndef LACKS_FDATASYNC
		fdatasync,
#endif
	};

	for (const auto &flush : flushes) {
		EXPECT_EQ(flush(writer), 0);
		EXPECT_EQ(flush(reader), 0);
		EXPECT_ERRNO(flush(-1), EBADF);
#ifndef LACKS_FSYNC_EINVAL
		EXPECT_ERRNO(flush(pipe.writer), EINVAL);
#endif
	}

	sync();
}

#ifndef LACKS_POSIX_FALLOCATE
TEST_F(File, SpaceCanBeReserved)
{
	write_file(path("data"), "0123456789");
	const Fd fd{open(path("data").c_str(), O_RDWR)};

	// WHEN: space is reserved inside and behind the file
	EXPECT_EQ(posix_fallocate(fd, 2, 3), 0);
	EXPECT_EQ(size_of(path("data")), 10);
	EXPECT_EQ(posix_fallocate(fd, 8, 5), 0);

	// THEN: the file grows by zeros and keeps its content
	EXPECT_EQ(content_of(fd), std::string("0123456789\0\0\0", 13));

	// THEN: errors are returned
	EXPECT_EQ(posix_fallocate(fd, 0, 0), EINVAL);
	EXPECT_EQ(posix_fallocate(fd, -1, 1), EINVAL);
	EXPECT_EQ(posix_fallocate(-1, 0, 1), EBADF);
	EXPECT_EQ(posix_fallocate(Fd{open(path("data").c_str(), O_RDONLY)}, 0, 1), EBADF);
	EXPECT_EQ(posix_fallocate(Pipe().writer, 0, 1), ESPIPE);
	const int result = posix_fallocate(fd, 0, off_t(1) << 60);
	EXPECT_TRUE(result == ENOSPC || result == EFBIG) << strerror(result);
	EXPECT_EQ(size_of(path("data")), 13);
}

TEST_F(File, AdviceIsAccepted)
{
	write_file(path("data"), "0123456789");
	const Fd fd{open(path("data").c_str(), O_RDONLY)};

	for (int advice : {POSIX_FADV_NORMAL, POSIX_FADV_SEQUENTIAL, POSIX_FADV_RANDOM, POSIX_FADV_WILLNEED, POSIX_FADV_DONTNEED, POSIX_FADV_NOREUSE}) {
		EXPECT_EQ(posix_fadvise(fd, 0, 0, advice), 0) << advice;
	}

	EXPECT_EQ(posix_fadvise(fd, 0, 0, 77), EINVAL);
	EXPECT_EQ(posix_fadvise(-1, 0, 0, POSIX_FADV_NORMAL), EBADF);
	EXPECT_EQ(posix_fadvise(Pipe().reader, 0, 0, POSIX_FADV_NORMAL), ESPIPE);
	EXPECT_EQ(read_file(path("data")), "0123456789");
}
#endif

TEST_F(File, StatDescribesTheFile)
{
	// WHEN: a file is written and stays open
	const time_t before = time(nullptr);
	const Fd fd{open(path("data").c_str(), O_CREAT | O_RDWR, 0644)};
	EXPECT_EQ(write(fd, "0123456789", 10), 10);

	// THEN: its name shows the new size at once, and both ways to ask agree
	const struct stat by_name = status_of(path("data"));
	struct stat by_fd {};
	EXPECT_EQ(fstat(fd, &by_fd), 0);
	EXPECT_EQ(by_name.st_size, 10);
	EXPECT_EQ(by_fd.st_size, 10);
	EXPECT_TRUE(S_ISREG(by_name.st_mode));
	EXPECT_EQ(by_name.st_mode, by_fd.st_mode);
	EXPECT_EQ(by_name.st_nlink, 1u);
	EXPECT_EQ(by_name.st_ino, by_fd.st_ino);
	EXPECT_EQ(by_name.st_dev, by_fd.st_dev);
	EXPECT_EQ(by_name.st_uid, getuid());
	EXPECT_GT(by_name.st_blksize, 0);

	// THEN: the time of the last change is the present, give or take the clock of the file system
	EXPECT_GE(by_name.st_mtime, before - 2);
	EXPECT_LE(by_name.st_mtime, time(nullptr) + 2);
	EXPECT_EQ(by_name.st_mtime, by_name.st_mtim.tv_sec);

	// THEN: other files have other numbers
	write_file(path("other"), "0123456789");
	const struct stat other = status_of(path("other"));
	EXPECT_NE(other.st_ino, by_name.st_ino);
	EXPECT_EQ(other.st_dev, by_name.st_dev);

	EXPECT_ERRNO(fstat(-1, &by_fd), EBADF);
}

TEST_F(File, StatKnowsWhatIsNoFile)
{
	EXPECT_TRUE(S_ISDIR(status_of(directory()).st_mode));
	EXPECT_TRUE(S_ISDIR(status_of(directory() + "/").st_mode));
	EXPECT_TRUE(S_ISDIR(status_of(".").st_mode));
	EXPECT_TRUE(S_ISDIR(status_of("/").st_mode));
	EXPECT_TRUE(S_ISCHR(status_of("/dev/null").st_mode));
	EXPECT_EQ(status_of(directory()).st_ino, status_of(directory() + "/.").st_ino);
}

TEST_F(File, NamesCanHaveAnyLetters)
{
	// WHEN: a file has a name with letters from everywhere
	write_file(path(kForeignName), "data");

	// THEN: every function finds it
	EXPECT_TRUE(exists(path(kForeignName)));
	EXPECT_EQ(access(path(kForeignName).c_str(), R_OK), 0);
	EXPECT_EQ(read_file(path(kForeignName)), "data");
	const std::string renamed = path(std::string("2 ") + kForeignName);
	EXPECT_EQ(rename(path(kForeignName).c_str(), renamed.c_str()), 0);
	EXPECT_FALSE(exists(path(kForeignName)));
	EXPECT_EQ(size_of(renamed), 4);
	EXPECT_EQ(unlink(renamed.c_str()), 0);
	EXPECT_FALSE(exists(renamed));
}

#ifndef LACKS_LETTER_CASE
TEST_F(File, TheCaseOfLettersMatters)
{
	write_file(path("name"), "small");

	if (applies(conformance::limits::letter_case)) {
		EXPECT_EQ(read_file(path("NAME")), "small");
		EXPECT_EQ(conformance::names_in(directory()), std::vector<std::string> {"name"});
		return;
	}

	EXPECT_FALSE(exists(path("NAME")));
	write_file(path("NAME"), "large");
	EXPECT_EQ(read_file(path("name")), "small");
}
#endif

TEST_F(File, ANameIsUsedAsItIsOrRefused)
{
	// GIVEN: names that Windows reserves or changes silently
	for (const std::string name : {"a:b", "a?b", "a*b", "a<b", "a>b", "a|b", "a\"b", "end.", "end ", "NUL", "com1.txt", "~", "$x%"}) {
		SCOPED_TRACE(name);
		errno = 0;
		const Fd fd{open(path(name).c_str(), O_CREAT | O_EXCL | O_RDWR, 0644)};

		if (name.find_first_of(":?*<>|\"") != std::string::npos && applies(conformance::limits::file_names)) {
			// THEN: a name that cannot be used creates nothing
			EXPECT_EQ(fd, -1);
			EXPECT_EQ(errno, EILSEQ) << strerror(errno);
			EXPECT_TRUE(conformance::names_in(directory()).empty());

		} else {
			// THEN: any other name is in the directory letter by letter
			EXPECT_GE(fd, 0) << strerror(errno);
			EXPECT_EQ(conformance::names_in(directory()), std::vector<std::string> {name});
			EXPECT_EQ(unlink(path(name).c_str()), 0);
		}
	}
}

TEST_F(File, PathsCanBeLongerThan260Characters)
{
	// GIVEN: directories inside each other
	std::string deep = directory();

	for (int i = 0; i < 5; i++) {
		deep += "/" + std::string(100, static_cast<char>('a' + i));
		ASSERT_EQ(mkdir(deep.c_str(), 0755), 0) << strerror(errno);
	}

	// THEN: files in the innermost one can be used as any other
	const std::string name = deep + "/" + std::string(NAME_MAX, 'f');
	write_file(name, "data");
	EXPECT_EQ(read_file(name), "data");
	EXPECT_EQ(rename(name.c_str(), (deep + "/g").c_str()), 0);
	EXPECT_EQ(size_of(deep + "/g"), 4);
	EXPECT_EQ(unlink((deep + "/g").c_str()), 0);

	while (deep != directory()) {
		EXPECT_EQ(rmdir(deep.c_str()), 0) << strerror(errno);
		deep.resize(deep.rfind('/'));
	}
}

TEST_F(File, PermissionsDecideWhatCanBeOpened)
{
	const std::string name = path("data");
	write_file(name, "x");

	auto by_name = [](const char *file, mode_t mode) { return chmod(file, mode); };
	auto by_descriptor = [](const char *file, mode_t mode) { return fchmod(Fd{open(file, O_RDONLY)}, mode); };
	auto by_directory = [](const char *file, mode_t mode) { return fchmodat(AT_FDCWD, file, mode, 0); };
	const std::function<int(const char *, mode_t)> changes[] {by_name, by_descriptor, by_directory};

	for (const auto &change : changes) {
		// WHEN: the file may only be read
		EXPECT_EQ(change(name.c_str(), 0444), 0);

		// THEN: its mode says so, and it cannot be opened for writing
		EXPECT_EQ(status_of(name).st_mode & 0600, 0400u);

		if (permissions_apply()) {
			EXPECT_ERRNO(open(name.c_str(), O_WRONLY), EACCES);
			EXPECT_ERRNO(truncate(name.c_str(), 0), EACCES);
			EXPECT_ERRNO(access(name.c_str(), W_OK), EACCES);
			EXPECT_ERRNO(fopen(name.c_str(), "w") ? 0 : -1, EACCES);
		}

		EXPECT_EQ(access(name.c_str(), R_OK), 0);

		// WHEN: it may be written again
		EXPECT_EQ(change(name.c_str(), 0644), 0);
		EXPECT_EQ(status_of(name).st_mode & 0600, 0600u);
		EXPECT_EQ(access(name.c_str(), R_OK | W_OK), 0);
		EXPECT_GE(Fd{open(name.c_str(), O_WRONLY)}, 0);

		// THEN: every bit is kept, or at least the one that lets the owner write
		int kept = 0;

		for (mode_t mode : {0421, 0600, 0755, 0644}) {
			EXPECT_EQ(change(name.c_str(), mode), 0);
			const mode_t seen = status_of(name).st_mode & 0777;
			EXPECT_EQ(seen & 0200, mode & 0200);
			kept += seen == mode;
		}

		EXPECT_EQ(kept == 4, !applies(conformance::limits::permission_bits));
	}

	EXPECT_ERRNO(fchmod(-1, 0644), EBADF);
}

TEST_F(File, TheMaskTakesPermissionsAway)
{
	// GIVEN: a mask without write permission
	const mode_t saved = umask(0222);

	// WHEN: a file is created with a mode that has it
	const Fd fd{open(path("masked").c_str(), O_CREAT | O_RDWR, 0666)};

	// THEN: the file is read-only, but the descriptor that created it can write
	EXPECT_EQ(status_of(path("masked")).st_mode & 0200, 0u);
	EXPECT_EQ(write(fd, "x", 1), 1);

	// THEN: each call returns the mask before it
	EXPECT_EQ(umask(022), 0222u);
	EXPECT_EQ(umask(0), 022u);
	EXPECT_GE(Fd{open(path("read-only").c_str(), O_CREAT | O_RDWR, 0444)}, 0);
	EXPECT_EQ(status_of(path("read-only")).st_mode & 0200, 0u);

	if (!applies(conformance::limits::permission_bits)) {
		umask(027);
		EXPECT_GE(Fd{open(path("other").c_str(), O_CREAT | O_RDWR, 0777)}, 0);
		EXPECT_EQ(status_of(path("other")).st_mode & 0777, 0750u);
	}

	umask(saved);
}

TEST_F(File, AccessAnswersForEachKindOfUse)
{
	write_file(path("data"), "x");
	EXPECT_EQ(access(path("data").c_str(), F_OK), 0);
	EXPECT_EQ(access(path("data").c_str(), R_OK | W_OK), 0);
	EXPECT_EQ(access(directory().c_str(), R_OK | W_OK | X_OK), 0);

	// THEN: a plain file cannot be executed
	if (applies(conformance::limits::execute_permission)) {
		EXPECT_EQ(access(path("data").c_str(), X_OK), 0);

	} else {
		EXPECT_ERRNO(access(path("data").c_str(), X_OK), EACCES);
		EXPECT_EQ(chmod(path("data").c_str(), 0755), 0);
		EXPECT_EQ(access(path("data").c_str(), X_OK), 0);
	}

	EXPECT_ERRNO(access(path("missing").c_str(), X_OK), ENOENT);
	EXPECT_EQ(access(conformance::program().c_str(), X_OK), 0);

#ifndef LACKS_ACCESS_EINVAL
	// THEN: a mode that does not exist is refused, and the process goes on
	EXPECT_ERRNO(access(path("data").c_str(), 0x80), EINVAL);
#endif
}

TEST_F(File, TheOwnerCanBeSetToWhatItIs)
{
	const std::string name = path("data");
	write_file(name, "x");
	const Fd fd{open(name.c_str(), O_RDONLY)};
	const uid_t unchanged_user = static_cast<uid_t>(-1);
	const gid_t unchanged_group = static_cast<gid_t>(-1);
	EXPECT_EQ(chown(name.c_str(), getuid(), getgid()), 0);
	EXPECT_EQ(chown(name.c_str(), unchanged_user, unchanged_group), 0);
	EXPECT_EQ(lchown(name.c_str(), getuid(), unchanged_group), 0);
	EXPECT_EQ(fchown(fd, unchanged_user, getgid()), 0);
	EXPECT_EQ(fchownat(AT_FDCWD, name.c_str(), getuid(), getgid(), 0), 0);
	EXPECT_EQ(status_of(name).st_uid, getuid());

	// THEN: only the superuser can give a file away, and on Windows nobody can
	if (permissions_apply() || applies(conformance::limits::ownership)) {
		EXPECT_ERRNO(chown(name.c_str(), getuid() + 1, unchanged_group), EPERM);
		EXPECT_ERRNO(lchown(name.c_str(), getuid() + 1, unchanged_group), EPERM);
		EXPECT_ERRNO(fchown(fd, getuid() + 1, unchanged_group), EPERM);
		EXPECT_ERRNO(fchownat(AT_FDCWD, name.c_str(), getuid() + 1, unchanged_group, 0), EPERM);
	}

	EXPECT_ERRNO(fchown(-1, unchanged_user, unchanged_group), EBADF);
}

TEST_F(File, TimesCanBeSetAndLeftAlone)
{
	const std::string name = path("data");
	write_file(name, "x");
	const Fd fd{open(name.c_str(), O_RDWR)};

	// GIVEN: times before and after what 32 bits hold, in steps of 100 ns
	const timespec times[2] {{2300000000, 123456700}, {315619200, 987654300}};
	auto expect_times = [&](const timespec & accessed, const timespec & modified) {
		const struct stat status = status_of(name);
		EXPECT_EQ(status.st_atim.tv_sec, accessed.tv_sec);
		EXPECT_EQ(status.st_atim.tv_nsec, accessed.tv_nsec);
		EXPECT_EQ(status.st_mtim.tv_sec, modified.tv_sec);
		EXPECT_EQ(status.st_mtim.tv_nsec, modified.tv_nsec);
	};

	// WHEN: they are set by descriptor and by name
	EXPECT_EQ(futimens(fd, times), 0);
	expect_times(times[0], times[1]);
	const timespec swapped[2] {times[1], times[0]};
	EXPECT_EQ(utimensat(AT_FDCWD, name.c_str(), swapped, 0), 0);
	expect_times(times[1], times[0]);

	// WHEN: one of them is left out
	const timespec only_modified[2] {{0, UTIME_OMIT}, {1000000000, 0}};
	EXPECT_EQ(futimens(fd, only_modified), 0);
	expect_times(times[1], only_modified[1]);
	const timespec neither[2] {{0, UTIME_OMIT}, {0, UTIME_OMIT}};
	EXPECT_EQ(utimensat(AT_FDCWD, name.c_str(), neither, 0), 0);
	expect_times(times[1], only_modified[1]);

	// WHEN: the older function sets them in microseconds
	const timeval old_times[2] {{1000000001, 5}, {1000000002, 6}};
	EXPECT_EQ(utimes(name.c_str(), old_times), 0);
	expect_times({1000000001, 5000}, {1000000002, 6000});

	// WHEN: the present is asked for
	const timespec present[2] {{0, UTIME_OMIT}, {0, UTIME_NOW}};
	EXPECT_EQ(utimensat(AT_FDCWD, name.c_str(), present, 0), 0);
	EXPECT_GE(status_of(name).st_mtime, time(nullptr) - 2);
	EXPECT_EQ(utimes(name.c_str(), old_times), 0);
	EXPECT_EQ(futimens(fd, nullptr), 0);
	EXPECT_GE(status_of(name).st_atime, time(nullptr) - 2);
	EXPECT_GE(status_of(name).st_mtime, time(nullptr) - 2);

	// WHEN: the file is written
	EXPECT_EQ(futimens(fd, times), 0);
	EXPECT_EQ(write(fd, "y", 1), 1);

	// THEN: its time follows
	EXPECT_GE(status_of(name).st_mtime, time(nullptr) - 2);

	EXPECT_ERRNO(futimens(-1, times), EBADF);
#ifndef LACKS_UTIMENS_EINVAL
	const timespec wrong[2] {{0, 1000000000}, {0, 0}};
	EXPECT_ERRNO(futimens(fd, wrong), EINVAL);
	EXPECT_ERRNO(utimensat(AT_FDCWD, name.c_str(), wrong, 0), EINVAL);
#endif
}

TEST_F(File, AnUnlinkedFileLivesUntilItIsClosed)
{
	// GIVEN: a file that is open twice
	const std::string name = path("log");
	write_file(name, "old");
	Fd first{open(name.c_str(), O_RDWR)};
	const Fd second{open(name.c_str(), O_RDONLY)};

	// WHEN: its name is removed
	EXPECT_EQ(unlink(name.c_str()), 0);

	// THEN: the name is gone at once and can be used for another file
	EXPECT_FALSE(exists(name));
	EXPECT_TRUE(conformance::names_in(directory()).empty());
	EXPECT_ERRNO(open(name.c_str(), O_RDONLY), ENOENT);
	EXPECT_GE(Fd{open(name.c_str(), O_CREAT | O_EXCL | O_WRONLY, 0644)}, 0);
	write_file(name, "new");

	// THEN: the old file can still be used
	EXPECT_EQ(pwrite(first, "er", 2, 3), 2);
	EXPECT_EQ(content_of(second), "older");
	struct stat status {};
	EXPECT_EQ(fstat(second, &status), 0);
	EXPECT_EQ(status.st_nlink, applies(conformance::limits::unlinked_files) ? 1u : 0u);
	first.reset();
	EXPECT_EQ(content_of(second), "older");
	EXPECT_EQ(read_file(name), "new");
}

TEST_F(File, UnlinkNeedsNoPermissionOnTheFile)
{
	// THEN: the directory decides, not the mode of the file
	write_file(path("data"), "x");
	EXPECT_EQ(chmod(path("data").c_str(), 0444), 0);
	EXPECT_EQ(unlink(path("data").c_str()), 0);
	EXPECT_FALSE(exists(path("data")));

	// THEN: directories are removed by another function. Linux has an error of its own for this case
	EXPECT_ERRNO(unlink(directory().c_str()), {EPERM, EISDIR});
}

TEST_F(File, RenameReplacesTheTarget)
{
	write_file(path("new"), "new");
	write_file(path("old"), "old");
	const ino_t number = status_of(path("new")).st_ino;

	// GIVEN: both files are open, as while a parameter file is written
	const Fd source{open(path("new").c_str(), O_RDWR)};
	const Fd target{open(path("old").c_str(), O_RDONLY)};

	// WHEN: one takes the name of the other
	EXPECT_EQ(rename(path("new").c_str(), path("old").c_str()), 0) << strerror(errno);

	// THEN: the name has the new file, and both descriptors still have theirs
	EXPECT_FALSE(exists(path("new")));
	EXPECT_EQ(read_file(path("old")), "new");
	EXPECT_EQ(status_of(path("old")).st_ino, number);
	EXPECT_EQ(content_of(target), "old");
	EXPECT_EQ(content_of(source), "new");

	// THEN: a read-only target is no obstacle, and a file can be renamed to itself
	write_file(path("newer"), "newer");
	EXPECT_EQ(chmod(path("old").c_str(), 0444), 0);
	EXPECT_EQ(rename(path("newer").c_str(), path("old").c_str()), 0);
	EXPECT_EQ(rename(path("old").c_str(), path("old").c_str()), 0);
	EXPECT_EQ(read_file(path("old")), "newer");

	// THEN: a name can change its case
	EXPECT_EQ(rename(path("old").c_str(), path("OLD").c_str()), 0);
	EXPECT_EQ(conformance::names_in(directory()), std::vector<std::string> {"OLD"});
}

TEST_F(File, RenameTreatsDirectoriesAsDirectories)
{
	ASSERT_EQ(mkdir(path("a").c_str(), 0755), 0);
	ASSERT_EQ(mkdir(path("empty").c_str(), 0755), 0);
	ASSERT_EQ(mkdir(path("full").c_str(), 0755), 0);
	write_file(path("a/inside"), "x");
	write_file(path("full/inside"), "y");
	write_file(path("file"), "z");

	const Fd base{open(directory().c_str(), O_RDONLY | O_DIRECTORY)};
	const std::function<int(const char *, const char *)> renames[] {
		[&](const char *from, const char *to) { return rename(path(from).c_str(), path(to).c_str()); },
		[&](const char *from, const char *to) { return renameat(base, from, base, to); },
	};

	for (const auto &call : renames) {
		EXPECT_ERRNO(call("a", "file"), ENOTDIR);
		EXPECT_ERRNO(call("file", "empty"), {EISDIR, EEXIST});
		EXPECT_ERRNO(call("a", "full"), {ENOTEMPTY, EEXIST});
		EXPECT_ERRNO(call("a", "a/b"), EINVAL);
	}

	// WHEN: the target is an empty directory or free
	EXPECT_EQ(rename(path("a").c_str(), path("empty").c_str()), 0);
	EXPECT_EQ(rename(path("empty").c_str(), path("b").c_str()), 0);

	// THEN: the content moves along
	EXPECT_EQ(conformance::names_in(directory()), (std::vector<std::string> {"b", "file", "full"}));
	EXPECT_EQ(read_file(path("b/inside")), "x");
}

TEST_F(File, AReaderSeesTheOldOrTheNewContent)
{
	// GIVEN: a thread that replaces a file again and again, as for parameters that are saved
	const std::string name = path("parameters");
	write_file(name, std::string(5000, 'a'));
	std::atomic<bool> stop{false};
	std::thread writer([&] {
		for (int i = 0; i < 300; i++)
		{
			write_file(path("temporary"), std::string(5000, static_cast<char>('a' + i % 20)));
			EXPECT_EQ(rename(path("temporary").c_str(), name.c_str()), 0) << strerror(errno);
		}

		stop = true;
	});

	// THEN: another one never finds the name missing or the content incomplete
	int wrong = 0;

	while (!stop) {
		const Fd fd{open(name.c_str(), O_RDONLY)};
		char data[6000];

		if (fd < 0) {
			ADD_FAILURE() << strerror(errno);
			break;
		}

		wrong += read(fd, data, sizeof(data)) != 5000 || data[0] != data[4999];
	}

	writer.join();
	EXPECT_EQ(wrong, 0);
}

TEST_F(File, RemoveWorksForFilesAndDirectories)
{
	ASSERT_EQ(mkdir(path("full").c_str(), 0755), 0);
	write_file(path("full/file"), "x");
	EXPECT_ERRNO(remove(path("full").c_str()), {ENOTEMPTY, EEXIST});
	EXPECT_EQ(remove(path("full/file").c_str()), 0);
	EXPECT_EQ(remove(path("full").c_str()), 0);
	EXPECT_FALSE(exists(path("full")));
}

TEST_F(File, NamesCanBeRelativeToAnOpenDirectory)
{
	ASSERT_EQ(mkdir(path("a").c_str(), 0755), 0);
	write_file(path("file"), "x");
	const Fd base{open(path("a").c_str(), O_RDONLY | O_DIRECTORY)};
	const Fd file{open(path("file").c_str(), O_RDONLY)};
	ASSERT_GE(base, 0);

	// WHEN: files are used through the descriptor of their directory
	{
		const Fd fd{openat(base, "one", O_CREAT | O_RDWR, 0644)};
		EXPECT_EQ(write(fd, "12345", 5), 5);
	}
	EXPECT_EQ(mkdirat(base, "sub", 0755), 0);
	struct stat status {};
	EXPECT_EQ(fstatat(base, "one", &status, 0), 0);
	EXPECT_EQ(status.st_size, 5);
	EXPECT_EQ(fstatat(base, "one", &status, AT_SYMLINK_NOFOLLOW), 0);
	EXPECT_EQ(faccessat(base, "one", R_OK | W_OK, 0), 0);
	EXPECT_EQ(faccessat(base, "one", R_OK, AT_EACCESS), 0);
	EXPECT_EQ(fchmodat(base, "one", 0444, 0), 0);
	EXPECT_EQ(fchmodat(base, "one", 0644, 0), 0);
	EXPECT_EQ(fchownat(base, "one", getuid(), getgid(), AT_SYMLINK_NOFOLLOW), 0);
	const timespec times[2] {{1000000000, 0}, {1000000000, 0}};
	EXPECT_EQ(utimensat(base, "one", times, 0), 0);
	EXPECT_EQ(renameat(base, "one", base, "sub/two"), 0);

	// THEN: they are where their names say
	EXPECT_EQ(read_file(path("a/sub/two")), "12345");
	EXPECT_EQ(status_of(path("a/sub/two")).st_mtime, 1000000000);
	EXPECT_ERRNO(unlinkat(base, "sub", 0), {EPERM, EISDIR});
	EXPECT_ERRNO(unlinkat(base, "sub", AT_REMOVEDIR), {ENOTEMPTY, EEXIST});
	EXPECT_ERRNO(unlinkat(base, "sub/two", AT_REMOVEDIR), ENOTDIR);
	EXPECT_EQ(unlinkat(base, "sub/two", 0), 0);
	EXPECT_EQ(unlinkat(base, "sub", AT_REMOVEDIR), 0);
	EXPECT_TRUE(conformance::names_in(path("a")).empty());

	// THEN: an absolute name does not need the descriptor, and AT_FDCWD means the working directory
	EXPECT_EQ(fstatat(-1, path("file").c_str(), &status, 0), 0);
	EXPECT_EQ(fstatat(AT_FDCWD, ".", &status, 0), 0);

	const std::function<int(int)> calls[] {
		[](int fd) { return openat(fd, "x", O_RDONLY); },
		[&](int fd) { return fstatat(fd, "x", &status, 0); },
		[](int fd) { return faccessat(fd, "x", F_OK, 0); },
		[](int fd) { return fchmodat(fd, "x", 0644, 0); },
		[](int fd) { return fchownat(fd, "x", getuid(), getgid(), 0); },
		[&](int fd) { return utimensat(fd, "x", times, 0); },
		[](int fd) { return mkdirat(fd, "x", 0755); },
		[](int fd) { return unlinkat(fd, "x", 0); },
		[&](int fd) { return renameat(fd, "x", base, "y"); },
		[&](int fd) { return renameat(base, "x", fd, "y"); },
	};

	for (size_t i = 0; i < sizeof(calls) / sizeof(calls[0]); i++) {
		SCOPED_TRACE(i);
		EXPECT_ERRNO(calls[i](-1), {EBADF, ENOENT});
		EXPECT_ERRNO(calls[i](file), {ENOTDIR, ENOENT});
	}

	EXPECT_ERRNO(openat(-1, "x", O_RDONLY), EBADF);
	EXPECT_ERRNO(openat(file, "x", O_RDONLY), ENOTDIR);
	EXPECT_ERRNO(fstatat(base, "one", &status, 0x4000000), EINVAL);
}

TEST_F(File, TemporaryNamesAreUniqueAndPrivate)
{
	// WHEN: many files are created from one template
	std::set<std::string> names;

	for (int i = 0; i < 200; i++) {
		std::string name = path("log-XXXXXX");
		const Fd fd{i % 2 ? mkstemp(name.data()) : mkostemp(name.data(), O_CLOEXEC | O_APPEND)};
		ASSERT_GE(fd, 0) << strerror(errno);
		EXPECT_TRUE(names.insert(name).second);
		EXPECT_EQ(name.size(), path("log-XXXXXX").size());
		EXPECT_EQ(name.find("XXXXXX"), std::string::npos);
		EXPECT_EQ(fcntl(fd, F_GETFL) & (O_ACCMODE | O_APPEND), i % 2 ? O_RDWR : O_RDWR | O_APPEND);
		EXPECT_EQ(fcntl(fd, F_GETFD), i % 2 ? 0 : FD_CLOEXEC);
		EXPECT_EQ(status_of(name).st_mode & 0600, 0600u);

		if (!applies(conformance::limits::permission_bits)) {
			EXPECT_EQ(status_of(name).st_mode & 0777, 0600u);
		}
	}

	// THEN: all of them exist
	EXPECT_EQ(conformance::names_in(directory()).size(), names.size());

	std::string directory_name = path("d-XXXXXX");
	EXPECT_EQ(mkdtemp(directory_name.data()), directory_name.data());
	EXPECT_TRUE(S_ISDIR(status_of(directory_name).st_mode));

	std::string missing = path("missing/XXXXXX");
	EXPECT_ERRNO(mkstemp(missing.data()), ENOENT);
#ifndef LACKS_MKSTEMP_EINVAL
	// THEN: a template without six signs is refused
	std::string wrong = path("log-XXXXX");
	EXPECT_ERRNO(mkstemp(wrong.data()), EINVAL);
	EXPECT_ERRNO(mkostemp(wrong.data(), 0), EINVAL);
	EXPECT_NULL_ERRNO(mkdtemp(wrong.data()), EINVAL);
#endif
}

TEST_F(File, TheFileSystemHasASize)
{
	write_file(path("data"), "x");
	struct statvfs by_name {}, by_fd {};
	ASSERT_EQ(statvfs(path("data").c_str(), &by_name), 0);
	ASSERT_EQ(fstatvfs(Fd{open(path("data").c_str(), O_RDONLY)}, &by_fd), 0);

	// THEN: the numbers are in order
	EXPECT_GT(by_name.f_blocks, 0u);
	EXPECT_LE(by_name.f_bfree, by_name.f_blocks);
	EXPECT_LE(by_name.f_bavail, by_name.f_bfree);
	EXPECT_GT(by_name.f_frsize, 0u);
	EXPECT_GE(by_name.f_namemax, 255u);
	EXPECT_EQ(by_name.f_blocks, by_fd.f_blocks);
	EXPECT_EQ(by_name.f_frsize, by_fd.f_frsize);
	EXPECT_EQ(by_name.f_flag & ST_RDONLY, 0u);
	EXPECT_ERRNO(fstatvfs(-1, &by_fd), EBADF);

#ifndef LACKS_STATFS
	// THEN: the function that the logger uses says the same
	struct statfs old {};
	ASSERT_EQ(statfs(directory().c_str(), &old), 0);
	EXPECT_EQ(static_cast<double>(old.f_blocks) * static_cast<double>(old.f_bsize),
		  static_cast<double>(by_name.f_blocks) * static_cast<double>(by_name.f_frsize));
	EXPECT_LE(old.f_bavail, old.f_bfree);
	EXPECT_ERRNO(statfs(path("missing").c_str(), &old), ENOENT);
#endif
}

TEST_F(File, LimitsCanBeAskedFor)
{
	write_file(path("data"), "x");
	const Fd fd{open(path("data").c_str(), O_RDONLY)};
	EXPECT_EQ(pathconf(directory().c_str(), _PC_NAME_MAX), NAME_MAX);
	EXPECT_GE(pathconf(directory().c_str(), _PC_PATH_MAX), 256);
	EXPECT_GE(fpathconf(fd, _PC_LINK_MAX), 1);
	EXPECT_GE(fpathconf(Pipe().reader, _PC_PIPE_BUF), _POSIX_PIPE_BUF);
	EXPECT_EQ(fpathconf(fd, _PC_NAME_MAX), NAME_MAX);
	EXPECT_NE(pathconf(directory().c_str(), _PC_NO_TRUNC), -1);
	EXPECT_ERRNO(pathconf(directory().c_str(), 9999), EINVAL);
	EXPECT_ERRNO(fpathconf(fd, 9999), EINVAL);
	EXPECT_ERRNO(fpathconf(-1, _PC_NAME_MAX), EBADF);
	EXPECT_ERRNO(pathconf(path("missing").c_str(), _PC_LINK_MAX), ENOENT);
}
