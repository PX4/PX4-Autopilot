/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file test_mapping.cpp
 *
 * Files and memory in the address space of the process.
 */

#include "files.h"
#include "known_limits.h"
#include "processes.h"
#include "reference_gaps.h"

#include <stdlib.h>
#include <sys/mman.h>

#include <atomic>

using conformance::exit_code;
using conformance::Fd;
using conformance::Pipe;
using conformance::read_file;
using conformance::spawn;
using conformance::status_of_child;
using conformance::write_file;

using Mapping = conformance::TempDirectory;

namespace
{

const size_t kPage = sysconf(_SC_PAGESIZE);

/** A mapping that is taken away at the end of the scope. If it fails there is other memory, so that the test goes on. */
class Map
{
public:
	Map(size_t length, int protection, int flags, int fd = -1, off_t offset = 0)
		: _address(mmap(nullptr, length, protection, flags, fd, offset)), _length(length)
	{
		EXPECT_NE(_address, MAP_FAILED) << strerror(errno);
		_substitute.resize(_address == MAP_FAILED ? length : 0);
		data = _address == MAP_FAILED ? _substitute.data() : static_cast<char *>(_address);
	}

	~Map()
	{
		if (_address != MAP_FAILED) {
			EXPECT_EQ(munmap(_address, _length), 0);
		}
	}

	char *data;

private:
	void *const _address;
	const size_t _length;
	std::vector<char> _substitute;
};

long long failure(void *address)
{
	return address == MAP_FAILED ? -1 : 0;
}

/** A file of three pages, filled with a, b and c. */
void write_pages(const std::string &path)
{
	write_file(path, std::string(kPage, 'a') + std::string(kPage, 'b') + std::string(kPage, 'c'));
}

} // namespace

TEST_F(Mapping, ASharedOneIsTheFile)
{
	write_pages(path("data"));
	Fd fd{open(path("data").c_str(), O_RDWR)};
	const Map first(3 * kPage, PROT_READ | PROT_WRITE, MAP_SHARED, fd);
	const Map second(3 * kPage, PROT_READ, MAP_SHARED, fd);

	// WHEN: the memory is changed after the descriptor has been closed
	fd.reset();
	EXPECT_EQ(first.data[kPage], 'b');
	first.data[kPage + 1] = 'X';

	// THEN: other mappings see it at once, and the file has it after msync()
	EXPECT_EQ(second.data[kPage + 1], 'X');
	EXPECT_EQ(msync(first.data, 3 * kPage, MS_SYNC), 0);
	EXPECT_EQ(read_file(path("data")).substr(kPage, 3), "bXb");
	EXPECT_EQ(msync(first.data + kPage, kPage, MS_ASYNC), 0);
	EXPECT_EQ(msync(first.data, kPage, MS_SYNC | MS_INVALIDATE), 0);
}

TEST_F(Mapping, APrivateOneIsACopy)
{
	write_pages(path("data"));

	for (int mode : {O_RDONLY, O_RDWR}) {
		// WHEN: a file is mapped for writing, even one that is open for reading only
		const Fd fd{open(path("data").c_str(), mode)};
		const Map map(3 * kPage, PROT_READ | PROT_WRITE, MAP_PRIVATE, fd);
		map.data[0] = 'X';

		// THEN: the change stays here
		EXPECT_EQ(map.data[0], 'X');
		EXPECT_EQ(map.data[1], 'a');
		EXPECT_EQ(read_file(path("data"))[0], 'a');
		const Map other(kPage, PROT_READ, MAP_PRIVATE, fd);
		EXPECT_EQ(other.data[0], 'a');
	}
}

TEST_F(Mapping, CanStartAtAnyPage)
{
	write_pages(path("data"));
	const Fd fd{open(path("data").c_str(), O_RDWR)};

	for (int page = 0; page < 3; page++) {
		const Map map(kPage, PROT_READ | PROT_WRITE, MAP_SHARED, fd, page * kPage);
		EXPECT_EQ(map.data[0], 'a' + page);
		EXPECT_EQ(map.data[kPage - 1], 'a' + page);
		map.data[7] = static_cast<char>('A' + page);
	}

	EXPECT_EQ(read_file(path("data"))[2 * kPage + 7], 'C');

	// THEN: the rest of the last page of a file is zero
	write_file(path("short"), "12345");
	const Map map(kPage, PROT_READ, MAP_PRIVATE, Fd{open(path("short").c_str(), O_RDONLY)});
	EXPECT_EQ(std::string(map.data, 7), std::string("12345\0\0", 7));
	EXPECT_EQ(map.data[kPage - 1], '\0');
}

TEST_F(Mapping, NeedsNoFile)
{
	const Map map(5 * kPage, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS);

	for (size_t i = 0; i < 5 * kPage; i += 512) {
		EXPECT_EQ(map.data[i], '\0');
	}

	memset(map.data, 'x', 5 * kPage);
	EXPECT_EQ(map.data[5 * kPage - 1], 'x');
	EXPECT_EQ(reinterpret_cast<uintptr_t>(map.data) % kPage, 0u);
}

TEST_F(Mapping, StaysAfterTheFileIsGone)
{
	write_pages(path("data"));
	const Map map(kPage, PROT_READ, MAP_SHARED, Fd{open(path("data").c_str(), O_RDONLY)});

	if (applies(conformance::limits::mapped_files)) {
		EXPECT_ERRNO(unlink(path("data").c_str()), EBUSY);

	} else {
		EXPECT_EQ(unlink(path("data").c_str()), 0) << strerror(errno);
		EXPECT_FALSE(conformance::exists(path("data")));
	}

	EXPECT_EQ(map.data[0], 'a');
}

TEST_F(Mapping, CanTakeAGivenPlace)
{
	write_pages(path("data"));
	const Fd fd{open(path("data").c_str(), O_RDONLY)};

	// GIVEN: a reserved range
	const Map range(3 * kPage, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS);
	memset(range.data, 'x', 3 * kPage);

	// WHEN: a page of the file is put into its middle
	void *const place = range.data + kPage;
	EXPECT_EQ(mmap(place, kPage, PROT_READ, MAP_PRIVATE | MAP_FIXED, fd, 2 * kPage), place) << strerror(errno);

	// THEN: only that page is different
	EXPECT_EQ(range.data[kPage - 1], 'x');
	EXPECT_EQ(range.data[kPage], 'c');
	EXPECT_EQ(range.data[2 * kPage], 'x');
}

TEST_F(Mapping, CanBeTakenAwayInParts)
{
	char *const data = static_cast<char *>(mmap(nullptr, 4 * kPage, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0));
	ASSERT_NE(data, MAP_FAILED);
	memset(data, 'x', 4 * kPage);

	// WHEN: two pages in the middle go
	EXPECT_EQ(munmap(data + kPage, 2 * kPage), 0);

	// THEN: the others stay
	EXPECT_EQ(data[0], 'x');
	EXPECT_EQ(data[4 * kPage - 1], 'x');
	EXPECT_ERRNO(msync(data + kPage, kPage, MS_ASYNC), ENOMEM);
	EXPECT_EQ(munmap(data, kPage), 0);
	EXPECT_EQ(munmap(data + 3 * kPage, kPage), 0);

	EXPECT_ERRNO(munmap(data + 1, kPage), EINVAL);
	EXPECT_ERRNO(munmap(data, 0), EINVAL);
}

TEST_F(Mapping, SaysWhatIsWrong)
{
	write_pages(path("data"));
	const Fd reader{open(path("data").c_str(), O_RDONLY)}, writer{open(path("data").c_str(), O_WRONLY)};
	const Pipe pipe;
	EXPECT_ERRNO(failure(mmap(nullptr, 0, PROT_READ, MAP_PRIVATE, reader, 0)), EINVAL);
	EXPECT_ERRNO(failure(mmap(nullptr, kPage, PROT_READ, MAP_PRIVATE, reader, 100)), EINVAL);
	EXPECT_ERRNO(failure(mmap(nullptr, kPage, PROT_READ, 0, reader, 0)), EINVAL);
	EXPECT_ERRNO(failure(mmap(nullptr, kPage, PROT_READ, MAP_PRIVATE, -1, 0)), EBADF);
	EXPECT_ERRNO(failure(mmap(nullptr, kPage, PROT_READ | PROT_WRITE, MAP_SHARED, reader, 0)), EACCES);
	EXPECT_ERRNO(failure(mmap(nullptr, kPage, PROT_READ, MAP_PRIVATE, writer, 0)), EACCES);
	EXPECT_ERRNO(failure(mmap(nullptr, kPage, PROT_READ, MAP_PRIVATE, pipe.reader, 0)), {ENODEV, EACCES, EINVAL});

	// THEN: more than the address space has room for is an error
	EXPECT_ERRNO(failure(mmap(nullptr, size_t(1) << 60, PROT_READ, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0)), ENOMEM);

	const Map map(kPage, PROT_READ, MAP_PRIVATE | MAP_ANONYMOUS);
	EXPECT_ERRNO(msync(map.data, kPage, MS_SYNC | MS_ASYNC), EINVAL);
	EXPECT_ERRNO(msync(map.data + 1, kPage, MS_SYNC), EINVAL);
	EXPECT_ERRNO(mprotect(map.data + 1, kPage, PROT_READ), EINVAL);
}

/** Writes to a page that may only be read. */
CHILD(write_to_read_only_page)
{
	if (args.at(0) == "handler") {
		struct sigaction action {};
		action.sa_handler = [](int) { _exit(5); };
		sigaction(SIGSEGV, &action, nullptr);
		sigaction(SIGBUS, &action, nullptr);
	}

	char *const data = static_cast<char *>(mmap(nullptr, kPage, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0));
	data[0] = 'x';

	if (mprotect(data, kPage, PROT_READ) == -1 || data[0] != 'x') {
		return 1;
	}

	*const_cast<volatile char *>(data) = 'y';
	return 2;
}

TEST_F(Mapping, ProtectionCanChange)
{
	const Map map(3 * kPage, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS);
	map.data[kPage] = 'x';
	EXPECT_EQ(mprotect(map.data + kPage, kPage, PROT_READ), 0);
	EXPECT_EQ(map.data[kPage], 'x');
	map.data[0] = 'y';
	map.data[2 * kPage] = 'z';
	EXPECT_EQ(mprotect(map.data + kPage, kPage, PROT_READ | PROT_WRITE), 0);
	map.data[kPage] = 'w';

	// WHEN: a file is open for reading only
	// THEN: its mapping cannot be made writable, as far as others would see it
	write_pages(path("data"));
	const Map file(kPage, PROT_READ, MAP_SHARED, Fd{open(path("data").c_str(), O_RDONLY)});
	EXPECT_ERRNO(mprotect(file.data, kPage, PROT_READ | PROT_WRITE), EACCES);

	// THEN: a write to a page without the permission ends the process with a signal, or calls the handler
	const int status = status_of_child(spawn("write_to_read_only_page", {"default"}));
	EXPECT_TRUE(WIFSIGNALED(status)) << status;
	EXPECT_TRUE(WTERMSIG(status) == SIGSEGV || WTERMSIG(status) == SIGBUS) << status;
	EXPECT_EQ(exit_code(status_of_child(spawn("write_to_read_only_page", {"handler"}))), 5);
}

TEST_F(Mapping, CanBeLockedAndAdvised)
{
	const Map map(4 * kPage, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS);
	map.data[0] = 'x';

	// THEN: a few pages can stay in memory for every user
	EXPECT_EQ(mlock(map.data, kPage), 0) << strerror(errno);
	EXPECT_EQ(munlock(map.data, kPage), 0);
	char *nowhere;
	{
		const Map gone(kPage, PROT_READ, MAP_PRIVATE | MAP_ANONYMOUS);
		nowhere = gone.data;
	}
	EXPECT_ERRNO(mlock(nowhere, kPage), ENOMEM);
	EXPECT_ERRNO(munlock(nowhere, kPage), ENOMEM);

	for (int advice : {POSIX_MADV_NORMAL, POSIX_MADV_SEQUENTIAL, POSIX_MADV_RANDOM, POSIX_MADV_WILLNEED}) {
		EXPECT_EQ(posix_madvise(map.data, 4 * kPage, advice), 0) << advice;
	}

	// THEN: the advice of POSIX never changes the content
	EXPECT_EQ(posix_madvise(map.data, 4 * kPage, POSIX_MADV_DONTNEED), 0);
	EXPECT_EQ(map.data[0], 'x');
#ifndef LACKS_POSIX_MADVISE_ERROR
	EXPECT_EQ(posix_madvise(map.data, kPage, 77), EINVAL);
#endif
	EXPECT_EQ(madvise(map.data, kPage, MADV_WILLNEED), 0);
	EXPECT_ERRNO(madvise(map.data, kPage, 77), EINVAL);
}

namespace
{

std::string shared_name()
{
	return "/conformance-" + std::to_string(getpid());
}

} // namespace

/** Adds one to a number in a shared memory object. */
CHILD(add_one)
{
	const Fd fd{shm_open(args.at(0).c_str(), O_RDWR, 0)};

	if (fd < 0) {
		return errno;
	}

	auto *const number = static_cast<std::atomic<int> *>(mmap(nullptr, kPage, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0));

	if (number == MAP_FAILED) {
		return 1;
	}

	++*number;
	return 0;
}

TEST(SharedMemory, ConnectsProcesses)
{
	// GIVEN: an object with a name
	const std::string name = shared_name();
	shm_unlink(name.c_str());
	EXPECT_ERRNO(shm_open(name.c_str(), O_RDWR, 0), ENOENT);
	const Fd fd{shm_open(name.c_str(), O_CREAT | O_EXCL | O_RDWR, 0600)};
	ASSERT_GE(fd, 0) << strerror(errno);
	EXPECT_ERRNO(shm_open(name.c_str(), O_CREAT | O_EXCL | O_RDWR, 0600), EEXIST);
	EXPECT_EQ(ftruncate(fd, kPage), 0);
	struct stat status {};
	EXPECT_EQ(fstat(fd, &status), 0);
	EXPECT_EQ(status.st_size % kPage, 0u);
	EXPECT_EQ(fcntl(fd, F_GETFD), FD_CLOEXEC);

	// WHEN: this process and two others change it
	const Map map(kPage, PROT_READ | PROT_WRITE, MAP_SHARED, fd);
	auto *const number = reinterpret_cast<std::atomic<int> *>(map.data);
	EXPECT_EQ(*number, 0);
	*number = 40;
	EXPECT_EQ(status_of_child(spawn("add_one", {name})), 0);
	EXPECT_EQ(status_of_child(spawn("add_one", {name})), 0);

	// THEN: all of them use the same memory
	EXPECT_EQ(*number, 42);

	// WHEN: the name is removed
	EXPECT_EQ(shm_unlink(name.c_str()), 0);

	// THEN: nobody finds it any more, but the memory stays for those who have it
	EXPECT_ERRNO(shm_open(name.c_str(), O_RDWR, 0), ENOENT);
	EXPECT_ERRNO(shm_unlink(name.c_str()), ENOENT);
	EXPECT_EQ(*number, 42);
}
