/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file test_lock.cpp
 *
 * Locks on files: flock(), which belongs to an open file, and the locks of fcntl() and lockf(), which belong to a
 * process. PX4 makes sure with them that an instance number is used once.
 */

#include "files.h"
#include "processes.h"
#include "reference_gaps.h"
#include "signals.h"
#include "threads.h"

#include <sys/file.h>

using conformance::exit_code;
using conformance::Fd;
using conformance::PipedChild;
using conformance::Stopwatch;
using conformance::Thread;
using conformance::write_file;

using FileLock = conformance::TempDirectory;

namespace
{

struct flock range(short type, off_t start = 0, off_t length = 0)
{
	struct flock lock {};
	lock.l_type = type;
	lock.l_whence = SEEK_SET;
	lock.l_start = start;
	lock.l_len = length;
	return lock;
}

int set_lock(int fd, int command, short type, off_t start = 0, off_t length = 0)
{
	const struct flock lock = range(type, start, length);
	return fcntl(fd, command, &lock);
}

} // namespace

/** Takes a lock, says so and keeps it until its input ends. The arguments are the file, the function and a range. */
CHILD(hold_lock)
{
	const Fd fd{open(args.at(0).c_str(), O_RDWR)};
	int result;

	if (args.at(1) == "flock") {
		result = flock(fd, args.at(2) == "shared" ? LOCK_SH : LOCK_EX);

	} else {
		result = set_lock(fd, F_SETLKW, args.at(2) == "shared" ? F_RDLCK : F_WRLCK, std::stoll(args.at(3)), std::stoll(args.at(4)));
	}

	char c = result == 0 ? '!' : '?';
	(void)!write(STDOUT_FILENO, &c, 1);
	(void)!read(STDIN_FILENO, &c, 1);
	return result;
}

/** Tries a lock and exits with 0 if it gets it, or with errno. */
CHILD(try_lock)
{
	const Fd fd{open(args.at(0).c_str(), O_RDWR)};
	const int result = args.at(1) == "flock" ? flock(fd, LOCK_EX | LOCK_NB) : set_lock(fd, F_SETLK, F_WRLCK, std::stoll(args.at(2)),
			   std::stoll(args.at(3)));
	return result == 0 ? 0 : errno;
}

namespace
{

/** What another process gets when it tries to lock. */
int elsewhere(const std::vector<std::string> &arguments)
{
	return exit_code(conformance::status_of_child(conformance::spawn("try_lock", arguments)));
}

bool is_refused(int error)
{
	return error == EAGAIN || error == EACCES;
}

} // namespace

TEST_F(FileLock, FlockBelongsToTheOpenFile)
{
	write_file(path("lock"), "data");
	const std::string name = path("lock");
	Fd first{open(name.c_str(), O_RDONLY)};
	const Fd second{open(name.c_str(), O_RDWR)};

	// WHEN: one open file has the lock for itself
	EXPECT_EQ(flock(first, LOCK_EX), 0);

	// THEN: another one of the same process does not get it, not even a shared one
	EXPECT_ERRNO(flock(second, LOCK_EX | LOCK_NB), EWOULDBLOCK);
	EXPECT_ERRNO(flock(second, LOCK_SH | LOCK_NB), EWOULDBLOCK);
	EXPECT_EQ(elsewhere({name, "flock"}), EWOULDBLOCK);

	// THEN: a duplicate is the same open file
	Fd duplicate{dup(first)};
	EXPECT_EQ(flock(duplicate, LOCK_EX | LOCK_NB), 0);
	first.reset();
	EXPECT_ERRNO(flock(second, LOCK_EX | LOCK_NB), EWOULDBLOCK);

	// WHEN: the last duplicate is closed
	// THEN: the lock is free
	duplicate.reset();
	EXPECT_EQ(flock(second, LOCK_EX | LOCK_NB), 0);
	EXPECT_EQ(flock(second, LOCK_UN), 0);
	EXPECT_EQ(elsewhere({name, "flock"}), 0);
}

TEST_F(FileLock, FlockCanBeSharedAndChanged)
{
	write_file(path("lock"), "");
	const Fd first{open(path("lock").c_str(), O_RDWR)}, second{open(path("lock").c_str(), O_RDWR)};
	EXPECT_EQ(flock(first, LOCK_SH), 0);
	EXPECT_EQ(flock(second, LOCK_SH), 0);

	// WHEN: one of two wants it for itself
	EXPECT_ERRNO(flock(first, LOCK_EX | LOCK_NB), EWOULDBLOCK);
	EXPECT_EQ(flock(second, LOCK_UN), 0);
	EXPECT_EQ(flock(first, LOCK_SH | LOCK_NB), 0);
	EXPECT_EQ(flock(first, LOCK_EX | LOCK_NB), 0);
	EXPECT_ERRNO(flock(second, LOCK_SH | LOCK_NB), EWOULDBLOCK);

	// WHEN: it is satisfied with less again
	EXPECT_EQ(flock(first, LOCK_SH), 0);
	EXPECT_EQ(flock(second, LOCK_SH | LOCK_NB), 0);

	// THEN: a lock can be given back more than once
	EXPECT_EQ(flock(first, LOCK_UN), 0);
	EXPECT_EQ(flock(first, LOCK_UN), 0);

	EXPECT_ERRNO(flock(first, 0), {EINVAL, EBADF});
	EXPECT_ERRNO(flock(-1, LOCK_EX), EBADF);
}

TEST_F(FileLock, FlockWaitsForItsTurn)
{
	write_file(path("lock"), "");
	const Fd first{open(path("lock").c_str(), O_RDWR)};
	const std::string name = path("lock");
	EXPECT_EQ(flock(first, LOCK_EX), 0);
	std::atomic<bool> locked{false};
	Thread other([&] {
		const Fd second{open(name.c_str(), O_RDWR)};
		EXPECT_EQ(flock(second, LOCK_EX), 0);
		locked = true;
	});
	std::this_thread::sleep_for(std::chrono::milliseconds(50));
	EXPECT_FALSE(locked);
	EXPECT_EQ(flock(first, LOCK_UN), 0);
	other.join();
	EXPECT_TRUE(locked);

	// WHEN: another process ends without giving its lock back
	PipedChild child("hold_lock", {name, "flock", "exclusive"});
	EXPECT_EQ(child.hear(), '!');
	EXPECT_ERRNO(flock(first, LOCK_EX | LOCK_NB), EWOULDBLOCK);
	EXPECT_EQ(kill(child.pid, SIGKILL), 0);
	child.finish();

	// THEN: the lock is free
	EXPECT_EQ(flock(first, LOCK_EX), 0);
}

TEST_F(FileLock, ALockedFileCanStillBeUsed)
{
	// GIVEN: another process that has locked the whole file, in either way
	for (const char *function : {"flock", "fcntl"}) {
		const std::string name = path("data");
		write_file(name, "0123456789");
		PipedChild child("hold_lock", {name, function, "exclusive", "0", "0"});
		EXPECT_EQ(child.hear(), '!');

		// THEN: the lock is only a sign: this process can read, write, rename and remove the file
		EXPECT_EQ(conformance::read_file(name), "0123456789");
		const Fd fd{open(name.c_str(), O_RDWR)};
		EXPECT_EQ(pwrite(fd, "ab", 2, 0), 2);
		EXPECT_EQ(ftruncate(fd, 5), 0);
		EXPECT_EQ(conformance::read_file(name), "ab234");
		EXPECT_EQ(rename(name.c_str(), path("moved").c_str()), 0);
		EXPECT_EQ(unlink(path("moved").c_str()), 0);
	}
}

TEST_F(FileLock, FcntlLocksBelongToTheProcess)
{
	// GIVEN: a lock file like that of an instance of px4
	const std::string name = path("lock");
	write_file(name, "0123456789");
	Fd fd{open(name.c_str(), O_RDWR)};
	EXPECT_EQ(set_lock(fd, F_SETLK, F_WRLCK, 2, 4), 0);

	// THEN: this process can lock it again through any descriptor, another one cannot
	Fd second{open(name.c_str(), O_RDWR)};
	EXPECT_EQ(set_lock(second, F_SETLK, F_WRLCK, 2, 4), 0);
	EXPECT_TRUE(is_refused(elsewhere({name, "fcntl", "0", "0"})));
	EXPECT_TRUE(is_refused(elsewhere({name, "fcntl", "5", "1"})));
	EXPECT_EQ(elsewhere({name, "fcntl", "0", "2"}), 0);
	EXPECT_EQ(elsewhere({name, "fcntl", "6", "100"}), 0);

	// WHEN: a part in the middle is given back
	EXPECT_EQ(set_lock(fd, F_SETLK, F_UNLCK, 3, 1), 0);
	EXPECT_EQ(elsewhere({name, "fcntl", "3", "1"}), 0);
	EXPECT_TRUE(is_refused(elsewhere({name, "fcntl", "2", "1"})));
	EXPECT_TRUE(is_refused(elsewhere({name, "fcntl", "4", "2"})));

	// THEN: a range without a lock can be given back too
	EXPECT_EQ(set_lock(fd, F_SETLK, F_UNLCK, 100, 5), 0);

	// WHEN: any descriptor of the file is closed
	// THEN: all locks of the process are gone, as the standard says
	second.reset();
	EXPECT_EQ(elsewhere({name, "fcntl", "0", "0"}), 0);
}

TEST_F(FileLock, FcntlTellsWhoHasTheLock)
{
	const std::string name = path("lock");
	write_file(name, "");
	const Fd fd{open(name.c_str(), O_RDWR)};

	// WHEN: nobody has it
	struct flock lock = range(F_WRLCK, 0, 10);
	EXPECT_EQ(fcntl(fd, F_GETLK, &lock), 0);
	EXPECT_EQ(lock.l_type, F_UNLCK);

	// WHEN: this process has it
	// THEN: it does not stand in its own way
	EXPECT_EQ(set_lock(fd, F_SETLK, F_WRLCK, 0, 10), 0);
	lock = range(F_WRLCK, 0, 10);
	EXPECT_EQ(fcntl(fd, F_GETLK, &lock), 0);
	EXPECT_EQ(lock.l_type, F_UNLCK);
	EXPECT_EQ(set_lock(fd, F_SETLK, F_UNLCK, 0, 0), 0);

	// WHEN: another process has it
	PipedChild child("hold_lock", {name, "fcntl", "exclusive", "0", "10"});
	EXPECT_EQ(child.hear(), '!');
	lock = range(F_RDLCK, 0, 10);
	EXPECT_EQ(fcntl(fd, F_GETLK, &lock), 0);

	// THEN: a px4 client sees that a server is running, and which one
	EXPECT_EQ(lock.l_type, F_WRLCK);

	EXPECT_EQ(lock.l_pid, child.pid);
	EXPECT_EQ(lock.l_whence, SEEK_SET);
	EXPECT_EQ(lock.l_start, 0);
	EXPECT_EQ(lock.l_len, 10);
}

TEST_F(FileLock, FcntlLocksCanBeShared)
{
	const std::string name = path("lock");
	write_file(name, "");
	PipedChild child("hold_lock", {name, "fcntl", "shared", "0", "0"});
	EXPECT_EQ(child.hear(), '!');
	const Fd fd{open(name.c_str(), O_RDWR)};
	EXPECT_EQ(set_lock(fd, F_SETLK, F_RDLCK), 0);
	EXPECT_ERRNO(set_lock(fd, F_SETLK, F_WRLCK), {EAGAIN, EACCES});

	// WHEN: the other process ends while this one waits for the exclusive lock
	const Stopwatch time;
	Thread release([&] {
		std::this_thread::sleep_for(std::chrono::milliseconds(50));
		child.to_child.reset();
	});
	EXPECT_EQ(set_lock(fd, F_SETLKW, F_WRLCK), 0);
	EXPECT_GE(time.ms(), 50);
	EXPECT_LT(time.ms(), 10000);
}

TEST_F(FileLock, FcntlLocksNeedTheRightDescriptor)
{
	write_file(path("lock"), "");
	const Fd reader{open(path("lock").c_str(), O_RDONLY)}, writer{open(path("lock").c_str(), O_WRONLY)};
	EXPECT_ERRNO(set_lock(reader, F_SETLK, F_WRLCK), EBADF);
	EXPECT_ERRNO(set_lock(writer, F_SETLK, F_RDLCK), EBADF);
	EXPECT_ERRNO(set_lock(-1, F_SETLK, F_WRLCK), EBADF);
	EXPECT_ERRNO(set_lock(writer, F_SETLK, 77), EINVAL);
	EXPECT_ERRNO(set_lock(writer, F_SETLK, F_WRLCK, -1, 1), EINVAL);

	// THEN: a range can start at the position or at the end, and can lie before it
	EXPECT_EQ(ftruncate(writer, 10), 0);
	struct flock lock = range(F_WRLCK, 0, -4);
	lock.l_whence = SEEK_END;
	EXPECT_EQ(fcntl(writer, F_SETLK, &lock), 0);
	EXPECT_EQ(elsewhere({path("lock"), "fcntl", "0", "6"}), 0);
	EXPECT_TRUE(is_refused(elsewhere({path("lock"), "fcntl", "6", "1"})));
	EXPECT_TRUE(is_refused(elsewhere({path("lock"), "fcntl", "9", "1"})));
	EXPECT_EQ(elsewhere({path("lock"), "fcntl", "10", "1"}), 0);
}

TEST_F(FileLock, AWaitForALockCanBeInterrupted)
{
	const std::string name = path("lock");
	write_file(name, "");
	const conformance::Handler handler(SIGUSR1);

	for (const char *function : {"flock", "fcntl"}) {
		// GIVEN: a thread that waits for the lock of another process
		PipedChild child("hold_lock", {name, function, "exclusive", "0", "0"});
		EXPECT_EQ(child.hear(), '!');
		std::atomic<int> error{-1};
		Thread waiting([&] {
			const Fd fd{open(name.c_str(), O_RDWR)};
			error = (function[1] == 'l' ? flock(fd, LOCK_EX) : set_lock(fd, F_SETLKW, F_WRLCK)) == -1 ? errno : 0;
		});

		// WHEN: it gets signals until the call returns
		const Stopwatch time;

		while (error == -1 && time.seconds() < 20) {
			std::this_thread::sleep_for(std::chrono::milliseconds(10));
			pthread_kill(waiting.id(), SIGUSR1);
		}

		EXPECT_EQ(error, EINTR);
	}
}

#ifdef F_OFD_SETLK
TEST_F(FileLock, LocksCanBelongToTheOpenFile)
{
	const std::string name = path("lock");
	write_file(name, "");
	Fd first{open(name.c_str(), O_RDWR)};
	const Fd second{open(name.c_str(), O_RDWR)};

	// WHEN: one open file locks a range for itself
	EXPECT_EQ(set_lock(first, F_OFD_SETLK, F_WRLCK, 0, 5), 0);

	// THEN: another open file of the same process is refused, and nobody is named
	EXPECT_ERRNO(set_lock(second, F_OFD_SETLK, F_WRLCK, 4, 1), EAGAIN);
	EXPECT_EQ(set_lock(second, F_OFD_SETLK, F_WRLCK, 5, 1), 0);
	struct flock lock = range(F_WRLCK, 0, 1);
	EXPECT_EQ(fcntl(second, F_OFD_GETLK, &lock), 0);
	EXPECT_EQ(lock.l_type, F_WRLCK);
	EXPECT_EQ(lock.l_pid, -1);

	// THEN: closing another descriptor of the file does not matter
	EXPECT_GE(Fd{open(name.c_str(), O_RDWR)}, 0);
	EXPECT_ERRNO(set_lock(second, F_OFD_SETLK, F_WRLCK, 0, 1), EAGAIN);
	first.reset();
	EXPECT_EQ(set_lock(second, F_OFD_SETLK, F_WRLCK, 0, 1), 0);
}
#endif

/** Tests a section with lockf() and exits with 0 if it is free, or with errno. */
CHILD(test_section)
{
	const Fd fd{open(args.at(0).c_str(), O_RDWR)};
	lseek(fd, std::stoll(args.at(1)), SEEK_SET);
	return lockf(fd, F_TEST, std::stoll(args.at(2))) == 0 ? 0 : errno;
}

TEST_F(FileLock, LockfStartsAtThePosition)
{
	const std::string name = path("lock");
	write_file(name, "0123456789");
	const Fd fd{open(name.c_str(), O_RDWR)};
	const auto test = [&](const char *start, const char *length) {
		return exit_code(conformance::status_of_child(conformance::spawn("test_section", {name, start, length})));
	};

	// WHEN: four bytes from the position on are locked
	EXPECT_EQ(lseek(fd, 3, SEEK_SET), 3);
	EXPECT_EQ(lockf(fd, F_TLOCK, 4), 0);
	EXPECT_EQ(lockf(fd, F_TEST, 4), 0);
	EXPECT_EQ(test("0", "3"), 0);
	EXPECT_TRUE(is_refused(test("6", "1")));
	EXPECT_EQ(test("7", "0"), 0);

	// WHEN: the lock grows to the end of any file and shrinks before the position
	EXPECT_EQ(lockf(fd, F_LOCK, 0), 0);
	EXPECT_TRUE(is_refused(test("1000000", "1")));
	EXPECT_EQ(lseek(fd, 5, SEEK_SET), 5);
	EXPECT_EQ(lockf(fd, F_ULOCK, -2), 0);
	EXPECT_EQ(test("3", "2"), 0);
	EXPECT_TRUE(is_refused(test("5", "1")));
	EXPECT_EQ(lockf(fd, F_ULOCK, 0), 0);
	EXPECT_EQ(test("0", "0"), 0);

	EXPECT_ERRNO(lockf(fd, 77, 1), EINVAL);
	EXPECT_ERRNO(lockf(-1, F_TLOCK, 1), EBADF);
	EXPECT_ERRNO(lockf(Fd{open(name.c_str(), O_RDONLY)}, F_TLOCK, 1), EBADF);
}
