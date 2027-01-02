/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file test_corners.cpp
 *
 * Corners of files, streams, mappings and the C library that the other topics leave out: arguments that are wrong,
 * names and positions at a limit, and the less common ways to use a function.
 */

#include "files.h"
#include "known_limits.h"
#include "processes.h"
#include "reference_gaps.h"

#include <dlfcn.h>
#include <getopt.h>
#include <glob.h>
#include <grp.h>
#include <limits.h>
#include <pwd.h>
#include <stdarg.h>
#include <stdlib.h>
#include <sys/mman.h>
#include <sys/statvfs.h>

#include <algorithm>
#include <memory>
#include <thread>

using conformance::exists;
using conformance::Fd;
using conformance::names_in;
using conformance::Pipe;
using conformance::read_file;
using conformance::size_of;
using conformance::spawn;
using conformance::status_of_child;
using conformance::write_file;

using FileCorner = conformance::TempDirectory;

namespace
{

constexpr int kNoFlag = 0x40000000; ///< that no function knows

long long result_of(const void *pointer) { return pointer == MAP_FAILED || pointer == nullptr ? -1 : 0; }

} // namespace

TEST_F(FileCorner, UnknownFlagsAreRefused)
{
	const std::string name = path("file");
	write_file(name, "x");
	struct stat status;
	char block[2048];
	EXPECT_ERRNO(fstatat(AT_FDCWD, name.c_str(), &status, kNoFlag), EINVAL);
	EXPECT_ERRNO(fchownat(AT_FDCWD, name.c_str(), -1, -1, kNoFlag), EINVAL);
	EXPECT_ERRNO(faccessat(AT_FDCWD, name.c_str(), F_OK, kNoFlag), EINVAL);
	EXPECT_ERRNO(linkat(AT_FDCWD, name.c_str(), AT_FDCWD, path("new").c_str(), kNoFlag), EINVAL);
	EXPECT_ERRNO(unlinkat(AT_FDCWD, name.c_str(), kNoFlag), EINVAL);
#ifndef LACKS_UTIMENSAT_FLAGS
	EXPECT_ERRNO(utimensat(AT_FDCWD, name.c_str(), nullptr, kNoFlag), EINVAL);
#endif
	EXPECT_ERRNO(fchmodat(AT_FDCWD, name.c_str(), 0644, kNoFlag), EINVAL);
#ifndef LACKS_POSIX_GETDENTS
	EXPECT_ERRNO(posix_getdents(Fd {open(directory().c_str(), O_RDONLY | O_DIRECTORY)}, block, sizeof(block), kNoFlag), EINVAL);
#else
	(void)block;
#endif
	EXPECT_EQ(names_in(directory()), std::vector<std::string> {"file"});
}

TEST_F(FileCorner, ANameWithASlashAtTheEndIsADirectory)
{
	write_file(path("file"), "x");
	ASSERT_EQ(mkdir(path("directory").c_str(), 0755), 0);

	// THEN: it cannot be created as a file, whatever is there
	EXPECT_ERRNO(open(path("directory/").c_str(), O_CREAT | O_RDWR, 0644), EISDIR);
	EXPECT_ERRNO(open(path("file/").c_str(), O_CREAT | O_RDWR, 0644), {ENOTDIR, EISDIR});
	EXPECT_ERRNO(open(path("new/").c_str(), O_CREAT | O_RDWR, 0644), {ENOENT, ENOTDIR, EISDIR});
	EXPECT_ERRNO(link(path("file/").c_str(), path("new").c_str()), ENOTDIR);
	EXPECT_ERRNO(link(path("file").c_str(), path("new/").c_str()), {ENOENT, ENOTDIR});
	EXPECT_POSIX_ERRNO(rename(path("file").c_str(), path("new/").c_str()), ENOTDIR, ENOENT);
	EXPECT_ERRNO(symlink("file", path("new/").c_str()), {ENOENT, ENOTDIR});
	EXPECT_ERRNO(symlink(std::string(PATH_MAX, 'x').c_str(), path("new").c_str()), ENAMETOOLONG);
	EXPECT_EQ(names_in(directory()), (std::vector<std::string> {"directory", "file"}));
}

TEST_F(FileCorner, TwoDotsLeadToTheRealParent)
{
	write_file(path("file"), "x");
	EXPECT_ERRNO(access(path("file/..").c_str(), F_OK), ENOTDIR);
	EXPECT_ERRNO(access(path("missing/..").c_str(), F_OK), ENOENT);

	// GIVEN: a link to a directory somewhere else
	ASSERT_EQ(mkdir(path("far").c_str(), 0755), 0);
	ASSERT_EQ(mkdir(path("far/away").c_str(), 0755), 0);
	write_file(path("far/neighbour"), "x");

	if (symlink(path("far/away").c_str(), path("link").c_str()) == -1) {
		GTEST_SKIP() << "this user cannot make links";
	}

	// THEN: the way up starts where the link leads
	const bool has_dangling = symlink("nowhere", path("dangling").c_str()) == 0; // Windows can allow links to directories only
	EXPECT_TRUE(exists(path("link/../neighbour")));
	EXPECT_FALSE(exists(path("link/../file")));
	char before[PATH_MAX], now[PATH_MAX];
	ASSERT_NE(getcwd(before, sizeof(before)), nullptr);
	EXPECT_EQ(chdir(path("link").c_str()), 0);
	EXPECT_TRUE(exists("../neighbour"));
	EXPECT_EQ(chdir(".."), 0);
	ASSERT_NE(getcwd(now, sizeof(now)), nullptr);
	const std::unique_ptr<char, decltype(&free)> expected(realpath(path("far").c_str(), nullptr), free);
	EXPECT_EQ(chdir(before), 0);
	EXPECT_STREQ(now, expected.get());
	EXPECT_ERRNO(access(path("dangling/..").c_str(), F_OK), ENOENT);
	EXPECT_EQ(exists(path("dangling")), has_dangling);
}

TEST_F(FileCorner, TheAccessModeCountsForPositionedCallsToo)
{
	write_file(path("file"), "0123456789");
	const Fd reader{open(path("file").c_str(), O_RDONLY)}, writer{open(path("file").c_str(), O_WRONLY)};
	char data[4];
	EXPECT_ERRNO(pread(writer, data, 1, 0), EBADF);
	EXPECT_ERRNO(pwrite(reader, data, 1, 0), EBADF);
	EXPECT_ERRNO(pread(reader, data, 1, -1), EINVAL);
	EXPECT_ERRNO(pwrite(writer, data, 1, -1), EINVAL);
	EXPECT_ERRNO(ftruncate(reader, 1), {EINVAL, EBADF});
	EXPECT_ERRNO(ftruncate(writer, -1), EINVAL);
	EXPECT_ERRNO(ftruncate(Pipe().writer, 1), EINVAL);
#ifndef LACKS_POSIX_FALLOCATE
	EXPECT_EQ(posix_fallocate(writer, INT64_MAX - 1, 10), EFBIG);
#endif
	struct flock lock {};
	lock.l_type = F_WRLCK;
	lock.l_whence = 9;
	EXPECT_ERRNO(fcntl(writer, F_SETLK, &lock), EINVAL);

	// THEN: a pipe has no permissions to change, or it has some
	EXPECT_TRUE(fchmod(Pipe().reader, 0644) == 0 || errno == EINVAL) << strerror(errno);
	EXPECT_TRUE(futimens(Pipe().reader, nullptr) == 0 || errno == EINVAL) << strerror(errno);
}

TEST_F(FileCorner, TheNullDeviceIsAFile)
{
	// THEN: it takes everything and gives nothing
	const Fd fd{open("/dev/null", O_RDWR | O_CREAT | O_TRUNC, 0644)};
	ASSERT_GE(fd, 0);
	char data[4];
	EXPECT_EQ(write(fd, "abc", 3), 3);
	EXPECT_EQ(read(fd, data, sizeof(data)), 0);
	struct stat status {};
	EXPECT_EQ(fstat(fd, &status), 0);
	EXPECT_TRUE(S_ISCHR(status.st_mode));
	EXPECT_EQ(stat("/dev/null", &status), 0);
	EXPECT_TRUE(S_ISCHR(status.st_mode));
	EXPECT_EQ(access("/dev/null", R_OK | W_OK), 0);
	EXPECT_ERRNO(access("/dev/null", X_OK), EACCES);
	EXPECT_ERRNO(open("/dev/null", O_RDWR | O_CREAT | O_EXCL, 0644), EEXIST);
}

TEST_F(FileCorner, TwoNamesOfOneFileAreNotRenamed)
{
	// GIVEN: a file with two names
	write_file(path("a"), "x");
	ASSERT_EQ(link(path("a").c_str(), path("b").c_str()), 0);

	// THEN: rename() has nothing to do, and both stay
	EXPECT_EQ(rename(path("a").c_str(), path("b").c_str()), 0);
	EXPECT_EQ(names_in(directory()), (std::vector<std::string> {"a", "b"}));
}

TEST_F(FileCorner, ADirectoryIsReadThroughItsDescriptor)
{
	for (int i = 0; i < 30; i++) {
		write_file(path(std::to_string(i)), "");
	}

	const Fd fd{open(directory().c_str(), O_RDONLY | O_DIRECTORY)};
	EXPECT_EQ(lseek(fd, 0, SEEK_CUR), 0);
	EXPECT_ERRNO(fsync(-1), EBADF);
	EXPECT_EQ(fsync(fd), 0) << strerror(errno);
#ifndef LACKS_POSIX_GETDENTS
	// WHEN: a part of the entries is read
	alignas(max_align_t) char block[600], again[600];
	const ssize_t length = posix_getdents(fd, block, sizeof(block), 0);
	EXPECT_GT(length, 0);
	const off_t middle = lseek(fd, 0, SEEK_CUR);
	const ssize_t second = posix_getdents(fd, block, sizeof(block), 0);

	// THEN: the position leads back to the next one
	EXPECT_EQ(lseek(fd, middle, SEEK_SET), middle);
	EXPECT_EQ(posix_getdents(fd, again, sizeof(again), 0), second);
	EXPECT_EQ(memcmp(block, again, second), 0);
#endif
}

TEST_F(FileCorner, NothingCanBeMadeInADirectoryThatIsGone)
{
	ASSERT_EQ(mkdir(path("gone").c_str(), 0755), 0);
	const Fd fd{open(path("gone").c_str(), O_RDONLY | O_DIRECTORY)};
	ASSERT_EQ(rmdir(path("gone").c_str()), 0);

	if (applies(conformance::limits::removed_directories)) {
		EXPECT_GE(Fd{openat(fd, "file", O_CREAT | O_RDWR, 0644)}, 0);
		return;
	}

	EXPECT_ERRNO(openat(fd, "file", O_CREAT | O_RDWR, 0644), ENOENT);
	EXPECT_ERRNO(mkdirat(fd, "directory", 0755), ENOENT);
	EXPECT_ERRNO(faccessat(fd, "file", F_OK, 0), ENOENT);
	EXPECT_TRUE(names_in(directory()).empty());
}

TEST_F(FileCorner, ADirectoryThatIsGoneIsEmpty)
{
	// GIVEN: a stream of a directory that is removed before the first entry is read
	ASSERT_EQ(mkdir(path("gone").c_str(), 0755), 0);
	DIR *const stream = opendir(path("gone").c_str());
	ASSERT_NE(stream, nullptr);
	ASSERT_EQ(rmdir(path("gone").c_str()), 0);

	// THEN: there is none, or only the directory itself
	int count = 0;

	while (const dirent *entry = readdir(stream)) {
		EXPECT_EQ(entry->d_name[0], '.');
		count++;
	}

	EXPECT_LE(count, 2);
	EXPECT_EQ(closedir(stream), 0);
}

#ifndef LACKS_VERSIONSORT
TEST_F(FileCorner, VersionsortKnowsFractions)
{
	// GIVEN: names in the order that the manual of glibc gives, with letters around them
	const std::vector<std::string> expected {"a000", "a00", "a01", "a010", "a09", "a0", "a1", "a9", "a10", "a10b", "b"};

	for (const std::string &name : expected) {
		write_file(path(name), "");
	}

	dirent **list = nullptr;
	const int count = scandir(directory().c_str(), &list, [](const dirent * entry) { return static_cast<int>(entry->d_name[0] != '.'); },
	versionsort);
	std::vector<std::string> names;

	for (int i = 0; i < count; i++) {
		names.emplace_back(list[i]->d_name);
		free(list[i]);
	}

	free(list);
	EXPECT_EQ(names, expected);
}
#endif

TEST_F(FileCorner, AMappingCanBeReplacedAndCutAnywhere)
{
	const size_t page = sysconf(_SC_PAGESIZE);
	write_file(path("data"), std::string(3 * page, 'f'));
	const Fd fd{open(path("data").c_str(), O_RDWR)};

	// WHEN: new memory takes the place of a page
	char *const memory = static_cast<char *>(mmap(nullptr, 3 * page, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0));
	ASSERT_NE(memory, MAP_FAILED);
	memset(memory, 'x', 3 * page);
	EXPECT_EQ(mmap(memory + page, page, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED, -1, 0), memory + page);
	EXPECT_EQ(memory[page], '\0');
	EXPECT_EQ(memory[2 * page], 'x');

	// WHEN: a page in the middle of a file goes
	char *const file = static_cast<char *>(mmap(nullptr, 3 * page, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0));
	ASSERT_NE(file, MAP_FAILED);
	EXPECT_EQ(munmap(file + page, page), 0);
	EXPECT_EQ(file[0], 'f');
	EXPECT_EQ(file[2 * page], 'f');
#ifndef LACKS_POSIX_MADVISE_ERROR
	EXPECT_EQ(posix_madvise(file + page, page, POSIX_MADV_NORMAL), ENOMEM);
#endif
	EXPECT_ERRNO(mprotect(file + page, page, PROT_READ), ENOMEM);

	// WHEN: a short file takes the place of memory
	write_file(path("short"), "abc");
	const Fd brief{open(path("short").c_str(), O_RDONLY)};
	EXPECT_EQ(mmap(memory + 2 * page, page, PROT_READ, MAP_PRIVATE | MAP_FIXED, brief, 0), memory + 2 * page);
	EXPECT_EQ(std::string(memory + 2 * page, 5), std::string("abc\0\0", 5));

	// THEN: a range over the hole can be given back
	EXPECT_EQ(munmap(file, 3 * page), 0);
	EXPECT_EQ(munmap(memory, 3 * page), 0);
	EXPECT_EQ(munmap(memory, 3 * page), 0);

	// THEN: memory can be out of reach at first
	char *const closed = static_cast<char *>(mmap(nullptr, page, PROT_NONE, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0));
	ASSERT_NE(closed, MAP_FAILED);
	EXPECT_EQ(mprotect(closed, page, PROT_READ | PROT_WRITE), 0);
	closed[0] = 'x';
	EXPECT_EQ(mprotect(closed, 0, PROT_READ), 0);
	EXPECT_EQ(munmap(closed, page), 0);
	EXPECT_ERRNO(shm_open("", O_RDWR, 0), {EINVAL, ENOENT, EISDIR});
	EXPECT_ERRNO(shm_open("/a/b", O_RDWR, 0), {EINVAL, ENOENT});
	EXPECT_ERRNO(shm_unlink("/a/b"), {EINVAL, ENOENT});
}

TEST_F(FileCorner, LargeMemoryCanBeLocked)
{
	// GIVEN: more than a process may lock without asking for it
	const size_t size = 8 << 20;
	void *const memory = mmap(nullptr, size, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
	ASSERT_NE(memory, MAP_FAILED);

	// THEN: that works, or it is an error
	if (mlock(memory, size) == -1) {
		EXPECT_TRUE(errno == ENOMEM || errno == EPERM || errno == EAGAIN) << strerror(errno);

	} else {
		EXPECT_EQ(munlock(memory, size), 0);
	}

	EXPECT_EQ(munmap(memory, size), 0);
}

TEST(AccountCorner, EachGroupIsFoundByItsName)
{
	std::vector<gid_t> groups(1000);
	const int count = getgroups(static_cast<int>(groups.size()), groups.data());
	ASSERT_GE(count, 0);
	groups.resize(count);

	for (gid_t number : groups) {
		const group *const entry = getgrgid(number);
		const std::string name = entry ? entry->gr_name : "";

		// THEN: a group that has a name can be found by it. Several systems have two groups with one name
		if (!name.empty()) {
			EXPECT_NE(getgrnam(name.c_str()), nullptr) << name;
		}
	}
}

/** Prints a variable of an environment in which there is nothing else. */
CHILD(print_only_variable)
{
	const char *const value = getenv("ONLY");
	printf("%s", value ? value : "unset");
	return 0;
}

TEST_F(FileCorner, AnEnvironmentCanBeReplaced)
{
	// GIVEN: an environment that the program makes itself
	char **const saved = environ;
	char only[] = "ONLY=one";
	char *own[] {only, nullptr};
	environ = own;

	// THEN: all functions use it
	EXPECT_STREQ(getenv("ONLY"), "one");
	EXPECT_EQ(getenv("PATH"), nullptr);
	EXPECT_EQ(setenv("MORE", "two", 1), 0);
	EXPECT_STREQ(getenv("MORE"), "two");
	EXPECT_EQ(unsetenv("ONLY"), 0);
	EXPECT_EQ(getenv("ONLY"), nullptr);
	char *none[] {nullptr};
	environ = none;
	EXPECT_EQ(getenv("MORE"), nullptr);
	EXPECT_EQ(setenv("MORE", "three", 1), 0);
	EXPECT_STREQ(getenv("MORE"), "three");
#ifndef LACKS_NULL_ENVIRON
	environ = nullptr;
	EXPECT_EQ(getenv("MORE"), nullptr);
	EXPECT_EQ(setenv("MORE", "four", 1), 0);
	EXPECT_STREQ(getenv("MORE"), "four");
#endif
	environ = saved;
	EXPECT_EQ(getenv("MORE"), nullptr);

	// THEN: a child can start with almost nothing
	posix_spawn_file_actions_t actions;
	ASSERT_EQ(posix_spawn_file_actions_init(&actions), 0);
	ASSERT_EQ(posix_spawn_file_actions_addopen(&actions, STDOUT_FILENO, path("output").c_str(), O_CREAT | O_WRONLY, 0644), 0);
	EXPECT_EQ(status_of_child(spawn("print_only_variable", {}, &actions, own)), 0);
	EXPECT_EQ(posix_spawn_file_actions_destroy(&actions), 0);
	EXPECT_EQ(read_file(path("output")), "one");
}

TEST_F(FileCorner, ThePathHasColonsBetweenItsDirectories)
{
	// GIVEN: PATH as main.cpp of PX4 makes it: the directory of the program in front of what was there
	const std::string &program = conformance::program();
	const std::string own_directory = program.substr(0, program.rfind('/')), base = program.substr(program.rfind('/') + 1);
	const char *const saved = getenv("PATH");
	const std::string old = saved ? saved : "";
	std::string name = base, child = "--child", function = "print_only_variable";
	char *argv[] {name.data(), child.data(), function.data(), nullptr};

	for (const std::string &value : {own_directory + ":" + old, "/nowhere:" + own_directory, directory() + "::" + own_directory + ":/nowhere"}) {
		EXPECT_EQ(setenv("PATH", value.c_str(), 1), 0);
		EXPECT_STREQ(getenv("PATH"), value.c_str());
		pid_t pid = -1;
		posix_spawn_file_actions_t actions;
		ASSERT_EQ(posix_spawn_file_actions_init(&actions), 0);
		ASSERT_EQ(posix_spawn_file_actions_addopen(&actions, STDOUT_FILENO, "/dev/null", O_WRONLY, 0), 0);
		EXPECT_EQ(posix_spawnp(&pid, name.c_str(), &actions, nullptr, argv, environ), 0) << value;
		EXPECT_EQ(posix_spawn_file_actions_destroy(&actions), 0);

		if (pid != -1) {
			EXPECT_EQ(status_of_child(pid), 0);
		}
	}

	EXPECT_EQ(setenv("PATH", old.c_str(), 1), 0);
}

/** Says where it is. */
CHILD(print_directory)
{
	char text[PATH_MAX];
	printf("%s", getcwd(text, sizeof(text)) ? text : "?");
	return 0;
}

TEST_F(FileCorner, AChildCanStartInAnotherDirectory)
{
	ASSERT_EQ(mkdir(path("start").c_str(), 0755), 0);
	write_file(path("start/input"), "x");
	posix_spawn_file_actions_t actions;
	ASSERT_EQ(posix_spawn_file_actions_init(&actions), 0);
	// WHEN: the directory changes before a file is opened by a relative name
	EXPECT_EQ(posix_spawn_file_actions_addchdir(&actions, path("start").c_str()), 0);
	EXPECT_EQ(posix_spawn_file_actions_addopen(&actions, STDIN_FILENO, "input", O_RDONLY, 0), 0);
	EXPECT_EQ(posix_spawn_file_actions_addopen(&actions, STDOUT_FILENO, "output", O_CREAT | O_WRONLY, 0644), 0);
	EXPECT_EQ(status_of_child(spawn("print_directory", {}, &actions)), 0);
	const std::unique_ptr<char, decltype(&free)> expected(realpath(path("start").c_str(), nullptr), free);
	EXPECT_EQ(read_file(path("start/output")), expected.get());

	// THEN: a directory that does not exist is an error
	EXPECT_EQ(posix_spawn_file_actions_addchdir(&actions, "missing"), 0);
	pid_t pid;
	std::string name = conformance::program();
	char *argv[] {name.data(), nullptr};
	EXPECT_EQ(posix_spawn(&pid, name.c_str(), &actions, nullptr, argv, environ), ENOENT);
	EXPECT_EQ(posix_spawn_file_actions_destroy(&actions), 0);

	// WHEN: a descriptor gives the directory, after another one
	ASSERT_EQ(posix_spawn_file_actions_init(&actions), 0);
	const Fd start{open(path("start").c_str(), O_RDONLY | O_DIRECTORY)};
	EXPECT_EQ(posix_spawn_file_actions_addchdir(&actions, "/"), 0);
	EXPECT_EQ(posix_spawn_file_actions_addfchdir(&actions, start), 0);
	EXPECT_EQ(posix_spawn_file_actions_addopen(&actions, STDOUT_FILENO, "second", O_CREAT | O_WRONLY, 0644), 0);
	EXPECT_EQ(status_of_child(spawn("print_directory", {}, &actions)), 0);
	EXPECT_EQ(read_file(path("start/second")), expected.get());
	EXPECT_EQ(posix_spawn_file_actions_destroy(&actions), 0);

	// THEN: a file that cannot be opened is an error
	ASSERT_EQ(posix_spawn_file_actions_init(&actions), 0);
	EXPECT_EQ(posix_spawn_file_actions_addopen(&actions, STDIN_FILENO, path("missing").c_str(), O_RDONLY, 0), 0);
	std::string first = conformance::program();
	char *only[] {first.data(), nullptr};
	EXPECT_EQ(posix_spawn(nullptr, first.c_str(), &actions, nullptr, only, environ), ENOENT);
	EXPECT_EQ(posix_spawn(nullptr, "", nullptr, nullptr, only, environ), ENOENT);
	EXPECT_EQ(posix_spawn_file_actions_destroy(&actions), 0);

	// THEN: a descriptor that is not open cannot be duplicated
	ASSERT_EQ(posix_spawn_file_actions_init(&actions), 0);
	EXPECT_EQ(posix_spawn_file_actions_adddup2(&actions, 200, 1), 0);
	std::string program = conformance::program();
	char *arguments[] {program.data(), nullptr};
	pid_t child;
	EXPECT_EQ(posix_spawn(&child, program.c_str(), &actions, nullptr, arguments, environ), EBADF);
	EXPECT_EQ(posix_spawn_file_actions_destroy(&actions), 0);
}

TEST_F(FileCorner, TemporaryNamesNeedTheirPattern)
{
	std::string wrong = path("name"), right = path("nameXXXXXX");
#ifndef LACKS_MKSTEMP_EINVAL
	EXPECT_ERRNO(mkstemp(wrong.data()), EINVAL);
	EXPECT_NULL_ERRNO(mkdtemp(wrong.data()), EINVAL);
#endif
	std::string missing = path("missing/XXXXXX");
	EXPECT_ERRNO(mkstemp(missing.data()), ENOENT);
	missing = path("missing/XXXXXX");
	EXPECT_NULL_ERRNO(mkdtemp(missing.data()), ENOENT);
	const Fd fd{mkstemp(right.data())};
	EXPECT_GE(fd, 0);
	EXPECT_EQ(names_in(directory()).size(), 1u);
}

TEST(LibcCorner, LongOptionsCanBeShort)
{
	// GIVEN: options with a common beginning
	int flag = 0;
	const option options[] {{"verbose", no_argument, &flag, 7}, {"version", no_argument, nullptr, 'V'}, {"file", required_argument, nullptr, 'f'},
		{"level", optional_argument, nullptr, 'l'}, {nullptr, 0, nullptr, 0}
	};
	char texts[][20] {"program", "--verb", "--fi=name", "--level", "--level=3", "--file", "other", "--ver", "--version=1", "--unknown", "--file"};
	std::vector<char *> argv;

	for (char *text : texts) {
		argv.push_back(text);
	}

	argv.push_back(nullptr);
	const int argc = static_cast<int>(argv.size()) - 1;
	optind = 1;
	opterr = 0;
	int index = -1;

	// THEN: as much of a name is enough as makes it clear
	EXPECT_EQ(getopt_long(argc, argv.data(), "f:", options, &index), 0);
	EXPECT_EQ(flag, 7);
	EXPECT_EQ(index, 0);
	EXPECT_EQ(getopt_long(argc, argv.data(), "f:", options, &index), 'f');
	EXPECT_STREQ(optarg, "name");
	EXPECT_EQ(getopt_long(argc, argv.data(), "f:", options, nullptr), 'l');
	EXPECT_EQ(optarg, nullptr);
	EXPECT_EQ(getopt_long(argc, argv.data(), "f:", options, nullptr), 'l');
	EXPECT_STREQ(optarg, "3");
	EXPECT_EQ(getopt_long(argc, argv.data(), "f:", options, nullptr), 'f');
	EXPECT_STREQ(optarg, "other");

	// THEN: less than that, an argument too many, an unknown name and one without its argument are errors
	for (int i = 0; i < 4; i++) {
		EXPECT_EQ(getopt_long(argc, argv.data(), "f:", options, nullptr), '?') << i;
	}

	EXPECT_EQ(getopt_long(argc, argv.data(), "f:", options, nullptr), -1);
	EXPECT_EQ(optind, argc);
	optind = 1;
	opterr = 1;
}

TEST(LibcCorner, LongOptionsCanHaveOneDash)
{
	const option options[] {{"file", required_argument, nullptr, 'f'}, {"x", no_argument, nullptr, 'x'}, {nullptr, 0, nullptr, 0}};
	char texts[][20] {"program", "-file", "name", "-x", "-ab", "--file=other"};
	std::vector<char *> argv;

	for (char *text : texts) {
		argv.push_back(text);
	}

	argv.push_back(nullptr);
	optind = 1;
	const auto next = [&argv, &options] { return getopt_long_only(static_cast<int>(argv.size()) - 1, argv.data(), "ab", options, nullptr); };

	// THEN: what is no long name is a group of letters
	EXPECT_EQ(next(), 'f');
	EXPECT_STREQ(optarg, "name");
	EXPECT_EQ(next(), 'x');
	EXPECT_EQ(next(), 'a');
	EXPECT_EQ(next(), 'b');
	EXPECT_EQ(next(), 'f');
	EXPECT_STREQ(optarg, "other");
	EXPECT_EQ(next(), -1);
	optind = 1;
}

TEST_F(FileCorner, NamesCanBeAskedForInSeveralWays)
{
	// THEN: getcwd() and realpath() take as much memory as they need
	const std::unique_ptr<char, decltype(&free)> own(getcwd(nullptr, 0), free);
	char text[PATH_MAX];
	ASSERT_NE(getcwd(text, sizeof(text)), nullptr);
	EXPECT_STREQ(own.get(), text);
	EXPECT_STREQ(realpath("/dev/null", text), "/dev/null");
	EXPECT_NULL_ERRNO(getcwd(text, 0), EINVAL);
	EXPECT_NULL_ERRNO(getcwd(text, 2), ERANGE);
	EXPECT_STREQ(ctermid(nullptr), "/dev/tty");
	EXPECT_STREQ(ctermid(text), "/dev/tty");
}

TEST_F(FileCorner, StreamsHaveLessCommonWays)
{
	write_file(path("file"), "abc");

	// THEN: a stream can write at the end of a file whose descriptor is anywhere
	const Fd fd{open(path("file").c_str(), O_RDWR)};
	FILE *stream = fdopen(dup(fd), "a");
	ASSERT_NE(stream, nullptr);
	EXPECT_GE(fputs("def", stream), 0);
	EXPECT_EQ(fclose(stream), 0);
	EXPECT_EQ(read_file(path("file")), "abcdef");

	// THEN: only its mode can change
	stream = fopen(path("file").c_str(), "r+");
	ASSERT_NE(stream, nullptr);
	ASSERT_EQ(freopen(nullptr, "r", stream), stream);
	EXPECT_EQ(fgetc(stream), 'a');

	// THEN: nothing can be pushed back for the end, and only so much for the rest
	EXPECT_EQ(ungetc(EOF, stream), EOF);
	int count = 0;

	while (count < 100000 && ungetc('x', stream) == 'x') { count++; }

	EXPECT_GE(count, 1);
	fclose(stream); // the position is in front of the beginning, and POSIX leaves open what that means
	EXPECT_NULL_ERRNO(fmemopen(nullptr, 10, "?"), EINVAL);
	volatile size_t half = SIZE_MAX / 2;
	EXPECT_NULL_ERRNO(fmemopen(nullptr, half, "w+"), ENOMEM);
}

TEST_F(FileCorner, AWriteThatFailsInTheMiddleIsNoticed)
{
	// GIVEN: a stream with some text in its buffer, whose descriptor is gone
	FILE *const stream = fopen(path("file").c_str(), "w");
	ASSERT_NE(stream, nullptr);
	EXPECT_GE(fputs("text", stream), 0);
	EXPECT_EQ(close(fileno(stream)), 0);

	// THEN: more than the buffer takes cannot be written
	const std::string much(100000, 'x');
	EXPECT_LT(fwrite(much.data(), 1, much.size(), stream), much.size());
	EXPECT_NE(ferror(stream), 0);
	fclose(stream);
}

int scan_with_list(const char *format, ...)
{
	va_list arguments;
	va_start(arguments, format);
	const int count = vscanf(format, arguments);
	va_end(arguments);
	return count;
}

/** Reads its input in several ways. */
CHILD(read_input)
{
	int first = 0, second = 0;
	const bool is_scanned = scanf("%d", &first) == 1 && scan_with_list("%d", &second) == 1 && first == 12 && second == 34;
	flockfile(stdin);
	const bool is_read = getchar_unlocked() == ' ' && getc_unlocked(stdin) == 'x' && getchar() == 'y';
	funlockfile(stdin);
	return is_scanned && is_read && getchar() == EOF ? 0 : 1;
}

TEST_F(FileCorner, TheInputCanBeReadInSeveralWays)
{
	posix_spawn_file_actions_t actions;
	ASSERT_EQ(posix_spawn_file_actions_init(&actions), 0);
	write_file(path("input"), "12 34 xy");
	ASSERT_EQ(posix_spawn_file_actions_addopen(&actions, STDIN_FILENO, path("input").c_str(), O_RDONLY, 0), 0);
	EXPECT_EQ(status_of_child(spawn("read_input", {}, &actions)), 0);
	EXPECT_EQ(posix_spawn_file_actions_destroy(&actions), 0);
}

/** Asks a question without the end of a line and says what of it is in the output when it reads the answer. */
CHILD(ask)
{
	setvbuf(stdout, nullptr, _IOLBF, 0);
	setvbuf(stdin, nullptr, _IONBF, 0);
	printf("question? ");
	fgetc(stdin);
	return static_cast<int>(size_of(args.at(0)));
}

TEST_F(FileCorner, AQuestionIsThereBeforeTheAnswer)
{
	posix_spawn_file_actions_t actions;
	ASSERT_EQ(posix_spawn_file_actions_init(&actions), 0);
	write_file(path("input"), "yes");
	ASSERT_EQ(posix_spawn_file_actions_addopen(&actions, STDIN_FILENO, path("input").c_str(), O_RDONLY, 0), 0);
	ASSERT_EQ(posix_spawn_file_actions_addopen(&actions, STDOUT_FILENO, path("output").c_str(), O_CREAT | O_WRONLY, 0644), 0);
	EXPECT_EQ(conformance::exit_code(status_of_child(spawn("ask", {path("output")}, &actions))), 10);
	EXPECT_EQ(posix_spawn_file_actions_destroy(&actions), 0);
}

TEST(LibcCorner, ScanningHasLessCommonForms)
{
	intmax_t number = 0;
	float real = 7;
	wchar_t wide[10] {};
	EXPECT_EQ(sscanf("-12345678901", "%jd", &number), 1);
	EXPECT_EQ(number, -12345678901);
	EXPECT_EQ(sscanf("ifx", "%f", &real), 0);
	EXPECT_EQ(sscanf("nap", "%f", &real), 0);
	std::string format = "%S"; // compilers warn about the forms of the option XSI
	EXPECT_EQ(sscanf("two words", format.c_str(), wide), 1);
	EXPECT_EQ(std::wstring(wide), L"two");
	format = "%C";
	EXPECT_EQ(sscanf("word", format.c_str(), wide), 1);
	EXPECT_EQ(wide[0], L'w');
}

TEST(LibcCorner, AddressesHaveNames)
{
#ifndef LACKS_DLADDR
	// THEN: an address in this program belongs to its file, one of the stack to none
	Dl_info information {};
	EXPECT_NE(dladdr(reinterpret_cast<const void *>(&result_of), &information), 0);
	ASSERT_NE(information.dli_fname, nullptr);
	EXPECT_NE(information.dli_fbase, nullptr);
	int local = 0;
	EXPECT_EQ(dladdr(&local, &information), 0);
#endif

	// THEN: what is not a library is an error with a text, which is given once
	for (const char *name : {"./conformance-no-such-library", "conformance-no-such-library", "./missing/../library"}) {
		EXPECT_EQ(dlopen(name, RTLD_NOW), nullptr) << name;
		EXPECT_NE(dlerror(), nullptr);
		EXPECT_EQ(dlerror(), nullptr);
	}

	void *const self = dlopen(nullptr, RTLD_NOW);
	ASSERT_NE(self, nullptr);
	EXPECT_EQ(dlsym(self, "conformance_no_such_symbol"), nullptr);
	EXPECT_NE(dlerror(), nullptr);
	EXPECT_EQ(dlclose(self), 0);
}

TEST(LibcCorner, NumberedArgumentsCanHaveEveryType)
{
	char text[200];
	const std::string format = "%3$*1$d|%3$-*1$d|%2$s|%4$.*1$f|%%|%5$lld|%6$zu|%7$c|%8$.2Lf|%2$.2s";
	snprintf(text, sizeof(text), format.c_str(), 4, "two", 7, 1.5, -5LL, size_t(9), 'c', 2.25L);
	EXPECT_STREQ(text, "   7|7   |two|1.5000|%|-5|9|c|2.25|tw");
	const std::string more = "%%%1$d end";
	EXPECT_EQ(snprintf(text, sizeof(text), more.c_str(), 5), 6);
	EXPECT_STREQ(text, "%5 end");
	int first = 0, second = 0;
	const std::string scan = "%2$d %1$d";
	EXPECT_EQ(sscanf("5 6", scan.c_str(), &first, &second), 2);
	EXPECT_EQ(first, 6);
	EXPECT_EQ(second, 5);
}

TEST(LibcCorner, TheMachineAnswersQuestions)
{
	const double memory = static_cast<double>(sysconf(_SC_PHYS_PAGES)) * static_cast<double>(sysconf(_SC_PAGESIZE));
	EXPECT_GT(memory, 256e6);
#ifdef _SC_AVPHYS_PAGES
	const double available = static_cast<double>(sysconf(_SC_AVPHYS_PAGES)) * static_cast<double>(sysconf(_SC_PAGESIZE));
	EXPECT_GT(available, 0);
	EXPECT_LE(available, memory);
#endif
}

TEST(LibcCorner, AlignedMemoryIsLikeAnyOther)
{
	std::vector<void *> blocks;

	for (size_t alignment = sizeof(void *); alignment <= size_t(1) << 20; alignment *= 2) {
		for (size_t size : {size_t(0), size_t(1), alignment, 3 * alignment + 5}) {
#ifdef LACKS_EMPTY_BLOCKS

			if (size == 0) { continue; }

#endif
			void *memory = nullptr;
			ASSERT_EQ(posix_memalign(&memory, alignment, size), 0) << alignment << ' ' << size;
			EXPECT_EQ(reinterpret_cast<uintptr_t>(memory) % alignment, 0u);
			memset(memory, 'x', size);
			blocks.push_back(memory);
		}
	}

	// THEN: realloc() keeps the content, and any thread can give it back
	char *larger = static_cast<char *>(realloc(blocks.back(), size_t(4) << 20));
	ASSERT_NE(larger, nullptr);
	EXPECT_EQ(larger[0], 'x');
	EXPECT_EQ(larger[(size_t(3) << 20) + 4], 'x');
	blocks.back() = realloc(larger, 10);
	EXPECT_EQ(static_cast<char *>(blocks.back())[9], 'x');
	std::thread([&blocks] { std::for_each(blocks.begin(), blocks.end(), [](void *memory) { free(memory); }); }).join();
	free(nullptr);

	// THEN: a block that cannot grow stays as it is
	void *block = nullptr;
	ASSERT_EQ(posix_memalign(&block, 256, 256), 0);
	char *const small = static_cast<char *>(block);
	small[255] = 'y';
	volatile size_t much = SIZE_MAX / 2;
	EXPECT_NULL_ERRNO(realloc(small, much), ENOMEM);
	EXPECT_EQ(small[255], 'y');
	free(small);
	EXPECT_NULL_ERRNO(aligned_alloc(256, much / 256 * 256), {ENOMEM, EINVAL}); // it may refuse the alignment
}

/** Prints only when it has ended. */
CHILD(print_at_the_end)
{
	return atexit([] { printf("last words"); });
}

TEST_F(FileCorner, AFunctionForTheEndCanPrint)
{
	posix_spawn_file_actions_t actions;
	ASSERT_EQ(posix_spawn_file_actions_init(&actions), 0);
	ASSERT_EQ(posix_spawn_file_actions_addopen(&actions, STDOUT_FILENO, path("output").c_str(), O_CREAT | O_WRONLY, 0644), 0);
	EXPECT_EQ(status_of_child(spawn("print_at_the_end", {}, &actions)), 0);
	EXPECT_EQ(posix_spawn_file_actions_destroy(&actions), 0);
	EXPECT_EQ(read_file(path("output")), "last words");
}

TEST(LibcCorner, MemoryNeedsAPowerOfTwo)
{
	void *memory = nullptr;
	EXPECT_EQ(posix_memalign(&memory, 3, 10), EINVAL);
	EXPECT_EQ(posix_memalign(&memory, 24, 10), EINVAL);
	volatile size_t half = SIZE_MAX / 2 + 1;
	EXPECT_EQ(posix_memalign(&memory, 64, half), ENOMEM);

	for (size_t size : {1, 100, 5000, 100000, 3000000}) {
		for (size_t alignment : {16, 32, 64}) {
			EXPECT_EQ(posix_memalign(&memory, alignment, size), 0);
			EXPECT_EQ(reinterpret_cast<uintptr_t>(memory) % alignment, 0u);
			memset(memory, 1, size);
			free(memory);
		}
	}
}
