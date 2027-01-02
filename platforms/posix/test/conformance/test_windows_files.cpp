/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file test_windows_files.cpp
 *
 * What only Windows has: names and accounts of its own, streams of its C runtime, and files that others do not share. The
 * tests of the other files know POSIX alone.
 */

#include "files.h"
#include "known_limits.h"
#include "processes.h"

#include <dlfcn.h>
#include <fnmatch.h>
#include <grp.h>
#include <io.h>
#include <libgen.h>
#include <limits.h>
#include <poll.h>
#include <pthread.h>
#include <signal.h>
#include <stdlib.h>
#include <sys/mman.h>
#include <sys/socket.h>
#include <sys/statvfs.h>

#include <filesystem>
#include <map>
#include <thread>

#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <sddl.h>
#include <winioctl.h>

using conformance::exists;
using conformance::Fd;
using conformance::names_in;
using conformance::read_file;
using conformance::status_of_child;
using conformance::Stopwatch;
using conformance::write_file;

using Windows = conformance::TempDirectory;

namespace
{

std::wstring wide(const std::string &text) { return std::filesystem::u8path(text).wstring(); }

/** Another program that has a file open. */
class Holder
{
public:
	Holder(const std::string &path, DWORD share)
	{
		// A virus scanner can have the new file open for a moment itself
		for (int i = 0; i < 100 && _handle == INVALID_HANDLE_VALUE; i++) {
			_handle = CreateFileW(wide(path).c_str(), GENERIC_READ, share, nullptr, OPEN_EXISTING, 0, nullptr);

			if (_handle == INVALID_HANDLE_VALUE) {
				Sleep(10);
			}
		}

		EXPECT_NE(_handle, INVALID_HANDLE_VALUE);
	}

	~Holder() { release(); }

	void release()
	{
		if (_handle != INVALID_HANDLE_VALUE) {
			CloseHandle(_handle);
			_handle = INVALID_HANDLE_VALUE;
		}
	}

private:
	HANDLE _handle{INVALID_HANDLE_VALUE};
};

/** The number of characters as Windows counts them. */
size_t length(const std::string &path) { return wide(path).size(); }

/**
 * Puts this program into another place, so that it can be removed after its end. With Wine that has to be a copy, because a
 * link to a program that runs stays there. Windows on Arm does not let go of a new program for x64 at once, so there it is a link.
 */
void install(const std::string &name)
{
	if (conformance::wine_version() != 0 || link(conformance::program().c_str(), name.c_str()) != 0) { // or on another volume
		write_file(name, read_file(conformance::program()));
	}
}

/** Starts a file and waits for the end. This program gets arguments that let it end with 0. Returns the error number. */
int start(const std::string &name, const std::vector<std::string> &arguments = {"--child", "end_with_code", "0"},
	  const posix_spawn_file_actions_t *actions = nullptr)
{
	std::vector<std::string> all{name};
	all.insert(all.end(), arguments.begin(), arguments.end());
	std::vector<char *> argv;

	for (std::string &argument : all) {
		argv.push_back(argument.data());
	}

	argv.push_back(nullptr);
	pid_t pid = -1;
	const int error = posix_spawn(&pid, name.c_str(), actions, nullptr, argv.data(), environ);
	EXPECT_EQ(error == 0 ? status_of_child(pid) : 0, 0) << name;
	return error;
}

} // namespace

TEST_F(Windows, NamesHaveTheFormOfWindowsToo)
{
	write_file(path("file"), "x");
	std::string name = path("file");
	std::replace(name.begin(), name.end(), '/', '\\');
	EXPECT_TRUE(exists(name));
	EXPECT_TRUE(exists("\\\\?\\" + name));

	// THEN: a drive has a root directory, and nothing is above it
	const std::string drive = name.substr(0, 2);
	EXPECT_TRUE(exists(drive));
	EXPECT_TRUE(exists(drive + "/.."));
	EXPECT_ERRNO(mkdir(drive.c_str(), 0755), EEXIST);
	EXPECT_ERRNO(mkdir((drive + "/").c_str(), 0755), EEXIST);

	// THEN: names that mean a device in other programs are files like any other
	for (const char *device : {"nul", "com1", "aux.txt", "dot.", "blank "}) {
		write_file(path(device), device);
		EXPECT_EQ(read_file(path(device)), device);
		EXPECT_EQ(unlink(path(device).c_str()), 0);
	}

	EXPECT_EQ(names_in(directory()), std::vector<std::string> {"file"});

	// THEN: what is not UTF-8 cannot be a name
	EXPECT_ERRNO(open(path("\xff\xfe").c_str(), O_CREAT | O_RDWR, 0644), EILSEQ);
	EXPECT_ERRNO(access(path("\xff\xfe").c_str(), F_OK), ENOENT);

	// THEN: such a path has parts too
	char first[] = "C:\\directory\\file", second[] = "C:\\directory\\file";
	EXPECT_STREQ(basename(first), "file");
	EXPECT_STREQ(dirname(second), "C:\\directory");

	// THEN: a link leads to the place that it is told, or it is not made
	EXPECT_ERRNO(symlink("/missing/../file", path("link").c_str()), ENOENT);
	EXPECT_ERRNO(symlink("/a?b", path("link").c_str()), ENOENT);
	EXPECT_ERRNO(symlink("\xff", path("link").c_str()), EILSEQ);
	EXPECT_EQ(names_in(directory()), std::vector<std::string> {"file"});

	// THEN: a link can lead to another computer
	if (symlink("//localhost/missing/directory", path("link").c_str()) == 0) {
		char target[100] {};
		EXPECT_EQ(readlink(path("link").c_str(), target, sizeof(target)), 29);
		EXPECT_STREQ(target, "//localhost/missing/directory");
	}
}

TEST_F(Windows, ABackslashDoesNotLeadOutOfADirectory)
{
	// GIVEN: a program that looks for "/../" in the paths that it gets from outside, as PX4 does for files over MAVLink
	EXPECT_EQ(mkdir(path("in").c_str(), 0755), 0);
	EXPECT_EQ(mkdir(path("in/directory").c_str(), 0755), 0);
	write_file(path("secret"), "x");
	char before[PATH_MAX];
	ASSERT_NE(getcwd(before, sizeof(before)), nullptr);
	ASSERT_EQ(chdir(path("in").c_str()), 0);

	for (const std::string &start : {std::string(), std::string("./"), std::string("/tmp/"), path("in/")}) {
		for (const char *inside : {"..\\secret", "directory\\file", "directory/..\\..\\secret", "\\file", "directory\\"}) {
			const std::string name = start + inside;
			SCOPED_TRACE(name);

			// WHEN: a path of POSIX has a backslash. THEN: it is part of a name, and Windows has no files with it
			EXPECT_ERRNO(open(name.c_str(), O_RDONLY), ENOENT);
			EXPECT_ERRNO(open(name.c_str(), O_CREAT | O_WRONLY, 0644), EILSEQ);
			EXPECT_ERRNO(mkdir(name.c_str(), 0755), EILSEQ);
			EXPECT_ERRNO(unlink(name.c_str()), ENOENT);
			EXPECT_ERRNO(rename("directory", name.c_str()), EILSEQ);
			EXPECT_EQ(opendir(name.c_str()), nullptr);
		}
	}

	// THEN: a link does not get such a target either
	EXPECT_ERRNO(symlink("..\\secret", "link"), EILSEQ);
	EXPECT_EQ(chdir(before), 0);
	EXPECT_EQ(names_in(path("in")), std::vector<std::string> {"directory"});
	EXPECT_EQ(names_in(path("in/directory")), std::vector<std::string>());
	EXPECT_EQ(read_file(path("secret")), "x");
}

TEST_F(Windows, DevicesHaveNamesToo)
{
	// THEN: the console is a device, and a serial port that is not there is none
	struct stat status {};
	EXPECT_EQ(access("/dev/tty", R_OK | W_OK), 0);
	EXPECT_ERRNO(access("/dev/tty", X_OK), EACCES);
	EXPECT_EQ(stat("/dev/tty", &status), 0);
	EXPECT_TRUE(S_ISCHR(status.st_mode));
	const Fd console{open("/dev/tty", O_RDWR)};
	EXPECT_TRUE(console == -1 || (fstat(console, &status) == 0 && S_ISCHR(status.st_mode)));
	EXPECT_ERRNO(open("COM255", O_RDWR), {ENOENT, ENXIO, ENODEV});

	// THEN: the null device has no mode to change
	EXPECT_ERRNO(chmod("/dev/null", 0644), {EPERM, EINVAL});
	struct statvfs volume;
	EXPECT_ERRNO(fstatvfs(conformance::Pipe().reader, &volume), EINVAL);
}

TEST_F(Windows, AProgramCanStartInADirectoryWithThePrefix)
{
	// GIVEN: the working directory in the form that has no limits
	wchar_t before[PATH_MAX];
	GetCurrentDirectoryW(PATH_MAX, before);
	const std::wstring name = L"\\\\?\\" + wide(directory());
	std::wstring there(name);
	std::replace(there.begin(), there.end(), L'/', L'\\');

	if (!SetCurrentDirectoryW(there.c_str())) {
		GTEST_SKIP() << "this version of Windows does not do that";
	}

	// THEN: it is the same directory
	char now[PATH_MAX];
	EXPECT_NE(getcwd(now, sizeof(now)), nullptr);
	EXPECT_EQ(now, directory());
	write_file("file", "x");
	EXPECT_TRUE(exists(path("file")));
	EXPECT_EQ(chdir(".."), 0);
	EXPECT_TRUE(SetCurrentDirectoryW(before));
}

TEST_F(Windows, TheTemporaryDirectoryBelongsToTheUser)
{
	// WHEN: the variables point somewhere else
	EXPECT_EQ(setenv("TMP", "C:/Windows", 1), 0);
	EXPECT_EQ(setenv("TEMP", "C:/Windows", 1), 0);
	char real[PATH_MAX];
	ASSERT_NE(realpath("/tmp", real), nullptr);

	// THEN: /tmp is the directory in the profile
	EXPECT_NE(std::string(real).find("/AppData/Local/Temp"), std::string::npos) << real;
}

TEST_F(Windows, AFileThatIsBusyForAMomentCanBeUsed)
{
	// GIVEN: a virus scanner that opens a new file and does not share it
	write_file(path("file"), "x");
	Holder scanner(path("file"), 0);
	std::thread end([&scanner] { Sleep(200); scanner.release(); });

	// THEN: open() waits for the end of that, and what needs no access does not
	EXPECT_EQ(conformance::size_of(path("file")), 1);
	EXPECT_EQ(access(path("file").c_str(), R_OK | W_OK), 0);
	EXPECT_GE(Fd{open(path("file").c_str(), O_RDWR)}, 0);
	end.join();

	// THEN: so do rename() and unlink()
	Holder second(path("file"), FILE_SHARE_READ);
	std::thread second_end([&second] { Sleep(100); second.release(); });
	EXPECT_EQ(rename(path("file").c_str(), path("other").c_str()), 0);
	second_end.join();
	Holder third(path("other"), FILE_SHARE_READ);
	std::thread third_end([&third] { Sleep(100); third.release(); });
	EXPECT_EQ(unlink(path("other").c_str()), 0);
	third_end.join();
}

TEST_F(Windows, AFileThatStaysBusyIsAnError)
{
	write_file(path("file"), "x");
	Holder other(path("file"), 0);
	const Stopwatch time;
	EXPECT_ERRNO(open(path("file").c_str(), O_RDWR), EBUSY); // reading is possible with the right to make backups
	EXPECT_LT(time.seconds(), 10);
}

TEST_F(Windows, AFileInUseIsNotReplaced)
{
	// GIVEN: a program that lets others read and write its file, but not delete it
	write_file(path("old"), "old");
	write_file(path("new"), "new");
	Holder other(path("old"), FILE_SHARE_READ | FILE_SHARE_WRITE);

	// THEN: both files stay as they are
	EXPECT_ERRNO(rename(path("new").c_str(), path("old").c_str()), {EBUSY, EACCES});
	EXPECT_EQ(names_in(directory()), (std::vector<std::string> {"new", "old"}));
	EXPECT_EQ(read_file(path("old")), "old");
	other.release();
	EXPECT_EQ(rename(path("new").c_str(), path("old").c_str()), 0);
	EXPECT_EQ(read_file(path("old")), "new");
}

TEST_F(Windows, ADirectoryInUseStaysWhereItIs)
{
	// GIVEN: an open file in a directory. Windows does not move that, and Wine does
	ASSERT_EQ(mkdir(path("from").c_str(), 0755), 0);
	ASSERT_EQ(mkdir(path("to").c_str(), 0755), 0);
	write_file(path("from/file"), "x");
	Holder other(path("from/file"), FILE_SHARE_READ | FILE_SHARE_WRITE | FILE_SHARE_DELETE);

	// THEN: it works, or both directories are there as before
	if (rename(path("from").c_str(), path("to").c_str()) == -1) {
		EXPECT_EQ(errno, EBUSY);
		EXPECT_EQ(names_in(directory()), (std::vector<std::string> {"from", "to"}));
		EXPECT_EQ(names_in(path("to")).size(), 0u);
		other.release();
		EXPECT_EQ(rename(path("from").c_str(), path("to").c_str()), 0);
	}

	EXPECT_EQ(names_in(directory()), std::vector<std::string> {"to"});
}

TEST_F(Windows, ALockOfAnotherProgramIsAnError)
{
	// GIVEN: a program that has locked a part of a file in the way of Windows
	write_file(path("file"), "0123456789");
	const Fd fd{open(path("file").c_str(), O_RDWR)};
	const HANDLE other = CreateFileW(wide(path("file")).c_str(), GENERIC_READ | GENERIC_WRITE, FILE_SHARE_READ | FILE_SHARE_WRITE, nullptr,
					 OPEN_EXISTING, 0, nullptr);
	ASSERT_NE(other, INVALID_HANDLE_VALUE);
	ASSERT_TRUE(LockFile(other, 2, 0, 3, 0));

	// THEN: nobody else can use these bytes, except under Wine
	char data[4];
	EXPECT_TRUE(pwrite(fd, "ab", 2, 3) == 2 || errno == EBUSY) << strerror(errno);
	EXPECT_TRUE(pread(fd, data, 2, 3) == 2 || errno == EBUSY) << strerror(errno);
	EXPECT_EQ(pwrite(fd, "ab", 2, 6), 2);
	CloseHandle(other);
	EXPECT_EQ(pwrite(fd, "ab", 2, 3), 2);
}

TEST_F(Windows, ALockCallEndsWhenAnotherProcessHasStoppedInOne)
{
	// GIVEN: a process that a debugger holds while it has the byte that guards the locks of a file
	write_file(path("file"), "x");
	const Fd fd{open(path("file").c_str(), O_RDWR)};
	const HANDLE other = CreateFileW(wide(path("file")).c_str(), GENERIC_READ | GENERIC_WRITE, FILE_SHARE_READ | FILE_SHARE_WRITE, nullptr,
					 OPEN_EXISTING, 0, nullptr);
	ASSERT_NE(other, INVALID_HANDLE_VALUE);
	ASSERT_TRUE(LockFile(other, 0xffffffff, 0x3fffffff, 1, 0));
	struct flock lock {};
	lock.l_type = F_WRLCK;

	// THEN: nobody waits for good, or hears that the file is free
	const Stopwatch time;
	EXPECT_ERRNO(fcntl(fd, F_GETLK, &lock), ENOLCK);
	EXPECT_ERRNO(fcntl(fd, F_SETLK, &lock), {EAGAIN, EACCES});
	EXPECT_LT(time.seconds(), 10);
	CloseHandle(other);
	EXPECT_EQ(fcntl(fd, F_SETLK, &lock), 0);
}

TEST_F(Windows, AFullDiskIsAnError)
{
	// GIVEN: the device that is always full, which Wine shows
	const Fd fd{open("Z:/dev/full", O_WRONLY)};

	if (fd == -1) {
		GTEST_SKIP() << "there is no such device";
	}

	EXPECT_ERRNO(write(fd, "0123456789", 10), ENOSPC);
}

TEST_F(Windows, FilesOfOtherSystemsHaveTheirType)
{
	// GIVEN: files as the subsystem for Linux and other programs make them
	struct { DWORD tag; WORD size, reserved; char data[20]; } point {};
	const auto make = [&](const char *name, DWORD tag, const std::string & data) {
		write_file(path(name), "");
		point.tag = tag;
		point.size = static_cast<WORD>(data.size());
		memcpy(point.data, data.data(), data.size());
		const HANDLE file = CreateFileW(wide(path(name)).c_str(), GENERIC_WRITE, 0, nullptr, OPEN_EXISTING, FILE_FLAG_OPEN_REPARSE_POINT, nullptr);
		DWORD unused;
		const bool is_done = DeviceIoControl(file, FSCTL_SET_REPARSE_POINT, &point, 8 + point.size, nullptr, 0, &unused, nullptr);
		CloseHandle(file);
		return is_done;
	};

	if (!make("link", 0xa000001d, std::string("\2\0\0\0file", 8))) {
		GTEST_SKIP() << "this volume has no such files";
	}

	EXPECT_TRUE(make("fifo", 0x80000024, ""));
	EXPECT_TRUE(make("socket", 0x80000023, ""));

	// THEN: they are what they are there
	struct stat status {};
	EXPECT_EQ(lstat(path("link").c_str(), &status), 0);
	EXPECT_TRUE(S_ISLNK(status.st_mode));
	EXPECT_EQ(lstat(path("fifo").c_str(), &status), 0);
	EXPECT_TRUE(S_ISFIFO(status.st_mode));
	EXPECT_EQ(lstat(path("socket").c_str(), &status), 0);
	EXPECT_TRUE(S_ISSOCK(status.st_mode));
	char target[10] {};
	EXPECT_EQ(readlink(path("link").c_str(), target, sizeof(target)), 4);
	EXPECT_STREQ(target, "file");
	EXPECT_ERRNO(readlink(path("fifo").c_str(), target, sizeof(target)), EINVAL);

	for (const char *name : {"link", "fifo", "socket"}) {
		EXPECT_EQ(unlink(path(name).c_str()), 0) << name;
	}
}

TEST_F(Windows, AJunctionIsALink)
{
	// GIVEN: a junction of another program, without the text that is only for people
	ASSERT_EQ(mkdir(path("directory").c_str(), 0755), 0);
	ASSERT_EQ(mkdir(path("junction").c_str(), 0755), 0);
	write_file(path("directory/file"), "x");
	std::wstring name = L"\\??\\" + wide(path("directory"));
	std::replace(name.begin(), name.end(), L'/', L'\\');
	struct { DWORD tag; WORD size, reserved, offset, length, print_offset, print_length; wchar_t names[1000]; } point {};
	point.tag = 0xa0000003;
	point.length = static_cast<WORD>(name.size() * sizeof(wchar_t));
	point.print_offset = static_cast<WORD>(point.length + sizeof(wchar_t));
	point.size = static_cast<WORD>(8 + point.length + 2 * sizeof(wchar_t));
	memcpy(point.names, name.data(), point.length);
	const HANDLE handle = CreateFileW(wide(path("junction")).c_str(), GENERIC_WRITE, 0, nullptr, OPEN_EXISTING,
					  FILE_FLAG_OPEN_REPARSE_POINT | FILE_FLAG_BACKUP_SEMANTICS, nullptr);
	DWORD unused;
	const bool is_done = DeviceIoControl(handle, FSCTL_SET_REPARSE_POINT, &point, 8 + point.size, nullptr, 0, &unused, nullptr);
	CloseHandle(handle);

	if (!is_done) {
		GTEST_SKIP() << "this volume has no junctions";
	}

	// THEN: it leads to the directory and is no directory itself
	struct stat status {};
	char target[PATH_MAX] {};
	EXPECT_EQ(lstat(path("junction").c_str(), &status), 0);
	EXPECT_TRUE(S_ISLNK(status.st_mode));
	EXPECT_GT(readlink(path("junction").c_str(), target, sizeof(target)), 0);
	EXPECT_EQ(target, path("directory"));
	EXPECT_EQ(names_in(path("junction")), std::vector<std::string> {"file"});
	EXPECT_ERRNO(rmdir(path("junction").c_str()), ENOTDIR);
	EXPECT_EQ(unlink(path("junction").c_str()), 0);
	EXPECT_TRUE(exists(path("directory/file")));
}

TEST_F(Windows, UnclearRequestsAreRefused)
{
	write_file(path("file"), "x");
	EXPECT_ERRNO(open(path("file").c_str(), O_ACCMODE), EINVAL);
	EXPECT_ERRNO(open(path("new").c_str(), O_CREAT | O_DIRECTORY, 0755), EINVAL);
	const Fd fd{open(directory().c_str(), O_RDONLY | O_DIRECTORY)};
	EXPECT_ERRNO(lseek(fd, 5, SEEK_END), EINVAL);

	// THEN: a file is put into memory that mmap() has given out, and nowhere else
	const Fd file{open(path("file").c_str(), O_RDONLY)};
	alignas(4096) static char memory[4096];
	EXPECT_ERRNO(mmap(memory, 1, PROT_READ, MAP_PRIVATE | MAP_FIXED, file, 0) == MAP_FAILED ? -1 : 0, EINVAL);
	EXPECT_ERRNO(mmap(memory, 1, PROT_READ, MAP_SHARED | MAP_FIXED, file, 0) == MAP_FAILED ? -1 : 0, EINVAL);
	EXPECT_ERRNO(mmap(memory, 1, PROT_READ, MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED, -1, 0) == MAP_FAILED ? -1 : 0, EINVAL);

	// THEN: a function of a library has a name, and what is not a library cannot be closed
	Dl_info information {};
	EXPECT_NE(dladdr(reinterpret_cast<const void *>(GetProcAddress(GetModuleHandleW(L"ntdll.dll"), "NtClose")), &information), 0);
	EXPECT_NE(information.dli_sname, nullptr);
	EXPECT_EQ(dlopen("\xff", RTLD_NOW), nullptr);
	EXPECT_NE(dlerror(), nullptr);
	EXPECT_NE(dlclose(nullptr), 0);
	EXPECT_NE(dlerror(), nullptr);
	void *const library = dlopen("ws2_32.dll", RTLD_NOW);
	ASSERT_NE(library, nullptr);
	EXPECT_NE(dlsym(library, "WSAStartup"), nullptr);
	EXPECT_EQ(dlclose(library), 0);
}

TEST_F(Windows, AMappedFileCannotGetShorter)
{
	write_file(path("file"), std::string(10000, 'x'));
	const Fd fd{open(path("file").c_str(), O_RDWR)};
	void *const map = mmap(nullptr, 10000, PROT_READ, MAP_SHARED, fd, 0);
	ASSERT_NE(map, MAP_FAILED);
	EXPECT_ERRNO(ftruncate(fd, 0), EBUSY);
	EXPECT_ERRNO(open(path("file").c_str(), O_WRONLY | O_TRUNC), EBUSY);
	EXPECT_EQ(munmap(map, 10000), 0);
	EXPECT_EQ(ftruncate(fd, 0), 0);

	// THEN: a mapping ends with the last page of the file, and nobody can run it
	void *const nothing = nullptr;
	EXPECT_ERRNO(mmap(nothing, 1, PROT_READ, MAP_SHARED, fd, 0) == MAP_FAILED ? -1 : 0, ENXIO);
	EXPECT_ERRNO(mmap(nothing, 1, PROT_READ | PROT_EXEC, MAP_PRIVATE, fd, 0) == MAP_FAILED ? -1 : 0, ENOTSUP);
}

TEST_F(Windows, StreamsOfTheRuntimeCanBeUsed)
{
	// GIVEN: a file that a library has opened with a function of the runtime
	FILE *stream = nullptr;
	ASSERT_EQ(fopen_s(&stream, path("file").c_str(), "wb"), 0);

	// THEN: the functions of <stdio.h> work on it
	EXPECT_EQ(setvbuf(stream, nullptr, _IOFBF, 4096), 0);
	EXPECT_EQ(fprintf(stream, "%d %s", 1, "two"), 5);
	EXPECT_EQ(fputc('!', stream), '!');
	EXPECT_GE(fputs("\nend", stream), 0);
	EXPECT_EQ(fwrite("ab", 1, 2, stream), 2u);
	EXPECT_EQ(ftell(stream), 12);
	EXPECT_GT(fileno(stream), 2);
	EXPECT_EQ(fflush(stream), 0);
	flockfile(stream);
	funlockfile(stream);
	EXPECT_EQ(ferror(stream), 0);
	const int fd = fileno(stream);
	EXPECT_EQ(fclose(stream), 0);
	EXPECT_ERRNO(fcntl(fd, F_GETFD), EBADF);

	ASSERT_EQ(fopen_s(&stream, path("file").c_str(), "rb"), 0);
	char text[20] {};
	int number = 0;
	EXPECT_EQ(fscanf(stream, "%d", &number), 1);
	EXPECT_EQ(getc(stream), ' ');
	EXPECT_EQ(ungetc('T', stream), 'T');
	EXPECT_NE(fgets(text, sizeof(text), stream), nullptr);
	EXPECT_STREQ(text, "Ttwo!\n");
	EXPECT_EQ(fread(text, 1, sizeof(text), stream), 5u);
	EXPECT_NE(feof(stream), 0);
	clearerr(stream);
	EXPECT_EQ(feof(stream), 0);
	EXPECT_EQ(fseek(stream, 0, SEEK_SET), 0);
	EXPECT_NULL_ERRNO(freopen(path("other").c_str(), "w", stream), EINVAL);
	EXPECT_EQ(fclose(stream), 0);

	// THEN: code for Windows finds the descriptors of our streams
	EXPECT_EQ(_fileno(stdin), 0);
	EXPECT_EQ(_fileno(stdout), 1);
	EXPECT_EQ(_fileno(stderr), 2);
}

TEST_F(Windows, TheEnvironmentIsThatOfOtherProgramsToo)
{
	// THEN: the case of a name does not matter, and libraries see what is set
	EXPECT_EQ(setenv("Conformance_Case", "one", 1), 0);
	EXPECT_STREQ(getenv("CONFORMANCE_CASE"), "one");
	wchar_t value[100] {};
	EXPECT_EQ(GetEnvironmentVariableW(L"conformance_case", value, 100), 3u);
	EXPECT_EQ(std::wstring(value), L"one");

	// THEN: directories of PATH arrive in the form of Windows
	const std::string old = getenv("PATH") ? getenv("PATH") : "";
	EXPECT_EQ(setenv("PATH", "C:/px4/bin:D:\\tools;relative", 1), 0);
	EXPECT_STREQ(getenv("PATH"), "C:/px4/bin:D:\\tools;relative");
	EXPECT_NE(GetEnvironmentVariableW(L"PATH", value, 100), 0u);
	EXPECT_EQ(std::wstring(value), L"C:\\px4\\bin;D:\\tools;relative");
	EXPECT_EQ(setenv("PATH", old.c_str(), 1), 0);

	// THEN: a text that is not UTF-8, and one that is too long, are errors
	EXPECT_ERRNO(setenv("CONFORMANCE_TEXT", "\xff\xfe", 1), EILSEQ);
	const std::string longer(40000, 'x');
	EXPECT_TRUE(setenv("CONFORMANCE_TEXT", longer.c_str(), 1) == -1 ? errno == ENOMEM : getenv("CONFORMANCE_TEXT") == longer);
	EXPECT_EQ(unsetenv("Conformance_Case"), 0);
	EXPECT_EQ(GetEnvironmentVariableW(L"conformance_case", value, 100), 0u);
}

/** Succeeds in this directory only. */
CHILD(works_in)
{
	char text[PATH_MAX];
	return getcwd(text, sizeof(text)) != nullptr && args.at(0) == text ? 0 : 1;
}

TEST_F(Windows, TheWorkingDirectoryHasALimit)
{
	// GIVEN: directories inside each other, and two in the last one that have names with 258 and 259 characters
	char before[PATH_MAX], real[PATH_MAX];
	ASSERT_NE(getcwd(before, sizeof(before)), nullptr);
	ASSERT_NE(realpath(directory().c_str(), real), nullptr);
	std::string deep = real;

	while (length(deep) < 240) {
		deep += "/123456789";
		ASSERT_EQ(mkdir(deep.c_str(), 0755), 0) << strerror(errno);
	}

	ASSERT_EQ(chdir(deep.c_str()), 0);

	for (const size_t characters : {258, 259}) {
		const std::string name(characters - length(deep) - 1, 'x');
		ASSERT_EQ(mkdir(name.c_str(), 0755), 0) << strerror(errno);

		// WHEN: this program goes there, or a child starts there
		// THEN: Windows starts no program in the longer one, so chdir() does not go there either
		const int expected = characters == 259 && applies(conformance::limits::working_directories) ? ENAMETOOLONG : 0;
		EXPECT_EQ(chdir(name.c_str()) == 0 ? 0 : errno, expected);
		EXPECT_EQ(chdir(deep.c_str()), 0);
		posix_spawn_file_actions_t actions;
		ASSERT_EQ(posix_spawn_file_actions_init(&actions), 0);
		EXPECT_EQ(posix_spawn_file_actions_addchdir(&actions, name.c_str()), 0);
		EXPECT_EQ(start(conformance::program(), {"--child", "works_in", deep + "/" + name}, &actions), expected);
		EXPECT_EQ(posix_spawn_file_actions_destroy(&actions), 0);

		// THEN: files in it are no problem
		write_file(name + "/file", "x");
		EXPECT_TRUE(exists(deep + "/" + name + "/file"));
	}

	EXPECT_EQ(chdir(before), 0);
}

TEST_F(Windows, StreamsRefuseWhatMakesNoSense)
{
	FILE *stream = fopen(path("file").c_str(), "w");
	ASSERT_NE(stream, nullptr);

	// THEN: a stream cannot be read whose descriptor cannot
	EXPECT_GE(fputs("text", stream), 0);
	EXPECT_NULL_ERRNO(freopen(nullptr, "r", stream), EBADF);
	EXPECT_ERRNO(fileno(stream), EBADF);
	fclose(stream);
	char memory[4];
	EXPECT_NULL_ERRNO(fmemopen(memory, 0, "w"), EINVAL);

	// THEN: a buffer cannot be replaced that cannot be written
	stream = fopen(path("file").c_str(), "we");
	ASSERT_NE(stream, nullptr);
	EXPECT_EQ(fcntl(fileno(stream), F_GETFD), FD_CLOEXEC);
	EXPECT_GE(fputs("text", stream), 0);
	EXPECT_EQ(close(fileno(stream)), 0);
	EXPECT_ERRNO(setvbuf(stream, nullptr, _IONBF, 0), EBADF);
	fclose(stream);
	const Fd fd{open(path("file").c_str(), O_RDONLY)};
	stream = fdopen(dup(fd), "re");
	ASSERT_NE(stream, nullptr);
	EXPECT_EQ(fcntl(fileno(stream), F_GETFD), FD_CLOEXEC);
	fclose(stream);

	// THEN: a text in memory ends where the memory does
	char *text = nullptr;
	size_t size = 0;
	stream = open_memstream(&text, &size);
	ASSERT_NE(stream, nullptr);
	EXPECT_EQ(fseeko(stream, int64_t{1} << 60, SEEK_SET), 0);
	EXPECT_EQ(fputc('x', stream), 'x');
	EXPECT_ERRNO(fflush(stream), ENOMEM);
	fclose(stream);
	free(text);
}

/** Ends while a thread keeps the standard output for itself. Other systems wait for that thread. */
CHILD(end_with_a_locked_stream)
{
	conformance::Pipe locked;
	std::thread([&locked] {
		flockfile(stdout);
		printf("last words");
		(void)!write(locked.writer, "x", 1);
		pause();
	}).detach();
	char c;
	return read(locked.reader, &c, 1) == 1 ? 0 : 1;
}

TEST_F(Windows, WhatALockedStreamHasIsWrittenAtTheEnd)
{
	posix_spawn_file_actions_t actions;
	ASSERT_EQ(posix_spawn_file_actions_init(&actions), 0);
	ASSERT_EQ(posix_spawn_file_actions_addopen(&actions, STDOUT_FILENO, path("output").c_str(), O_CREAT | O_WRONLY, 0644), 0);
	EXPECT_EQ(status_of_child(conformance::spawn("end_with_a_locked_stream", {}, &actions)), 0);
	EXPECT_EQ(posix_spawn_file_actions_destroy(&actions), 0);
	EXPECT_EQ(read_file(path("output")), "last words");
}

TEST_F(Windows, AClosedStreamStaysClosed)
{
	// GIVEN: a stream that somebody closes while another thread still has it, as the server of px4 does
	FILE *const stream = fopen(path("file").c_str(), "w");
	ASSERT_NE(stream, nullptr);
	EXPECT_EQ(fclose(stream), 0);

	// THEN: that is an error for the other thread, and no damage
	EXPECT_ERRNO(fileno(stream), EBADF);
	EXPECT_GE(fputs("text", stream), 0);
	EXPECT_ERRNO(fflush(stream), EBADF);
	EXPECT_EQ(fclose(stream), EOF);

	// THEN: many streams can come and go
	for (int i = 0; i < 1000; i++) {
		FILE *const other = fopen(path("file").c_str(), "r");
		ASSERT_NE(other, nullptr);
		EXPECT_EQ(fclose(other), 0);
	}
}

TEST_F(Windows, AStreamCanAnswerWhileItReads)
{
	// GIVEN: one stream for both directions of a connection, with more in its buffer than was asked for
	int fds[2];
	ASSERT_EQ(socketpair(AF_UNIX, SOCK_STREAM, 0, fds), 0);
	FILE *const stream = fdopen(fds[0], "r+");
	ASSERT_NE(stream, nullptr);
	EXPECT_EQ(write(fds[1], "abc", 3), 3);
	EXPECT_EQ(fgetc(stream), 'a');

	// THEN: an answer goes out, and the rest can still be read
	EXPECT_GE(fputs("reply", stream), 0);
	char data[10] {};
	EXPECT_EQ(read(fds[1], data, sizeof(data)), 5);
	EXPECT_STREQ(data, "reply");
	EXPECT_EQ(fgetc(stream), 'b');
	EXPECT_EQ(fgetc(stream), 'c');
	EXPECT_EQ(fclose(stream), 0);
	EXPECT_EQ(close(fds[1]), 0);
}

TEST(WindowsLibc, FormatsAreUtf8)
{
	// THEN: a character of several bytes counts as one in a pattern
	EXPECT_EQ(fnmatch("a?c", "a\u00e9c", 0), 0);
	EXPECT_EQ(fnmatch("[\u00e0-\u00ff]", "\u00e9", 0), 0);
	EXPECT_EQ(fnmatch("a?c", "a\xc3" "c", 0), 0);

	// THEN: what cannot be converted is an error
	wchar_t wide_text[10];
	char text[100];
	EXPECT_ERRNO(sscanf("\xff", "%ls", wide_text), EILSEQ);
	std::string format = "%y";
	EXPECT_EQ(sscanf("1", format.c_str(), wide_text), 0);

	// THEN: numbers of arguments go with each kind of conversion, and only together
	int count = 0;
	format = "%1$d %d";
	EXPECT_EQ(snprintf(text, sizeof(text), format.c_str(), 1, 2), 2);
	format = "%1$.*2$s|%3$n%1$s";
	EXPECT_EQ(snprintf(text, sizeof(text), format.c_str(), "abc", -1, &count), 7);
	EXPECT_STREQ(text, "abc|abc");
	EXPECT_EQ(count, 4);
	EXPECT_EQ(confstr(_CS_V8_ENV, nullptr, 0), 0u);
}

/** Waits for input, and gives it back in capitals. */
CHILD(shout)
{
	for (char c;;) {
		pollfd wait{STDIN_FILENO, POLLIN, 0};

		if (poll(&wait, 1, 10000) != 1 || read(STDIN_FILENO, &c, 1) != 1) {
			return 0;
		}

		c = static_cast<char>(toupper(c));
		pollfd room{STDOUT_FILENO, POLLOUT, 0};

		if (poll(&room, 1, 10000) != 1 || write(STDOUT_FILENO, &c, 1) != 1) {
			return 1;
		}
	}
}

TEST_F(Windows, OtherProgramsConnectWithPipesOfTheirOwn)
{
	SECURITY_ATTRIBUTES inherited{sizeof(inherited), nullptr, TRUE};
	const std::wstring name = L"\\\\.\\pipe\\conformance-" + std::to_wstring(getpid());

	for (const char *kind : {"two pipes", "one for both directions"}) {
		// GIVEN: the pipes of a program that knows Windows only. Reading from them blocks, and one has no buffer
		HANDLE to_child, from_child, input, output;

		if (kind[0] == 't') {
			ASSERT_TRUE(CreatePipe(&input, &to_child, &inherited, 0));
			ASSERT_TRUE(CreatePipe(&from_child, &output, &inherited, 0));

		} else {
			to_child = from_child = CreateNamedPipeW(name.c_str(), PIPE_ACCESS_DUPLEX, 0, 1, 0, 0, 0, nullptr);
			input = output = CreateFileW(name.c_str(), GENERIC_READ | GENERIC_WRITE, 0, &inherited, OPEN_EXISTING, 0, nullptr);
			ASSERT_NE(input, INVALID_HANDLE_VALUE);
		}

		SetHandleInformation(to_child, HANDLE_FLAG_INHERIT, 0);
		SetHandleInformation(from_child, HANDLE_FLAG_INHERIT, 0);
		STARTUPINFOW startup{};
		startup.cb = sizeof(startup);
		startup.dwFlags = STARTF_USESTDHANDLES;
		startup.hStdInput = input;
		startup.hStdOutput = output;
		startup.hStdError = output;
		PROCESS_INFORMATION child{};
		std::wstring command = L"\"" + wide(conformance::program()) + L"\" --child shout";
		ASSERT_TRUE(CreateProcessW(nullptr, command.data(), nullptr, nullptr, TRUE, 0, nullptr, nullptr, &startup, &child));
		CloseHandle(input);

		if (output != input) {
			CloseHandle(output);
		}

		// THEN: a program of the layer can use them
		Sleep(50);
		std::string answer;

		for (char c : {'a', 'b', 'c'}) {
			DWORD length = 0;
			EXPECT_TRUE(WriteFile(to_child, &c, 1, &length, nullptr)); // without a buffer it ends when the child has read it
			EXPECT_TRUE(ReadFile(from_child, &c, 1, &length, nullptr));
			answer += c;
		}

		EXPECT_EQ(answer, "ABC") << kind;
		CloseHandle(to_child);
		EXPECT_EQ(WaitForSingleObject(child.hProcess, 10000), WAIT_OBJECT_0);
		CloseHandle(child.hProcess);
		CloseHandle(child.hThread);

		if (from_child != to_child) {
			CloseHandle(from_child);
		}
	}
}

/** Ends with a code of Windows. */
CHILD(end_with_code)
{
	ExitProcess(strtoul(args.at(0).c_str(), nullptr, 16));
}

TEST_F(Windows, ExitCodesOfWindowsHaveAMeaning)
{
	const std::map<const char *, int> signals {{"c0000005", SIGSEGV}, {"c00000fd", SIGSEGV}, {"c0000006", SIGBUS}, {"80000002", SIGBUS},
		{"c000001d", SIGILL}, {"c0000096", SIGILL}, {"c0000094", SIGFPE}, {"c0000090", SIGFPE}, {"80000003", SIGTRAP}, {"c000013a", SIGINT},
		{"c0000409", SIGABRT}
	};

	for (const auto &code : signals) {
		const int status = status_of_child(conformance::spawn("end_with_code", {code.first}));
		EXPECT_TRUE(WIFSIGNALED(status)) << code.first;
		EXPECT_EQ(WTERMSIG(status), code.second) << code.first;
	}

	// THEN: of other codes the last 8 bits count, but an error is never a success
	EXPECT_EQ(conformance::exit_code(status_of_child(conformance::spawn("end_with_code", {"1234"}))), 0x34);
	EXPECT_EQ(conformance::exit_code(status_of_child(conformance::spawn("end_with_code", {"c0000100"}))), 0xff);
}

/** Ends after the functions for that. */
CHILD(quick_end)
{
	static int count;
	int failures = 0;

	for (int i = 0; i < 32; i++) {
		failures += at_quick_exit([] { count++; if (count == 32) { (void)!write(STDOUT_FILENO, "all", 3); } }) != 0;
	}

	failures += at_quick_exit([] {}) == 0; // no room
	quick_exit(failures);
}

TEST_F(Windows, ProgramsOfTheSystemAreFoundWithoutAPath)
{
	// GIVEN: no PATH, and a program of the same name here
	const std::string old = getenv("PATH") ? getenv("PATH") : "";
	EXPECT_EQ(unsetenv("PATH"), 0);
	write_file("cmd.exe", "no program");
	std::string name = "cmd", option = "/c", command = "exit 5";
	char *argv[] {name.data(), option.data(), command.data(), nullptr};
	pid_t pid = -1;

	// THEN: it is not that one
	EXPECT_EQ(posix_spawnp(&pid, "cmd", nullptr, nullptr, argv, environ), 0);
	EXPECT_EQ(conformance::exit_code(status_of_child(pid)), 5);
	EXPECT_EQ(unlink("cmd.exe"), 0);
	EXPECT_EQ(setenv("PATH", old.c_str(), 1), 0);
}

TEST_F(Windows, CommandsHaveToBeText)
{
	EXPECT_EQ(system("\xff"), 127 << 8);
	EXPECT_NULL_ERRNO(popen("\xff", "r"), EILSEQ);
	pid_t pid;
	std::string name = conformance::program(), argument = "\xff", option = "-c", command = "exit 3", shell = "sh";
	char *argv[] {name.data(), argument.data(), nullptr}, *shell_argv[] {shell.data(), option.data(), command.data(), nullptr};
	EXPECT_EQ(posix_spawn(&pid, name.c_str(), nullptr, nullptr, argv, environ), EILSEQ);
	char no_name[] = "=x", no_value[] = "x", no_text[] = "CONFORMANCE_TEXT=\xff";
	EXPECT_ERRNO(putenv(no_name), EINVAL);
	EXPECT_ERRNO(putenv(no_value), EINVAL);
	EXPECT_ERRNO(putenv(no_text), EILSEQ);

	// THEN: /bin/sh is there if a shell for POSIX systems is installed
	const int error = posix_spawn(&pid, "/bin/sh", nullptr, nullptr, shell_argv, environ);
	EXPECT_TRUE(error == 0 || error == ENOENT) << strerror(error);

	if (error == 0) {
		EXPECT_EQ(conformance::exit_code(status_of_child(pid)), 3);
	}

	posix_spawn_file_actions_t actions;
	ASSERT_EQ(posix_spawn_file_actions_init(&actions), 0);
	ASSERT_EQ(posix_spawn_file_actions_addopen(&actions, STDOUT_FILENO, path("output").c_str(), O_CREAT | O_WRONLY, 0644), 0);
	EXPECT_EQ(status_of_child(conformance::spawn("quick_end", {}, &actions)), 0);
	EXPECT_EQ(posix_spawn_file_actions_destroy(&actions), 0);
	EXPECT_EQ(read_file(path("output")), "all");
}

TEST_F(Windows, NobodyGetsIntoAnotherDirectory)
{
	if (conformance::wine_version() == 9) {
		GTEST_SKIP() << "Wine 9 leaves out dots and spaces in the name of an open directory, too";
	}

	// GIVEN: directories with a dot or a space at the end, which Windows leaves out, alone and beside the one without it
	char before[PATH_MAX], now[PATH_MAX];
	ASSERT_NE(getcwd(before, sizeof(before)), nullptr);
	// Create the parent directory before testing its child.
	constexpr struct { const char *requested; const char *other; } names[] {
		{"dot.", "dot"},
		{"dot./inside", "dot/inside"},
		{"space ", "space"}
	};

	for (const auto &item : names) {
		const std::string name = path(item.requested);
		SCOPED_TRACE(name);
		ASSERT_EQ(mkdir(name.c_str(), 0755), 0) << strerror(errno);

		for (const bool has_other : {false, true}) {
			if (has_other) {
				ASSERT_EQ(mkdir(path(item.other).c_str(), 0755), 0) << strerror(errno);
			}

			// THEN: it cannot be a working directory
			EXPECT_TRUE(applies(conformance::limits::working_directories));
			EXPECT_ERRNO(chdir(name.c_str()), ENOENT);
			EXPECT_ERRNO(fchdir(Fd{open(name.c_str(), O_RDONLY | O_DIRECTORY)}), ENOENT);
			EXPECT_STREQ(getcwd(now, sizeof(now)), before);
			posix_spawn_file_actions_t actions;
			ASSERT_EQ(posix_spawn_file_actions_init(&actions), 0);
			EXPECT_EQ(posix_spawn_file_actions_addchdir(&actions, name.c_str()), 0);
			EXPECT_EQ(start(conformance::program(), {"--child", "end_with_code", "0"}, &actions), ENOENT);
			EXPECT_EQ(posix_spawn_file_actions_destroy(&actions), 0);
		}
	}

	// THEN: neither does a library come from another one
	EXPECT_TRUE(applies(conformance::limits::program_names));
	wchar_t system[MAX_PATH];
	GetSystemDirectoryW(system, MAX_PATH);

	for (const char *name : {"dot/library.dll", "dot./library.dll"}) {
		std::wstring target = L"\\\\?\\" + wide(path(name));
		std::replace(target.begin(), target.end(), L'/', L'\\');
		ASSERT_TRUE(CopyFileW((std::wstring(system) + L"\\version.dll").c_str(), target.c_str(), TRUE)) << GetLastError();
	}

	void *const library = dlopen(path("dot/library.dll").c_str(), RTLD_NOW);
	ASSERT_NE(library, nullptr) << dlerror();
	EXPECT_EQ(dlclose(library), 0);
	EXPECT_EQ(dlopen(path("dot./library.dll").c_str(), RTLD_NOW), nullptr);
	EXPECT_NE(dlerror(), nullptr);
}

TEST_F(Windows, BatchFilesAreNotStartedByAccident)
{
	// GIVEN: a batch file. Windows would run it with cmd.exe, which takes parts of the arguments for commands
	const std::vector<std::string> arguments {"\" & echo injected"};
	write_file(path("script.bat"), "@echo off\r\n");
	EXPECT_EQ(start(path("script.bat"), arguments), ENOEXEC);

	// WHEN: another file has the same name but for a dot or a space at the end, which many functions of Windows leave out
	for (const std::string &name : {path("script.bat."), path("script.bat ")}) {
		write_file(name, "no program");

		for (const char *beginning : {"", "//?/", "//./"}) {
			EXPECT_EQ(start(beginning + name, arguments), ENOEXEC) << beginning << name;
		}
	}

	write_file(path("text"), "no program");
	EXPECT_EQ(start(path("text"), arguments), ENOEXEC);

	// WHEN: it is found in PATH
	const std::string old = getenv("PATH") ? getenv("PATH") : "";
	EXPECT_EQ(setenv("PATH", directory().c_str(), 1), 0);
	std::string name = "script.bat";
	char *argv[] {name.data(), nullptr};
	pid_t pid = -1;

	// THEN: the error says that as well, and not that there is no such file
	EXPECT_EQ(posix_spawnp(&pid, name.c_str(), nullptr, nullptr, argv, environ), ENOEXEC);
	EXPECT_EQ(setenv("PATH", old.c_str(), 1), 0);
}

TEST_F(Windows, LinksLeadWhereTheySay)
{
	if (conformance::wine_version() == 9) {
		GTEST_SKIP() << "Wine 9 leaves out dots and spaces in the name of an open directory, too";
	}

	// GIVEN: directories that Windows knows by their exact name only, each with a file that has this name in it
	const std::string longer = std::string(150, 'x') + "/" + std::string(150, 'y');
	ASSERT_EQ(mkdir(path(std::string(150, 'x')).c_str(), 0755), 0);

	for (const std::string &name : std::vector<std::string> {"dot", "dot.", "space", "space ", "nul", longer}) {
		ASSERT_EQ(mkdir(path(name).c_str(), 0755), 0) << name;
		write_file(path(name + "/file"), name);
	}

	for (const std::string &name : std::vector<std::string> {"dot", "dot.", "space ", "nul", longer}) {
		// WHEN: a link gets the whole path of one of them, or its name
		for (const std::string &target : {path(name), name}) {
			const std::string link = path("link");
			SCOPED_TRACE(target);
			ASSERT_EQ(symlink(target.c_str(), link.c_str()), 0) << strerror(errno);

			// THEN: it leads there and says so
			char text[PATH_MAX] {};
			EXPECT_EQ(readlink(link.c_str(), text, sizeof(text)), static_cast<ssize_t>(target.size()));
			EXPECT_EQ(text, target);
			EXPECT_EQ(read_file(link + "/file"), name);
			EXPECT_EQ(unlink(link.c_str()), 0);
		}
	}
}

TEST_F(Windows, NoOtherProgramStartsForAName)
{
	// GIVEN: this program in several places. Windows leaves out the dot or space at the end of some names
	for (const char *name : {"dot", "dot.", "space", "a.b"}) {
		ASSERT_EQ(mkdir(path(name).c_str(), 0755), 0) << name;
		install(path(name + std::string("/tool.exe")));
	}

	install(path("a.b/aux.exe"));
	write_file(path("space/tool.exe "), "no program");

	// THEN: these start nothing. The program in "dot." would get its name and its libraries from "dot"
	EXPECT_TRUE(applies(conformance::limits::program_names));
	EXPECT_EQ(start(path("dot./tool.exe")), ENOEXEC);
	EXPECT_EQ(start(path("dot./tool")), ENOEXEC);
	EXPECT_EQ(start(path("space/tool.exe ")), ENOEXEC);

	// THEN: others start what they say, also if other programs take the name for that of a device
	EXPECT_EQ(start(path("dot/tool")), 0);
	EXPECT_EQ(start(path("a.b/tool")), 0);
	EXPECT_EQ(start(path("a.b/aux")), 0);
}

TEST_F(Windows, AProgramWithoutRightsIsNotMissing)
{
	if (conformance::wine_version() != 0) {
		GTEST_SKIP() << "Wine does not let the owner take the rights back";
	}

	// GIVEN: a file in a directory, and nobody has a right to either. Then Windows does not even tell the attributes
	ASSERT_EQ(mkdir(path("closed").c_str(), 0755), 0);
	write_file(path("closed/tool.exe"), "no program");
	const auto give_rights = [&](bool to_everybody) {
		ACL nobody;
		SECURITY_DESCRIPTOR security;
		EXPECT_TRUE(InitializeAcl(&nobody, sizeof(nobody), ACL_REVISION));
		EXPECT_TRUE(InitializeSecurityDescriptor(&security, SECURITY_DESCRIPTOR_REVISION));
		EXPECT_TRUE(SetSecurityDescriptorDacl(&security, TRUE, to_everybody ? nullptr : &nobody, FALSE));
		return SetFileSecurityW(wide(path("closed/tool.exe")).c_str(), DACL_SECURITY_INFORMATION, &security)
		       && SetFileSecurityW(wide(path("closed")).c_str(), DACL_SECURITY_INFORMATION, &security);
	};
	const bool is_closed = give_rights(false) && access(path("closed/tool.exe").c_str(), F_OK) == -1;
	const int error = start(path("closed/tool.exe")), error_without_ending = start(path("closed/tool"));
	give_rights(true);

	if (!is_closed) {
		GTEST_SKIP() << "this volume knows no rights";
	}

	// THEN: that is the error, and not that there is no such file
	EXPECT_EQ(error, EACCES);
	EXPECT_EQ(error_without_ending, EACCES);
}

/** Tells the name that Windows has for this program. */
CHILD(own_name)
{
	wchar_t name[PATH_MAX];
	const DWORD length = GetModuleFileNameW(nullptr, name, PATH_MAX);
	printf("%s", std::filesystem::path(name, name + length).u8string().c_str());
	return 0;
}

TEST_F(Windows, ProgramsHaveOrdinaryNamesIfTheyCan)
{
	std::string deep = directory();

	while (length(deep) < 200) {
		deep += "/" + std::string(40, 'd');
		ASSERT_EQ(mkdir(deep.c_str(), 0755), 0) << strerror(errno);
	}

	for (const size_t characters : {259, 260}) {
		const bool is_long = characters >= MAX_PATH;

		if (is_long && conformance::wine_version() != 0) {
			continue; // it has no room for such a name (dlls/kernelbase/process.c)
		}

		// GIVEN: this program with a name of this length. Many functions of Windows do not take the longer one
		const std::string program = deep + "/" + std::string(characters - length(deep) - 5, 'x') + ".exe";
		install(program);
		posix_spawn_file_actions_t actions;
		ASSERT_EQ(posix_spawn_file_actions_init(&actions), 0);
		ASSERT_EQ(posix_spawn_file_actions_addopen(&actions, STDOUT_FILENO, path("output").c_str(), O_CREAT | O_TRUNC | O_WRONLY, 0644), 0);
		EXPECT_EQ(start(program, {"--child", "own_name"}, &actions), 0);
		EXPECT_EQ(posix_spawn_file_actions_destroy(&actions), 0);

		// THEN: only that one sees the prefix, which many programs do not understand
		EXPECT_EQ(read_file(path("output")), (is_long ? "\\\\?\\" : "") + std::filesystem::u8path(program).make_preferred().u8string());
	}
}

/** Looks for its primary group, which gets this SID and has this name. */
CHILD(has_primary_group)
{
	// GIVEN: a primary group. Every program may choose its own, but the layer asks for it only once
	TOKEN_PRIMARY_GROUP primary{};
	HANDLE token = nullptr;
	EXPECT_TRUE(ConvertStringSidToSidA(args.at(0).c_str(), &primary.PrimaryGroup));
	EXPECT_TRUE(OpenProcessToken(GetCurrentProcess(), TOKEN_ADJUST_DEFAULT, &token));
	EXPECT_TRUE(SetTokenInformation(token, TokenPrimaryGroup, &primary, sizeof(primary))) << GetLastError();

	// THEN: its number and its name belong together
	const group *entry = getgrgid(getgid());
	EXPECT_EQ(entry ? entry->gr_name : "", args.at(1));
	entry = getgrnam(args.at(1).c_str());
	EXPECT_TRUE(entry && entry->gr_gid == getgid());

	// THEN: other users are no groups. This one is the guest on every computer
	EXPECT_EQ(getgrgid(DOMAIN_USER_RID_GUEST), nullptr);
	return testing::Test::HasFailure();
}

TEST_F(Windows, ThePrimaryGroupCanBeTheUser)
{
	if (conformance::wine_version() != 0) {
		GTEST_SKIP() << "Wine cannot change the primary group";
	}

	// GIVEN: the user of this program and its groups that are in use
	std::vector<char> user(65536), groups(65536);
	DWORD size = 0;
	HANDLE token = nullptr;
	ASSERT_TRUE(OpenProcessToken(GetCurrentProcess(), TOKEN_QUERY, &token));
	EXPECT_TRUE(GetTokenInformation(token, TokenUser, user.data(), static_cast<DWORD>(user.size()), &size));
	EXPECT_TRUE(GetTokenInformation(token, TokenGroups, groups.data(), static_cast<DWORD>(groups.size()), &size));
	CloseHandle(token);
	const TOKEN_GROUPS &list = *reinterpret_cast<const TOKEN_GROUPS *>(groups.data());
	std::vector<PSID> accounts{reinterpret_cast<const TOKEN_USER *>(user.data())->User.Sid};

	for (DWORD i = 0; i < list.GroupCount; i++) {
		if (list.Groups[i].Attributes & SE_GROUP_ENABLED) {
			accounts.push_back(list.Groups[i].Sid);
		}
	}

	for (const PSID account : accounts) {
		char name[256], domain[256], *text = nullptr;
		DWORD name_size = sizeof(name), domain_size = sizeof(domain);
		SID_NAME_USE use;

		if (LookupAccountSidA(nullptr, account, name, &name_size, domain, &domain_size, &use) && use <= SidTypeWellKnownGroup) {
			// WHEN: one of them is the primary group. For Microsoft accounts, services and containers it is the user
			// THEN: a program finds it, also if another group has the same number, as "Everyone" and "LOCAL" have
			EXPECT_TRUE(ConvertSidToStringSidA(account, &text));
			EXPECT_EQ(conformance::exit_code(status_of_child(conformance::spawn("has_primary_group", {text, name}))), 0) << name;
			LocalFree(text);
		}
	}
}
