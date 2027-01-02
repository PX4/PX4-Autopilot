/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file test_directory.cpp
 *
 * Directories: making, removing, listing and moving into them.
 */

#include "files.h"
#include "reference_gaps.h"

#include <glob.h>
#include <limits.h>
#include <stddef.h>

#include <atomic>
#include <memory>
#include <set>
#include <thread>

using conformance::exists;
using conformance::Fd;
using conformance::names_in;
using conformance::status_of;
using conformance::write_file;

using Directory = conformance::TempDirectory;

namespace
{

/** Changes the working directory for the time of a scope. */
class WorkingDirectory
{
public:
	explicit WorkingDirectory(const std::string &path) { EXPECT_EQ(chdir(path.c_str()), 0) << strerror(errno); }
	~WorkingDirectory() { EXPECT_EQ(chdir(_saved.c_str()), 0); }

	static std::string current()
	{
		char path[PATH_MAX] {};
		EXPECT_EQ(getcwd(path, sizeof(path)), path);
		return path;
	}

private:
	const std::string _saved{current()};
};

std::string resolved(const std::string &path)
{
	const std::unique_ptr<char, decltype(&free)> result(realpath(path.c_str(), nullptr), free);
	EXPECT_NE(result, nullptr) << path << ": " << strerror(errno);
	return result ? result.get() : "";
}

} // namespace

TEST_F(Directory, CanBeMadeAndRemoved)
{
	EXPECT_EQ(mkdir(path("a").c_str(), 0755), 0);
	EXPECT_EQ(mkdir(path("a/b/").c_str(), 0755), 0);
	EXPECT_TRUE(S_ISDIR(status_of(path("a/b")).st_mode));
	EXPECT_EQ(status_of(path("a")).st_mode & 0700, 0700u);

	// THEN: a name can be used once, whatever has it
	write_file(path("file"), "x");
	EXPECT_ERRNO(mkdir(path("a").c_str(), 0755), EEXIST);
	EXPECT_ERRNO(mkdir(path("file").c_str(), 0755), EEXIST);
	EXPECT_ERRNO(mkdir(path("missing/a").c_str(), 0755), ENOENT);
	EXPECT_ERRNO(mkdir(path("file/a").c_str(), 0755), ENOTDIR);
	EXPECT_ERRNO(mkdir("", 0755), ENOENT);
	EXPECT_ERRNO(mkdir(path(std::string(NAME_MAX + 1, 'n')).c_str(), 0755), ENAMETOOLONG);

	// THEN: only an empty directory can be removed
	EXPECT_ERRNO(rmdir(path("a").c_str()), {ENOTEMPTY, EEXIST});
	EXPECT_ERRNO(rmdir(path("file").c_str()), ENOTDIR);
	EXPECT_ERRNO(rmdir(path("missing").c_str()), ENOENT);
	EXPECT_ERRNO(rmdir(""), ENOENT);
	EXPECT_ERRNO(rmdir(path("a/b/.").c_str()), EINVAL);
	EXPECT_EQ(rmdir(path("a/b").c_str()), 0);
	EXPECT_EQ(rmdir(path("a").c_str()), 0);
	EXPECT_EQ(names_in(directory()), std::vector<std::string> {"file"});
}

TEST_F(Directory, IsEmptyAfterItsOpenFilesAreRemoved)
{
	// GIVEN: a log that is still open while MAVLink removes all logs with their directories
	ASSERT_EQ(mkdir(path("log").c_str(), 0755), 0);
	const Fd fd{open(path("log/a.ulg").c_str(), O_CREAT | O_RDWR, 0644)};
	EXPECT_EQ(unlink(path("log/a.ulg").c_str()), 0);

	// THEN: the directory can go
	EXPECT_EQ(rmdir(path("log").c_str()), 0) << strerror(errno);
	EXPECT_EQ(write(fd, "x", 1), 1);
}

TEST_F(Directory, ListsEachEntryOnce)
{
	// GIVEN: files and directories, one of them with letters from everywhere
	const std::string foreign = "\xd0\x9f\xe6\x97\xa5\xf0\x9f\x9a\x81";
	std::string longest;

	while (longest.size() + 3 <= NAME_MAX) {
		longest += "\xe9\xbe\x8d";
	}

	std::vector<std::string> expected {".hidden", "file.txt", "directory", foreign, longest};
	std::sort(expected.begin(), expected.end());

	for (const std::string &name : expected) {
		name == "directory" ? void(mkdir(path(name).c_str(), 0755)) : write_file(path(name), "x");
	}

	// WHEN: the directory is read
	DIR *const stream = opendir(directory().c_str());
	ASSERT_NE(stream, nullptr);
	std::vector<std::string> seen;
	errno = 1234;

	while (const dirent *entry = readdir(stream)) {
		seen.emplace_back(entry->d_name);
		struct stat status {};
		EXPECT_EQ(lstat(path(entry->d_name).c_str(), &status), 0);

		// THEN: each entry has the number and the type of its file
		if (strcmp(entry->d_name, "..") != 0) {
			EXPECT_EQ(entry->d_ino, status.st_ino) << entry->d_name;
		}

		EXPECT_EQ(entry->d_type, S_ISDIR(status.st_mode) ? DT_DIR : DT_REG) << entry->d_name;
		errno = 1234;
	}

	// THEN: the end is no error
	EXPECT_EQ(errno, 1234);
	EXPECT_EQ(readdir(stream), nullptr);
	EXPECT_EQ(closedir(stream), 0);
	expected.emplace_back(".");
	expected.emplace_back("..");
	std::sort(expected.begin(), expected.end());
	std::sort(seen.begin(), seen.end());
	EXPECT_EQ(seen, expected);
}

TEST_F(Directory, EntriesCanBeRemovedWhileItIsRead)
{
	for (int i = 0; i < 300; i++) {
		write_file(path("log" + std::to_string(i)), "");
	}

	// WHEN: each file is removed as soon as it is found
	DIR *const stream = opendir(directory().c_str());
	ASSERT_NE(stream, nullptr);
	int removed = 0;

	while (const dirent *entry = readdir(stream)) {
		if (entry->d_type == DT_REG) {
			EXPECT_EQ(unlink(path(entry->d_name).c_str()), 0) << entry->d_name;
			removed++;
		}
	}

	EXPECT_EQ(closedir(stream), 0);

	// THEN: none is left out
	EXPECT_EQ(removed, 300);
	EXPECT_TRUE(names_in(directory()).empty());
}

TEST_F(Directory, OpendirSaysWhatIsWrong)
{
	write_file(path("file"), "x");
	EXPECT_NULL_ERRNO(opendir(path("missing").c_str()), ENOENT);
	EXPECT_NULL_ERRNO(opendir(""), ENOENT);
	EXPECT_NULL_ERRNO(opendir(path("file").c_str()), ENOTDIR);
	EXPECT_NULL_ERRNO(opendir(path("file/below").c_str()), ENOTDIR);
	EXPECT_NULL_ERRNO(fdopendir(Fd{open(path("file").c_str(), O_RDONLY)}), ENOTDIR);
	EXPECT_NULL_ERRNO(fdopendir(-1), EBADF);
}

TEST_F(Directory, AStreamHasADescriptor)
{
	write_file(path("file"), "x");
	DIR *stream = opendir(directory().c_str());
	ASSERT_NE(stream, nullptr);
	const int fd = dirfd(stream);
	struct stat status {};
	EXPECT_EQ(fstat(fd, &status), 0);
	EXPECT_EQ(status.st_ino, status_of(directory()).st_ino);
	EXPECT_EQ(fcntl(fd, F_GETFD), FD_CLOEXEC);
	EXPECT_EQ(fstatat(fd, "file", &status, 0), 0);
	EXPECT_EQ(closedir(stream), 0);
	EXPECT_ERRNO(fcntl(fd, F_GETFD), EBADF);

	// WHEN: the stream is made from a descriptor
	const int own = open(directory().c_str(), O_RDONLY | O_DIRECTORY);
	stream = fdopendir(own);
	ASSERT_NE(stream, nullptr);
	EXPECT_EQ(dirfd(stream), own);
	int entries = 0;

	while (readdir(stream)) {
		entries++;
	}

	EXPECT_EQ(entries, 3);

	// THEN: it closes the descriptor
	EXPECT_EQ(closedir(stream), 0);
	EXPECT_ERRNO(fcntl(own, F_GETFD), EBADF);
}

TEST_F(Directory, AClosedStreamKeepsNothingOpen)
{
	ASSERT_EQ(mkdir(path("directory").c_str(), 0755), 0);
	// GIVEN: the two lowest free numbers
	const auto lowest_two = [] {
		const Fd first{dup(STDOUT_FILENO)}, second{dup(STDOUT_FILENO)};
		return std::make_pair(static_cast<int>(first), static_cast<int>(second));
	};
	const auto before = lowest_two();

	for (int i = 0; i < 10; i++) {
		DIR *const stream = opendir(path("directory").c_str());
		ASSERT_NE(stream, nullptr);
		EXPECT_NE(readdir(stream), nullptr);
		EXPECT_EQ(closedir(stream), 0);
	}

	// THEN: they are free again, and the directory can go
	EXPECT_EQ(lowest_two(), before);
	EXPECT_EQ(rmdir(path("directory").c_str()), 0);
}

TEST_F(Directory, AStreamCanStartAgain)
{
	write_file(path("a"), "");
	DIR *const stream = opendir(directory().c_str());
	ASSERT_NE(stream, nullptr);

	while (readdir(stream)) {}

	// WHEN: a file is added and the stream goes back to the start
	write_file(path("b"), "");
	rewinddir(stream);
	std::set<std::string> seen;

	while (const dirent *entry = readdir(stream)) {
		EXPECT_TRUE(seen.insert(entry->d_name).second);
	}

	// THEN: the new file is there
	EXPECT_EQ(seen, (std::set<std::string> {".", "..", "a", "b"}));
	EXPECT_EQ(closedir(stream), 0);
}

TEST_F(Directory, AStreamCanReturnToAPosition)
{
	for (int i = 0; i < 20; i++) {
		write_file(path("file" + std::to_string(i)), "");
	}

	// GIVEN: the position and the name of each entry
	DIR *const stream = opendir(directory().c_str());
	ASSERT_NE(stream, nullptr);
	std::vector<std::pair<long, std::string>> entries;

	while (true) {
		const long position = telldir(stream);
		const dirent *entry = readdir(stream);

		if (!entry) {
			break;
		}

		entries.emplace_back(position, entry->d_name);
	}

	ASSERT_EQ(entries.size(), 22u);

	// WHEN: the stream goes back to some of them
	for (size_t i : {21, 0, 13, 7, 14}) {
		seekdir(stream, entries[i].first);

		// THEN: it continues there
		for (size_t j = i; j < entries.size(); j++) {
			const dirent *entry = readdir(stream);
			ASSERT_NE(entry, nullptr);
			EXPECT_EQ(entry->d_name, entries[j].second);
		}

		EXPECT_EQ(readdir(stream), nullptr);
	}

	EXPECT_EQ(closedir(stream), 0);
}

TEST_F(Directory, StreamsAreIndependent)
{
	// GIVEN: two streams of the same directory in two threads
	for (int i = 0; i < 100; i++) {
		write_file(path(std::to_string(i)), "");
	}

	auto count = [this] {
		for (int round = 0; round < 20; round++)
		{
			EXPECT_EQ(names_in(directory()).size(), 100u);
		}
	};
	std::thread other(count);
	count();
	other.join();
}

TEST_F(Directory, ScandirFiltersAndSorts)
{
	for (const char *name : {"b.ulg", "a.ulg", "c.txt", "D.ulg"}) {
		write_file(path(name), "");
	}

	// WHEN: only some entries are wanted, in the order of their names
	dirent **list = nullptr;
	const int count = scandir(directory().c_str(), &list, [](const dirent * entry) {
		return static_cast<int>(strstr(entry->d_name, ".ulg") != nullptr);
	}, alphasort);
	ASSERT_EQ(count, 3);

	for (int i = 1; i < count; i++) {
		EXPECT_LT(strcoll(list[i - 1]->d_name, list[i]->d_name), 0);
	}

	// THEN: the caller frees each entry and the list
	for (int i = 0; i < count; i++) {
		free(list[i]);
	}

	free(list);
	EXPECT_EQ(scandir(directory().c_str(), &list, [](const dirent *) { return 0; }, nullptr), 0);
	free(list);
	EXPECT_ERRNO(scandir(path("missing").c_str(), &list, nullptr, alphasort), ENOENT);
	EXPECT_ERRNO(scandir(path("c.txt").c_str(), &list, nullptr, alphasort), ENOTDIR);
}

#ifndef LACKS_VERSIONSORT
TEST_F(Directory, VersionsortKnowsNumbers)
{
	for (const char *name : {"log10", "log9", "log100"}) {
		write_file(path(name), "");
	}

	dirent **list = nullptr;
	const auto is_log = [](const dirent * entry) { return static_cast<int>(entry->d_name[0] == 'l'); };
	ASSERT_EQ(scandir(directory().c_str(), &list, is_log, versionsort), 3);
	EXPECT_STREQ(list[0]->d_name, "log9");
	EXPECT_STREQ(list[1]->d_name, "log10");
	EXPECT_STREQ(list[2]->d_name, "log100");

	for (int i = 0; i < 3; i++) {
		free(list[i]);
	}

	free(list);
}
#endif

TEST_F(Directory, TheReentrantFunctionWorksToo)
{
	write_file(path("file"), "");
	DIR *const stream = opendir(directory().c_str());
	ASSERT_NE(stream, nullptr);
	// The structure ends in a name of any length, so the caller brings the room
	alignas(dirent) char storage[sizeof(dirent) + NAME_MAX + 1];
	dirent *const entry = reinterpret_cast<dirent *>(storage);
	dirent *result = nullptr;
	int count = 0;
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"

	while (readdir_r(stream, entry, &result) == 0 && result) {
		EXPECT_EQ(result, entry);
		count++;
	}

#pragma GCC diagnostic pop
	EXPECT_EQ(result, nullptr);
	EXPECT_EQ(count, 3);
	EXPECT_EQ(closedir(stream), 0);
}

#ifndef LACKS_POSIX_GETDENTS
TEST_F(Directory, EntriesCanBeReadThroughADescriptor)
{
	for (int i = 0; i < 100; i++) {
		write_file(path("file" + std::to_string(i)), "");
	}

	// WHEN: the entries are read in blocks
	const Fd fd{open(directory().c_str(), O_RDONLY | O_DIRECTORY)};
	alignas(max_align_t) char block[2048];
	std::set<std::string> seen;
	ssize_t length;

	while ((length = posix_getdents(fd, block, sizeof(block), 0)) > 0) {
		for (ssize_t at = 0; at < length;) {
			const posix_dent *const entry = reinterpret_cast<const posix_dent *>(block + at);
			const std::string name = entry->d_name;
			ASSERT_GT(entry->d_reclen, 0);
			at += entry->d_reclen;

			// The entries for the directory itself and the one above are optional
			if (name != "." && name != "..") {
				EXPECT_TRUE(seen.insert(name).second) << name;
				EXPECT_EQ(entry->d_ino, status_of(path(name)).st_ino) << name;
				EXPECT_TRUE(entry->d_type == DT_REG || entry->d_type == DT_UNKNOWN) << name;
			}
		}
	}

	// THEN: all are there, and the end is no error
	EXPECT_EQ(length, 0);
	EXPECT_EQ(seen.size(), 100u);

	// THEN: the position can be set back to the start
	EXPECT_EQ(lseek(fd, 0, SEEK_SET), 0);
	EXPECT_GT(posix_getdents(fd, block, sizeof(block), 0), 0);

	EXPECT_ERRNO(posix_getdents(Fd{open(directory().c_str(), O_RDONLY | O_DIRECTORY)}, block, 1, 0), EINVAL);
	EXPECT_ERRNO(posix_getdents(Fd{open(path("file1").c_str(), O_RDONLY)}, block, sizeof(block), 0), ENOTDIR);
	EXPECT_ERRNO(posix_getdents(-1, block, sizeof(block), 0), EBADF);
}
#endif

TEST_F(Directory, TheWorkingDirectoryDecidesWhereNamesAre)
{
	const std::string inner = "\xc3\xa9\xe6\x97\xa5";
	ASSERT_EQ(mkdir(path(inner).c_str(), 0755), 0);
	const std::string before = WorkingDirectory::current();
	{
		// WHEN: the process moves into a directory with letters from everywhere
		const WorkingDirectory in(path(inner));

		// THEN: relative names belong to it
		write_file("file", "x");
		EXPECT_TRUE(exists("file"));
		EXPECT_TRUE(exists("../" + inner + "/./file"));
		const std::string now = WorkingDirectory::current();
		EXPECT_EQ(now.substr(now.size() - inner.size() - 1), "/" + inner);
		EXPECT_EQ(now, resolved("."));

		// THEN: a buffer has to be large enough for the name and its end
		std::vector<char> buffer(now.size() + 1);
		EXPECT_NULL_ERRNO(getcwd(buffer.data(), now.size()), ERANGE);
		EXPECT_EQ(getcwd(buffer.data(), buffer.size()), buffer.data());
		EXPECT_NULL_ERRNO(getcwd(buffer.data(), 0), EINVAL);

		// WHEN: it moves by descriptor
		EXPECT_EQ(fchdir(Fd{open("..", O_RDONLY | O_DIRECTORY)}), 0);
		EXPECT_EQ(WorkingDirectory::current(), resolved(directory()));
	}
	EXPECT_EQ(WorkingDirectory::current(), before);
	EXPECT_TRUE(exists(path(inner + "/file")));

	EXPECT_ERRNO(chdir(path("missing").c_str()), ENOENT);
	EXPECT_ERRNO(chdir(""), ENOENT);
	EXPECT_ERRNO(chdir(path(inner + "/file").c_str()), ENOTDIR);
	EXPECT_ERRNO(fchdir(Fd{open(path(inner + "/file").c_str(), O_RDONLY)}), ENOTDIR);
	EXPECT_ERRNO(fchdir(-1), EBADF);
	EXPECT_EQ(WorkingDirectory::current(), before);
}

TEST_F(Directory, RealpathMakesNamesComparable)
{
	ASSERT_EQ(mkdir(path("a").c_str(), 0755), 0);
	write_file(path("a/file"), "x");
	const std::string base = resolved(directory());

	// THEN: dots, doubled and final slashes disappear
	EXPECT_EQ(resolved(directory() + "/a/../a/./file"), base + "/a/file");
	EXPECT_EQ(resolved(directory() + "//a///"), base + "/a");
	EXPECT_EQ(resolved(base), base);

	// THEN: the result fits into a buffer of the caller too
	char buffer[PATH_MAX];
	EXPECT_EQ(realpath(path("a").c_str(), buffer), buffer);
	EXPECT_EQ(buffer, base + "/a");

	EXPECT_NULL_ERRNO(realpath(path("missing").c_str(), buffer), ENOENT);
	EXPECT_NULL_ERRNO(realpath("", buffer), ENOENT);
	EXPECT_NULL_ERRNO(realpath(path("a/file/below").c_str(), buffer), ENOTDIR);
#ifndef LACKS_REALPATH_ENOTDIR
	EXPECT_NULL_ERRNO(realpath(path("a/file/").c_str(), buffer), ENOTDIR);
#endif
	const char *volatile nothing = nullptr;
	EXPECT_NULL_ERRNO(realpath(nothing, buffer), EINVAL);
}

TEST_F(Directory, GlobFindsNamesByPattern)
{
	ASSERT_EQ(mkdir(path("sub").c_str(), 0755), 0);

	for (const char *name : {"b.ulg", "a.ulg", "c.txt", ".hidden.ulg", "sub/d.ulg", "[x].ulg"}) {
		write_file(path(name), "");
	}

	const WorkingDirectory in(directory());
	auto find = [](const char *pattern, int flags) {
		glob_t found{};
		std::vector<std::string> names;
		const int result = glob(pattern, flags, nullptr, &found);

		if (result == 0) {
			names.assign(found.gl_pathv, found.gl_pathv + found.gl_pathc);
			EXPECT_EQ(found.gl_pathv[found.gl_pathc], nullptr);

		} else {
			names.push_back("error " + std::to_string(result == GLOB_NOMATCH ? 0 : result));
		}

		globfree(&found);
		return names;
	};
	using Names = std::vector<std::string>;

	// THEN: the names are sorted, and hidden ones have to be asked for
	EXPECT_EQ(find("[ab]*.ulg", 0), (Names{"a.ulg", "b.ulg"}));
	EXPECT_EQ(find("?.*", 0), (Names{"a.ulg", "b.ulg", "c.txt"}));
	EXPECT_EQ(find(".h*", 0), (Names{".hidden.ulg"}));
	EXPECT_EQ(find("[!a-b].*", 0), (Names{"c.txt"}));
	EXPECT_EQ(find("*/*.ulg", 0), (Names{"sub/d.ulg"}));
	EXPECT_EQ(find("s*", GLOB_MARK), (Names{"sub/"}));
	EXPECT_EQ(find("\\[x\\].ulg", 0), (Names{"[x].ulg"}));

	// THEN: a pattern that fits nothing is an error or comes back unchanged
	EXPECT_EQ(find("*.csv", 0), (Names{"error 0"}));
	EXPECT_EQ(find("*.csv", GLOB_NOCHECK), (Names{"*.csv"}));
	EXPECT_EQ(find("missing/*", 0), (Names{"error 0"}));

	// WHEN: two searches share a list that has free places in front
	glob_t found{};
	found.gl_offs = 2;
	EXPECT_EQ(glob("a*", GLOB_DOOFFS, nullptr, &found), 0);
	EXPECT_EQ(glob("c*", GLOB_DOOFFS | GLOB_APPEND, nullptr, &found), 0);
	ASSERT_EQ(found.gl_pathc, 2u);
	EXPECT_EQ(found.gl_pathv[0], nullptr);
	EXPECT_EQ(found.gl_pathv[1], nullptr);
	EXPECT_STREQ(found.gl_pathv[2], "a.ulg");
	EXPECT_STREQ(found.gl_pathv[3], "c.txt");
	globfree(&found);
}
