/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file test_link.cpp
 *
 * Symbolic and hard links.
 */

#include "files.h"
#include "known_limits.h"
#include "reference_gaps.h"

#include <limits.h>

#include <memory>

using conformance::exists;
using conformance::Fd;
using conformance::names_in;
using conformance::read_file;
using conformance::status_of;
using conformance::write_file;

using HardLink = conformance::TempDirectory;

class SymbolicLink : public conformance::TempDirectory
{
protected:
	void SetUp() override
	{
		if (symlink("anything", path("probe").c_str()) == -1) {
			ASSERT_TRUE(errno == EPERM && applies(conformance::limits::symlink_permission)) << strerror(errno);
			GTEST_SKIP() << "this user cannot create symbolic links";
		}

		ASSERT_EQ(unlink(path("probe").c_str()), 0);
	}

	/** What a link says, byte by byte. */
	static std::string target_of(const std::string &link)
	{
		std::string target(PATH_MAX, '\0');
		const ssize_t length = readlink(link.c_str(), target.data(), target.size());
		EXPECT_GE(length, 0) << link << ": " << strerror(errno);
		target.resize(length < 0 ? 0 : length);
		return target;
	}

	static struct stat link_status(const std::string &path)
	{
		struct stat status {};
		EXPECT_EQ(lstat(path.c_str(), &status), 0) << path << ": " << strerror(errno);
		return status;
	}
};

TEST_F(SymbolicLink, SaysWhatItWasToldAndLeadsThere)
{
	// GIVEN: a file and links to it, relative and absolute, and one that leads nowhere
	ASSERT_EQ(mkdir(path("a").c_str(), 0755), 0);
	write_file(path("a/file"), "12345");
	const std::string absolute = path("a/file");
	const struct {
		const char *link;
		std::string target;
		bool leads;
	} links[] {
		{"one", "a/file", true},
		{"a/two", "file", true},
		{"three", absolute, true},
		{"four", "a/../a/./file", true},
		{"five", "missing/file", false},
		{"six", "../\xe6\x97\xa5", false},
	};

	for (const auto &link : links) {
		SCOPED_TRACE(link.link);
		ASSERT_EQ(symlink(link.target.c_str(), path(link.link).c_str()), 0) << strerror(errno);

		// THEN: the link returns its text letter by letter, and its size is the length of the text
		EXPECT_EQ(target_of(path(link.link)), link.target);
		const struct stat status = link_status(path(link.link));
		EXPECT_TRUE(S_ISLNK(status.st_mode)) << std::oct << status.st_mode;
		EXPECT_EQ(status.st_size, static_cast<off_t>(link.target.size()));

		// THEN: every function that follows links finds the file, seen from the directory of the link
		struct stat target {};

		if (link.leads) {
			EXPECT_EQ(read_file(path(link.link)), "12345");
			EXPECT_EQ(stat(path(link.link).c_str(), &target), 0);
			EXPECT_TRUE(S_ISREG(target.st_mode));
			EXPECT_EQ(target.st_ino, status_of(path("a/file")).st_ino);

		} else {
			EXPECT_ERRNO(stat(path(link.link).c_str(), &target), ENOENT);
			EXPECT_ERRNO(open(path(link.link).c_str(), O_RDONLY), ENOENT);
			EXPECT_ERRNO(access(path(link.link).c_str(), F_OK), ENOENT);
		}
	}
}

TEST_F(SymbolicLink, KeepsABackslashOrIsRefused)
{
	// GIVEN: a file that the link would lead to, if a backslash separated directories like a slash
	ASSERT_EQ(mkdir(path("directory").c_str(), 0755), 0);
	write_file(path("directory/file"), "x");

	for (const std::string target : {"directory\\file", "directory\\", "\\directory", ".\\directory/file", "/missing\\file"}) {
		SCOPED_TRACE(target);

		if (applies(conformance::limits::link_targets)) {
			EXPECT_ERRNO(symlink(target.c_str(), path("link").c_str()), EILSEQ);
			EXPECT_EQ(names_in(directory()), std::vector<std::string> {"directory"});

		} else {
			// THEN: the link has this text and leads nowhere
			ASSERT_EQ(symlink(target.c_str(), path("link").c_str()), 0);
			EXPECT_EQ(target_of(path("link")), target);
			EXPECT_ERRNO(open(path("link").c_str(), O_RDONLY), ENOENT);
			EXPECT_EQ(unlink(path("link").c_str()), 0);
		}
	}
}

TEST_F(SymbolicLink, DoesNotTakeAnExistingName)
{
	write_file(path("file"), "content");
	ASSERT_EQ(symlink("missing", path("link").c_str()), 0);

	EXPECT_ERRNO(symlink("other", path("file").c_str()), EEXIST);
	EXPECT_ERRNO(symlink("other", path("link").c_str()), EEXIST);
	EXPECT_ERRNO(symlink("other", directory().c_str()), EEXIST);
	EXPECT_ERRNO(symlink("other", path("missing/link").c_str()), ENOENT);
	EXPECT_ERRNO(symlink("other", path("file/link").c_str()), ENOTDIR);
	EXPECT_ERRNO(mkdir(path("link").c_str(), 0755), EEXIST);

	// THEN: what was there is still there
	EXPECT_EQ(read_file(path("file")), "content");
	EXPECT_EQ(target_of(path("link")), "missing");
}

TEST_F(SymbolicLink, ReadlinkCutsWithoutAnEnd)
{
	write_file(path("file"), "x");
	ASSERT_EQ(symlink("abcdef", path("link").c_str()), 0);

	// THEN: a short buffer gets the beginning, and nothing is written behind it
	char data[8];
	memset(data, '#', sizeof(data));
	EXPECT_EQ(readlink(path("link").c_str(), data, 3), 3);
	EXPECT_EQ(std::string(data, 5), "abc##");
	EXPECT_EQ(readlink(path("link").c_str(), data, sizeof(data)), 6);
	EXPECT_EQ(std::string(data, 8), "abcdef##");

	EXPECT_ERRNO(readlink(path("file").c_str(), data, sizeof(data)), EINVAL);
	EXPECT_ERRNO(readlink(directory().c_str(), data, sizeof(data)), EINVAL);
	EXPECT_ERRNO(readlink(path("missing").c_str(), data, sizeof(data)), ENOENT);
	EXPECT_ERRNO(readlink(path("file/below").c_str(), data, sizeof(data)), ENOTDIR);
}

TEST_F(SymbolicLink, IsRemovedAndRenamedItself)
{
	write_file(path("file"), "content");
	ASSERT_EQ(symlink("file", path("link").c_str()), 0);

	// WHEN: the link is renamed, over another file even
	write_file(path("other"), "other");
	EXPECT_EQ(rename(path("link").c_str(), path("other").c_str()), 0);

	// THEN: it is still a link to the same file
	EXPECT_EQ(target_of(path("other")), "file");
	EXPECT_EQ(names_in(directory()), (std::vector<std::string> {"file", "other"}));

	// WHEN: a file is renamed over it
	write_file(path("new"), "new");
	EXPECT_EQ(rename(path("new").c_str(), path("other").c_str()), 0);

	// THEN: the link is gone, its target is not touched
	EXPECT_TRUE(S_ISREG(link_status(path("other")).st_mode));
	EXPECT_EQ(read_file(path("file")), "content");

	ASSERT_EQ(symlink("file", path("link").c_str()), 0);
	EXPECT_EQ(unlink(path("link").c_str()), 0);
	EXPECT_FALSE(exists(path("link")));
	EXPECT_EQ(read_file(path("file")), "content");
}

TEST_F(SymbolicLink, CanLeadToADirectory)
{
	ASSERT_EQ(mkdir(path("directory").c_str(), 0755), 0);
	write_file(path("directory/file"), "x");
	ASSERT_EQ(symlink("directory", path("link").c_str()), 0);

	// THEN: names go through it, in both directions
	EXPECT_EQ(read_file(path("link/file")), "x");
	write_file(path("link/new"), "y");
	EXPECT_EQ(names_in(path("link")), (std::vector<std::string> {"file", "new"}));
	EXPECT_TRUE(S_ISDIR(status_of(path("link")).st_mode));
	EXPECT_TRUE(S_ISLNK(link_status(path("link")).st_mode));
	const std::unique_ptr<char, decltype(&free)> real(realpath(path("link/file").c_str(), nullptr), free);
	const std::unique_ptr<char, decltype(&free)> expected(realpath(path("directory/file").c_str(), nullptr), free);
	EXPECT_STREQ(real.get(), expected.get());

	// THEN: a list of the directory shows it as a link
	DIR *const stream = opendir(directory().c_str());
	ASSERT_NE(stream, nullptr);

	while (const dirent *entry = readdir(stream)) {
		if (strcmp(entry->d_name, "link") == 0) {
			EXPECT_EQ(entry->d_type, DT_LNK);
		}
	}

	EXPECT_EQ(closedir(stream), 0);

	// THEN: it is removed as a file, not as a directory
	EXPECT_ERRNO(rmdir(path("link").c_str()), ENOTDIR);
	EXPECT_EQ(unlink(path("link").c_str()), 0);
	EXPECT_EQ(names_in(path("directory")).size(), 2u);
}

TEST_F(SymbolicLink, CanBeLeftUnfollowed)
{
	write_file(path("file"), "x");
	ASSERT_EQ(symlink("file", path("link").c_str()), 0);

	// WHEN: links are not wanted
	EXPECT_ERRNO(open(path("link").c_str(), O_RDONLY | O_NOFOLLOW), ELOOP);
	EXPECT_GE(Fd{open(path("file").c_str(), O_RDONLY | O_NOFOLLOW)}, 0);
	struct stat status {};
	EXPECT_EQ(fstatat(AT_FDCWD, path("link").c_str(), &status, AT_SYMLINK_NOFOLLOW), 0);
	EXPECT_TRUE(S_ISLNK(status.st_mode));

	// WHEN: the time of the link itself is set
	const timespec times[2] {{1000000000, 0}, {1100000000, 0}};
	EXPECT_EQ(utimensat(AT_FDCWD, path("link").c_str(), times, AT_SYMLINK_NOFOLLOW), 0);
	EXPECT_EQ(link_status(path("link")).st_mtime, 1100000000);
	EXPECT_NE(status_of(path("file")).st_mtime, 1100000000);

	// WHEN: it is followed
	EXPECT_EQ(utimensat(AT_FDCWD, path("link").c_str(), times, 0), 0);
	EXPECT_EQ(status_of(path("file")).st_mtime, 1100000000);
	EXPECT_EQ(lchown(path("link").c_str(), getuid(), getgid()), 0);
}

TEST_F(SymbolicLink, LeadsToAFileThatIsYetToBeCreated)
{
	ASSERT_EQ(symlink("later", path("link").c_str()), 0);

	// THEN: an exclusive creation stops at the link, an ordinary one creates the target
	EXPECT_ERRNO(open(path("link").c_str(), O_CREAT | O_EXCL | O_WRONLY, 0644), EEXIST);
	EXPECT_FALSE(exists(path("later")));
	write_file(path("link"), "x");
	EXPECT_EQ(read_file(path("later")), "x");
	EXPECT_EQ(target_of(path("link")), "later");
}

TEST_F(SymbolicLink, ACircleIsAnError)
{
	ASSERT_EQ(symlink("b", path("a").c_str()), 0);
	ASSERT_EQ(symlink("a", path("b").c_str()), 0);
	struct stat status {};
	EXPECT_ERRNO(open(path("a").c_str(), O_RDONLY), ELOOP);
	EXPECT_ERRNO(stat(path("a").c_str(), &status), ELOOP);
	EXPECT_ERRNO(access(path("a").c_str(), F_OK), ELOOP);
	EXPECT_NULL_ERRNO(opendir(path("a").c_str()), ELOOP);
	char buffer[PATH_MAX];
	EXPECT_NULL_ERRNO(realpath(path("a").c_str(), buffer), ELOOP);

	// THEN: the links themselves are in order
	EXPECT_EQ(target_of(path("a")), "b");
	EXPECT_EQ(unlink(path("a").c_str()), 0);
	EXPECT_EQ(unlink(path("b").c_str()), 0);
}

TEST_F(SymbolicLink, CanBeRelativeToAnOpenDirectory)
{
	ASSERT_EQ(mkdir(path("a").c_str(), 0755), 0);
	write_file(path("a/file"), "x");
	const Fd base{open(path("a").c_str(), O_RDONLY | O_DIRECTORY)};
	EXPECT_EQ(symlinkat("file", base, "link"), 0);
	char data[16];
	EXPECT_EQ(readlinkat(base, "link", data, sizeof(data)), 4);
	EXPECT_EQ(std::string(data, 4), "file");
	EXPECT_EQ(read_file(path("a/link")), "x");

	EXPECT_ERRNO(symlinkat("x", -1, "y"), EBADF);
	EXPECT_ERRNO(readlinkat(-1, "link", data, sizeof(data)), EBADF);
	EXPECT_ERRNO(readlinkat(base, "file", data, sizeof(data)), EINVAL);
	const Fd file{open(path("a/file").c_str(), O_RDONLY)};
	EXPECT_ERRNO(symlinkat("x", file, "y"), ENOTDIR);
	EXPECT_ERRNO(readlinkat(file, "link", data, sizeof(data)), ENOTDIR);
	EXPECT_ERRNO(openat(base, "link", O_RDONLY | O_NOFOLLOW), ELOOP);

	// THEN: a hard link can be made to the link or to its target
	EXPECT_EQ(linkat(base, "link", base, "hard", AT_SYMLINK_FOLLOW), 0);
	EXPECT_EQ(link_status(path("a/hard")).st_ino, status_of(path("a/file")).st_ino);
}

TEST_F(HardLink, IsASecondNameOfTheSameFile)
{
	write_file(path("a"), "one");

	// WHEN: the file gets another name
	ASSERT_EQ(link(path("a").c_str(), path("b").c_str()), 0) << strerror(errno);

	// THEN: both names have the same number and count each other
	EXPECT_EQ(status_of(path("a")).st_ino, status_of(path("b")).st_ino);
	EXPECT_EQ(status_of(path("a")).st_dev, status_of(path("b")).st_dev);
	EXPECT_EQ(status_of(path("a")).st_nlink, 2u);
	EXPECT_EQ(status_of(path("b")).st_nlink, 2u);

	// THEN: a change through one is seen through the other, and removing one leaves the other
	write_file(path("a"), "two");
	EXPECT_EQ(read_file(path("b")), "two");
	EXPECT_EQ(unlink(path("a").c_str()), 0);
	EXPECT_EQ(read_file(path("b")), "two");
	EXPECT_EQ(status_of(path("b")).st_nlink, 1u);
}

TEST_F(HardLink, SaysWhatIsWrong)
{
	write_file(path("a"), "one");
	write_file(path("b"), "two");
	EXPECT_ERRNO(link(path("a").c_str(), path("b").c_str()), EEXIST);
	EXPECT_EQ(read_file(path("b")), "two");
	EXPECT_ERRNO(link(path("missing").c_str(), path("c").c_str()), ENOENT);
	EXPECT_ERRNO(link(path("a").c_str(), path("missing/c").c_str()), ENOENT);
	EXPECT_ERRNO(link(path("a/b").c_str(), path("c").c_str()), ENOTDIR);
	ASSERT_EQ(mkdir(path("directory").c_str(), 0755), 0);
	EXPECT_ERRNO(link(path("directory").c_str(), path("c").c_str()), EPERM);
	EXPECT_FALSE(exists(path("c")));

	const Fd base{open(directory().c_str(), O_RDONLY | O_DIRECTORY)};
	EXPECT_EQ(linkat(base, "a", base, "c", 0), 0);
	EXPECT_EQ(status_of(path("c")).st_nlink, 2u);
	EXPECT_ERRNO(linkat(-1, "a", base, "d", 0), EBADF);
	EXPECT_ERRNO(linkat(base, "a", -1, "d", 0), EBADF);
	EXPECT_ERRNO(linkat(base, "a", base, "d", 0x4000000), EINVAL);
	EXPECT_ERRNO(linkat(base, "directory", base, "d", 0), EPERM);
}
