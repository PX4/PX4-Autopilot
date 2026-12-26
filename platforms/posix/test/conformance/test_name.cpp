/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file test_name.cpp
 *
 * Names that cannot work, for every function that takes one. Each function has to say what is wrong, and all of them
 * with the same errors.
 */

#include "files.h"
#include "known_limits.h"
#include "reference_gaps.h"

#include <limits.h>
#include <stdio.h>
#include <stdlib.h>
#include <sys/statvfs.h>
#include <sys/time.h>

#include <functional>

using conformance::exists;
using conformance::Fd;
using conformance::names_in;
using conformance::permissions_apply;
using conformance::read_file;
using conformance::write_file;

namespace
{

struct Call {
	const char *function;
	std::function<long(const char *)> call;
};

long result_of(const void *pointer) { return pointer ? 0 : -1; }

/** Closes a descriptor that a function has returned. */
long result_of(int fd) { return Fd{fd} == -1 ? -1 : 0; }

} // namespace

class Name : public conformance::TempDirectory
{
protected:
	void SetUp() override
	{
		write_file(path("file"), "x");
		ASSERT_EQ(mkdir(path("directory").c_str(), 0755), 0);
		ASSERT_EQ(mkdir(path("locked").c_str(), 0), 0);

		// Two links that lead to each other
		_has_links = symlink("two", path("one").c_str()) == 0;
		ASSERT_TRUE(_has_links || (errno == EPERM && applies(conformance::limits::symlink_permission))) << strerror(errno);
		EXPECT_EQ(symlink("one", path("two").c_str()) == 0, _has_links);
	}

	void TearDown() override { EXPECT_EQ(chmod(path("locked").c_str(), 0755), 0); }

	/** Functions that use something that exists already. */
	std::vector<Call> users() const
	{
		static struct stat status;
		static struct statvfs system;
		static char target[PATH_MAX];
		static const timespec times[2] {{1000000000, 0}, {1000000000, 0}};
		static const timeval old_times[2] {{1000000000, 0}, {1000000000, 0}};
		static std::string fresh;
		fresh = path("new");
		return {
			{"access", [](const char *p) { return access(p, F_OK); }},
			{"chdir", [](const char *p) { return chdir(p); }},
			{"chmod", [](const char *p) { return chmod(p, 0644); }},
			{"chown", [](const char *p) { return chown(p, getuid(), getgid()); }},
			{"faccessat", [](const char *p) { return faccessat(AT_FDCWD, p, F_OK, 0); }},
			{"fchmodat", [](const char *p) { return fchmodat(AT_FDCWD, p, 0644, 0); }},
			{"fchownat", [](const char *p) { return fchownat(AT_FDCWD, p, getuid(), getgid(), 0); }},
			{"fopen", [](const char *p) { return result_of(fopen(p, "r")); }},
			{"freopen", [](const char *p) { return result_of(freopen(p, "r", fopen("/dev/null", "r"))); }},
			{"fstatat", [](const char *p) { return fstatat(AT_FDCWD, p, &status, 0); }},
			{"lchown", [](const char *p) { return lchown(p, getuid(), getgid()); }},
			{"link", [](const char *p) { return link(p, fresh.c_str()); }},
			{"linkat", [](const char *p) { return linkat(AT_FDCWD, p, AT_FDCWD, fresh.c_str(), 0); }},
			{"lstat", [](const char *p) { return lstat(p, &status); }},
			{"open", [](const char *p) { return result_of(open(p, O_RDONLY)); }},
			{"openat", [](const char *p) { return result_of(openat(AT_FDCWD, p, O_RDONLY)); }},
			{"opendir", [](const char *p) { return result_of(opendir(p)); }},
			{"readlink", [](const char *p) { return static_cast<long>(readlink(p, target, sizeof(target))); }},
			{"readlinkat", [](const char *p) { return static_cast<long>(readlinkat(AT_FDCWD, p, target, sizeof(target))); }},
			{"realpath", [](const char *p) { return result_of(realpath(p, target)); }},
			{"remove", [](const char *p) { return remove(p); }},
			{"rename", [](const char *p) { return rename(p, fresh.c_str()); }},
			{"renameat", [](const char *p) { return renameat(AT_FDCWD, p, AT_FDCWD, fresh.c_str()); }},
			{"rmdir", [](const char *p) { return rmdir(p); }},
			{"scandir", [](const char *p) { dirent **list; return scandir(p, &list, nullptr, nullptr); }},
			{"stat", [](const char *p) { return stat(p, &status); }},
			{"statvfs", [](const char *p) { return statvfs(p, &system); }},
			{"truncate", [](const char *p) { return truncate(p, 0); }},
			{"unlink", [](const char *p) { return unlink(p); }},
			{"unlinkat", [](const char *p) { return unlinkat(AT_FDCWD, p, 0); }},
			{"utimensat", [](const char *p) { return utimensat(AT_FDCWD, p, times, 0); }},
			{"utimes", [](const char *p) { return utimes(p, old_times); }},
		};
	}

	/** Functions that make a name. */
	std::vector<Call> makers() const
	{
		static std::string file;
		file = path("file");
		std::vector<Call> calls {
			{"link", [](const char *p) { return link(file.c_str(), p); }},
			{"linkat", [](const char *p) { return linkat(AT_FDCWD, file.c_str(), AT_FDCWD, p, 0); }},
			{"mkdir", [](const char *p) { return mkdir(p, 0755); }},
			{"mkdirat", [](const char *p) { return mkdirat(AT_FDCWD, p, 0755); }},
			{"open", [](const char *p) { return result_of(open(p, O_CREAT | O_EXCL | O_RDWR, 0644)); }},
			{"openat", [](const char *p) { return result_of(openat(AT_FDCWD, p, O_CREAT | O_EXCL | O_RDWR, 0644)); }},
		};

		if (_has_links) {
			calls.push_back({"symlink", [](const char *p) { return symlink("target", p); }});
			calls.push_back({"symlinkat", [](const char *p) { return symlinkat("target", AT_FDCWD, p); }});
		}

		return calls;
	}

	/** Functions that make a name or take over one that exists. */
	std::vector<Call> replacers() const
	{
		static std::string file;
		file = path("file");
		return {
			{"creat", [](const char *p) { return result_of(creat(p, 0644)); }},
			{"fopen", [](const char *p) { return result_of(fopen(p, "w")); }},
			{"rename", [](const char *p) { return rename(file.c_str(), p); }},
			{"renameat", [](const char *p) { return renameat(AT_FDCWD, file.c_str(), AT_FDCWD, p); }},
		};
	}

	static void expect_failure(const std::vector<Call> &calls, const std::string &name, int error)
	{
		for (const Call &call : calls) {
			SCOPED_TRACE(std::string(call.function) + " " + name);
			EXPECT_ERRNO(call.call(name.c_str()), error);
		}
	}

	bool _has_links{false};
	const std::string _too_long = std::string(NAME_MAX + 1, 'n');
};

TEST_F(Name, HasToExist)
{
	expect_failure(users(), "", ENOENT);
	expect_failure(users(), path("missing"), ENOENT);
	expect_failure(users(), path("missing/file"), ENOENT);

	expect_failure(makers(), "", ENOENT);
	expect_failure(makers(), path("missing/file"), ENOENT);
	expect_failure(replacers(), "", ENOENT);
	expect_failure(replacers(), path("missing/file"), ENOENT);
	EXPECT_FALSE(exists(path("missing")) || exists(path("new")));
}

TEST_F(Name, LeadsThroughDirectoriesOnly)
{
	expect_failure(users(), path("file/below"), ENOTDIR);
	expect_failure(makers(), path("file/below"), ENOTDIR);
	expect_failure(replacers(), path("file/below"), ENOTDIR);

	// WHEN: a slash behind the name says that it is a directory
	for (const Call &call : users()) {
#ifdef LACKS_REALPATH_ENOTDIR

		if (strcmp(call.function, "realpath") == 0) {
			continue;
		}

#endif
		expect_failure({call}, path("file/"), ENOTDIR);
	}

	EXPECT_EQ(read_file(path("file")), "x");
}

TEST_F(Name, HasALargestLength)
{
	for (const std::string &name : {path(_too_long), path(_too_long + "/file")}) {
		expect_failure(users(), name, ENAMETOOLONG);
		expect_failure(makers(), name, ENAMETOOLONG);
		expect_failure(replacers(), name, ENAMETOOLONG);
	}

	// WHEN: each part is short, and all together are too long
	std::string deep = directory();

	while (deep.size() < 2 * PATH_MAX) {
		deep += "/directory";
	}

	EXPECT_ERRNO(open(deep.c_str(), O_RDONLY), {ENAMETOOLONG, ENOENT});
}

TEST_F(Name, CannotGoInCircles)
{
	if (!_has_links) {
		GTEST_SKIP() << "this user cannot create symbolic links";
	}

	expect_failure(users(), path("one/file"), ELOOP);
	expect_failure(makers(), path("one/file"), ELOOP);
	expect_failure(replacers(), path("one/file"), ELOOP);
}

TEST_F(Name, CannotLeadThroughALockedDirectory)
{
	if (applies(conformance::limits::permission_bits)) {
		EXPECT_GE(Fd{open(path("locked/file").c_str(), O_CREAT | O_RDWR, 0644)}, 0) << strerror(errno);
		return;
	}

	if (!permissions_apply()) {
		GTEST_SKIP() << "permissions of directories do not stop this user";
	}

	expect_failure(users(), path("locked/file"), EACCES);
	expect_failure(makers(), path("locked/file"), EACCES);
	expect_failure(replacers(), path("locked/file"), EACCES);

	// WHEN: a directory is locked after it has been opened
	const Fd directory{open(path("directory").c_str(), O_RDONLY | O_DIRECTORY)};
	EXPECT_EQ(chmod(path("directory").c_str(), 0), 0);
	EXPECT_ERRNO(fchdir(directory), EACCES);
	EXPECT_EQ(chmod(path("directory").c_str(), 0755), 0);
}

TEST_F(Name, CanBeMadeOnce)
{
	expect_failure(makers(), path("file"), EEXIST);
	expect_failure(makers(), path("directory"), EEXIST);
	EXPECT_EQ(read_file(path("file")), "x");
}

TEST_F(Name, WithASpecialCharacterIsUsedOrRefused)
{
	// GIVEN: files that a name with a backslash would lead to, if that separated directories like a slash
	write_file(path("directory/file"), "y");
	const std::vector<std::string> before = names_in(directory());

	for (const std::string name : {
		     "a:b", "a?b", "a*b", "a<b", "a>b", "a|b", "a\"b", "a\\b", "\\file", "file\\", ".\\file", "directory\\file",
		     "directory\\..\\file", "directory/..\\file", "directory/..\\..\\up"
	     }) {
		// THEN: no function finds something else under it
		expect_failure(users(), path(name), ENOENT);

		if (applies(conformance::limits::file_names)) {
			// THEN: no function makes something else out of it
			expect_failure(makers(), path(name), EILSEQ);
			expect_failure(replacers(), path(name), EILSEQ);

		} else {
			for (const Call &call : makers()) {
				EXPECT_NE(call.call(path(name).c_str()), -1) << call.function << ' ' << name << ": " << strerror(errno);
				EXPECT_EQ(remove(path(name).c_str()), 0);
			}
		}

		EXPECT_EQ(names_in(directory()), before);
		EXPECT_EQ(names_in(path("directory")), std::vector<std::string> {"file"});
	}

	EXPECT_EQ(read_file(path("file")), "x");
	EXPECT_EQ(read_file(path("directory/file")), "y");
}
