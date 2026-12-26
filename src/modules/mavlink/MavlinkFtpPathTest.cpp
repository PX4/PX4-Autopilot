/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * Tests the two checks that keep the MAVLink file transfer in its directories. _validatePath() is asked for every path,
 * _validatePathIsWritable() also for those that a client wants to change.
 */

#include <gtest/gtest.h>

#include <dirent.h>
#include <fcntl.h>
#include <stdlib.h>
#include <string.h>
#include <string>
#include <sys/stat.h>
#include <unistd.h>
#include <vector>

#include "mavlink_ftp.h"
#include "mavlink_main.h"

class MavlinkFtpPathTest : public ::testing::Test
{
protected:
	bool canRead(const std::string &path) { return _ftp._validatePath(path.c_str()); }
	bool canWrite(const std::string &path) { return canRead(path) && _ftp._validatePathIsWritable(path.c_str()); }

private:
	// Neither check uses the link, so there is none
	alignas(Mavlink) unsigned char _no_link[sizeof(Mavlink)] {};
	MavlinkFTP _ftp{*reinterpret_cast<Mavlink *>(_no_link)};
};

static std::vector<std::string> namesIn(const char *directory)
{
	std::vector<std::string> names;
	DIR *const stream = opendir(directory);

	while (const dirent *entry = stream ? readdir(stream) : nullptr) {
		if (strcmp(entry->d_name, ".") != 0 && strcmp(entry->d_name, "..") != 0) {
			names.emplace_back(entry->d_name);
		}
	}

	if (stream) {
		closedir(stream);
	}

	return names;
}

TEST_F(MavlinkFtpPathTest, NoPathLeadsUp)
{
	// WHEN: a path has a parent directory at its start, in the middle or at its end
	// THEN: it is refused
	EXPECT_FALSE(canRead(".."));
	EXPECT_FALSE(canRead("../x"));
	EXPECT_FALSE(canRead(PX4_ROOTFSDIR "/../x"));
	EXPECT_FALSE(canRead(PX4_ROOTFSDIR "/etc/../../x"));
	EXPECT_FALSE(canRead(PX4_ROOTFSDIR "/etc//../x"));
	EXPECT_FALSE(canRead(PX4_ROOTFSDIR "/etc/.."));
	EXPECT_FALSE(canWrite(PX4_STORAGEDIR "/.."));
	EXPECT_FALSE(canWrite(PX4_STORAGEDIR "/log/../../x"));

	// WHEN: a name only starts or ends with two dots
	// THEN: it is a name like any other
	EXPECT_TRUE(canRead(PX4_ROOTFSDIR "/etc/..hidden"));
	EXPECT_TRUE(canRead(PX4_ROOTFSDIR "/etc/more..."));
	EXPECT_TRUE(canWrite(PX4_STORAGEDIR "/a../b"));
}

TEST_F(MavlinkFtpPathTest, OnlyTheStorageIsWritable)
{
	// WHEN: a client wants to change something in the storage directory
	// THEN: it can
	EXPECT_TRUE(canWrite(PX4_STORAGEDIR "/x"));
	EXPECT_TRUE(canWrite(PX4_STORAGEDIR "/log/x"));

	// WHEN: it wants to change the storage directory itself, or something next to it
	// THEN: it can only read there
	for (const char *path : {PX4_STORAGEDIR, PX4_STORAGEDIR "2/x", PX4_ROOTFSDIR "/etc/x", PX4_ROOTFSDIR "/x", "/etc/x", "x"}) {
		EXPECT_FALSE(canWrite(path)) << path;
		EXPECT_TRUE(canRead(path)) << path;
	}
}

TEST_F(MavlinkFtpPathTest, WhatIsWritableIsInTheStorage)
{
	// GIVEN: a root directory with nothing but the storage directory, two directories down
	char start[1024];
	char top[] = "mavlink_ftp_XXXXXX";
	ASSERT_NE(getcwd(start, sizeof(start)), nullptr);
	ASSERT_NE(mkdtemp(top), nullptr);
	ASSERT_EQ(chdir(top), 0);
	ASSERT_EQ(mkdir("above", 0777), 0);
	ASSERT_EQ(chdir("above"), 0);
	ASSERT_EQ(mkdir("root", 0777), 0);
	ASSERT_EQ(chdir("root"), 0);
	ASSERT_EQ(mkdir(PX4_STORAGEDIR, 0777), 0);
	ASSERT_EQ(mkdir(PX4_STORAGEDIR "/log", 0777), 0);

	// WHEN: a client creates files with names that lead out of it, if slashes and backslashes separate directories. For
	// POSIX a backslash is a letter like others, and Windows has no names with one
	for (const char *name : {
		     "/x", "/../x", "/../../x", "/log/../../x", "/..\\x", "/..\\..\\x", "/log/..\\..\\x", "/log\\..\\..\\x",
		     "\\..\\x", "/\\x", "/C:\\x"
	     }) {
		const std::string path = std::string(PX4_STORAGEDIR) + name;
		const int fd = canWrite(path) ? open(path.c_str(), O_CREAT | O_WRONLY, 0666) : -1;

		if (fd >= 0) {
			close(fd);
		}
	}

	// THEN: they are in the storage directory, or they do not exist
	EXPECT_EQ(namesIn("."), std::vector<std::string> {strrchr(PX4_STORAGEDIR, '/') + 1});
	EXPECT_EQ(namesIn(".."), std::vector<std::string> {"root"});
	EXPECT_EQ(namesIn("../.."), std::vector<std::string> {"above"});
	EXPECT_EQ(access(PX4_STORAGEDIR "/x", F_OK), 0);

	for (const char *directory : {PX4_STORAGEDIR "/log", PX4_STORAGEDIR}) {
		for (const std::string &name : namesIn(directory)) {
			remove((std::string(directory) + "/" + name).c_str());
		}
	}

	EXPECT_EQ(rmdir(PX4_STORAGEDIR), 0);
	EXPECT_EQ(chdir(start), 0);
	EXPECT_EQ(rmdir((std::string(top) + "/above/root").c_str()), 0);
	EXPECT_EQ(rmdir((std::string(top) + "/above").c_str()), 0);
	EXPECT_EQ(rmdir(top), 0);
}
