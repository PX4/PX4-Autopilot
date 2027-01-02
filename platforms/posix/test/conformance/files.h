/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file files.h
 *
 * Small helpers for tests with files.
 */

#pragma once

#include "conformance.h"

#include <dirent.h>
#include <fcntl.h>
#include <string.h>
#include <sys/stat.h>

#include <algorithm>

namespace conformance
{

/** Creates a file or replaces its content. */
inline void write_file(const std::string &path, const std::string &content)
{
	const Fd fd{open(path.c_str(), O_CREAT | O_TRUNC | O_WRONLY, 0666)};
	EXPECT_GE(fd, 0) << path << ": " << strerror(errno);
	EXPECT_EQ(write(fd, content.data(), content.size()), static_cast<ssize_t>(content.size()));
}

inline std::string read_file(const std::string &path)
{
	const Fd fd{open(path.c_str(), O_RDONLY)};
	EXPECT_GE(fd, 0) << path << ": " << strerror(errno);
	std::string content;
	char block[4096];
	ssize_t length;

	while ((length = read(fd, block, sizeof(block))) > 0) {
		content.append(block, length);
	}

	EXPECT_EQ(length, 0);
	return content;
}

inline bool exists(const std::string &path)
{
	struct stat status {};
	return lstat(path.c_str(), &status) == 0;
}

inline struct stat status_of(const std::string &path)
{
	struct stat status {};
	EXPECT_EQ(stat(path.c_str(), &status), 0) << path << ": " << strerror(errno);
	return status;
}

inline off_t size_of(const std::string &path) { return status_of(path).st_size; }

/** The names in a directory without "." and "..", sorted. */
inline std::vector<std::string> names_in(const std::string &path)
{
	std::vector<std::string> names;
	DIR *const stream = opendir(path.c_str());
	EXPECT_NE(stream, nullptr) << path << ": " << strerror(errno);

	if (stream) {
		while (const dirent *entry = readdir(stream)) {
			if (strcmp(entry->d_name, ".") != 0 && strcmp(entry->d_name, "..") != 0) {
				names.emplace_back(entry->d_name);
			}
		}

		EXPECT_EQ(closedir(stream), 0);
	}

	std::sort(names.begin(), names.end());
	return names;
}

/** Permissions do not stop the superuser, as in many containers. */
inline bool permissions_apply() { return geteuid() != 0; }

} // namespace conformance
