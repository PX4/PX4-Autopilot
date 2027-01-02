/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file test_px4_files.cpp
 *
 * What PX4 does with files, call by call: parameters, logs, dataman, MAVLink FTP and log download, the lock of an
 * instance and the directory of an instance. The names of the functions and files that do it are in the comments.
 */

#include "files.h"
#include "known_limits.h"
#include "processes.h"
#include "reference_gaps.h"

#include <limits.h>
#ifndef LACKS_STATFS
#include <sys/statfs.h>
#endif

#include <atomic>
#include <map>
#include <thread>

using conformance::exists;
using conformance::Fd;
using conformance::names_in;
using conformance::PipedChild;
using conformance::read_file;
using conformance::size_of;
using conformance::spawn;
using conformance::status_of_child;
using conformance::Stopwatch;
using conformance::write_file;

using PX4Files = conformance::TempDirectory;

namespace
{

/** The content of a parameter file: its length in the first four bytes, then `version` again and again. */
std::string parameters(uint32_t version, uint32_t size)
{
	std::string content(reinterpret_cast<const char *>(&size), sizeof(size));

	while (content.size() < size) {
		content.append(reinterpret_cast<const char *>(&version), sizeof(version));
	}

	return content;
}

/** param_export_internal() with the encoder of tinybson: blocks of up to 256 bytes, then the length, then fsync(). */
bool export_parameters(const char *name, const std::string &content)
{
	const int fd = open(name, O_WRONLY | O_CREAT | O_TRUNC, 0666);

	if (fd < 0 || lseek(fd, 0, SEEK_SET) != 0) {
		return false;
	}

	const std::string no_length(4, '\0');
	bool is_done = write(fd, no_length.data(), 4) == 4;

	for (size_t start = 4; start < content.size(); start += 256) {
		const size_t part = std::min<size_t>(256, content.size() - start);
		is_done = is_done && write(fd, content.data() + start, part) == static_cast<ssize_t>(part);
	}

	is_done = is_done && lseek(fd, 0, SEEK_SET) == 0 && write(fd, content.data(), 4) == 4 && fsync(fd) == 0;
	return close(fd) == 0 && is_done;
}

/** param_verify(): reads the file twice through one descriptor. The version if it is complete, otherwise -1. */
long long verify_parameters(const char *name)
{
	const Fd fd{open(name, O_RDONLY)};
	struct stat status;
	uint32_t size = 0;

	if (fd < 0 || fstat(fd, &status) != 0 || read(fd, &size, 4) != 4 || size != status.st_size || lseek(fd, 0, SEEK_SET) != 0) {
		return -1;
	}

	std::string content(size, '\0');

	if (read(fd, content.data(), size) != static_cast<ssize_t>(size)) {
		return -1;
	}

	uint32_t version = 0;
	memcpy(&version, &content[4], sizeof(version));
	return content == parameters(version, size) ? static_cast<long long>(version) : -1;
}

/** param_save_default(): the file, and when that is complete its backup. */
bool save_parameters(const std::string &directory, uint32_t version)
{
	const std::string content = parameters(version, 40000);
	const std::string file = directory + "/parameters.bson", backup = directory + "/parameters_backup.bson";
	return export_parameters(file.c_str(), content) && verify_parameters(file.c_str()) == version
	       && export_parameters(backup.c_str(), content) && verify_parameters(backup.c_str()) == version;
}

} // namespace

/** Saves parameters again and again, and says when it has begun. */
CHILD(save_parameters_forever)
{
	for (uint32_t version = std::stoul(args.at(1)); ; version++) {
		if (!save_parameters(args.at(0), version)) {
			return errno;
		}

		(void)!write(STDOUT_FILENO, "!", 1);
	}
}

TEST_F(PX4Files, ParametersSurviveAKill)
{
	// GIVEN: a first save
	ASSERT_TRUE(save_parameters(directory(), 1));
	long long last = 1;

	for (int round = 0; round < 20; round++) {
		// WHEN: px4 is killed at any moment of a save
		PipedChild child("save_parameters_forever", {directory(), std::to_string(last + 1)});
		EXPECT_EQ(child.hear(), '!');
		std::this_thread::sleep_for(std::chrono::microseconds(700 * round));
		EXPECT_EQ(kill(child.pid, SIGKILL), 0);
		child.finish();

		// THEN: the file or its backup is complete, and not older than the save that was reported
		const long long version = std::max(verify_parameters(path("parameters.bson").c_str()),
						   verify_parameters(path("parameters_backup.bson").c_str()));
		EXPECT_GT(version, last);
		last = std::max(last, version);
	}

	// THEN: the next px4 can write both again at once
	EXPECT_TRUE(save_parameters(directory(), 1000000));
}

TEST_F(PX4Files, ALogCanBeWrittenListedAndRemoved)
{
	// GIVEN: logger/util.cpp and logger.cpp: free space, a directory for the day, a file
#ifndef LACKS_STATFS
	struct statfs volume {};
	ASSERT_EQ(statfs(directory().c_str(), &volume), 0);
	EXPECT_GT(static_cast<uint64_t>(volume.f_bavail) * volume.f_bsize, 0u);
#endif
	ASSERT_EQ(mkdir(path("log").c_str(), 0777), 0);
	EXPECT_ERRNO(mkdir(path("log").c_str(), 0777), EEXIST);

	for (const char *day : {"log/2026-12-23", "log/2026-12-24", "log/sess001"}) {
		ASSERT_EQ(mkdir(path(day).c_str(), 0777), 0);
	}

	const Fd fd{open(path("log/2026-12-24/10_00_00.ulg").c_str(), O_CREAT | O_WRONLY, 0666)};
	ASSERT_GE(fd, 0);

	// WHEN: log_writer_file.cpp writes blocks and flushes them once a second, while MAVLink reads the same file
	const std::string block(4096, 'L');
	std::atomic<bool> is_done{false};
	std::thread reader([&] {
		while (!is_done)
		{
			const Fd other{open(path("log/2026-12-24/10_00_00.ulg").c_str(), O_RDONLY)};
			EXPECT_GE(other, 0);
			std::string data(300, '\0');
			EXPECT_GE(read(other, data.data(), data.size()), 0);
		}
	});

	for (int i = 0; i < 200; i++) {
		EXPECT_EQ(write(fd, block.data(), block.size()), static_cast<ssize_t>(block.size()));

		if (i % 50 == 0) {
			EXPECT_EQ(fsync(fd), 0);
		}
	}

	is_done = true;
	reader.join();
	EXPECT_EQ(size_of(path("log/2026-12-24/10_00_00.ulg")), 200 * 4096);

	// WHEN: remove_directory() clears away a directory while it is open, and another one with a log that is still written
	write_file(path("log/2026-12-23/09_00_00.ulg"), "old");

	for (const char *name : {"log/2026-12-23", "log/2026-12-24"}) {
		DIR *const stream = opendir(path(name).c_str());
		ASSERT_NE(stream, nullptr);

		while (const dirent *entry = readdir(stream)) {
			if (strcmp(entry->d_name, ".") != 0 && strcmp(entry->d_name, "..") != 0) {
				struct stat status;
				const std::string file = path(name) + "/" + entry->d_name;
				EXPECT_EQ(lstat(file.c_str(), &status), 0);
				EXPECT_FALSE(S_ISDIR(status.st_mode));
				EXPECT_EQ(unlink(file.c_str()), 0);
			}
		}

		EXPECT_EQ(closedir(stream), 0);
		EXPECT_EQ(rmdir(path(name).c_str()), 0);
	}

	// THEN: they are gone at once, and the logger does not notice
	EXPECT_EQ(names_in(path("log")), std::vector<std::string> {"sess001"});
	EXPECT_EQ(write(fd, "x", 1), 1);
}

TEST_F(PX4Files, DatamanUsesItsFileAtAnyOffset)
{
	const std::string name = path("dataman");
	EXPECT_ERRNO(access(name.c_str(), F_OK), ENOENT);

	// WHEN: _file_initialize() makes the file and writes behind its end
	Fd fd{open(name.c_str(), O_RDWR | O_CREAT, 0666)};
	ASSERT_GE(fd, 0);
	EXPECT_EQ(lseek(fd, 1000000, SEEK_SET), 1000000);
	EXPECT_EQ(write(fd, "item", 4), 4);
	EXPECT_EQ(fsync(fd), 0);

	// THEN: what was never written is zero, and a read behind the end gives nothing
	char data[8] {'x', 'x', 'x', 'x'};
	EXPECT_EQ(lseek(fd, 500000, SEEK_SET), 500000);
	EXPECT_EQ(read(fd, data, 4), 4);
	EXPECT_EQ(data[0], '\0');
	EXPECT_EQ(lseek(fd, 2000000, SEEK_SET), 2000000);
	EXPECT_EQ(read(fd, data, 4), 0);

	// THEN: the next px4 finds the item
	fd.reset();
	EXPECT_EQ(access(name.c_str(), F_OK), 0);
	fd.reset(open(name.c_str(), O_RDWR | O_CREAT, 0666));
	EXPECT_EQ(lseek(fd, 1000000, SEEK_SET), 1000000);
	EXPECT_EQ(read(fd, data, sizeof(data)), 4);
	EXPECT_EQ(std::string(data, 4), "item");
}

TEST_F(PX4Files, FtpManagesFiles)
{
	// GIVEN: mavlink_ftp.cpp: _workCreateDirectory() and _workOpen() for a new file
	EXPECT_EQ(mkdir(path("dir").c_str(), 0777), 0);
	Fd fd{open(path("dir/new").c_str(), O_CREAT | O_TRUNC | O_WRONLY, 0666)};
	ASSERT_GE(fd, 0);

	// WHEN: _workWrite() gets the parts in any order
	for (int part : {2, 0, 1}) {
		EXPECT_EQ(lseek(fd, part * 100, SEEK_SET), part * 100);
		EXPECT_EQ(write(fd, std::string(100, static_cast<char>('a' + part)).data(), 100), 100);
	}

	fd.reset();
	EXPECT_EQ(read_file(path("dir/new")), std::string(100, 'a') + std::string(100, 'b') + std::string(100, 'c'));

	// THEN: _workList() tells the type and the size of each entry
	std::map<std::string, off_t> entries;
	DIR *const stream = opendir(path("").c_str());
	ASSERT_NE(stream, nullptr);
	errno = 0;

	while (const dirent *entry = readdir(stream)) {
		struct stat status;
		ASSERT_EQ(stat((path("") + entry->d_name).c_str(), &status), 0);
		entries[entry->d_name] = entry->d_type == DT_DIR ? -1 : status.st_size;
		errno = 0;
	}

	EXPECT_EQ(errno, 0);
	EXPECT_EQ(closedir(stream), 0);
	EXPECT_EQ(entries, (std::map<std::string, off_t> {{".", -1}, {"..", -1}, {"dir", -1}}));

	// WHEN: _workTruncateFile(), _workRename() onto a file that somebody reads, _workRemoveFile(), _workRemoveDirectory()
	EXPECT_EQ(truncate(path("dir/new").c_str(), 150), 0);
	EXPECT_EQ(size_of(path("dir/new")), 150);
	write_file(path("dir/old"), "old");
	const Fd reader{open(path("dir/old").c_str(), O_RDONLY)};
	EXPECT_EQ(rename(path("dir/new").c_str(), path("dir/old").c_str()), 0);
	EXPECT_EQ(names_in(path("dir")), std::vector<std::string> {"old"});
	EXPECT_EQ(size_of(path("dir/old")), 150);
	EXPECT_ERRNO(rmdir(path("dir").c_str()), {ENOTEMPTY, EEXIST});
	EXPECT_EQ(unlink(path("dir/old").c_str()), 0);

	// THEN: the directory can go, although the reader still has the old content
	EXPECT_EQ(rmdir(path("dir").c_str()), 0);
	char data[4] {};
	EXPECT_EQ(read(reader, data, 3), 3);
	EXPECT_STREQ(data, "old");
}

TEST_F(PX4Files, TheLogListIsReplacedWhileItIsRead)
{
	// GIVEN: mavlink_log_handler.cpp: init() makes a list under another name and renames it
	const std::string list = path("logdata.txt"), temporary = path("$log$.txt");

	for (int i = 0; i < 30; i++) {
		write_file(path("log" + std::to_string(i) + ".ulg"), std::string(i, 'x'));
	}

	std::vector<long> positions;

	for (int round = 0; round < 3; round++) {
		FILE *const old = fopen(list.c_str(), "r");
		EXPECT_EQ(old != nullptr, round > 0);
		EXPECT_EQ(unlink(list.c_str()), round > 0 ? 0 : -1);
		FILE *const stream = fopen(temporary.c_str(), "w");
		ASSERT_NE(stream, nullptr);
		DIR *const entries = opendir(directory().c_str());

		while (const dirent *entry = readdir(entries)) {
			struct stat status;

			if (entry->d_type == DT_REG && strstr(entry->d_name, ".ulg") && stat(path(entry->d_name).c_str(), &status) == 0) {
				EXPECT_GT(fprintf(stream, "%u %u %s\n", 1000u, static_cast<unsigned>(status.st_size), entry->d_name), 0);
			}
		}

		closedir(entries);
		EXPECT_EQ(fclose(stream), 0);
		EXPECT_EQ(rename(temporary.c_str(), list.c_str()), 0);

		if (old) {
			fclose(old);
		}
	}

	// WHEN: it is read line by line, and once more from a remembered position
	FILE *stream = fopen(list.c_str(), "r");
	ASSERT_NE(stream, nullptr);
	char line[300];
	unsigned time, size;
	unsigned total = 0;
	char name[200];

	while (positions.push_back(ftell(stream)), fgets(line, sizeof(line), stream)) {
		ASSERT_EQ(sscanf(line, "%u %u %199s", &time, &size, name), 3) << line;
		total += size;
	}

	EXPECT_EQ(positions.size(), 31u);
	EXPECT_EQ(total, 435u);
	EXPECT_EQ(fseek(stream, positions[10], SEEK_SET), 0);
	ASSERT_NE(fgets(line, sizeof(line), stream), nullptr);
	ASSERT_EQ(sscanf(line, "%u %u %199s", &time, &size, name), 3);
	EXPECT_EQ(fclose(stream), 0);

	// THEN: a log is sent from any place, in the pieces of LOG_DATA
	stream = fopen(path(name).c_str(), "rb");
	ASSERT_NE(stream, nullptr);
	EXPECT_EQ(fseek(stream, size / 2, SEEK_CUR), 0);
	EXPECT_EQ(fread(line, 1, 90, stream), size - size / 2);
	EXPECT_EQ(fclose(stream), 0);
}

/** main.cpp: get_server_running() of a client, for some time. Counts how often there was an answer. */
CHILD(ask_for_server)
{
	const Stopwatch time;

	while (time.seconds() < std::stod(args.at(1))) {
		const Fd fd{open(args.at(0).c_str(), O_RDWR | O_CREAT, 0666)};
		struct flock lock {};
		lock.l_type = F_WRLCK;
		lock.l_whence = SEEK_SET;

		if (fd < 0 || fcntl(fd, F_GETLK, &lock) == -1) {
			return 1;
		}
	}

	return 0;
}

TEST_F(PX4Files, AClientNeverKeepsAServerFromStarting)
{
	// GIVEN: clients that ask all the time whether a server runs
	const std::string name = path("px4_lock-0");
	std::vector<pid_t> clients;
	clients.reserve(3);

	for (int i = 0; i < 3; i++) {
		clients.push_back(spawn("ask_for_server", {name, "3"}));
	}

	// WHEN: servers start: set_server_running()
	const Stopwatch time;
	int starts = 0, failures = 0;
	double longest = 0;

	while (time.seconds() < 2.5) {
		const Fd fd{open(name.c_str(), O_RDWR | O_CREAT, 0666)};
		struct flock lock {};
		lock.l_type = F_WRLCK;
		lock.l_whence = SEEK_SET;
		const Stopwatch call;
		failures += fcntl(fd, F_SETLK, &lock) == -1;
		longest = std::max(longest, call.ms());
		starts++;
	}

	for (pid_t client : clients) {
		EXPECT_EQ(status_of_child(client), 0);
	}

	// THEN: each one gets the lock, without a noticeable wait
	printf("%d starts, longest %.2f ms\n", starts, longest);
	EXPECT_GT(starts, 20);
	EXPECT_EQ(failures, 0);
	EXPECT_LT(longest, 500);
}

TEST_F(PX4Files, AnInstanceGetsItsDirectory)
{
	if (conformance::wine_version() == 9) {
		GTEST_SKIP() << "Wine 9 cannot make links";
	}

	// GIVEN: main.cpp: mkdir_p() starts at the root, chdir() and getcwd()
	char before[PATH_MAX];
	ASSERT_EQ(getcwd(before, sizeof(before)), before);
	const std::string root = path("rootfs/0");

	for (size_t slash = root.find('/'); slash != std::string::npos; slash = root.find('/', slash + 1)) {
		if (slash > 0) {
			EXPECT_TRUE(mkdir(root.substr(0, slash).c_str(), 0755) == 0 || errno == EEXIST) << root.substr(0, slash) << strerror(errno);
		}
	}

	ASSERT_EQ(mkdir(root.c_str(), 0755), 0);
	ASSERT_EQ(mkdir(path("etc").c_str(), 0755), 0);
	write_file(path("etc/rcS"), "#!/bin/sh");
	ASSERT_EQ(chdir(root.c_str()), 0);

	// WHEN: create_symlinks_if_needed() makes "etc" lead to the source tree, and does it again for the next start
	for (int i = 0; i < 2; i++) {
		struct stat status;

		if (lstat("etc", &status) == 0) {
			EXPECT_TRUE(S_ISLNK(status.st_mode));
			EXPECT_EQ(unlink("etc"), 0);
		}

		EXPECT_EQ(symlink(path("etc").c_str(), "etc"), 0) << strerror(errno); // no right is needed for a directory
	}

	// THEN: the scripts are there
	EXPECT_EQ(read_file("etc/rcS"), "#!/bin/sh");
	write_file("parameters.bson", "x");
	EXPECT_TRUE(exists(path("rootfs/0/parameters.bson")));
	EXPECT_EQ(chdir(before), 0);
}
