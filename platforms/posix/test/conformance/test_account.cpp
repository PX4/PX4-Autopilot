/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file test_account.cpp
 *
 * Users and groups, the machine and its limits.
 */

#include "conformance.h"
#include "known_limits.h"
#include "reference_gaps.h"

#include <grp.h>
#include <limits.h>
#include <pwd.h>
#include <string.h>
#include <sys/random.h>
#include <sys/resource.h>


namespace
{

/** Containers often run with a user who is in no database. Such a system has the file, but not the entry. */
bool is_unknown_user()
{
	return getpwuid(getuid()) == nullptr && access("/etc/passwd", F_OK) == 0;
}

} // namespace

TEST(Account, TheProcessHasIds)
{
	const uid_t user = getuid();
	const gid_t group = getgid();
	EXPECT_EQ(getuid(), user);
	EXPECT_EQ(geteuid(), user);
	EXPECT_EQ(getgid(), group);
	EXPECT_EQ(getegid(), group);
#ifndef LACKS_GETRESUID
	uid_t users[3] {};
	EXPECT_EQ(getresuid(&users[0], &users[1], &users[2]), 0);
	gid_t groups[3] {};
	EXPECT_EQ(getresgid(&groups[0], &groups[1], &groups[2]), 0);

	for (int i = 0; i < 3; i++) {
		EXPECT_EQ(users[i], user);
		EXPECT_EQ(groups[i], group);
	}

#endif

	// THEN: the supplementary groups can be counted and read
	const int count = getgroups(0, nullptr);
	ASSERT_GE(count, 0);
	std::vector<gid_t> all(count + 1);
	EXPECT_EQ(getgroups(count + 1, all.data()), count);

	if (count > 1) {
		EXPECT_ERRNO(getgroups(count - 1, all.data()), EINVAL);
	}
}

TEST(Account, AUserCanBeFoundByNumberAndName)
{
	if (is_unknown_user()) {
		GTEST_SKIP() << "the user of this container is in no database";
	}

	const passwd *entry = getpwuid(getuid());
	ASSERT_NE(entry, nullptr);
	EXPECT_EQ(entry->pw_uid, getuid());
	EXPECT_STRNE(entry->pw_name, "");
	EXPECT_NE(entry->pw_dir, nullptr);
	EXPECT_NE(entry->pw_shell, nullptr);
	const std::string name = entry->pw_name;

	// THEN: the name leads back
	entry = getpwnam(name.c_str());
	ASSERT_NE(entry, nullptr);
	EXPECT_EQ(entry->pw_uid, getuid());
	EXPECT_EQ(entry->pw_name, name);

	// THEN: the reentrant functions say the same, into the memory of the caller
	passwd own{};
	passwd *result = nullptr;
	char buffer[4096];

	for (int error : {getpwuid_r(getuid(), &own, buffer, sizeof(buffer), &result), getpwnam_r(name.c_str(), &own, buffer, sizeof(buffer), &result)}) {
		EXPECT_EQ(error, 0);
		ASSERT_EQ(result, &own);
		EXPECT_EQ(own.pw_name, name);
		EXPECT_TRUE(own.pw_name >= buffer && own.pw_name < buffer + sizeof(buffer));
	}

	EXPECT_EQ(getpwuid_r(getuid(), &own, buffer, 1, &result), ERANGE);
	EXPECT_EQ(result, nullptr);
	EXPECT_EQ(getpwnam_r(name.c_str(), &own, buffer, 1, &result), ERANGE);

	// THEN: the name of the session is that of the user, if there is a session
	char login[256] {};

	if (getlogin_r(login, sizeof(login)) == 0) {
		EXPECT_STRNE(login, "");
		EXPECT_STREQ(getlogin(), login);
		EXPECT_EQ(getlogin_r(login, 1), ERANGE);
	}
}

TEST(Account, AnUnknownUserIsNoError)
{
	errno = 0;
	EXPECT_EQ(getpwuid(static_cast<uid_t>(423456789)), nullptr);
	EXPECT_EQ(getpwnam("conformance-nobody"), nullptr);
	passwd own{};
	passwd *result = &own;
	char buffer[4096];
	EXPECT_EQ(getpwuid_r(static_cast<uid_t>(423456789), &own, buffer, sizeof(buffer), &result), 0);
	EXPECT_EQ(result, nullptr);
	result = &own;
	EXPECT_EQ(getpwnam_r("conformance-nobody", &own, buffer, sizeof(buffer), &result), 0);
	EXPECT_EQ(result, nullptr);
}

TEST(Account, AGroupCanBeFoundByNumberAndName)
{
	EXPECT_EQ(getgrgid(static_cast<gid_t>(423456789)), nullptr);
	EXPECT_EQ(getgrnam("conformance-nobody"), nullptr);
	group own{};
	group *result = &own;
	std::vector<char> buffer(65536);
	EXPECT_EQ(getgrgid_r(static_cast<gid_t>(423456789), &own, buffer.data(), buffer.size(), &result), 0);
	EXPECT_EQ(result, nullptr);

	const group *entry = getgrgid(getgid());

	if (!entry && access("/etc/group", F_OK) == 0) {
		GTEST_SKIP() << "the group of this container is in no database";
	}

	ASSERT_NE(entry, nullptr);
	EXPECT_EQ(entry->gr_gid, getgid());
	EXPECT_NE(entry->gr_mem, nullptr);
	const std::string name = entry->gr_name;
	EXPECT_NE(name, "");
	entry = getgrnam(name.c_str());
	ASSERT_NE(entry, nullptr);
	EXPECT_EQ(entry->gr_gid, getgid());
	EXPECT_EQ(getgrgid_r(getgid(), &own, buffer.data(), buffer.size(), &result), 0);
	EXPECT_EQ(result, &own);
	EXPECT_EQ(own.gr_name, name);
	EXPECT_EQ(getgrnam_r(name.c_str(), &own, buffer.data(), buffer.size(), &result), 0);
	EXPECT_EQ(result, &own);
	EXPECT_EQ(getgrgid_r(getgid(), &own, buffer.data(), 1, &result), ERANGE);
	EXPECT_EQ(getgrnam_r(name.c_str(), &own, buffer.data(), 1, &result), ERANGE);
}

TEST(Machine, HasANameAndANumber)
{
	std::string name(sysconf(_SC_HOST_NAME_MAX) + 1, '\0');
	EXPECT_EQ(gethostname(name.data(), name.size()), 0);
	EXPECT_NE(name[0], '\0');
	EXPECT_EQ(gethostid(), gethostid());

	// THEN: a short buffer is an error or has the beginning
	char start[2] {};
	errno = 0;

	if (gethostname(start, 1) == -1) {
		EXPECT_EQ(errno, ENAMETOOLONG);

	} else {
		EXPECT_TRUE(start[0] == name[0] || start[0] == '\0');
	}
}

TEST(Machine, GivesRandomBytes)
{
	// THEN: two draws of 32 bytes are never the same
	unsigned char first[32] {}, second[32] {}, nothing[32] {};
	EXPECT_EQ(getentropy(first, sizeof(first)), 0);
	EXPECT_EQ(getentropy(second, sizeof(second)), 0);
	EXPECT_NE(memcmp(first, second, sizeof(first)), 0);
	EXPECT_NE(memcmp(first, nothing, sizeof(first)), 0);
	unsigned char many[257];
	EXPECT_EQ(getentropy(many, 256), 0);
#ifndef LACKS_GETENTROPY_EINVAL
	EXPECT_ERRNO(getentropy(many, 257), EINVAL);
#else
	EXPECT_ERRNO(getentropy(many, 257), EIO);
#endif
#ifndef LACKS_GETRANDOM
	EXPECT_EQ(getrandom(second, sizeof(second), 0), static_cast<ssize_t>(sizeof(second)));
	EXPECT_NE(memcmp(first, second, sizeof(first)), 0);
	EXPECT_EQ(getrandom(many, sizeof(many), GRND_NONBLOCK), static_cast<ssize_t>(sizeof(many)));
	EXPECT_ERRNO(getrandom(many, 1, 0x7000), EINVAL);
#endif
}

TEST(Machine, TellsItsLimits)
{
	const long page = sysconf(_SC_PAGESIZE);
	EXPECT_GE(page, 4096);
	EXPECT_EQ(page & (page - 1), 0);
	EXPECT_EQ(sysconf(_SC_PAGE_SIZE), page);
	EXPECT_EQ(getpagesize(), page);
	const long configured = sysconf(_SC_NPROCESSORS_CONF), online = sysconf(_SC_NPROCESSORS_ONLN);
	EXPECT_GE(online, 1);
	EXPECT_GE(configured, online);
	EXPECT_GE(sysconf(_SC_CLK_TCK), 1);
	EXPECT_GE(sysconf(_SC_OPEN_MAX), _POSIX_OPEN_MAX);
	EXPECT_GE(sysconf(_SC_IOV_MAX), _XOPEN_IOV_MAX);
	EXPECT_GT(sysconf(_SC_HOST_NAME_MAX), 0);
	EXPECT_GE(sysconf(_SC_LOGIN_NAME_MAX), _POSIX_LOGIN_NAME_MAX);
	EXPECT_GE(sysconf(_SC_ARG_MAX), _POSIX_ARG_MAX);
	EXPECT_GE(sysconf(_SC_THREAD_KEYS_MAX), _POSIX_THREAD_KEYS_MAX);
	EXPECT_GE(sysconf(_SC_THREAD_STACK_MIN), 0);
	EXPECT_GE(sysconf(_SC_VERSION), 200112);
	EXPECT_GT(sysconf(_SC_THREADS), 0);
#ifndef LACKS_SC_MONOTONIC_CLOCK
	EXPECT_GE(sysconf(_SC_MONOTONIC_CLOCK), 0);
#endif

	// THEN: a limit that does not exist is no error, a name that does not exist is one
	errno = 0;
	const long children = sysconf(_SC_CHILD_MAX);
	EXPECT_TRUE(children > 0 || (children == -1 && errno == 0)) << children << " " << errno;
	EXPECT_ERRNO(sysconf(9999), EINVAL);

	char path[1000] {};
	const size_t length = confstr(_CS_PATH, path, sizeof(path));
	EXPECT_EQ(length, strlen(path) + 1);
	EXPECT_GT(length, 1u);
	errno = 0;
	EXPECT_EQ(confstr(9999, path, sizeof(path)), 0u);
	EXPECT_EQ(errno, EINVAL);
}

TEST(Machine, TellsWhatAProcessMayUse)
{
	rlimit limit{};
	EXPECT_EQ(getrlimit(RLIMIT_NOFILE, &limit), 0);
	EXPECT_LE(limit.rlim_cur, limit.rlim_max);
	EXPECT_EQ(static_cast<rlim_t>(sysconf(_SC_OPEN_MAX)), limit.rlim_cur);

	for (int resource : {RLIMIT_AS, RLIMIT_CORE, RLIMIT_CPU, RLIMIT_DATA, RLIMIT_FSIZE, RLIMIT_STACK}) {
		EXPECT_EQ(getrlimit(resource, &limit), 0) << resource;
		EXPECT_TRUE(limit.rlim_cur <= limit.rlim_max || limit.rlim_max == RLIM_INFINITY) << resource;

		// THEN: what is set already can be set
		EXPECT_EQ(setrlimit(resource, &limit), 0) << resource;
	}

	EXPECT_ERRNO(getrlimit(static_cast<decltype(RLIMIT_AS)>(9999), &limit), EINVAL);
	rlimit wrong{2, 1};
	EXPECT_ERRNO(setrlimit(RLIMIT_CORE, &wrong), EINVAL);

	// THEN: only the superuser can raise the upper limit
	EXPECT_EQ(getrlimit(RLIMIT_NOFILE, &limit), 0);

	if (geteuid() != 0 && limit.rlim_max != RLIM_INFINITY) {
		limit.rlim_max++;
		EXPECT_ERRNO(setrlimit(RLIMIT_NOFILE, &limit), EPERM);
	}
}
