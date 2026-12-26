/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file pwd.h
 *
 * <pwd.h>: the accounts of Windows as POSIX users.
 *
 * A uid is the last part of the account's SID. Windows does not guarantee that it is unique, so an
 * account of the computer and one of a domain can have the same. A uid is looked up among the
 * accounts of the domain that the caller belongs to. No uid is 0, because Windows has no user whose
 * access is not checked.
 *
 * pw_passwd is "*". Windows has no function to list all users for getpwent().
 */

#pragma once

#include <px4_posix/linkage.h>

#include <sys/types.h>

struct passwd {
	char *pw_name;
	char *pw_passwd;
	uid_t pw_uid;
	gid_t pw_gid;
	char *pw_gecos;
	char *pw_dir;
	char *pw_shell;
};

PX4_POSIX_C_BEGIN

struct passwd *px4_posix_getpwnam(const char *name);
int px4_posix_getpwnam_r(const char *name, struct passwd *entry, char *buffer, size_t size, struct passwd **result);
struct passwd *px4_posix_getpwuid(uid_t uid);
int px4_posix_getpwuid_r(uid_t uid, struct passwd *entry, char *buffer, size_t size, struct passwd **result);

PX4_POSIX_C_END

PX4_POSIX_INLINE_BEGIN

PX4_POSIX_INLINE struct passwd *getpwnam(const char *name) { return px4_posix_getpwnam(name); }

PX4_POSIX_INLINE int getpwnam_r(const char *name, struct passwd *entry, char *buffer, size_t size, struct passwd **result)
{
	return px4_posix_getpwnam_r(name, entry, buffer, size, result);
}

PX4_POSIX_INLINE struct passwd *getpwuid(uid_t uid) { return px4_posix_getpwuid(uid); }

PX4_POSIX_INLINE int getpwuid_r(uid_t uid, struct passwd *entry, char *buffer, size_t size, struct passwd **result)
{
	return px4_posix_getpwuid_r(uid, entry, buffer, size, result);
}

PX4_POSIX_INLINE_END
