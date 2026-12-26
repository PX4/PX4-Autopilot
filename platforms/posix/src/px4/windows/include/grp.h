/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file grp.h
 *
 * <grp.h>: the groups of Windows. For the numbers see <pwd.h>. gr_mem is always empty: who belongs to
 * a group of a domain can only be asked at its server.
 */

#pragma once

#include <px4_posix/linkage.h>

#include <sys/types.h>

struct group {
	char *gr_name;
	char *gr_passwd;
	gid_t gr_gid;
	char **gr_mem;
};

PX4_POSIX_C_BEGIN

struct group *px4_posix_getgrgid(gid_t gid);
int px4_posix_getgrgid_r(gid_t gid, struct group *entry, char *buffer, size_t size, struct group **result);
struct group *px4_posix_getgrnam(const char *name);
int px4_posix_getgrnam_r(const char *name, struct group *entry, char *buffer, size_t size, struct group **result);

PX4_POSIX_C_END

PX4_POSIX_INLINE_BEGIN

PX4_POSIX_INLINE struct group *getgrgid(gid_t gid) { return px4_posix_getgrgid(gid); }

PX4_POSIX_INLINE int getgrgid_r(gid_t gid, struct group *entry, char *buffer, size_t size, struct group **result)
{
	return px4_posix_getgrgid_r(gid, entry, buffer, size, result);
}

PX4_POSIX_INLINE struct group *getgrnam(const char *name) { return px4_posix_getgrnam(name); }

PX4_POSIX_INLINE int getgrnam_r(const char *name, struct group *entry, char *buffer, size_t size, struct group **result)
{
	return px4_posix_getgrnam_r(name, entry, buffer, size, result);
}

PX4_POSIX_INLINE_END
