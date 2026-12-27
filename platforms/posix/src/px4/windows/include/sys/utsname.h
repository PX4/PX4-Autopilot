/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/** @file utsname.h <sys/utsname.h>: sysname is Windows_NT, as in the variable OS of Windows. */

#pragma once

#include <px4_posix/linkage.h>

struct utsname {
	char sysname[65];
	char nodename[65];
	char release[65]; ///< such as 10.0.22631
	char version[65]; ///< such as "build 22631"
	char machine[65]; ///< x86_64 or aarch64
};

PX4_POSIX_C_BEGIN

int px4_posix_uname(struct utsname *name);

PX4_POSIX_C_END

PX4_POSIX_INLINE_BEGIN

PX4_POSIX_INLINE int uname(struct utsname *name) { return px4_posix_uname(name); }

PX4_POSIX_INLINE_END
