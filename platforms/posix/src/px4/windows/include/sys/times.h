/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file times.h
 *
 * <sys/times.h>. Windows charges processor time in steps of about 16 ms.
 */

#pragma once

#include <px4_posix/linkage.h>

#include <time.h> // clock_t

struct tms {
	clock_t tms_utime;
	clock_t tms_stime;
	clock_t tms_cutime; ///< of child processes that waitpid() has reported
	clock_t tms_cstime;
};

PX4_POSIX_C_BEGIN

clock_t times(struct tms *used); // in units of sysconf(_SC_CLK_TCK)

PX4_POSIX_C_END
