/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file resource.h
 *
 * <sys/resource.h>.
 *
 * The limits can be read. Windows has no limits that a process sets for itself: setrlimit() accepts the
 * values that are in effect and refuses others. getpriority(), getrusage() and setpriority() are not declared.
 */

#pragma once

#include <px4_posix/linkage.h>

#include <stdint.h>

typedef uint64_t rlim_t;

#define RLIM_INFINITY  (~(rlim_t)0)
#define RLIM_SAVED_MAX RLIM_INFINITY
#define RLIM_SAVED_CUR RLIM_INFINITY

#define RLIMIT_CPU    0
#define RLIMIT_FSIZE  1
#define RLIMIT_DATA   2
#define RLIMIT_STACK  3
#define RLIMIT_CORE   4
#define RLIMIT_NOFILE 7
#define RLIMIT_AS     9

struct rlimit {
	rlim_t rlim_cur;
	rlim_t rlim_max;
};

PX4_POSIX_C_BEGIN

int getrlimit(int resource, struct rlimit *limit);
int setrlimit(int resource, const struct rlimit *limit);

PX4_POSIX_C_END
