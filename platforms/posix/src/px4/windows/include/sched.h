/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file sched.h
 *
 * <sched.h>. Every thread runs with SCHED_OTHER. The other policies exist by name, and asking for one
 * fails with EPERM, as on Linux without the privilege. PX4 expects that (tasks.cpp). The priorities of
 * Windows are no substitute: they starve threads that PX4 needs in every step of the simulation.
 *
 * sched_getscheduler() and sched_rr_get_interval() are not declared.
 */

#pragma once

#include <px4_posix/threads.h>
#include <sys/types.h> // pid_t

#define SCHED_OTHER 0
#define SCHED_FIFO  1
#define SCHED_RR    2

struct sched_param {
	int sched_priority;
};

PX4_POSIX_C_BEGIN

int sched_get_priority_max(int policy);
int sched_get_priority_min(int policy);
int sched_yield(void);

// Every process of Windows counts as one with SCHED_OTHER
int sched_getparam(pid_t pid, struct sched_param *param);
int sched_setparam(pid_t pid, const struct sched_param *param);
int sched_setscheduler(pid_t pid, int policy, const struct sched_param *param);

PX4_POSIX_C_END
