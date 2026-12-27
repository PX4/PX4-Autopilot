/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file status.h
 *
 * The status of a child process, for <sys/wait.h> and <stdlib.h>.
 *
 * Windows knows an exit code of 32 bits and nothing else. A process that kill() has ended, or that
 * Windows has stopped because of a fault, counts as ended by the signal it would get on a POSIX system.
 */

#pragma once

#define WNOHANG    1
#define WUNTRACED  2 // children never stop on Windows, so these two change nothing
#define WCONTINUED 8

#define WEXITSTATUS(status)  (((status) >> 8) & 0xff)
#define WTERMSIG(status)     ((status) & 0x7f)
#define WSTOPSIG(status)     WEXITSTATUS(status)
#define WIFEXITED(status)    (WTERMSIG(status) == 0)
#define WIFSIGNALED(status)  (WTERMSIG(status) != 0 && WTERMSIG(status) != 0x7f)
#define WIFSTOPPED(status)   (((status) & 0xff) == 0x7f)
#define WIFCONTINUED(status) ((status) == 0xffff)
#define WCOREDUMP(status)    ((void)(status), 0)
