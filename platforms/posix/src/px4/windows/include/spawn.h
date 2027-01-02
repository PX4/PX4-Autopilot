/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file spawn.h
 *
 * <spawn.h>: child processes.
 *
 * Limits against POSIX, because Windows cannot copy the state of a process:
 *
 *  - A child starts with no signal blocked and with the default action for all of them. A mask with
 *    signals in it is an error, EINVAL.
 *  - Files and pipes keep their numbers in a child that is a program of this layer or uses a C
 *    runtime. Others get 0, 1 and 2. A socket can only be one of these three.
 *  - There are no process groups, sessions or scheduling attributes, so they are not declared.
 *  - A name that no file has can also be that of a file with ".exe" at the end.
 *  - A program does not start if its path ends in a dot or a space, or if a directory in it ends in one
 *    dot: ENOEXEC. Windows leaves these out when it starts a program, and that would be another one.
 */

#pragma once

#include <px4_posix/linkage.h>

#include <errno.h>
#include <sched.h>
#include <signal.h>
#include <sys/types.h>

#define POSIX_SPAWN_RESETIDS   0x01
#define POSIX_SPAWN_SETSIGDEF  0x04
#define POSIX_SPAWN_SETSIGMASK 0x08

typedef struct {
	short flags;
	sigset_t signals_with_default;
	sigset_t mask;
} posix_spawnattr_t;

struct px4_posix_spawn_actions;

typedef struct {
	struct px4_posix_spawn_actions *actions;
} posix_spawn_file_actions_t;

PX4_POSIX_C_BEGIN

int px4_posix_spawn(pid_t *pid, const char *path, int searches, const posix_spawn_file_actions_t *actions, char *const argv[],
		    char *const envp[]);
int px4_posix_spawn_add_chdir(posix_spawn_file_actions_t *actions, const char *path);
int px4_posix_spawn_add_close(posix_spawn_file_actions_t *actions, int fd);
int px4_posix_spawn_add_dup2(posix_spawn_file_actions_t *actions, int fd, int wanted);
int px4_posix_spawn_add_fchdir(posix_spawn_file_actions_t *actions, int fd);
int px4_posix_spawn_add_open(posix_spawn_file_actions_t *actions, int fd, const char *path, int flags, mode_t mode);
int px4_posix_spawn_actions_destroy(posix_spawn_file_actions_t *actions);
int px4_posix_spawn_actions_init(posix_spawn_file_actions_t *actions);

PX4_POSIX_C_END

PX4_POSIX_INLINE_BEGIN

PX4_POSIX_INLINE int posix_spawn(pid_t *pid, const char *path, const posix_spawn_file_actions_t *actions,
				 const posix_spawnattr_t *attributes, char *const argv[], char *const envp[])
{
	(void)attributes; // a child has what they can ask for
	return px4_posix_spawn(pid, path, 0, actions, argv, envp);
}

PX4_POSIX_INLINE int posix_spawnp(pid_t *pid, const char *file, const posix_spawn_file_actions_t *actions,
				  const posix_spawnattr_t *attributes, char *const argv[], char *const envp[])
{
	(void)attributes;
	return px4_posix_spawn(pid, file, 1, actions, argv, envp);
}

PX4_POSIX_INLINE int posix_spawn_file_actions_addchdir(posix_spawn_file_actions_t *actions, const char *path)
{
	return px4_posix_spawn_add_chdir(actions, path);
}

PX4_POSIX_INLINE int posix_spawn_file_actions_addclose(posix_spawn_file_actions_t *actions, int fd)
{
	return px4_posix_spawn_add_close(actions, fd);
}

PX4_POSIX_INLINE int posix_spawn_file_actions_adddup2(posix_spawn_file_actions_t *actions, int fd, int wanted)
{
	return px4_posix_spawn_add_dup2(actions, fd, wanted);
}

PX4_POSIX_INLINE int posix_spawn_file_actions_addfchdir(posix_spawn_file_actions_t *actions, int fd)
{
	return px4_posix_spawn_add_fchdir(actions, fd);
}

PX4_POSIX_INLINE int posix_spawn_file_actions_addopen(posix_spawn_file_actions_t *actions, int fd, const char *path, int flags,
		mode_t mode)
{
	return px4_posix_spawn_add_open(actions, fd, path, flags, mode);
}

PX4_POSIX_INLINE int posix_spawn_file_actions_destroy(posix_spawn_file_actions_t *actions)
{
	return px4_posix_spawn_actions_destroy(actions);
}

PX4_POSIX_INLINE int posix_spawn_file_actions_init(posix_spawn_file_actions_t *actions)
{
	return px4_posix_spawn_actions_init(actions);
}

PX4_POSIX_INLINE int posix_spawnattr_destroy(posix_spawnattr_t *attributes)
{
	(void)attributes;
	return 0;
}

PX4_POSIX_INLINE int posix_spawnattr_getflags(const posix_spawnattr_t *attributes, short *flags)
{
	*flags = attributes->flags;
	return 0;
}

PX4_POSIX_INLINE int posix_spawnattr_getsigdefault(const posix_spawnattr_t *attributes, sigset_t *signals)
{
	*signals = attributes->signals_with_default;
	return 0;
}

PX4_POSIX_INLINE int posix_spawnattr_getsigmask(const posix_spawnattr_t *attributes, sigset_t *mask)
{
	*mask = attributes->mask;
	return 0;
}

PX4_POSIX_INLINE int posix_spawnattr_init(posix_spawnattr_t *attributes)
{
	attributes->flags = 0;
	attributes->signals_with_default = 0;
	attributes->mask = 0;
	return 0;
}

PX4_POSIX_INLINE int posix_spawnattr_setflags(posix_spawnattr_t *attributes, short flags)
{
	if (flags & ~(POSIX_SPAWN_RESETIDS | POSIX_SPAWN_SETSIGDEF | POSIX_SPAWN_SETSIGMASK)) {
		return EINVAL;
	}

	attributes->flags = flags;
	return 0;
}

PX4_POSIX_INLINE int posix_spawnattr_setsigdefault(posix_spawnattr_t *attributes, const sigset_t *signals)
{
	attributes->signals_with_default = *signals;
	return 0;
}

PX4_POSIX_INLINE int posix_spawnattr_setsigmask(posix_spawnattr_t *attributes, const sigset_t *mask)
{
	attributes->mask = 0;
	return *mask == 0 ? 0 : EINVAL;
}

PX4_POSIX_INLINE_END
