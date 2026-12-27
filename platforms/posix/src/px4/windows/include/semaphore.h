/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file semaphore.h
 *
 * <semaphore.h>: unnamed semaphores within one process.
 *
 * Not declared: sem_open(), sem_close() and sem_unlink(). A named semaphore of Windows disappears with
 * its last handle, one of POSIX stays until sem_unlink(). sem_init() with pshared fails with ENOSYS.
 */

#pragma once

#include <px4_posix/threads.h>

#include <time.h>

typedef intptr_t sem_t;

PX4_POSIX_C_BEGIN

int sem_clockwait(sem_t *semaphore, clockid_t clock, const struct timespec *deadline);
int sem_destroy(sem_t *semaphore);
int sem_getvalue(sem_t *semaphore, int *value);
int sem_init(sem_t *semaphore, int pshared, unsigned int value);
int sem_post(sem_t *semaphore);
int sem_timedwait(sem_t *semaphore, const struct timespec *deadline);
int sem_trywait(sem_t *semaphore);
int sem_wait(sem_t *semaphore);

PX4_POSIX_C_END
