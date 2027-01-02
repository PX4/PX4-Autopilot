/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file pthread.h
 *
 * <pthread.h>: POSIX threads within one process.
 *
 * The functions are ordinary C symbols, because libstdc++ of MinGW GCC calls them: there is one
 * implementation of threads in a program, and winpthreads is not linked.
 *
 * Limits:
 *  - Cancellation is deferred: a thread ends at its next cancellation point. Windows cannot stop a
 *    running thread without damage, so PTHREAD_CANCEL_ASYNCHRONOUS does not exist.
 *  - A thread always has an inaccessible page below its stack, also with a guard size of 0, and at
 *    least 1 MiB of reserved address space.
 *  - A thread that asks for SCHED_FIFO or SCHED_RR gets EPERM, see sched.h.
 *  - With Microsoft's C++ library, and with a GCC that has the thread model win32 (gcc -v), std::thread
 *    does not call pthread_create(). Such a thread can use every function below, but it does not keep
 *    the program alive after pthread_exit() in main(), and pthread_exit() and cancellation end it without
 *    the destructors of the objects on its stack.
 *  - With /EHsc cl.exe and clang-cl assume that no C function throws. A function that calls nothing else
 *    is left without the destructors of its objects then, if its thread ends there. /EHs lets them run.
 *
 * Not declared, because Windows has no counterpart: pthread_atfork() (there is no fork()), the stack
 * of the caller in pthread_attr_setstack(), objects that processes share (WaitOnAddress() works within
 * one), and the priority protocols of mutexes.
 */

#pragma once

#include <px4_posix/threads.h>

#include <sched.h>
#include <time.h>

#define PTHREAD_MUTEX_NORMAL     0
#define PTHREAD_MUTEX_ERRORCHECK 1
#define PTHREAD_MUTEX_RECURSIVE  2
#define PTHREAD_MUTEX_DEFAULT    PTHREAD_MUTEX_NORMAL

#define PTHREAD_MUTEX_STALLED 0
#define PTHREAD_MUTEX_ROBUST  1

#define PTHREAD_PROCESS_PRIVATE 0

#define PTHREAD_CREATE_JOINABLE 0
#define PTHREAD_CREATE_DETACHED 1

#define PTHREAD_INHERIT_SCHED  0
#define PTHREAD_EXPLICIT_SCHED 1

#define PTHREAD_SCOPE_SYSTEM  0
#define PTHREAD_SCOPE_PROCESS 1

#define PTHREAD_CANCEL_ENABLE   0
#define PTHREAD_CANCEL_DISABLE  1
#define PTHREAD_CANCEL_DEFERRED 0
#define PTHREAD_CANCELED        ((void *)-1)

#define PTHREAD_BARRIER_SERIAL_THREAD (-1)

#define PTHREAD_NULL ((pthread_t)0)

// The values that winpthreads uses, see px4_posix/threads.h
#define PTHREAD_MUTEX_INITIALIZER            ((pthread_mutex_t)-1)
#define PTHREAD_ERRORCHECK_MUTEX_INITIALIZER ((pthread_mutex_t)-2)
#define PTHREAD_RECURSIVE_MUTEX_INITIALIZER  ((pthread_mutex_t)-3)
#define PTHREAD_COND_INITIALIZER             ((pthread_cond_t)-1)
#define PTHREAD_RWLOCK_INITIALIZER           ((pthread_rwlock_t)-1)
#define PTHREAD_ONCE_INIT                    0

PX4_POSIX_C_BEGIN

// Threads
int pthread_create(pthread_t *thread, const pthread_attr_t *attr, void *(*start)(void *), void *argument);
int pthread_detach(pthread_t thread);
int pthread_equal(pthread_t a, pthread_t b);
PX4_POSIX_NO_RETURN void pthread_exit(void *result);
int pthread_getcpuclockid(pthread_t thread, clockid_t *clock);
int pthread_getschedparam(pthread_t thread, int *policy, struct sched_param *param);
int pthread_join(pthread_t thread, void **result);
pthread_t pthread_self(void);
int pthread_setschedparam(pthread_t thread, int policy, const struct sched_param *param);

int pthread_attr_destroy(pthread_attr_t *attr);
int pthread_attr_getdetachstate(const pthread_attr_t *attr, int *state);
int pthread_attr_getguardsize(const pthread_attr_t *attr, size_t *size);
int pthread_attr_getschedparam(const pthread_attr_t *attr, struct sched_param *param);
int pthread_attr_getstacksize(const pthread_attr_t *attr, size_t *size);
int pthread_attr_init(pthread_attr_t *attr);
int pthread_attr_setdetachstate(pthread_attr_t *attr, int state);
int pthread_attr_setguardsize(pthread_attr_t *attr, size_t size);
int pthread_attr_setinheritsched(pthread_attr_t *attr, int inherit);
int pthread_attr_setschedparam(pthread_attr_t *attr, const struct sched_param *param);
int pthread_attr_setschedpolicy(pthread_attr_t *attr, int policy);
int pthread_attr_setscope(pthread_attr_t *attr, int scope);
int pthread_attr_setstacksize(pthread_attr_t *attr, size_t size);

// Cancellation
int pthread_cancel(pthread_t thread);
int pthread_setcancelstate(int state, int *old_state);
int pthread_setcanceltype(int type, int *old_type);
void pthread_testcancel(void);

typedef struct px4_posix_cleanup px4_posix_cleanup_t;
void px4_posix_cleanup_push(px4_posix_cleanup_t *entry, void (*routine)(void *), void *argument);
void px4_posix_cleanup_pop(px4_posix_cleanup_t *entry, int execute);
void px4_posix_cleanup_leave(px4_posix_cleanup_t *entry);

struct px4_posix_cleanup {
	void (*routine)(void *);
	void *argument;
	px4_posix_cleanup_t *next;
#ifdef __cplusplus
	~px4_posix_cleanup() { px4_posix_cleanup_leave(this); }
#endif
};

#if defined(_MSC_VER) && !defined(__clang__)
#define PX4_POSIX_MAY_HIDE __pragma(warning(suppress : 4456)) // the entry of a push inside of another one
#else
#define PX4_POSIX_MAY_HIDE
#endif

#define pthread_cleanup_push(routine, argument) \
	do { \
		PX4_POSIX_MAY_HIDE px4_posix_cleanup_t px4_posix_cleanup_entry; \
		px4_posix_cleanup_push(&px4_posix_cleanup_entry, routine, argument)
#define pthread_cleanup_pop(execute) \
	px4_posix_cleanup_pop(&px4_posix_cleanup_entry, execute); \
	} while (0)

// Mutexes
int pthread_mutex_clocklock(pthread_mutex_t *mutex, clockid_t clock, const struct timespec *deadline);
int pthread_mutex_consistent(pthread_mutex_t *mutex);
int pthread_mutex_destroy(pthread_mutex_t *mutex);
int pthread_mutex_init(pthread_mutex_t *mutex, const pthread_mutexattr_t *attr);
int pthread_mutex_lock(pthread_mutex_t *mutex);
int pthread_mutex_timedlock(pthread_mutex_t *mutex, const struct timespec *deadline);
int pthread_mutex_trylock(pthread_mutex_t *mutex);
int pthread_mutex_unlock(pthread_mutex_t *mutex);

int pthread_mutexattr_destroy(pthread_mutexattr_t *attr);
int pthread_mutexattr_getrobust(const pthread_mutexattr_t *attr, int *robust);
int pthread_mutexattr_gettype(const pthread_mutexattr_t *attr, int *type);
int pthread_mutexattr_init(pthread_mutexattr_t *attr);
int pthread_mutexattr_setrobust(pthread_mutexattr_t *attr, int robust);
int pthread_mutexattr_settype(pthread_mutexattr_t *attr, int type);

// Condition variables
int pthread_cond_broadcast(pthread_cond_t *cond);
int pthread_cond_clockwait(pthread_cond_t *cond, pthread_mutex_t *mutex, clockid_t clock, const struct timespec *deadline);
int pthread_cond_destroy(pthread_cond_t *cond);
int pthread_cond_init(pthread_cond_t *cond, const pthread_condattr_t *attr);
int pthread_cond_signal(pthread_cond_t *cond);
int pthread_cond_timedwait(pthread_cond_t *cond, pthread_mutex_t *mutex, const struct timespec *deadline);
int pthread_cond_wait(pthread_cond_t *cond, pthread_mutex_t *mutex);

int pthread_condattr_destroy(pthread_condattr_t *attr);
int pthread_condattr_getclock(const pthread_condattr_t *attr, clockid_t *clock);
int pthread_condattr_init(pthread_condattr_t *attr);
int pthread_condattr_setclock(pthread_condattr_t *attr, clockid_t clock);

// Read-write locks
int pthread_rwlock_clockrdlock(pthread_rwlock_t *lock, clockid_t clock, const struct timespec *deadline);
int pthread_rwlock_clockwrlock(pthread_rwlock_t *lock, clockid_t clock, const struct timespec *deadline);
int pthread_rwlock_destroy(pthread_rwlock_t *lock);
int pthread_rwlock_init(pthread_rwlock_t *lock, const pthread_rwlockattr_t *attr);
int pthread_rwlock_rdlock(pthread_rwlock_t *lock);
int pthread_rwlock_timedrdlock(pthread_rwlock_t *lock, const struct timespec *deadline);
int pthread_rwlock_timedwrlock(pthread_rwlock_t *lock, const struct timespec *deadline);
int pthread_rwlock_tryrdlock(pthread_rwlock_t *lock);
int pthread_rwlock_trywrlock(pthread_rwlock_t *lock);
int pthread_rwlock_unlock(pthread_rwlock_t *lock);
int pthread_rwlock_wrlock(pthread_rwlock_t *lock);

int pthread_rwlockattr_destroy(pthread_rwlockattr_t *attr);
int pthread_rwlockattr_init(pthread_rwlockattr_t *attr);

// Barriers
int pthread_barrier_destroy(pthread_barrier_t *barrier);
int pthread_barrier_init(pthread_barrier_t *barrier, const pthread_barrierattr_t *attr, unsigned int count);
int pthread_barrier_wait(pthread_barrier_t *barrier);

int pthread_barrierattr_destroy(pthread_barrierattr_t *attr);
int pthread_barrierattr_init(pthread_barrierattr_t *attr);

// Spin locks
int pthread_spin_destroy(pthread_spinlock_t *lock);
int pthread_spin_init(pthread_spinlock_t *lock, int pshared);
int pthread_spin_lock(pthread_spinlock_t *lock);
int pthread_spin_trylock(pthread_spinlock_t *lock);
int pthread_spin_unlock(pthread_spinlock_t *lock);

// Data of a thread, and once
void *pthread_getspecific(pthread_key_t key);
int pthread_key_create(pthread_key_t *key, void (*destructor)(void *));
int pthread_key_delete(pthread_key_t key);
int pthread_once(pthread_once_t *once, void (*init)(void));
int pthread_setspecific(pthread_key_t key, const void *value);

// Not in POSIX: names of threads as on Linux, and the number of processors for libstdc++
int pthread_getname_np(pthread_t thread, char *name, size_t size);
int pthread_num_processors_np(void);
int pthread_setname_np(pthread_t thread, const char *name);

PX4_POSIX_C_END
