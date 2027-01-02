/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file threads.h
 *
 * Types and functions of threads, signals and time that more than one POSIX header needs.
 *
 * The libstdc++ of a MinGW GCC with the thread model posix is compiled against winpthreads. std::mutex,
 * std::condition_variable, std::shared_mutex and std::thread contain the types below, and code inside
 * libstdc++.a creates and uses them. So they have the size and the initialisers of winpthreads, with
 * every compiler. No object owns memory or a handle: std::mutex never calls pthread_mutex_destroy().
 */

#pragma once

#include <px4_posix/linkage.h>

#include <stddef.h>
#include <stdint.h>

typedef int clockid_t;
typedef void *timer_t;
typedef uint64_t sigset_t; // signal n is bit n - 1

typedef uintptr_t pthread_t; // never 0, and never used twice
typedef intptr_t pthread_mutex_t;
typedef intptr_t pthread_cond_t;
typedef intptr_t pthread_rwlock_t;
typedef intptr_t pthread_barrier_t;
typedef intptr_t pthread_spinlock_t;
typedef long pthread_once_t;
typedef unsigned int pthread_key_t;

typedef unsigned int pthread_mutexattr_t;
typedef int pthread_condattr_t;
typedef int pthread_rwlockattr_t;
typedef int pthread_barrierattr_t;

typedef struct pthread_attr_t {
	size_t stack_size;
	size_t guard_size;
	int priority;
	unsigned char detach_state;
	unsigned char inherit_sched;
	unsigned char policy;
} pthread_attr_t;

// <limits.h>, except what the machine alone limits
#define PTHREAD_DESTRUCTOR_ITERATIONS 4
#define PTHREAD_KEYS_MAX              128
#define PTHREAD_STACK_MIN             16384
#define SEM_VALUE_MAX                 0x7fffffff
#define DELAYTIMER_MAX                0x7fffffff
#define TIMER_MAX                     64
#define NSIG_MAX                      65
#define RTSIG_MAX                     31
#define SIGQUEUE_MAX                  128

PX4_POSIX_C_BEGIN

// <unistd.h>
unsigned int sleep(unsigned int seconds);
int usleep(unsigned int microseconds);
int pause(void);

// <stdlib.h>
PX4_POSIX_NO_RETURN void px4_posix_abort(void);

PX4_POSIX_C_END
