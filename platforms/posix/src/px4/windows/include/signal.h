/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file signal.h
 *
 * POSIX signal declarations on top of the C runtime's <signal.h>.
 *
 * Windows has no signals between threads or processes. sigaction() maps
 * SIGINT and SIGTERM onto the runtime's console handling and only records
 * the other handlers, and pthread_kill(thread, SIGCONT) wakes the thread
 * from usleep()/nanosleep() instead of delivering a signal (see pthread.cpp).
 * The runtime's own signal() rejects the extra numbers below with SIG_ERR.
 */

#pragma once

#include_next <signal.h>
#include <sys/types.h>

// 2, 4, 8, 11, 15, 21 (SIGBREAK) and 22 (SIGABRT) are the C runtime's.
#define SIGHUP    1
#define SIGQUIT   3
#define SIGTRAP   5
#define SIGBUS    7
#define SIGKILL   9
#define SIGUSR1   10
#define SIGUSR2   12
#define SIGPIPE   13
#define SIGALRM   14
#define SIGCHLD   17
#define SIGCONT   18
#define SIGSTOP   19
#define SIGTSTP   20
#define SIGTTIN   24
#define SIGTTOU   25
#define SIGURG    26
#define SIGXCPU   27
#define SIGWINCH  28
#define SIGIO     29
#define SIGSYS    31
#define SIGRTMIN  34
#define SIGRTMAX  63

#define SA_NOCLDSTOP 0x00000001
#define SA_NOCLDWAIT 0x00000002
#define SA_SIGINFO   0x00000004
#define SA_ONSTACK   0x08000000
#define SA_RESTART   0x10000000
#define SA_NODEFER   0x40000000
#define SA_RESETHAND 0x80000000

#define SIG_BLOCK   0
#define SIG_UNBLOCK 1
#define SIG_SETMASK 2

typedef unsigned long long sigset_t;

union sigval {
	int sival_int;
	void *sival_ptr;
};

typedef struct {
	int si_signo;
	int si_code;
	int si_errno;
	pid_t si_pid;
	void *si_addr;
	union sigval si_value;
} siginfo_t;

struct sigaction {
	union {
		void (*sa_handler)(int);
		void (*sa_sigaction)(int, siginfo_t *, void *);
	};
	sigset_t sa_mask;
	int sa_flags;
};

#ifdef __cplusplus
extern "C" {
#endif

int sigaction(int sig, const struct sigaction *act, struct sigaction *oldact);
int sigprocmask(int how, const sigset_t *set, sigset_t *oldset);
int pthread_sigmask(int how, const sigset_t *set, sigset_t *oldset);
int kill(pid_t pid, int sig);

static inline int sigemptyset(sigset_t *set) { *set = 0; return 0; }
static inline int sigfillset(sigset_t *set) { *set = ~(sigset_t)0; return 0; }
static inline int sigaddset(sigset_t *set, int sig) { *set |= (sigset_t)1 << (sig & 63); return 0; }
static inline int sigdelset(sigset_t *set, int sig) { *set &= ~((sigset_t)1 << (sig & 63)); return 0; }
static inline int sigismember(const sigset_t *set, int sig) { return (int)((*set >> (sig & 63)) & 1); }

#ifdef __cplusplus
}
#endif
