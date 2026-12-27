/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file signal.h
 *
 * <signal.h>: signals within the process.
 *
 * A handler runs in the thread that the signal is for, when this thread blocks in a function of the
 * layer, is blocked in one, or calls pthread_sigmask(), raise() or kill(). Windows cannot interrupt a
 * thread that computes: it runs the handler at its next such call.
 *
 * Signals come from kill(), raise(), sigqueue(), pthread_kill(), timers and the layer itself, from
 * Ctrl+C and the closing of the console (SIGINT, SIGHUP, SIGTERM), and from faults of the program
 * (SIGSEGV, SIGFPE, SIGILL, SIGBUS). Other processes accept SIGKILL, SIGTERM and the test with 0.
 *
 * A shell can start a program with Ctrl+C ignored. The first handler for SIGINT ends that, as in POSIX.
 * Until then the program ignores the key, although sigaction() reports SIG_DFL: Windows does not tell.
 *
 * Windows has no job control and no process groups, and a handler runs on the stack of its thread.
 * So kill() refuses to stop a process, and SA_ONSTACK, SA_NOCLDWAIT, sigaltstack(), stack_t,
 * ucontext_t and killpg() are not declared. The third argument of an SA_SIGINFO handler is null.
 */

#pragma once

#if defined(__GNUC__) || defined(__clang__)
#pragma GCC system_header // POSIX has a function and a structure with the name sigaction, -Wshadow objects
#endif

#include <px4_posix/linkage.h>
#include <px4_posix/threads.h> // sigset_t
#include <sys/types.h>         // pid_t, uid_t

#include <time.h> // struct timespec

typedef int sig_atomic_t;

// The runtime raises SIGINT, SIGILL, SIGFPE, SIGSEGV, SIGTERM and SIGABRT with its own numbers. Most
// others are those of Linux. 6 and 21 stay free, they are SIGABRT_COMPAT and SIGBREAK of the runtime.
#define SIGHUP    1
#define SIGINT    2
#define SIGQUIT   3
#define SIGILL    4
#define SIGTRAP   5
#define SIGBUS    7
#define SIGFPE    8
#define SIGKILL   9
#define SIGUSR1   10
#define SIGSEGV   11
#define SIGUSR2   12
#define SIGPIPE   13
#define SIGALRM   14
#define SIGTERM   15
#define SIGTTIN   16
#define SIGCHLD   17
#define SIGCONT   18
#define SIGSTOP   19
#define SIGTSTP   20
#define SIGABRT   22
#define SIGURG    23
#define SIGXCPU   24
#define SIGXFSZ   25
#define SIGVTALRM 26
#define SIGPROF   27
#define SIGWINCH  28
#define SIGPOLL   29
#define SIGIO     SIGPOLL
#define SIGTTOU   30
#define SIGSYS    31

#define SIGRTMIN 34
#define SIGRTMAX 64
#define NSIG     NSIG_MAX

#define SIG_DFL ((void (*)(int))0)
#define SIG_IGN ((void (*)(int))1)
#define SIG_ERR ((void (*)(int))-1)

#define SIG_BLOCK   0
#define SIG_UNBLOCK 1
#define SIG_SETMASK 2

#define SA_NOCLDSTOP 0x00000001
#define SA_SIGINFO   0x00000004
#define SA_RESTART   0x10000000
#define SA_NODEFER   0x40000000
#define SA_RESETHAND 0x20000000

#define SIGEV_SIGNAL 0
#define SIGEV_NONE   1
#define SIGEV_THREAD 2

#define SIG2STR_MAX 32

// si_code: not above 0 if a function sent the signal
#define SI_USER    0
#define SI_QUEUE   (-1)
#define SI_TIMER   (-2)
#define SI_MESGQ   (-3)
#define SI_ASYNCIO (-4)

#define ILL_ILLOPC 1
#define ILL_ILLOPN 2
#define ILL_ILLADR 3
#define ILL_ILLTRP 4
#define ILL_PRVOPC 5
#define ILL_PRVREG 6
#define ILL_COPROC 7
#define ILL_BADSTK 8

#define FPE_INTDIV 1
#define FPE_INTOVF 2
#define FPE_FLTDIV 3
#define FPE_FLTOVF 4
#define FPE_FLTUND 5
#define FPE_FLTRES 6
#define FPE_FLTINV 7
#define FPE_FLTSUB 8

#define SEGV_MAPERR 1
#define SEGV_ACCERR 2

#define BUS_ADRALN 1
#define BUS_ADRERR 2
#define BUS_OBJERR 3

#define TRAP_BRKPT 1
#define TRAP_TRACE 2

#define CLD_EXITED    1
#define CLD_KILLED    2
#define CLD_DUMPED    3
#define CLD_TRAPPED   4
#define CLD_STOPPED   5
#define CLD_CONTINUED 6

union sigval {
	int sival_int;
	void *sival_ptr;
};

typedef struct {
	int si_signo;
	int si_code;
	int si_errno;
	pid_t si_pid;
	uid_t si_uid;
	int si_status;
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

struct sigevent {
	int sigev_notify;
	int sigev_signo;
	union sigval sigev_value;
	void (*sigev_notify_function)(union sigval);
	pthread_attr_t *sigev_notify_attributes;
};

PX4_POSIX_C_BEGIN

int kill(pid_t pid, int number);
void psiginfo(const siginfo_t *info, const char *message);
void psignal(int number, const char *message);
int pthread_kill(pthread_t thread, int number);
int pthread_sigmask(int how, const sigset_t *set, sigset_t *old_set);
int sig2str(int number, char *name);
int sigaction(int number, const struct sigaction *action, struct sigaction *old_action);
int sigaddset(sigset_t *set, int number);
int sigdelset(sigset_t *set, int number);
int sigemptyset(sigset_t *set);
int sigfillset(sigset_t *set);
int sigismember(const sigset_t *set, int number);
int sigpending(sigset_t *set);
int sigprocmask(int how, const sigset_t *set, sigset_t *old_set);
int sigqueue(pid_t pid, int number, union sigval value);
int sigsuspend(const sigset_t *set);
int sigtimedwait(const sigset_t *set, siginfo_t *info, const struct timespec *timeout);
int sigwait(const sigset_t *set, int *number);
int sigwaitinfo(const sigset_t *set, siginfo_t *info);
int str2sig(const char *name, int *number);

int px4_posix_raise(int number);
void (*px4_posix_signal(int number, void (*handler)(int)))(int);

PX4_POSIX_C_END

#ifndef PX4_POSIX_RUNTIME_SIGNAL // signal.cpp uses the functions of the C runtime

PX4_POSIX_INLINE_BEGIN

PX4_POSIX_INLINE int raise(int number) { return px4_posix_raise(number); }

PX4_POSIX_INLINE void (*signal(int number, void (*handler)(int)))(int)
{
	return px4_posix_signal(number, handler);
}

PX4_POSIX_INLINE_END

#endif
