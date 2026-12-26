/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file absent.cpp
 *
 * What the layer leaves out on purpose, with the reason. Code that uses one of these does not compile on Windows,
 * which tells its author more than a function that pretends to work. The list for the documentation is this one.
 *
 * Each line below adds an overload that takes anything, in a namespace that is searched as well. As long as the name
 * is not declared elsewhere, a call chooses that overload. If somebody adds the function, the call finds it, and the
 * build stops with the name and the reason. The file is built for Windows only: on Linux most lines have to fail, and
 * that is how they are tested.
 */

#include <arpa/inet.h>
#include <ctype.h>
#include <fcntl.h>
#include <grp.h>
#include <locale.h>
#include <netinet/in.h>
#include <pthread.h>
#include <pwd.h>
#include <sched.h>
#include <semaphore.h>
#include <signal.h>
#include <spawn.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/mount.h>
#include <sys/resource.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

#include <type_traits>

namespace fallback
{
struct Missing {};
}

using namespace fallback;

#define ABSENT(name, arguments, reason) \
	namespace fallback { Missing name(...); } \
	static_assert(std::is_same<decltype(name arguments), fallback::Missing>::value, #name "() must not be declared. " reason)

/** The same for a constant. Its declaration elsewhere makes the name ambiguous. */
#define ABSENT_CONSTANT(name, reason) \
	namespace fallback { extern Missing name; } \
	static_assert(std::is_same<decltype(name), fallback::Missing>::value, #name " must not be defined. " reason)

// Arguments of the right types. Nothing here is ever called, so they are not defined anywhere
extern char *text;
extern char **texts;
extern const char *constant;
extern int number;
extern int *numbers;
extern size_t size;
extern pthread_attr_t *attributes;
extern void *memory;
extern void **memories;

ABSENT(fork, (), "Windows cannot copy a process");
ABSENT(_Fork, (), "Windows cannot copy a process");
ABSENT(vfork, (), "Windows cannot copy a process");
ABSENT(daemon, (0, 0), "Windows cannot copy a process");
ABSENT(pthread_atfork, (nullptr, nullptr, nullptr), "Windows cannot copy a process");

ABSENT(execl, (constant, constant, nullptr), "Windows cannot replace the program of a process: use posix_spawn()");
ABSENT(execle, (constant, constant, nullptr, texts), "Windows cannot replace the program of a process: use posix_spawn()");
ABSENT(execlp, (constant, constant, nullptr), "Windows cannot replace the program of a process: use posix_spawnp()");
ABSENT(execv, (constant, texts), "Windows cannot replace the program of a process: use posix_spawn()");
ABSENT(execve, (constant, texts, texts), "Windows cannot replace the program of a process: use posix_spawn()");
ABSENT(execvp, (constant, texts), "Windows cannot replace the program of a process: use posix_spawnp()");
ABSENT(fexecve, (0, texts, texts), "Windows cannot replace the program of a process: use posix_spawn()");

ABSENT(setuid, (0), "a Windows process cannot change its user");
ABSENT(seteuid, (0), "a Windows process cannot change its user");
ABSENT(setreuid, (0, 0), "a Windows process cannot change its user");
ABSENT(setresuid, (0, 0, 0), "a Windows process cannot change its user");
ABSENT(setgid, (0), "a Windows process cannot change its group");
ABSENT(setegid, (0), "a Windows process cannot change its group");
ABSENT(setregid, (0, 0), "a Windows process cannot change its group");
ABSENT(setresgid, (0, 0, 0), "a Windows process cannot change its group");

ABSENT(getpgid, (0), "Windows has no process groups that a program can ask for");
ABSENT(getpgrp, (), "Windows has no process groups that a program can ask for");
ABSENT(setpgid, (0, 0), "Windows has no process groups that a program can ask for");
ABSENT(killpg, (0, 0), "Windows has no process groups that a program can ask for");
ABSENT(getsid, (0), "Windows has no sessions with a terminal");
ABSENT(setsid, (), "Windows has no sessions with a terminal");
ABSENT(tcgetsid, (0), "Windows has no sessions with a terminal");
ABSENT(tcgetpgrp, (0), "Windows has no job control");
ABSENT(tcsetpgrp, (0, 0), "Windows has no job control");

ABSENT(alarm, (0u), "Windows sends no signals: use timer_create() or a thread");
ABSENT(sigaltstack, (nullptr, nullptr), "a handler runs on the stack of its thread");
ABSENT_CONSTANT(SA_ONSTACK, "a handler runs on the stack of its thread");
ABSENT_CONSTANT(SA_NOCLDWAIT, "Windows sends no SIGCHLD");

ABSENT(mkfifo, (constant, 0), "NTFS has no pipes with a name: use a socket with a name");
ABSENT(mkfifoat, (0, constant, 0), "NTFS has no pipes with a name: use a socket with a name");
ABSENT(mknod, (constant, 0, 0), "NTFS has no device files");
ABSENT(mknodat, (0, constant, 0, 0), "NTFS has no device files");

ABSENT(mlockall, (0), "Windows cannot lock memory that is allocated later");
ABSENT(munlockall, (), "Windows cannot lock memory that is allocated later");
ABSENT_CONSTANT(MCL_CURRENT, "Windows cannot lock memory that is allocated later");
ABSENT_CONSTANT(MCL_FUTURE, "Windows cannot lock memory that is allocated later");

ABSENT_CONSTANT(PTHREAD_CANCEL_ASYNCHRONOUS, "Windows cannot stop a running thread without damage");
ABSENT(pthread_attr_setstack, (attributes, memory, 0), "a Windows thread cannot run on memory of the caller");
ABSENT(pthread_attr_getstack, (attributes, memories, &size), "a Windows thread cannot run on memory of the caller");

#define ONE_PROCESS "WaitOnAddress() works within one process"
ABSENT_CONSTANT(PTHREAD_PROCESS_SHARED, ONE_PROCESS);
ABSENT(pthread_mutexattr_setpshared, (static_cast<pthread_mutexattr_t *>(memory), 0), ONE_PROCESS);
ABSENT(pthread_mutexattr_getpshared, (static_cast<pthread_mutexattr_t *>(memory), numbers), ONE_PROCESS);
ABSENT(pthread_condattr_setpshared, (static_cast<pthread_condattr_t *>(memory), 0), ONE_PROCESS);
ABSENT(pthread_condattr_getpshared, (static_cast<pthread_condattr_t *>(memory), numbers), ONE_PROCESS);
ABSENT(pthread_rwlockattr_setpshared, (static_cast<pthread_rwlockattr_t *>(memory), 0), ONE_PROCESS);
ABSENT(pthread_rwlockattr_getpshared, (static_cast<pthread_rwlockattr_t *>(memory), numbers), ONE_PROCESS);
ABSENT(pthread_barrierattr_setpshared, (static_cast<pthread_barrierattr_t *>(memory), 0), ONE_PROCESS);
ABSENT(pthread_barrierattr_getpshared, (static_cast<pthread_barrierattr_t *>(memory), numbers), ONE_PROCESS);
ABSENT(sem_open, (constant, 0), "a Windows semaphore disappears with the last process that has it open");
ABSENT(sem_close, (static_cast<sem_t *>(memory)), "a Windows semaphore disappears with the last process that has it open");
ABSENT(sem_unlink, (constant), "a Windows semaphore disappears with the last process that has it open");

#define NO_INHERITANCE "Windows has no priority inheritance or ceiling for the locks of a process"
ABSENT_CONSTANT(PTHREAD_PRIO_INHERIT, NO_INHERITANCE);
ABSENT_CONSTANT(PTHREAD_PRIO_PROTECT, NO_INHERITANCE);
ABSENT(pthread_mutexattr_setprotocol, (static_cast<pthread_mutexattr_t *>(memory), 0), NO_INHERITANCE);
ABSENT(pthread_mutexattr_getprotocol, (static_cast<pthread_mutexattr_t *>(memory), numbers), NO_INHERITANCE);
ABSENT(pthread_mutexattr_setprioceiling, (static_cast<pthread_mutexattr_t *>(memory), 0), NO_INHERITANCE);
ABSENT(pthread_mutexattr_getprioceiling, (static_cast<pthread_mutexattr_t *>(memory), numbers), NO_INHERITANCE);
ABSENT(pthread_mutex_setprioceiling, (static_cast<pthread_mutex_t *>(memory), 0, numbers), NO_INHERITANCE);
ABSENT(pthread_mutex_getprioceiling, (static_cast<pthread_mutex_t *>(memory), numbers), NO_INHERITANCE);

ABSENT_CONSTANT(SCM_RIGHTS, "a Windows socket cannot carry descriptors");
ABSENT_CONSTANT(F_SETOWN, "Windows sends no SIGURG");
ABSENT_CONSTANT(F_GETOWN, "Windows sends no SIGURG");

#define ONE_BOARD "only the code for VOXL 2 calls it"
ABSENT(pthread_timedjoin_np, (pthread_self(), memories, nullptr), ONE_BOARD);
ABSENT(pthread_setaffinity_np, (pthread_self(), 0, nullptr), ONE_BOARD);
ABSENT(pthread_getaffinity_np, (pthread_self(), 0, nullptr), ONE_BOARD);

#ifndef LC_ALL_MASK
// Locales as objects come with all their functions, which test_libc.cpp checks, or not at all
#define ONE_LOCALE "without newlocale() there is no locale that a caller could give"
ABSENT(newlocale, (0, constant, nullptr), "PX4 stays in the locale of C");
ABSENT(uselocale, (nullptr), "PX4 stays in the locale of C");
ABSENT(duplocale, (nullptr), ONE_LOCALE);
ABSENT(freelocale, (nullptr), ONE_LOCALE);
ABSENT(strcasecmp_l, (constant, constant, nullptr), ONE_LOCALE);
ABSENT(strncasecmp_l, (constant, constant, 0, nullptr), ONE_LOCALE);
ABSENT(strcoll_l, (constant, constant, nullptr), ONE_LOCALE);
ABSENT(strxfrm_l, (text, constant, 0, nullptr), ONE_LOCALE);
ABSENT(strerror_l, (0, nullptr), ONE_LOCALE);
ABSENT(strftime_l, (text, 0, constant, nullptr, nullptr), ONE_LOCALE);
ABSENT(isalnum_l, (0, nullptr), ONE_LOCALE);
ABSENT(isalpha_l, (0, nullptr), ONE_LOCALE);
ABSENT(isblank_l, (0, nullptr), ONE_LOCALE);
ABSENT(iscntrl_l, (0, nullptr), ONE_LOCALE);
ABSENT(isdigit_l, (0, nullptr), ONE_LOCALE);
ABSENT(isgraph_l, (0, nullptr), ONE_LOCALE);
ABSENT(islower_l, (0, nullptr), ONE_LOCALE);
ABSENT(isprint_l, (0, nullptr), ONE_LOCALE);
ABSENT(ispunct_l, (0, nullptr), ONE_LOCALE);
ABSENT(isspace_l, (0, nullptr), ONE_LOCALE);
ABSENT(isupper_l, (0, nullptr), ONE_LOCALE);
ABSENT(isxdigit_l, (0, nullptr), ONE_LOCALE);
ABSENT(tolower_l, (0, nullptr), ONE_LOCALE);
ABSENT(toupper_l, (0, nullptr), ONE_LOCALE);
#endif

// Left out because nobody calls them. They are options, or old functions with a better one next to them
#define NO_CALLER "PX4 does not call it, and it is optional or obsolete"
ABSENT(gettid, (), NO_CALLER);
ABSENT(crypt, (constant, constant), NO_CALLER);
ABSENT(encrypt, (text, 0), NO_CALLER);
ABSENT(setkey, (constant), NO_CALLER);
ABSENT(getdate, (constant), NO_CALLER);
ABSENT(inet_network, (constant), NO_CALLER);
ABSENT(inet_makeaddr, (0u, 0u), NO_CALLER);
ABSENT(inet_lnaof, (in_addr{}), NO_CALLER);
ABSENT(inet_netof, (in_addr{}), NO_CALLER);
ABSENT(inet_ntoa_r, (in_addr{}, text, 0), NO_CALLER);
ABSENT(getpwent, (), NO_CALLER);
ABSENT(setpwent, (), NO_CALLER);
ABSENT(endpwent, (), NO_CALLER);
ABSENT(getgrent, (), NO_CALLER);
ABSENT(setgrent, (), NO_CALLER);
ABSENT(endgrent, (), NO_CALLER);
ABSENT(pthread_getconcurrency, (), NO_CALLER);
ABSENT(pthread_setconcurrency, (0), NO_CALLER);
ABSENT(pthread_setschedprio, (pthread_self(), 0), NO_CALLER);
ABSENT(pthread_attr_getinheritsched, (attributes, numbers), NO_CALLER);
ABSENT(pthread_attr_getschedpolicy, (attributes, numbers), NO_CALLER);
ABSENT(pthread_attr_getscope, (attributes, numbers), NO_CALLER);
ABSENT(sched_getscheduler, (0), NO_CALLER);
ABSENT(sched_rr_get_interval, (0, nullptr), NO_CALLER);
ABSENT(getpriority, (0, 0u), NO_CALLER);
ABSENT(setpriority, (0, 0u, 0), NO_CALLER);
ABSENT(nice, (0), NO_CALLER);
ABSENT(getrusage, (0, nullptr), NO_CALLER);
ABSENT(clock_getcpuclockid, (0, static_cast<clockid_t *>(memory)), NO_CALLER);
ABSENT(strptime, (constant, constant, nullptr), NO_CALLER);
ABSENT(a64l, (constant), NO_CALLER);
ABSENT(l64a, (0L), NO_CALLER);
ABSENT(drand48, (), NO_CALLER);
ABSENT(erand48, (static_cast<unsigned short *>(memory)), NO_CALLER);
ABSENT(lrand48, (), NO_CALLER);
ABSENT(nrand48, (static_cast<unsigned short *>(memory)), NO_CALLER);
ABSENT(mrand48, (), NO_CALLER);
ABSENT(jrand48, (static_cast<unsigned short *>(memory)), NO_CALLER);
ABSENT(srand48, (0L), NO_CALLER);
ABSENT(seed48, (static_cast<unsigned short *>(memory)), NO_CALLER);
ABSENT(lcong48, (static_cast<unsigned short *>(memory)), NO_CALLER);
ABSENT(initstate, (0u, text, 0), NO_CALLER);
ABSENT(setstate, (text), NO_CALLER);
ABSENT(posix_openpt, (0), NO_CALLER);
ABSENT(grantpt, (0), NO_CALLER);
ABSENT(unlockpt, (0), NO_CALLER);
ABSENT(ptsname, (0), NO_CALLER);
ABSENT(ptsname_r, (0, text, 0), NO_CALLER);
ABSENT(mount, (constant, constant, constant, 0ul, memory), NO_CALLER);
ABSENT(umount, (constant), NO_CALLER);
ABSENT(posix_mem_offset, (memory, 0, static_cast<off_t *>(memory), &size, numbers), NO_CALLER);
ABSENT(posix_typed_mem_open, (constant, 0, 0), NO_CALLER);
ABSENT(posix_typed_mem_get_info, (0, static_cast<struct posix_typed_mem_info *>(memory)), NO_CALLER);

// PX4 asks for these options before it uses what belongs to them (main.cpp:185)
#if defined(_POSIX_MEMLOCK) && _POSIX_MEMLOCK > 0
#error "_POSIX_MEMLOCK promises mlockall()"
#endif
#if defined(_POSIX_THREAD_PROCESS_SHARED) && _POSIX_THREAD_PROCESS_SHARED > 0
#error "_POSIX_THREAD_PROCESS_SHARED promises PTHREAD_PROCESS_SHARED"
#endif
#if defined(_POSIX_THREAD_PRIO_INHERIT) && _POSIX_THREAD_PRIO_INHERIT > 0
#error "_POSIX_THREAD_PRIO_INHERIT promises PTHREAD_PRIO_INHERIT"
#endif
#if defined(_POSIX_JOB_CONTROL) && _POSIX_JOB_CONTROL > 0
#error "_POSIX_JOB_CONTROL promises tcsetpgrp()"
#endif

#if __has_include(<sys/prctl.h>)
#error "<sys/prctl.h> belongs to Linux: px4_prctl() uses pthread_setname_np() elsewhere"
#endif

#if __has_include(<sys/queue.h>)
#error "<sys/queue.h> is not in POSIX, and no file of a build for Windows includes it"
#endif

#if __has_include(<sys/shm.h>) || __has_include(<sys/ipc.h>)
#error "shmget() and its relatives have no caller outside the code for the Raspberry Pi: use shm_open()"
#endif
