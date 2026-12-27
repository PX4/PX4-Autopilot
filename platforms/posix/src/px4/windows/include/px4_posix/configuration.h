/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file configuration.h
 *
 * The part of <unistd.h> that says what the layer supports: the options of POSIX.1-2024 and the names
 * for sysconf(), pathconf() and confstr().
 *
 * An option is -1 if one of its functions is missing. POSIX requires some of these on every system
 * (asynchronous I/O, regular expressions, named semaphores, job control); PX4 does not use them, and
 * the layer does not claim them.
 */

#pragma once

#define _POSIX_VERSION  202405L
#define _POSIX2_VERSION 202405L

#define _POSIX_ADVISORY_INFO              _POSIX_VERSION
#define _POSIX_ASYNCHRONOUS_IO            (-1)
#define _POSIX_BARRIERS                   _POSIX_VERSION
#define _POSIX_CLOCK_SELECTION            _POSIX_VERSION
#define _POSIX_CPUTIME                    (-1)
#define _POSIX_DEVICE_CONTROL             (-1)
#define _POSIX_FSYNC                      _POSIX_VERSION
#define _POSIX_IPV6                       _POSIX_VERSION
#define _POSIX_JOB_CONTROL                (-1)
#define _POSIX_MAPPED_FILES               _POSIX_VERSION
#define _POSIX_MEMLOCK                    (-1)
#define _POSIX_MEMLOCK_RANGE              _POSIX_VERSION
#define _POSIX_MEMORY_PROTECTION          _POSIX_VERSION
#define _POSIX_MESSAGE_PASSING            (-1)
#define _POSIX_MONOTONIC_CLOCK            _POSIX_VERSION
#define _POSIX_PRIORITIZED_IO             (-1)
#define _POSIX_PRIORITY_SCHEDULING        (-1)
#define _POSIX_RAW_SOCKETS                (-1)
#define _POSIX_READER_WRITER_LOCKS        _POSIX_VERSION
#define _POSIX_REALTIME_SIGNALS           _POSIX_VERSION
#define _POSIX_REGEXP                     (-1)
#define _POSIX_SAVED_IDS                  (-1)
#define _POSIX_SEMAPHORES                 (-1)
#define _POSIX_SHARED_MEMORY_OBJECTS      _POSIX_VERSION
#define _POSIX_SHELL                      (-1)
#define _POSIX_SPAWN                      _POSIX_VERSION
#define _POSIX_SPIN_LOCKS                 _POSIX_VERSION
#define _POSIX_SPORADIC_SERVER            (-1)
#define _POSIX_SYNCHRONIZED_IO            _POSIX_VERSION
#define _POSIX_THREADS                    _POSIX_VERSION
#define _POSIX_THREAD_ATTR_STACKADDR      (-1)
#define _POSIX_THREAD_ATTR_STACKSIZE      _POSIX_VERSION
#define _POSIX_THREAD_CPUTIME             _POSIX_VERSION
#define _POSIX_THREAD_PRIORITY_SCHEDULING (-1)
#define _POSIX_THREAD_PRIO_INHERIT        (-1)
#define _POSIX_THREAD_PRIO_PROTECT        (-1)
#define _POSIX_THREAD_PROCESS_SHARED      (-1)
#define _POSIX_THREAD_ROBUST_PRIO_INHERIT (-1)
#define _POSIX_THREAD_ROBUST_PRIO_PROTECT (-1)
#define _POSIX_THREAD_SAFE_FUNCTIONS      _POSIX_VERSION
#define _POSIX_THREAD_SPORADIC_SERVER     (-1)
#define _POSIX_TIMEOUTS                   _POSIX_VERSION
#define _POSIX_TIMERS                     _POSIX_VERSION
#define _POSIX_TRACE                      (-1)
#define _POSIX_TRACE_EVENT_FILTER         (-1)
#define _POSIX_TRACE_INHERIT              (-1)
#define _POSIX_TRACE_LOG                  (-1)
#define _POSIX_TYPED_MEMORY_OBJECTS       (-1)
#define _POSIX_V8_ILP32_OFF32             (-1)
#define _POSIX_V8_ILP32_OFFBIG            (-1)
#define _POSIX_V8_LP64_OFF64              (-1)
#define _POSIX_V8_LPBIG_OFFBIG            (-1)

#define _POSIX2_C_BIND                    _POSIX2_VERSION
#define _POSIX2_C_DEV                     (-1)
#define _POSIX2_CHAR_TERM                 (-1)
#define _POSIX2_FORT_RUN                  (-1)
#define _POSIX2_LOCALEDEF                 (-1)
#define _POSIX2_SW_DEV                    (-1)
#define _POSIX2_UPE                       (-1)

#define _XOPEN_CRYPT                      (-1)
#define _XOPEN_ENH_I18N                   (-1)
#define _XOPEN_REALTIME                   (-1)
#define _XOPEN_REALTIME_THREADS           (-1)
#define _XOPEN_SHM                        (-1)
#define _XOPEN_UNIX                       (-1)
#define _XOPEN_UUCP                       (-1)

// The same for all files
#define _POSIX_ASYNC_IO             (-1)
#define _POSIX_CHOWN_RESTRICTED     1
#define _POSIX_FALLOC               1
#define _POSIX_NO_TRUNC             1
#define _POSIX_PRIO_IO              (-1)
#define _POSIX_SYNC_IO              1
#define _POSIX_TIMESTAMP_RESOLUTION 100
#define _POSIX2_SYMLINKS            1

// For sysconf()
#define _SC_AIO_LISTIO_MAX               0
#define _SC_AIO_MAX                      1
#define _SC_AIO_PRIO_DELTA_MAX           2
#define _SC_ARG_MAX                      3
#define _SC_ATEXIT_MAX                   4
#define _SC_BC_BASE_MAX                  5
#define _SC_BC_DIM_MAX                   6
#define _SC_BC_SCALE_MAX                 7
#define _SC_BC_STRING_MAX                8
#define _SC_CHILD_MAX                    9
#define _SC_CLK_TCK                      10
#define _SC_COLL_WEIGHTS_MAX             11
#define _SC_DELAYTIMER_MAX               12
#define _SC_EXPR_NEST_MAX                13
#define _SC_FILE_LOCKING                 14
#define _SC_GETGR_R_SIZE_MAX             15
#define _SC_GETPW_R_SIZE_MAX             16
#define _SC_HOST_NAME_MAX                17
#define _SC_IOV_MAX                      18
#define _SC_LINE_MAX                     19
#define _SC_LOGIN_NAME_MAX               20
#define _SC_MQ_OPEN_MAX                  21
#define _SC_MQ_PRIO_MAX                  22
#define _SC_NGROUPS_MAX                  23
#define _SC_NPROCESSORS_CONF             24
#define _SC_NPROCESSORS_ONLN             25
#define _SC_NSIG                         26
#define _SC_OPEN_MAX                     27
#define _SC_PAGESIZE                     28
#define _SC_RE_DUP_MAX                   29
#define _SC_RTSIG_MAX                    30
#define _SC_SEM_NSEMS_MAX                31
#define _SC_SEM_VALUE_MAX                32
#define _SC_SIGQUEUE_MAX                 33
#define _SC_SS_REPL_MAX                  34
#define _SC_STREAM_MAX                   35
#define _SC_SYMLOOP_MAX                  36
#define _SC_THREAD_DESTRUCTOR_ITERATIONS 37
#define _SC_THREAD_KEYS_MAX              38
#define _SC_THREAD_STACK_MIN             39
#define _SC_THREAD_THREADS_MAX           40
#define _SC_TIMER_MAX                    41
#define _SC_TRACE_EVENT_NAME_MAX         42
#define _SC_TRACE_NAME_MAX               43
#define _SC_TRACE_SYS_MAX                44
#define _SC_TRACE_USER_EVENT_MAX         45
#define _SC_TTY_NAME_MAX                 46
#define _SC_TZNAME_MAX                   47
#define _SC_VERSION                      48
#define _SC_2_VERSION                    49
#define _SC_2_C_BIND                     50
#define _SC_ADVISORY_INFO                51
#define _SC_ASYNCHRONOUS_IO              52
#define _SC_BARRIERS                     53
#define _SC_CLOCK_SELECTION              54
#define _SC_CPUTIME                      55
#define _SC_DEVICE_CONTROL               56
#define _SC_FSYNC                        57
#define _SC_IPV6                         58
#define _SC_JOB_CONTROL                  59
#define _SC_MAPPED_FILES                 60
#define _SC_MEMLOCK                      61
#define _SC_MEMLOCK_RANGE                62
#define _SC_MEMORY_PROTECTION            63
#define _SC_MESSAGE_PASSING              64
#define _SC_MONOTONIC_CLOCK              65
#define _SC_PRIORITIZED_IO               66
#define _SC_PRIORITY_SCHEDULING          67
#define _SC_RAW_SOCKETS                  68
#define _SC_READER_WRITER_LOCKS          69
#define _SC_REALTIME_SIGNALS             70
#define _SC_REGEXP                       71
#define _SC_SAVED_IDS                    72
#define _SC_SEMAPHORES                   73
#define _SC_SHARED_MEMORY_OBJECTS        74
#define _SC_SHELL                        75
#define _SC_SPAWN                        76
#define _SC_SPIN_LOCKS                   77
#define _SC_SPORADIC_SERVER              78
#define _SC_SYNCHRONIZED_IO              79
#define _SC_THREADS                      80
#define _SC_THREAD_ATTR_STACKADDR        81
#define _SC_THREAD_ATTR_STACKSIZE        82
#define _SC_THREAD_CPUTIME               83
#define _SC_THREAD_PRIORITY_SCHEDULING   84
#define _SC_THREAD_PRIO_INHERIT          85
#define _SC_THREAD_PRIO_PROTECT          86
#define _SC_THREAD_PROCESS_SHARED        87
#define _SC_THREAD_ROBUST_PRIO_INHERIT   88
#define _SC_THREAD_ROBUST_PRIO_PROTECT   89
#define _SC_THREAD_SAFE_FUNCTIONS        90
#define _SC_THREAD_SPORADIC_SERVER       91
#define _SC_TIMEOUTS                     92
#define _SC_TIMERS                       93
#define _SC_TRACE                        94
#define _SC_TRACE_EVENT_FILTER           95
#define _SC_TRACE_INHERIT                96
#define _SC_TRACE_LOG                    97
#define _SC_TYPED_MEMORY_OBJECTS         98
#define _SC_V8_ILP32_OFF32               99
#define _SC_V8_ILP32_OFFBIG              100
#define _SC_V8_LP64_OFF64                101
#define _SC_V8_LPBIG_OFFBIG              102
#define _SC_2_C_DEV                      103
#define _SC_2_CHAR_TERM                  104
#define _SC_2_FORT_RUN                   105
#define _SC_2_LOCALEDEF                  106
#define _SC_2_SW_DEV                     107
#define _SC_2_UPE                        108
#define _SC_XOPEN_CRYPT                  109
#define _SC_XOPEN_ENH_I18N               110
#define _SC_XOPEN_REALTIME               111
#define _SC_XOPEN_REALTIME_THREADS       112
#define _SC_XOPEN_SHM                    113
#define _SC_XOPEN_UNIX                   114
#define _SC_XOPEN_UUCP                   115
#define _SC_PAGE_SIZE                    _SC_PAGESIZE
#define _SC_PHYS_PAGES                   500 // this one and the next are not in POSIX, but on Linux, macOS and Solaris
#define _SC_AVPHYS_PAGES                 501

// For pathconf() and fpathconf()
#define _PC_2_SYMLINKS           0
#define _PC_ALLOC_SIZE_MIN       1
#define _PC_ASYNC_IO             2
#define _PC_CHOWN_RESTRICTED     3
#define _PC_FALLOC               4
#define _PC_FILESIZEBITS         5
#define _PC_LINK_MAX             6
#define _PC_MAX_CANON            7
#define _PC_MAX_INPUT            8
#define _PC_NAME_MAX             9
#define _PC_NO_TRUNC             10
#define _PC_PATH_MAX             11
#define _PC_PIPE_BUF             12
#define _PC_PRIO_IO              13
#define _PC_REC_INCR_XFER_SIZE   14
#define _PC_REC_MAX_XFER_SIZE    15
#define _PC_REC_MIN_XFER_SIZE    16
#define _PC_REC_XFER_ALIGN       17
#define _PC_SYMLINK_MAX          18
#define _PC_SYNC_IO              19
#define _PC_TEXTDOMAIN_MAX       20
#define _PC_TIMESTAMP_RESOLUTION 21
#define _PC_VDISABLE             22

// For confstr()
#define _CS_PATH                           0
#define _CS_POSIX_V8_ILP32_OFF32_CFLAGS    1
#define _CS_POSIX_V8_ILP32_OFF32_LDFLAGS   2
#define _CS_POSIX_V8_ILP32_OFF32_LIBS      3
#define _CS_POSIX_V8_ILP32_OFFBIG_CFLAGS   4
#define _CS_POSIX_V8_ILP32_OFFBIG_LDFLAGS  5
#define _CS_POSIX_V8_ILP32_OFFBIG_LIBS     6
#define _CS_POSIX_V8_LP64_OFF64_CFLAGS     7
#define _CS_POSIX_V8_LP64_OFF64_LDFLAGS    8
#define _CS_POSIX_V8_LP64_OFF64_LIBS       9
#define _CS_POSIX_V8_LPBIG_OFFBIG_CFLAGS   10
#define _CS_POSIX_V8_LPBIG_OFFBIG_LDFLAGS  11
#define _CS_POSIX_V8_LPBIG_OFFBIG_LIBS     12
#define _CS_POSIX_V8_THREADS_CFLAGS        13
#define _CS_POSIX_V8_THREADS_LDFLAGS       14
#define _CS_POSIX_V8_WIDTH_RESTRICTED_ENVS 15
#define _CS_V8_ENV                         16
