/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file limits.h
 *
 * <limits.h>: the runtime's limits of the integer types, and the limits of POSIX.
 *
 * NAME_MAX counts what Windows counts, units of UTF-16. A name with characters outside ASCII can take
 * up to three times as many bytes, and struct dirent has room for that. macOS does the same.
 */

#ifdef _GCC_NEXT_LIMITS_H // the <limits.h> of GCC looks for the next one and starts here again
#pragma GCC system_header
#include_next <limits.h>
#endif

#ifndef PX4_POSIX_LIMITS_H
#define PX4_POSIX_LIMITS_H

#if defined(_MSC_VER) && !defined(__clang__)
// cl.exe has no #include_next, and its own file is not part of the runtime but in a directory
// "include" like this one. So its content is here
#define CHAR_BIT   8
#define SCHAR_MIN  (-128)
#define SCHAR_MAX  127
#define UCHAR_MAX  0xff
#ifdef _CHAR_UNSIGNED
#define CHAR_MIN   0
#define CHAR_MAX   UCHAR_MAX
#else
#define CHAR_MIN   SCHAR_MIN
#define CHAR_MAX   SCHAR_MAX
#endif
#define MB_LEN_MAX 5
#define SHRT_MIN   (-32768)
#define SHRT_MAX   32767
#define USHRT_MAX  0xffff
#define INT_MIN    (-2147483647 - 1)
#define INT_MAX    2147483647
#define UINT_MAX   0xffffffff
#define LONG_MIN   (-2147483647L - 1)
#define LONG_MAX   2147483647L
#define ULONG_MAX  0xffffffffUL
#define LLONG_MIN  (-9223372036854775807i64 - 1)
#define LLONG_MAX  9223372036854775807i64
#define ULLONG_MAX 0xffffffffffffffffui64
#define _I8_MIN    (-127i8 - 1)
#define _I8_MAX    127i8
#define _UI8_MAX   0xffui8
#define _I16_MIN   (-32767i16 - 1)
#define _I16_MAX   32767i16
#define _UI16_MAX  0xffffui16
#define _I32_MIN   (-2147483647i32 - 1)
#define _I32_MAX   2147483647i32
#define _UI32_MAX  0xffffffffui32
#define _I64_MIN   LLONG_MIN
#define _I64_MAX   LLONG_MAX
#define _UI64_MAX  ULLONG_MAX
#ifndef SIZE_MAX
#ifdef _WIN64
#define SIZE_MAX   0xffffffffffffffffui64
#else
#define SIZE_MAX   0xffffffffui32
#endif
#endif
#ifndef RSIZE_MAX
#define RSIZE_MAX  (SIZE_MAX >> 1)
#endif
#else
#ifdef __GNUC__
#pragma GCC system_header // #include_next is an extension
#endif
#include_next <limits.h>
#endif

#include <px4_posix/threads.h> // the limits of threads, signals and timers

#undef PATH_MAX // 260 in mingw-w64
#undef NAME_MAX
#undef SSIZE_MAX

#ifndef LONG_BIT
#define LONG_BIT 32
#endif
#ifndef WORD_BIT
#define WORD_BIT 32
#endif

#define SSIZE_MAX LLONG_MAX

#define FILESIZEBITS                 64
#define GETENTROPY_MAX               256
#define HOST_NAME_MAX                255
#define IOV_MAX                      1024
#define LINE_MAX                     2048
#define LINK_MAX                     1024
#define LOGIN_NAME_MAX               257
#define MAX_CANON                    255
#define MAX_INPUT                    255
#define NAME_MAX                     255
#define NGROUPS_MAX                  1024
#define NZERO                        20
#ifdef _UCRT
#define OPEN_MAX                     8192 // descriptors of the C runtime
#else
#define OPEN_MAX                     2048 // msvcrt.dll
#endif
#define PATH_MAX                     4096
#define PIPE_BUF                     4096
#define RE_DUP_MAX                   255
#define SYMLINK_MAX                  4095
#define SYMLOOP_MAX                  63
#define TTY_NAME_MAX                 32
#define POSIX_ALLOC_SIZE_MIN         4096
#define POSIX_REC_INCR_XFER_SIZE     4096
#define POSIX_REC_MAX_XFER_SIZE      1048576
#define POSIX_REC_MIN_XFER_SIZE      4096
#define POSIX_REC_XFER_ALIGN         4096

// The least that every system has
#define _POSIX_AIO_LISTIO_MAX               2
#define _POSIX_AIO_MAX                      1
#define _POSIX_CLOCKRES_MIN                 20000000
#define _POSIX_DELAYTIMER_MAX               32
#define _POSIX_HOST_NAME_MAX                255
#define _POSIX_LOGIN_NAME_MAX               9
#define _POSIX_MQ_OPEN_MAX                  8
#define _POSIX_MQ_PRIO_MAX                  32
#define _POSIX_RE_DUP_MAX                   255
#define _POSIX_RTSIG_MAX                    8
#define _POSIX_SEM_NSEMS_MAX                256
#define _POSIX_SEM_VALUE_MAX                32767
#define _POSIX_SIGQUEUE_MAX                 32
#define _POSIX_SS_REPL_MAX                  4
#define _POSIX_SYMLINK_MAX                  255
#define _POSIX_SYMLOOP_MAX                  8
#define _POSIX_THREAD_DESTRUCTOR_ITERATIONS 4
#define _POSIX_THREAD_KEYS_MAX              128
#define _POSIX_THREAD_THREADS_MAX           64
#define _POSIX_TIMER_MAX                    32
#define _POSIX_TTY_NAME_MAX                 9
#define _POSIX_TZNAME_MAX                   6
#define _POSIX2_BC_BASE_MAX                 99
#define _POSIX2_BC_DIM_MAX                  2048
#define _POSIX2_BC_SCALE_MAX                99
#define _POSIX2_BC_STRING_MAX               1000
#define _POSIX2_CHARCLASS_NAME_MAX          14
#define _POSIX2_COLL_WEIGHTS_MAX            2
#define _POSIX2_EXPR_NEST_MAX               32
#define _POSIX2_LINE_MAX                    2048
#define _POSIX2_RE_DUP_MAX                  255
#define _XOPEN_IOV_MAX                      16
#define _XOPEN_NAME_MAX                     255
#define _XOPEN_PATH_MAX                     1024

#ifndef _POSIX_ARG_MAX // these are in the <limits.h> of mingw-w64 if _POSIX_ is defined
#define _POSIX_ARG_MAX     4096
#define _POSIX_CHILD_MAX   25
#define _POSIX_LINK_MAX    8
#define _POSIX_MAX_CANON   255
#define _POSIX_MAX_INPUT   255
#define _POSIX_NAME_MAX    14
#define _POSIX_NGROUPS_MAX 8
#define _POSIX_OPEN_MAX    20
#define _POSIX_PATH_MAX    256
#define _POSIX_PIPE_BUF    512
#define _POSIX_SSIZE_MAX   32767
#define _POSIX_STREAM_MAX  8
#endif

#endif // PX4_POSIX_LIMITS_H
