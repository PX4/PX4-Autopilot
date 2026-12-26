/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file time.h
 *
 * <time.h>: clocks, sleeps, timers and dates.
 *
 * Limits:
 *  - Processor time moves in steps of about 16 ms.
 *  - clock_settime() fails with EPERM for every user, because a flight simulation has no business with
 *    the clock of the computer.
 *  - TZ can have every form that POSIX describes, except the names of the tz database (Europe/Berlin),
 *    which Windows does not have. They stand for UTC. Without TZ the zone is that of Windows, whose
 *    names are long: "Pacific Standard Time".
 *  - strftime() uses the names of the POSIX locale.
 *  - clock_getcpuclockid(), strptime() and getdate() are not declared.
 */

#pragma once

#include <px4_posix/threads.h> // clockid_t, timer_t

// Before the header of the runtime, because mingw-w64 has one with 32-bit seconds in it. Winsock has
// the same, so a file that needs both headers includes <winsock2.h> first and gets Winsock's type.
#if !defined(_TIMEVAL_DEFINED) && !defined(WSADESCRIPTION_LEN)
#define _TIMEVAL_DEFINED
#if defined(_MSC_VER) && !defined(_WINSOCKAPI_)
#define _WINSOCKAPI_ // a <windows.h> that comes later leaves out Winsock, which would define the type again
#endif
struct timeval {
	long long tv_sec;
	long tv_usec;
};
#endif

#define WIN_PTHREADS_TIME_H // leaves out the clocks of winpthreads, which mingw-w64's <time.h> includes

// The runtime declares these names for functions that do something else: its clock() is the time since the
// start of the program, in 32 bits, and its dates have the limits that calendar.cpp describes. While its
// header is read they have other names, so that they are free for the functions below
#define asctime px4_runtime_asctime
#define asctime_r px4_runtime_asctime_r
#define clock px4_runtime_clock
#define clock_t px4_runtime_clock_t
#define ctime px4_runtime_ctime
#define ctime_r px4_runtime_ctime_r
#define gmtime px4_runtime_gmtime
#define gmtime_r px4_runtime_gmtime_r
#define localtime px4_runtime_localtime
#define localtime_r px4_runtime_localtime_r
#define mktime px4_runtime_mktime
#define strftime px4_runtime_strftime
#define timespec_get px4_runtime_timespec_get
#define tzset px4_runtime_tzset

// POSIX.1-2024 adds two members to struct tm. They come after those of the runtime, whose functions, like
// the compiled ones of the C++ library, do not see them
#define tm_isdst tm_isdst; long tm_gmtoff; const char *tm_zone

#if defined(_MSC_VER) && !defined(__clang__)
#include <../ucrt/time.h> // cl.exe has no #include_next
#else
#if defined(__GNUC__) || defined(__clang__)
#pragma GCC system_header // #include_next is an extension
#endif
#include_next <time.h>
#endif

#undef asctime
#undef asctime_r
#undef clock
#undef clock_t
#undef ctime
#undef ctime_r
#undef gmtime
#undef gmtime_r
#undef localtime
#undef localtime_r
#undef mktime
#undef strftime
#undef timespec_get
#undef tzset
#undef tm_isdst
#undef CLOCKS_PER_SEC

typedef long long clock_t;
#define CLOCKS_PER_SEC ((clock_t)1000000)

#ifdef _MSC_VER // mingw-w64 has it together with struct timespec
struct itimerspec {
	struct timespec it_interval;
	struct timespec it_value;
};
#endif

#ifndef TIME_UTC
#define TIME_UTC 1
#endif

#define CLOCK_REALTIME           0
#define CLOCK_MONOTONIC          1
#define CLOCK_PROCESS_CPUTIME_ID 2
#define CLOCK_THREAD_CPUTIME_ID  3

#define TIMER_ABSTIME 1

PX4_POSIX_C_BEGIN

int clock_getres(clockid_t clock, struct timespec *resolution);
int clock_gettime(clockid_t clock, struct timespec *now);
int clock_nanosleep(clockid_t clock, int flags, const struct timespec *request, struct timespec *remaining);
int clock_settime(clockid_t clock, const struct timespec *now);
int nanosleep(const struct timespec *request, struct timespec *remaining);

struct sigevent; // <signal.h>
int timer_create(clockid_t clock, struct sigevent *event, timer_t *id);
int timer_delete(timer_t id);
int timer_getoverrun(timer_t id);
int timer_gettime(timer_t id, struct itimerspec *value);
int timer_settime(timer_t id, int flags, const struct itimerspec *value, struct itimerspec *old_value);

extern char *tzname[2];
extern long timezone;
extern int daylight;

time_t timegm(struct tm *time); // not in POSIX, but in Linux and macOS

char *px4_posix_asctime(const struct tm *time);
clock_t px4_posix_clock(void);
char *px4_posix_ctime(const time_t *time);
struct tm *px4_posix_gmtime(const time_t *time);
struct tm *px4_posix_gmtime_r(const time_t *time, struct tm *result);
struct tm *px4_posix_localtime(const time_t *time);
struct tm *px4_posix_localtime_r(const time_t *time, struct tm *result);
time_t px4_posix_mktime(struct tm *time);
size_t px4_posix_strftime(char *buffer, size_t size, const char *format, const struct tm *time);
void px4_posix_tzset(void);

PX4_POSIX_C_END

PX4_POSIX_INLINE_BEGIN

PX4_POSIX_INLINE char *asctime(const struct tm *time) { return px4_posix_asctime(time); }
PX4_POSIX_INLINE clock_t clock(void) { return px4_posix_clock(); }
PX4_POSIX_INLINE char *ctime(const time_t *time) { return px4_posix_ctime(time); }
PX4_POSIX_INLINE struct tm *gmtime(const time_t *time) { return px4_posix_gmtime(time); }
PX4_POSIX_INLINE struct tm *gmtime_r(const time_t *time, struct tm *result) { return px4_posix_gmtime_r(time, result); }
PX4_POSIX_INLINE struct tm *localtime(const time_t *time) { return px4_posix_localtime(time); }
PX4_POSIX_INLINE struct tm *localtime_r(const time_t *time, struct tm *result) { return px4_posix_localtime_r(time, result); }
PX4_POSIX_INLINE time_t mktime(struct tm *time) { return px4_posix_mktime(time); }

PX4_POSIX_INLINE size_t strftime(char *buffer, size_t size, const char *format, const struct tm *time)
{
	return px4_posix_strftime(buffer, size, format, time);
}

PX4_POSIX_INLINE void tzset(void) { px4_posix_tzset(); }

PX4_POSIX_INLINE int timespec_get(struct timespec *now, int base)
{
	return base == TIME_UTC && clock_gettime(CLOCK_REALTIME, now) == 0 ? base : 0;
}

PX4_POSIX_INLINE_END
