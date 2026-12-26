/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file sysconf.cpp
 *
 * What this system is and what its limits are: uname(), sysconf(), pathconf() and their relatives.
 */

#define _CRT_RAND_S // rand_s(), the random numbers of the system

#include "path.h"
#include "descriptor.h"

#include <px4_posix/files.h>

#include <fcntl.h>
#include <limits.h>
#include <stdlib.h>
#include <string.h>
#include <sys/utsname.h>

#include <algorithm>

extern "C" LONG WINAPI RtlGetVersion(OSVERSIONINFOW *version); // tells the truth without a manifest

namespace px4_posix
{

namespace
{

struct Value {
	int name;
	long value;
};

constexpr long NO_LIMIT = -1; // sysconf() then leaves errno as it is

constexpr Value SYSTEM_VALUES[] = {
	{_SC_ARG_MAX, 32767}, // the longest command line of CreateProcessW()
	{_SC_ATEXIT_MAX, NO_LIMIT},
	{_SC_CHILD_MAX, NO_LIMIT},
	{_SC_CLK_TCK, CLOCKS_PER_SEC},
	{_SC_DELAYTIMER_MAX, DELAYTIMER_MAX},
	{_SC_FILE_LOCKING, _POSIX_VERSION},
	{_SC_GETGR_R_SIZE_MAX, 2048},
	{_SC_GETPW_R_SIZE_MAX, 2048},
	{_SC_HOST_NAME_MAX, HOST_NAME_MAX},
	{_SC_IOV_MAX, IOV_MAX},
	{_SC_LINE_MAX, LINE_MAX},
	{_SC_LOGIN_NAME_MAX, LOGIN_NAME_MAX},
	{_SC_NGROUPS_MAX, NGROUPS_MAX},
	{_SC_NSIG, NSIG_MAX},
	{_SC_OPEN_MAX, OPEN_MAX},
	{_SC_RTSIG_MAX, RTSIG_MAX},
	{_SC_SEM_NSEMS_MAX, NO_LIMIT},
	{_SC_SEM_VALUE_MAX, SEM_VALUE_MAX},
	{_SC_SIGQUEUE_MAX, SIGQUEUE_MAX},
	{_SC_STREAM_MAX, OPEN_MAX},
	{_SC_SYMLOOP_MAX, SYMLOOP_MAX},
	{_SC_THREAD_DESTRUCTOR_ITERATIONS, PTHREAD_DESTRUCTOR_ITERATIONS},
	{_SC_THREAD_KEYS_MAX, PTHREAD_KEYS_MAX},
	{_SC_THREAD_STACK_MIN, PTHREAD_STACK_MIN},
	{_SC_THREAD_THREADS_MAX, NO_LIMIT},
	{_SC_TIMER_MAX, TIMER_MAX},
	{_SC_TTY_NAME_MAX, TTY_NAME_MAX},
	{_SC_TZNAME_MAX, NO_LIMIT},
	{_SC_VERSION, _POSIX_VERSION},
	{_SC_2_VERSION, _POSIX2_VERSION},
	{_SC_2_C_BIND, _POSIX2_C_BIND},

	// Options without an implementation have no limits either
	{_SC_AIO_LISTIO_MAX, NO_LIMIT},
	{_SC_AIO_MAX, NO_LIMIT},
	{_SC_AIO_PRIO_DELTA_MAX, NO_LIMIT},
	{_SC_BC_BASE_MAX, NO_LIMIT},
	{_SC_BC_DIM_MAX, NO_LIMIT},
	{_SC_BC_SCALE_MAX, NO_LIMIT},
	{_SC_BC_STRING_MAX, NO_LIMIT},
	{_SC_COLL_WEIGHTS_MAX, NO_LIMIT},
	{_SC_EXPR_NEST_MAX, NO_LIMIT},
	{_SC_MQ_OPEN_MAX, NO_LIMIT},
	{_SC_MQ_PRIO_MAX, NO_LIMIT},
	{_SC_RE_DUP_MAX, RE_DUP_MAX},
	{_SC_SS_REPL_MAX, NO_LIMIT},
	{_SC_TRACE_EVENT_NAME_MAX, NO_LIMIT},
	{_SC_TRACE_NAME_MAX, NO_LIMIT},
	{_SC_TRACE_SYS_MAX, NO_LIMIT},
	{_SC_TRACE_USER_EVENT_MAX, NO_LIMIT},

	{_SC_ADVISORY_INFO, _POSIX_ADVISORY_INFO},
	{_SC_ASYNCHRONOUS_IO, _POSIX_ASYNCHRONOUS_IO},
	{_SC_BARRIERS, _POSIX_BARRIERS},
	{_SC_CLOCK_SELECTION, _POSIX_CLOCK_SELECTION},
	{_SC_CPUTIME, _POSIX_CPUTIME},
	{_SC_DEVICE_CONTROL, _POSIX_DEVICE_CONTROL},
	{_SC_FSYNC, _POSIX_FSYNC},
	{_SC_IPV6, _POSIX_IPV6},
	{_SC_JOB_CONTROL, _POSIX_JOB_CONTROL},
	{_SC_MAPPED_FILES, _POSIX_MAPPED_FILES},
	{_SC_MEMLOCK, _POSIX_MEMLOCK},
	{_SC_MEMLOCK_RANGE, _POSIX_MEMLOCK_RANGE},
	{_SC_MEMORY_PROTECTION, _POSIX_MEMORY_PROTECTION},
	{_SC_MESSAGE_PASSING, _POSIX_MESSAGE_PASSING},
	{_SC_MONOTONIC_CLOCK, _POSIX_MONOTONIC_CLOCK},
	{_SC_PRIORITIZED_IO, _POSIX_PRIORITIZED_IO},
	{_SC_PRIORITY_SCHEDULING, _POSIX_PRIORITY_SCHEDULING},
	{_SC_RAW_SOCKETS, _POSIX_RAW_SOCKETS},
	{_SC_READER_WRITER_LOCKS, _POSIX_READER_WRITER_LOCKS},
	{_SC_REALTIME_SIGNALS, _POSIX_REALTIME_SIGNALS},
	{_SC_REGEXP, _POSIX_REGEXP},
	{_SC_SAVED_IDS, _POSIX_SAVED_IDS},
	{_SC_SEMAPHORES, _POSIX_SEMAPHORES},
	{_SC_SHARED_MEMORY_OBJECTS, _POSIX_SHARED_MEMORY_OBJECTS},
	{_SC_SHELL, _POSIX_SHELL},
	{_SC_SPAWN, _POSIX_SPAWN},
	{_SC_SPIN_LOCKS, _POSIX_SPIN_LOCKS},
	{_SC_SPORADIC_SERVER, _POSIX_SPORADIC_SERVER},
	{_SC_SYNCHRONIZED_IO, _POSIX_SYNCHRONIZED_IO},
	{_SC_THREADS, _POSIX_THREADS},
	{_SC_THREAD_ATTR_STACKADDR, _POSIX_THREAD_ATTR_STACKADDR},
	{_SC_THREAD_ATTR_STACKSIZE, _POSIX_THREAD_ATTR_STACKSIZE},
	{_SC_THREAD_CPUTIME, _POSIX_THREAD_CPUTIME},
	{_SC_THREAD_PRIORITY_SCHEDULING, _POSIX_THREAD_PRIORITY_SCHEDULING},
	{_SC_THREAD_PRIO_INHERIT, _POSIX_THREAD_PRIO_INHERIT},
	{_SC_THREAD_PRIO_PROTECT, _POSIX_THREAD_PRIO_PROTECT},
	{_SC_THREAD_PROCESS_SHARED, _POSIX_THREAD_PROCESS_SHARED},
	{_SC_THREAD_ROBUST_PRIO_INHERIT, _POSIX_THREAD_ROBUST_PRIO_INHERIT},
	{_SC_THREAD_ROBUST_PRIO_PROTECT, _POSIX_THREAD_ROBUST_PRIO_PROTECT},
	{_SC_THREAD_SAFE_FUNCTIONS, _POSIX_THREAD_SAFE_FUNCTIONS},
	{_SC_THREAD_SPORADIC_SERVER, _POSIX_THREAD_SPORADIC_SERVER},
	{_SC_TIMEOUTS, _POSIX_TIMEOUTS},
	{_SC_TIMERS, _POSIX_TIMERS},
	{_SC_TRACE, _POSIX_TRACE},
	{_SC_TRACE_EVENT_FILTER, _POSIX_TRACE_EVENT_FILTER},
	{_SC_TRACE_INHERIT, _POSIX_TRACE_INHERIT},
	{_SC_TRACE_LOG, _POSIX_TRACE_LOG},
	{_SC_TYPED_MEMORY_OBJECTS, _POSIX_TYPED_MEMORY_OBJECTS},
	{_SC_V8_ILP32_OFF32, _POSIX_V8_ILP32_OFF32},
	{_SC_V8_ILP32_OFFBIG, _POSIX_V8_ILP32_OFFBIG},
	{_SC_V8_LP64_OFF64, _POSIX_V8_LP64_OFF64},
	{_SC_V8_LPBIG_OFFBIG, _POSIX_V8_LPBIG_OFFBIG},
	{_SC_2_C_DEV, _POSIX2_C_DEV},
	{_SC_2_CHAR_TERM, _POSIX2_CHAR_TERM},
	{_SC_2_FORT_RUN, _POSIX2_FORT_RUN},
	{_SC_2_LOCALEDEF, _POSIX2_LOCALEDEF},
	{_SC_2_SW_DEV, _POSIX2_SW_DEV},
	{_SC_2_UPE, _POSIX2_UPE},
	{_SC_XOPEN_CRYPT, _XOPEN_CRYPT},
	{_SC_XOPEN_ENH_I18N, _XOPEN_ENH_I18N},
	{_SC_XOPEN_REALTIME, _XOPEN_REALTIME},
	{_SC_XOPEN_REALTIME_THREADS, _XOPEN_REALTIME_THREADS},
	{_SC_XOPEN_SHM, _XOPEN_SHM},
	{_SC_XOPEN_UNIX, _XOPEN_UNIX},
	{_SC_XOPEN_UUCP, _XOPEN_UUCP},
};

/** The answer for any file. */
constexpr Value PATH_VALUES[] = {
	{_PC_2_SYMLINKS, _POSIX2_SYMLINKS},
	{_PC_ALLOC_SIZE_MIN, POSIX_ALLOC_SIZE_MIN},
	{_PC_ASYNC_IO, _POSIX_ASYNC_IO},
	{_PC_CHOWN_RESTRICTED, _POSIX_CHOWN_RESTRICTED},
	{_PC_FALLOC, _POSIX_FALLOC},
	{_PC_FILESIZEBITS, FILESIZEBITS},
	{_PC_LINK_MAX, LINK_MAX},
	{_PC_MAX_CANON, MAX_CANON},
	{_PC_MAX_INPUT, MAX_INPUT},
	{_PC_NAME_MAX, NAME_MAX},
	{_PC_NO_TRUNC, _POSIX_NO_TRUNC},
	{_PC_PATH_MAX, PATH_MAX},
	{_PC_PIPE_BUF, PIPE_BUF},
	{_PC_PRIO_IO, _POSIX_PRIO_IO},
	{_PC_REC_INCR_XFER_SIZE, POSIX_REC_INCR_XFER_SIZE},
	{_PC_REC_MAX_XFER_SIZE, POSIX_REC_MAX_XFER_SIZE},
	{_PC_REC_MIN_XFER_SIZE, POSIX_REC_MIN_XFER_SIZE},
	{_PC_REC_XFER_ALIGN, POSIX_REC_XFER_ALIGN},
	{_PC_SYMLINK_MAX, SYMLINK_MAX},
	{_PC_SYNC_IO, _POSIX_SYNC_IO},
	{_PC_TEXTDOMAIN_MAX, NAME_MAX - 3},
	{_PC_TIMESTAMP_RESOLUTION, _POSIX_TIMESTAMP_RESOLUTION},
	{_PC_VDISABLE, 0},
};

template<size_t N>
long find_value(const Value(&values)[N], int name)
{
	for (const Value &value : values) {
		if (value.name == name) {
			return value.value;
		}
	}

	return fail(EINVAL);
}

/** Copies a text with its terminator. Returns false if it does not fit; then as much of it as fits is there. */
bool copy_text(const std::string &text, char *buffer, size_t size)
{
	if (size > 0) {
		const size_t length = std::min(text.size(), size - 1);
		memcpy(buffer, text.data(), length);
		buffer[length] = '\0';
	}

	return text.size() < size;
}

std::string host_name()
{
	wchar_t name[HOST_NAME_MAX + 1] {};
	DWORD size = HOST_NAME_MAX + 1;
	GetComputerNameExW(ComputerNameDnsHostname, name, &size);
	return to_utf8(name, size);
}

} // namespace

} // namespace px4_posix

using namespace px4_posix;

long px4_posix_sysconf(int name)
{
	SYSTEM_INFO system;
	MEMORYSTATUSEX memory;
	GetSystemInfo(&system);

	switch (name) {
	case _SC_PAGESIZE:
		return static_cast<long>(system.dwPageSize);

	case _SC_PHYS_PAGES:
	case _SC_AVPHYS_PAGES:
		memory.dwLength = sizeof(memory);
		GlobalMemoryStatusEx(&memory);
		return static_cast<long>((name == _SC_PHYS_PAGES ? memory.ullTotalPhys : memory.ullAvailPhys) / system.dwPageSize);

	case _SC_NPROCESSORS_CONF:
	case _SC_NPROCESSORS_ONLN:
		return static_cast<long>(GetActiveProcessorCount(ALL_PROCESSOR_GROUPS)); // GetSystemInfo() sees 64 at most

	default:
		return find_value(SYSTEM_VALUES, name);
	}
}

long px4_posix_pathconf(const char *path, int name)
{
	return px4_posix_access(AT_FDCWD, path, F_OK, 0) == 0 ? find_value(PATH_VALUES, name) : -1;
}

long px4_posix_fpathconf(int fd, int name)
{
	return find(fd) ? find_value(PATH_VALUES, name) : -1;
}

size_t px4_posix_confstr(int name, char *buffer, size_t size)
{
	if (name < _CS_PATH || name > _CS_V8_ENV) {
		errno = EINVAL;
		return 0;
	}

	if (name != _CS_PATH) {
		return 0; // no compiler option or variable is needed
	}

	wchar_t directory[MAX_PATH];
	const std::string path = to_utf8(directory, GetSystemDirectoryW(directory, MAX_PATH));
	copy_text(path, buffer, size);
	return path.size() + 1;
}

int px4_posix_uname(struct utsname *name)
{
	OSVERSIONINFOW version{};
	version.dwOSVersionInfoSize = sizeof(version);
	RtlGetVersion(&version);

	USHORT process_machine;
	USHORT machine = IMAGE_FILE_MACHINE_AMD64;
	IsWow64Process2(GetCurrentProcess(), &process_machine, &machine);

	const std::string build = std::to_string(version.dwBuildNumber);
	const std::string release = std::to_string(version.dwMajorVersion) + '.' + std::to_string(version.dwMinorVersion) + '.' + build;
	copy_text("Windows_NT", name->sysname, sizeof(name->sysname));
	copy_text(host_name(), name->nodename, sizeof(name->nodename));
	copy_text(release, name->release, sizeof(name->release));
	copy_text("build " + build, name->version, sizeof(name->version));
	copy_text(machine == IMAGE_FILE_MACHINE_ARM64 ? "aarch64" : "x86_64", name->machine, sizeof(name->machine));
	return 0;
}

int px4_posix_gethostname(char *name, size_t size)
{
	return copy_text(host_name(), name, size) ? 0 : fail(ENAMETOOLONG);
}

long px4_posix_gethostid(void)
{
	// Windows makes this id when it is installed
	wchar_t guid[64] {};
	DWORD size = sizeof(guid);
	RegGetValueW(HKEY_LOCAL_MACHINE, L"SOFTWARE\\Microsoft\\Cryptography", L"MachineGuid", RRF_RT_REG_SZ | RRF_SUBKEY_WOW6464KEY,
		     nullptr, guid, &size);
	return static_cast<long>(wcstoul(guid, nullptr, 16)); // the first of its groups has 32 bits
}

int px4_posix_getentropy(void *buffer, size_t size)
{
	if (size > GETENTROPY_MAX) {
		return fail(EINVAL);
	}

	char *next = static_cast<char *>(buffer);

	while (size > 0) {
		unsigned int value;

		if (rand_s(&value) != 0) {
			return fail(ENOSYS);
		}

		const size_t part = std::min(size, sizeof(value));
		memcpy(next, &value, part);
		next += part;
		size -= part;
	}

	return 0;
}
