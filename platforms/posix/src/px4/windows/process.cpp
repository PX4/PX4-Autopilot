/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file process.cpp
 *
 * Process-level POSIX functions on Win32: environment, signals, system
 * configuration, and the process setup in px4_windows_init().
 */

#include "px4_windows_internal.h"

#include <px4_windows/px4_windows.h>

#include <fcntl.h>
#include <signal.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include <dbghelp.h>
#include <io.h>
#include <process.h>
#include <timeapi.h>
#include <tlhelp32.h>

#include <cerrno>
#include <cstdio>

namespace
{

// signals

constexpr int kSignals = 64;
SRWLOCK signal_lock = SRWLOCK_INIT;
struct sigaction signal_actions[kSignals] {};
thread_local sigset_t signal_mask = 0;

/** Runs the recorded action for a signal: false when its action is the default one. */
bool run_signal_action(int sig)
{
	AcquireSRWLockShared(&signal_lock);
	const struct sigaction action = signal_actions[sig];
	ReleaseSRWLockShared(&signal_lock);

	if (action.sa_flags & SA_SIGINFO) {
		if (action.sa_sigaction == nullptr) {
			return false;
		}

		siginfo_t info{};
		info.si_signo = sig;
		info.si_pid = _getpid();
		action.sa_sigaction(sig, &info, nullptr);
		return true;
	}

	if (action.sa_handler == SIG_DFL) {
		return false;
	}

	if (action.sa_handler != SIG_IGN) {
		action.sa_handler(sig);
	}

	return true;
}

BOOL WINAPI console_control_handler(DWORD type)
{
	switch (type) {
	case CTRL_C_EVENT:
	case CTRL_BREAK_EVENT:
		return run_signal_action(SIGINT) ? TRUE : FALSE;

	case CTRL_CLOSE_EVENT:
	case CTRL_LOGOFF_EVENT:
	case CTRL_SHUTDOWN_EVENT:
		if (!run_signal_action(SIGTERM)) {
			return FALSE;
		}

		// Windows ends the process when this returns: give the shutdown some time
		Sleep(3000);
		return TRUE;

	default:
		return FALSE;
	}
}

// process setup

void invalid_parameter_handler(const wchar_t *expression, const wchar_t *function, const wchar_t *file,
			       unsigned int line, uintptr_t reserved)
{
	// POSIX functions report bad arguments (close(-1), a closed descriptor) with
	// errno: returning here makes the C runtime do the same instead of aborting.
	(void)expression;
	(void)function;
	(void)file;
	(void)line;
	(void)reserved;
}

LONG WINAPI unhandled_exception_filter(EXCEPTION_POINTERS *info)
{
	const EXCEPTION_RECORD *record = info->ExceptionRecord;
	fprintf(stderr, "\npx4: unhandled exception 0x%08lx at %p\n", record->ExceptionCode, record->ExceptionAddress);

	HANDLE process = GetCurrentProcess();
	SymSetOptions(SYMOPT_UNDNAME | SYMOPT_DEFERRED_LOADS | SYMOPT_LOAD_LINES);
	SymInitialize(process, nullptr, TRUE);

	void *frames[64];
	const USHORT count = RtlCaptureStackBackTrace(0, 64, frames, nullptr);
	alignas(SYMBOL_INFO) char symbol_storage[sizeof(SYMBOL_INFO) + 256];
	SYMBOL_INFO *symbol = reinterpret_cast<SYMBOL_INFO *>(symbol_storage);

	for (USHORT i = 0; i < count; i++) {
		const DWORD64 address = reinterpret_cast<DWORD64>(frames[i]);
		memset(symbol_storage, 0, sizeof(symbol_storage));
		symbol->SizeOfStruct = sizeof(SYMBOL_INFO);
		symbol->MaxNameLen = 255;
		DWORD64 displacement = 0;
		IMAGEHLP_LINE64 line{};
		line.SizeOfStruct = sizeof(line);
		DWORD line_displacement = 0;

		if (SymFromAddr(process, address, &displacement, symbol)) {
			if (SymGetLineFromAddr64(process, address, &line_displacement, &line)) {
				fprintf(stderr, "  #%u %s+0x%llx (%s:%lu)\n", i, symbol->Name, displacement, line.FileName, line.LineNumber);

			} else {
				fprintf(stderr, "  #%u %s+0x%llx\n", i, symbol->Name, displacement);
			}

		} else {
			fprintf(stderr, "  #%u %p\n", i, frames[i]);
		}
	}

	fflush(stderr);
	return EXCEPTION_CONTINUE_SEARCH;
}

void enable_vt_output(DWORD std_handle)
{
	HANDLE handle = GetStdHandle(std_handle);
	DWORD mode;

	if (handle != INVALID_HANDLE_VALUE && GetConsoleMode(handle, &mode)) {
		SetConsoleMode(handle, mode | ENABLE_VIRTUAL_TERMINAL_PROCESSING);
	}
}

BOOL CALLBACK init_once(PINIT_ONCE once, PVOID parameter, PVOID *context)
{
	(void)once;
	(void)parameter;
	(void)context;

	WSADATA wsa_data;
	WSAStartup(MAKEWORD(2, 2), &wsa_data);

	timeBeginPeriod(1);

	// Windows 11 stops honouring timeBeginPeriod() a few seconds after the start of a process
	// without a visible window, such as px4 started in the background or headless: Win32 waits
	// then end on the 15.6 ms system tick (Sleep(30) took 46 ms in 3 to 5 % of the sleeps).
	// This asks for the 1 ms resolution to be honoured always. It fails on Windows 10 before
	// version 1709, which honours timeBeginPeriod() anyway.
	PROCESS_POWER_THROTTLING_STATE throttling{};
	throttling.Version = PROCESS_POWER_THROTTLING_CURRENT_VERSION;
	throttling.ControlMask = PROCESS_POWER_THROTTLING_IGNORE_TIMER_RESOLUTION;
	throttling.StateMask = 0;
	SetProcessInformation(GetCurrentProcess(), ProcessPowerThrottling, &throttling, sizeof(throttling));

	_set_invalid_parameter_handler(invalid_parameter_handler);
	_set_abort_behavior(0, _WRITE_ABORT_MSG | _CALL_REPORTFAULT);
	SetErrorMode(SEM_FAILCRITICALERRORS | SEM_NOGPFAULTERRORBOX);
	SetUnhandledExceptionFilter(unhandled_exception_filter);

	// files are binary unless opened with O_TEXT, as on POSIX
	_set_fmode(_O_BINARY);
	_setmode(0, _O_BINARY);
	_setmode(1, _O_BINARY);
	_setmode(2, _O_BINARY);

	SetConsoleOutputCP(CP_UTF8);
	enable_vt_output(STD_OUTPUT_HANDLE);
	enable_vt_output(STD_ERROR_HANDLE);
	return TRUE;
}

int __cdecl early_init()
{
	px4_windows_init();
	return 0;
}

} // namespace

// Runs px4_windows_init() among the C runtime's C initializers, so before
// any C++ static constructor opens a file or a socket.
extern "C" __attribute__((section(".CRT$XIY"), used)) int (__cdecl *const px4_windows_early_init)(void) = early_init;

void px4_windows_init(void)
{
	// keeps the initializer above from being discarded with unreferenced data
	(void) * static_cast<int (__cdecl *const volatile *)(void)>(&px4_windows_early_init);

	static INIT_ONCE once = INIT_ONCE_STATIC_INIT;
	InitOnceExecuteOnce(&once, init_once, nullptr, nullptr);
}

int px4_windows_contain_child_processes(void)
{
	// Never closed: the system closes it when this process exits, and the job
	// then ends its remaining processes.
	static HANDLE job = nullptr;

	if (job) {
		return 0;
	}

	HANDLE created = CreateJobObjectW(nullptr, nullptr);

	if (created == nullptr) {
		errno = ENOMEM;
		return -1;
	}

	JOBOBJECT_EXTENDED_LIMIT_INFORMATION limits{};
	limits.BasicLimitInformation.LimitFlags = JOB_OBJECT_LIMIT_KILL_ON_JOB_CLOSE;

	// Since Windows 8 a process can be in nested jobs, so this works when
	// px4 already runs in one (px4_windows.ps1 run, a terminal or an IDE),
	// unless that job forbids it.
	if (!SetInformationJobObject(created, JobObjectExtendedLimitInformation, &limits, sizeof(limits))
	    || !AssignProcessToJobObject(created, GetCurrentProcess())) {
		CloseHandle(created);
		errno = EPERM;
		return -1;
	}

	job = created;
	return 0;
}

// signals

int sigaction(int sig, const struct sigaction *act, struct sigaction *oldact)
{
	if (sig <= 0 || sig >= kSignals || (act && (sig == SIGKILL || sig == SIGSTOP))) {
		errno = EINVAL;
		return -1;
	}

	AcquireSRWLockExclusive(&signal_lock);

	if (oldact) {
		*oldact = signal_actions[sig];
	}

	if (act) {
		signal_actions[sig] = *act;
	}

	ReleaseSRWLockExclusive(&signal_lock);

	if (act && (sig == SIGINT || sig == SIGTERM)) {
		static INIT_ONCE once = INIT_ONCE_STATIC_INIT;
		InitOnceExecuteOnce(&once, [](PINIT_ONCE, PVOID, PVOID *) -> BOOL {
			SetConsoleCtrlHandler(console_control_handler, TRUE);
			return TRUE;
		}, nullptr, nullptr);
	}

	return 0;
}

int sigprocmask(int how, const sigset_t *set, sigset_t *oldset)
{
	return pthread_sigmask(how, set, oldset) == 0 ? 0 : -1;
}

int pthread_sigmask(int how, const sigset_t *set, sigset_t *oldset)
{
	if (oldset) {
		*oldset = signal_mask;
	}

	if (set) {
		switch (how) {
		case SIG_BLOCK: signal_mask |= *set; break;

		case SIG_UNBLOCK: signal_mask &= ~*set; break;

		case SIG_SETMASK: signal_mask = *set; break;

		default: return EINVAL;
		}
	}

	return 0;
}

int kill(pid_t pid, int sig)
{
	if (sig < 0 || sig >= kSignals) {
		errno = EINVAL;
		return -1;
	}

	if (pid == 0 || pid == _getpid()) {
		if (sig == 0 || run_signal_action(sig)) {
			return 0;
		}

		if (sig == SIGCONT || sig == SIGCHLD || sig == SIGURG || sig == SIGWINCH) {
			return 0; // ignored by default
		}

		_exit(128 + sig);
	}

	HANDLE process = OpenProcess(sig == 0 ? PROCESS_QUERY_LIMITED_INFORMATION : PROCESS_TERMINATE, FALSE,
				     static_cast<DWORD>(pid));

	if (process == nullptr) {
		errno = GetLastError() == ERROR_ACCESS_DENIED ? EPERM : ESRCH;
		return -1;
	}

	BOOL ok = TRUE;

	if (sig != 0) {
		ok = TerminateProcess(process, 128 + static_cast<UINT>(sig));
	}

	CloseHandle(process);

	if (!ok) {
		errno = EPERM;
		return -1;
	}

	return 0;
}

// environment

int setenv(const char *name, const char *value, int overwrite)
{
	if (name == nullptr || *name == '\0' || strchr(name, '=') != nullptr) {
		errno = EINVAL;
		return -1;
	}

	if (!overwrite && getenv(name) != nullptr) {
		return 0;
	}

	const errno_t error = _putenv_s(name, value ? value : "");

	if (error != 0) {
		errno = error;
		return -1;
	}

	return 0;
}

int unsetenv(const char *name)
{
	if (name == nullptr || *name == '\0' || strchr(name, '=') != nullptr) {
		errno = EINVAL;
		return -1;
	}

	_putenv_s(name, ""); // an empty value removes the variable
	return 0;
}

// system configuration and identity

long sysconf(int name)
{
	SYSTEM_INFO info;
	GetSystemInfo(&info);

	switch (name) {
	case _SC_PAGESIZE:
		return static_cast<long>(info.dwPageSize);

	case _SC_NPROCESSORS_CONF:
	case _SC_NPROCESSORS_ONLN:
		return static_cast<long>(info.dwNumberOfProcessors);

	case _SC_CLK_TCK:
		return 100;

	case _SC_OPEN_MAX:
		return _getmaxstdio();

	case _SC_PHYS_PAGES: {
			MEMORYSTATUSEX status{};
			status.dwLength = sizeof(status);
			GlobalMemoryStatusEx(&status);
			return static_cast<long>(status.ullTotalPhys / info.dwPageSize);
		}

	default:
		errno = EINVAL;
		return -1;
	}
}

int getpagesize(void)
{
	return static_cast<int>(sysconf(_SC_PAGESIZE));
}

uid_t getuid(void)
{
	return 1000;
}

uid_t geteuid(void)
{
	return 1000;
}

gid_t getgid(void)
{
	return 1000;
}

gid_t getegid(void)
{
	return 1000;
}

pid_t getppid(void)
{
	pid_t parent = 0;
	HANDLE snapshot = CreateToolhelp32Snapshot(TH32CS_SNAPPROCESS, 0);

	if (snapshot == INVALID_HANDLE_VALUE) {
		return 0;
	}

	PROCESSENTRY32W entry{};
	entry.dwSize = sizeof(entry);
	const DWORD self = GetCurrentProcessId();

	for (BOOL more = Process32FirstW(snapshot, &entry); more; more = Process32NextW(snapshot, &entry)) {
		if (entry.th32ProcessID == self) {
			parent = static_cast<pid_t>(entry.th32ParentProcessID);
			break;
		}
	}

	CloseHandle(snapshot);
	return parent;
}
