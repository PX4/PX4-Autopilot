/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file test_windows_threads.cpp
 *
 * What the layer promises where POSIX says nothing, and what only exists on Windows: errors for threads and objects
 * whose life is over, limits, threads that Windows has started, faults and console events as signals, and the exit
 * code of a process that a signal has ended.
 */

#include "clocks.h"
#include "processes.h"
#include "signals.h"
#include "threads.h"

#include <limits.h>
#include <semaphore.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include <atomic>
#include <regex>

#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>

using conformance::Blocked;
using conformance::exit_code;
using conformance::set_of;
using conformance::spawn;
using conformance::status_of_child;
using conformance::Thread;
using conformance::wine_version;

namespace
{

void pause_ms(int ms) { std::this_thread::sleep_for(std::chrono::milliseconds(ms)); }

/** Runs a child of this program and returns its exit code as Windows knows it. */
DWORD windows_exit_code(const std::string &child, const std::string &arguments, DWORD flags = 0)
{
	std::string line = "\"" + conformance::program() + "\" --child " + child + " " + arguments;
	STARTUPINFOA startup{};
	startup.cb = sizeof(startup);
	PROCESS_INFORMATION process{};

	if (!CreateProcessA(nullptr, line.data(), nullptr, nullptr, FALSE, flags, nullptr, nullptr, &startup, &process)) {
		ADD_FAILURE() << "error " << GetLastError() << " of " << line;
		return 0;
	}

	DWORD code = 0;
	EXPECT_EQ(WaitForSingleObject(process.hProcess, 30000), WAIT_OBJECT_0);
	EXPECT_TRUE(GetExitCodeProcess(process.hProcess, &code));
	CloseHandle(process.hThread);
	CloseHandle(process.hProcess);
	return code;
}

constexpr DWORD exit_code_of(int signal) { return 0xE0535000u | static_cast<DWORD>(signal); }

void (*last_function)();

/**
 * Runs a function in the last thread of the process, when Windows has stopped all others.
 *
 * At this point Windows calls the layer as well, for the end of that thread.
 */
void run_at_the_very_end(void (*function)())
{
	last_function = function;
	EXPECT_TRUE(FlsSetValue(FlsAlloc([](void *) { last_function(); }), &last_function));
}

} // namespace

TEST(WindowsThread, TheIdOfAThreadThatIsGoneIsKnownAsSuch)
{
	// GIVEN: the id of a thread that has been joined
	pthread_t id;
	ASSERT_EQ(pthread_create(&id, nullptr, [](void *argument) { return argument; }, nullptr), 0);
	ASSERT_EQ(pthread_join(id, nullptr), 0);

	// THEN: every function says so, and the id never means another thread
	int policy;
	sched_param parameter{};
	char name[16];
	clockid_t clock;
	const Thread other([] { pause_ms(50); });
	EXPECT_EQ(pthread_join(id, nullptr), ESRCH);
	EXPECT_EQ(pthread_detach(id), ESRCH);
	EXPECT_EQ(pthread_cancel(id), ESRCH);
	EXPECT_EQ(pthread_kill(id, 0), ESRCH);
	EXPECT_EQ(pthread_getschedparam(id, &policy, &parameter), ESRCH);
	EXPECT_EQ(pthread_setschedparam(id, SCHED_OTHER, &parameter), ESRCH);
	EXPECT_EQ(pthread_getname_np(id, name, sizeof(name)), ESRCH);
	EXPECT_EQ(pthread_setname_np(id, "name"), ESRCH);
	EXPECT_EQ(pthread_getcpuclockid(id, &clock), ESRCH);
}

TEST(WindowsThread, AThreadOfWindowsCanUseTheLayer)
{
	// GIVEN: a thread that pthread_create() does not know, as those of Windows and its libraries
	static pthread_key_t key;
	static std::atomic<int> destroyed;
	static std::atomic<pthread_t> id;
	destroyed = 0;
	ASSERT_EQ(pthread_key_create(&key, [](void *) { destroyed++; }), 0);
	const auto body = [](void *exits) -> DWORD {
		id = pthread_self();
		EXPECT_EQ(pthread_kill(id, 0), 0);
		EXPECT_EQ(pthread_setspecific(key, &key), 0);
		static pthread_mutex_t mutex = PTHREAD_MUTEX_INITIALIZER;
		EXPECT_EQ(pthread_mutex_lock(&mutex), 0);
		EXPECT_EQ(pthread_mutex_unlock(&mutex), 0);

		if (exits)
		{
			pthread_exit(nullptr);
		}

		return 0;
	};

	for (void *exits : {static_cast<void *>(nullptr), static_cast<void *>(&key)}) {
		// WHEN: it ends, by itself or with pthread_exit()
		const HANDLE thread = CreateThread(nullptr, 0, body, exits, 0, nullptr);
		ASSERT_NE(thread, nullptr);
		ASSERT_EQ(WaitForSingleObject(thread, 10000), WAIT_OBJECT_0);
		CloseHandle(thread);

		// THEN: its data has been destroyed, and its id is no longer in use
		EXPECT_EQ(destroyed, exits ? 2 : 1);
		EXPECT_EQ(pthread_kill(id, 0), ESRCH);
	}

	EXPECT_EQ(pthread_key_delete(key), 0);
}

CHILD(ends_with_busy_threads)
{
	// GIVEN: threads that Windows stops at any point of their work with shared objects
	static pthread_mutex_t mutexes[4];
	static pthread_cond_t condition;
	static sem_t semaphore;
	static pthread_t one;
	static std::atomic<bool> begin{false};
	EXPECT_EQ(pthread_cond_init(&condition, nullptr), 0);
	EXPECT_EQ(sem_init(&semaphore, 0, 0), 0);

	for (pthread_mutex_t &mutex : mutexes) {
		EXPECT_EQ(pthread_mutex_init(&mutex, nullptr), 0);
	}

	for (int i = 0; i < 6; i++) {
		EXPECT_EQ(pthread_create(&one, nullptr, [](void *argument) {
			while (!begin) { pause_ms(1); }

			unsigned int k = 0;

			while (!argument) {
				pthread_mutex_t &mutex = mutexes[k % 4];
				pthread_mutex_lock(&mutex);
				timespec soon;
				clock_gettime(CLOCK_REALTIME, &soon);
				k % 16 ? pthread_cond_broadcast(&condition) : pthread_cond_timedwait(&condition, &mutex, &soon);
				pthread_mutex_unlock(&mutex);
				k % 2 ? sem_post(&semaphore) : sem_trywait(&semaphore);
				k++;
			}

			return argument;
		}, nullptr), 0);
		// These hold a lock of the layer nearly all the time
		EXPECT_EQ(pthread_create(&one, nullptr, [](void *argument) {
			while (!begin) { pause_ms(1); }

			while (!argument) { pthread_kill(pthread_self(), 0); }

			return argument;
		}, nullptr), 0);
	}

	// THEN: whatever they have left behind, calls that do not have to wait for another thread come back
	run_at_the_very_end([] {
		static pthread_mutex_t own = PTHREAD_MUTEX_INITIALIZER;
		const timespec time{0, 1000000};
		pthread_mutex_lock(&own);
		pthread_mutex_unlock(&own);
		pthread_mutex_trylock(&mutexes[0]);
		pthread_cond_broadcast(&condition);
		sem_post(&semaphore);
		pthread_cancel(one);
		nanosleep(&time, nullptr);
	});
	begin = true;
	pause_ms(20);
	exit(7);
}

CHILD(waits_for_a_stopped_thread)
{
	static pthread_mutex_t mutex = PTHREAD_MUTEX_INITIALIZER;
	static sem_t locked;
	pthread_t thread;
	EXPECT_EQ(sem_init(&locked, 0, 0), 0);
	EXPECT_EQ(pthread_create(&thread, nullptr, [](void *argument) {
		pthread_mutex_lock(&mutex);
		sem_post(&locked);
		pause();
		return argument;
	}, nullptr), 0);
	EXPECT_EQ(sem_wait(&locked), 0);
	run_at_the_very_end([] { pthread_mutex_lock(&mutex); });
	exit(7);
}

TEST(WindowsThread, TheLastOneIsNotHeldUpByThoseThatWindowsHasStopped)
{
	// THEN: a process ends, whatever its threads were doing
	for (int i = 0; i < 5; i++) {
		EXPECT_EQ(exit_code(status_of_child(spawn("ends_with_busy_threads"))), 7);
	}

	// THEN: a wait for something that only a stopped thread could do ends the process, instead of lasting for ever
	const int status = status_of_child(spawn("waits_for_a_stopped_thread"));
	EXPECT_TRUE(WIFSIGNALED(status));
	EXPECT_EQ(WTERMSIG(status), SIGABRT);
}

TEST(WindowsThread, LocksHaveLimits)
{
	// GIVEN: robust mutexes, of which one thread can hold 32
	pthread_mutexattr_t attributes;
	ASSERT_EQ(pthread_mutexattr_init(&attributes), 0);
	ASSERT_EQ(pthread_mutexattr_setrobust(&attributes, PTHREAD_MUTEX_ROBUST), 0);
	std::vector<pthread_mutex_t> robust(33);

	for (pthread_mutex_t &mutex : robust) {
		ASSERT_EQ(pthread_mutex_init(&mutex, &attributes), 0);
	}

	for (size_t i = 0; i < 32; i++) {
		EXPECT_EQ(pthread_mutex_lock(&robust[i]), 0);
	}

	EXPECT_EQ(pthread_mutex_lock(&robust[32]), EAGAIN);
	EXPECT_EQ(pthread_mutex_unlock(&robust[7]), 0);
	EXPECT_EQ(pthread_mutex_lock(&robust[32]), 0);

	for (size_t i = 0; i < 33; i++) {
		EXPECT_EQ(pthread_mutex_unlock(&robust[i]), i == 7 ? EPERM : 0);
	}

	// WHEN: a recursive mutex is locked more than 16 million times
	pthread_mutex_t recursive = PTHREAD_RECURSIVE_MUTEX_INITIALIZER;
	long count = 0;
	int error;

	while ((error = pthread_mutex_lock(&recursive)) == 0) {
		count++;
	}

	// THEN: that is an error, and the count is still right
	EXPECT_EQ(error, EAGAIN);
	EXPECT_EQ(count, 1 << 24);

	while (pthread_mutex_unlock(&recursive) == 0) {
		count--;
	}

	EXPECT_EQ(count, 0);
}

TEST(WindowsThread, WhatIsInUseCannotBeDestroyed)
{
	static pthread_mutex_t mutex = PTHREAD_MUTEX_INITIALIZER;
	static pthread_cond_t condition = PTHREAD_COND_INITIALIZER;
	static pthread_rwlock_t lock = PTHREAD_RWLOCK_INITIALIZER;
	static pthread_barrier_t barrier;
	static sem_t semaphore;
	static bool go;
	static std::atomic<int> arrived;
	go = false;
	arrived = 0;
	ASSERT_EQ(sem_init(&semaphore, 0, 0), 0);
	ASSERT_EQ(pthread_barrier_init(&barrier, nullptr, 2), 0);

	// GIVEN: threads that use each of them
	const Thread a([] {
		pthread_mutex_lock(&mutex);
		arrived++;

		while (!go)
		{
			pthread_cond_wait(&condition, &mutex);
		}

		pthread_mutex_unlock(&mutex);
	});
	const Thread b([] { arrived++; sem_wait(&semaphore); });
	const Thread c([] { arrived++; pthread_barrier_wait(&barrier); });

	while (arrived < 3) { pause_ms(1); } // on a busy computer a thread can take long to start

	pause_ms(50);
	ASSERT_EQ(pthread_mutex_lock(&mutex), 0);
	ASSERT_EQ(pthread_rwlock_rdlock(&lock), 0);
	EXPECT_EQ(pthread_mutex_destroy(&mutex), EBUSY);
	EXPECT_EQ(pthread_cond_destroy(&condition), EBUSY);
	EXPECT_EQ(pthread_rwlock_destroy(&lock), EBUSY);
	EXPECT_EQ(pthread_barrier_destroy(&barrier), EBUSY);
	EXPECT_ERRNO(sem_destroy(&semaphore), EBUSY);
	go = true;
	EXPECT_EQ(pthread_cond_signal(&condition), 0);
	EXPECT_EQ(pthread_mutex_unlock(&mutex), 0);
	EXPECT_EQ(pthread_rwlock_unlock(&lock), 0);
	EXPECT_EQ(sem_post(&semaphore), 0);
	pthread_barrier_wait(&barrier);
}

TEST(WindowsThread, WhatIsDestroyedCannotBeUsed)
{
	pthread_mutex_t mutex = PTHREAD_MUTEX_INITIALIZER, other = PTHREAD_MUTEX_INITIALIZER;
	EXPECT_EQ(pthread_mutex_destroy(&mutex), 0);
	EXPECT_EQ(pthread_mutex_lock(&mutex), EINVAL);
	EXPECT_EQ(pthread_mutex_trylock(&mutex), EINVAL);
	EXPECT_EQ(pthread_mutex_destroy(&mutex), EINVAL);

	pthread_cond_t condition = PTHREAD_COND_INITIALIZER;
	EXPECT_EQ(pthread_cond_destroy(&condition), 0);
	EXPECT_EQ(pthread_mutex_lock(&other), 0);
	EXPECT_EQ(pthread_cond_wait(&condition, &other), EINVAL);
	EXPECT_EQ(pthread_mutex_unlock(&other), 0);

	sem_t semaphore;
	int value;
	EXPECT_EQ(sem_init(&semaphore, 0, 1), 0);
	EXPECT_EQ(sem_destroy(&semaphore), 0);
	EXPECT_ERRNO(sem_wait(&semaphore), EINVAL);
	EXPECT_ERRNO(sem_trywait(&semaphore), EINVAL);
	EXPECT_ERRNO(sem_post(&semaphore), EINVAL);
	EXPECT_ERRNO(sem_getvalue(&semaphore, &value), EINVAL);
	EXPECT_ERRNO(sem_destroy(&semaphore), EINVAL);

	pthread_rwlock_t lock = PTHREAD_RWLOCK_INITIALIZER;
	EXPECT_EQ(pthread_rwlock_destroy(&lock), 0);
	EXPECT_EQ(pthread_rwlock_rdlock(&lock), EINVAL);
	EXPECT_EQ(pthread_rwlock_wrlock(&lock), EINVAL);

	pthread_barrier_t barrier;
	EXPECT_EQ(pthread_barrier_init(&barrier, nullptr, 1), 0);
	EXPECT_EQ(pthread_barrier_destroy(&barrier), 0);
	EXPECT_EQ(pthread_barrier_wait(&barrier), EINVAL);

	pthread_spinlock_t spin;
	EXPECT_EQ(pthread_spin_init(&spin, 1), EINVAL);
}

TEST(WindowsThread, EverybodyHearsThatAMutexIsLost)
{
	// GIVEN: a robust mutex whose owner has died, a new owner, and four threads that wait
	static pthread_mutex_t mutex;
	static std::atomic<int> lost;
	lost = 0;
	pthread_mutexattr_t attributes;
	ASSERT_EQ(pthread_mutexattr_init(&attributes), 0);
	ASSERT_EQ(pthread_mutexattr_setrobust(&attributes, PTHREAD_MUTEX_ROBUST), 0);
	ASSERT_EQ(pthread_mutex_init(&mutex, &attributes), 0);
	Thread([] { EXPECT_EQ(pthread_mutex_lock(&mutex), 0); }).join();
	ASSERT_EQ(pthread_mutex_lock(&mutex), EOWNERDEAD);
	std::vector<Thread> threads;
	threads.reserve(4);

	for (int i = 0; i < 4; i++) {
		threads.emplace_back([] { lost += pthread_mutex_lock(&mutex) == ENOTRECOVERABLE; });
	}

	pause_ms(50);

	// WHEN: the owner unlocks it without repairing what it protects
	EXPECT_EQ(pthread_mutex_unlock(&mutex), 0);

	// THEN: all of them come back
	threads.clear();
	EXPECT_EQ(lost, 4);
	EXPECT_EQ(pthread_mutex_destroy(&mutex), 0);
}

TEST(WindowsThread, AnInitialisationThatThrowsIsDoneAgain)
{
	static pthread_once_t once = PTHREAD_ONCE_INIT;
	static int calls;
	calls = 0;
	void (*const initialise)() = [] {
		if (calls++ == 0)
		{
			throw 7;
		}
	};
	int caught = 0;

	try {
		pthread_once(&once, initialise);

	} catch (int number) {
		caught = number;
	}

	EXPECT_EQ(caught, 7);
	EXPECT_EQ(pthread_once(&once, initialise), 0);
	EXPECT_EQ(pthread_once(&once, initialise), 0);
	EXPECT_EQ(calls, 2);
}

namespace
{

// What the handler has seen. The compiler cannot know that a write to memory calls it
volatile int fault_number, fault_code;
void *volatile fault_address;

/** Makes each fault that Windows has a number for. */
void provoke_faults()
{
	// WHEN: a thread writes to memory that it may not use
	char *const page = static_cast<char *>(VirtualAlloc(nullptr, 4096, MEM_COMMIT | MEM_RESERVE, PAGE_NOACCESS));
	ASSERT_NE(page, nullptr);
	*const_cast<volatile char *>(page + 100) = 5;

	// THEN: the handler gets the address, and as it has repaired the reason, the instruction works the second time
	EXPECT_EQ(fault_number, SIGSEGV);
	EXPECT_EQ(fault_code, SEGV_MAPERR);
	EXPECT_EQ(fault_address, page + 100);
	EXPECT_EQ(page[100], 5);
	VirtualFree(page, 0, MEM_RELEASE);

	// THEN: each fault of Windows has its signal
	const struct {
		DWORD exception;
		int number, code;
	} faults[] {
		{EXCEPTION_DATATYPE_MISALIGNMENT, SIGBUS, BUS_ADRALN}, {EXCEPTION_ILLEGAL_INSTRUCTION, SIGILL, ILL_ILLOPC}, {EXCEPTION_PRIV_INSTRUCTION, SIGILL, ILL_PRVOPC},
		{EXCEPTION_INT_DIVIDE_BY_ZERO, SIGFPE, FPE_INTDIV}, {EXCEPTION_INT_OVERFLOW, SIGFPE, FPE_INTOVF}, {EXCEPTION_FLT_DIVIDE_BY_ZERO, SIGFPE, FPE_FLTDIV},
		{EXCEPTION_FLT_OVERFLOW, SIGFPE, FPE_FLTOVF}, {EXCEPTION_FLT_UNDERFLOW, SIGFPE, FPE_FLTUND}, {EXCEPTION_FLT_INEXACT_RESULT, SIGFPE, FPE_FLTRES},
		{EXCEPTION_FLT_INVALID_OPERATION, SIGFPE, FPE_FLTINV},
	};

	for (const auto &fault : faults) {
		RaiseException(fault.exception, 0, 0, nullptr);
		EXPECT_EQ(fault_number, fault.number) << std::hex << fault.exception;
		EXPECT_EQ(fault_code, fault.code) << std::hex << fault.exception;
	}

	const ULONG_PTR information[] {0, 0};
	RaiseException(static_cast<DWORD>(EXCEPTION_IN_PAGE_ERROR), 0, 2, information);
	EXPECT_EQ(fault_number, SIGBUS);
	EXPECT_EQ(fault_code, BUS_ADRERR);
}

} // namespace

TEST(WindowsSignal, FaultsBecomeSignals)
{
	// GIVEN: handlers for faults
	std::vector<std::pair<int, struct sigaction>> saved;

	for (int signal : {SIGSEGV, SIGBUS, SIGILL, SIGFPE}) {
		struct sigaction action {}, old {};
		action.sa_flags = SA_SIGINFO;
		action.sa_sigaction = [](int number, siginfo_t *info, void *) {
			fault_number = number;
			fault_code = info->si_code;
			fault_address = info->si_addr;

			if (number == SIGSEGV && fault_address) { // makes the memory accessible
				DWORD before;
				VirtualProtect(fault_address, 1, PAGE_READWRITE, &before);
			}
		};
		ASSERT_EQ(sigaction(signal, &action, &old), 0);
		saved.emplace_back(signal, old);
	}

	// The main thread is not the place for this. GoogleTest catches the faults of a test itself with Microsoft's
	// compilers, and the start-up code of mingw-w64 hides misaligned accesses and integer overflows
	Thread(provoke_faults).join();

	for (const auto &old : saved) {
		EXPECT_EQ(sigaction(old.first, &old.second, nullptr), 0);
	}
}

CHILD(end_by_signal)
{
	const int signal = atoi(args[0].c_str());

	if (signal == SIGSEGV) {
		SetErrorMode(SEM_FAILCRITICALERRORS | SEM_NOGPFAULTERRORBOX);
		volatile uintptr_t nowhere = 16; // GCC refuses a constant
		*reinterpret_cast<volatile int *>(nowhere) = 1;
	}

	if (signal == 0) {
		struct sigaction action {};
		action.sa_handler = [](int) {};
		sigaction(SIGSEGV, &action, nullptr); // so that the layer looks at faults
		RaiseException(0xE0001234, 0, 0, nullptr); // and this is none
	}

	raise(signal);
	return 1;
}

TEST(WindowsSignal, TheExitCodeSaysWhichOneHasEndedTheProcess)
{
	for (int signal : {SIGHUP, SIGINT, SIGKILL, SIGPIPE, SIGTERM, SIGUSR1}) {
		EXPECT_EQ(windows_exit_code("end_by_signal", std::to_string(signal)), exit_code_of(signal));
	}

	// THEN: a crash keeps the code that Windows gives it, for those who look for it
	EXPECT_EQ(windows_exit_code("end_by_signal", std::to_string(SIGSEGV)), static_cast<DWORD>(EXCEPTION_ACCESS_VIOLATION));

	if (wine_version() == 0) { // Wine may give the exit code of its debugger instead
		EXPECT_EQ(windows_exit_code("end_by_signal", "0"), 0xE0001234u);
	}
}

CHILD(crash)
{
	// px4 has handlers for some signals from its start on
	struct sigaction action {};
	action.sa_handler = [](int) {};
	EXPECT_EQ(sigaction(SIGINT, &action, nullptr), 0);
	SetErrorMode(SEM_FAILCRITICALERRORS | SEM_NOGPFAULTERRORBOX);
	volatile uintptr_t nowhere = 16; // GCC refuses a constant
	*reinterpret_cast<volatile int *>(nowhere) = 1;
	return 0;
}

TEST(WindowsSignal, ACrashSaysWhereItHappened)
{
	// WHEN: a program crashes
	conformance::Pipe errors;
	posix_spawn_file_actions_t actions;
	EXPECT_EQ(posix_spawn_file_actions_init(&actions), 0);
	EXPECT_EQ(posix_spawn_file_actions_adddup2(&actions, errors.writer, STDERR_FILENO), 0);
	const pid_t pid = conformance::spawn("crash", {}, &actions);
	EXPECT_EQ(posix_spawn_file_actions_destroy(&actions), 0);
	errors.writer.reset();
	std::string text;

	for (char c; read(errors.reader, &c, 1) == 1;) {
		text += c;
	}

	// THEN: a line has the exception, the module and the place in it
	conformance::status_of_child(pid);
	const std::regex line("Segmentation fault: exception 0xc0000005 at [^ ]*unit-test[^ ]*\\.exe\\+0x[0-9a-f]+\n");
	EXPECT_TRUE(std::regex_search(text, line)) << text;
}

TEST(WindowsSignal, TheQueueHasALimit)
{
	// GIVEN: a signal that nobody takes
	const Blocked blocked{SIGRTMIN};
	int sent = 0;

	while (sent < 100000 && sigqueue(getpid(), SIGRTMIN, sigval{}) == 0) {
		sent++;
	}

	// THEN: at some point no more fit, and none of the others is lost
	EXPECT_EQ(errno, EAGAIN);
	EXPECT_GE(sent, 32); // _POSIX_SIGQUEUE_MAX
	const sigset_t set = set_of({SIGRTMIN});
	const timespec no_time{0, 0};

	while (sigtimedwait(&set, nullptr, &no_time) == SIGRTMIN) {
		sent--;
	}

	EXPECT_EQ(sent, 0);
}

TEST(WindowsSignal, NobodyCanStopAProcess)
{
	EXPECT_ERRNO(raise(SIGSTOP), EINVAL);
	EXPECT_ERRNO(kill(-1, SIGTERM), EPERM);
	EXPECT_ERRNO(kill(-12345, SIGTERM), ESRCH);
}

CHILD(presses_a_key)
{
	// Like the shell of px4: the main thread waits for input, and the handler does not ask for a restart
	static volatile bool should_exit;
	static DWORD event;
	event = args[0] == "ctrl_c" ? CTRL_C_EVENT : CTRL_BREAK_EVENT;
	const bool as_started = args.size() > 2;

	if (!as_started) {
		SetConsoleCtrlHandler(nullptr, FALSE); // who ignores Ctrl+C hands that down to its children
	}

	if (args[1] == "with_handler") {
		static DWORD main_thread;
		main_thread = GetCurrentThreadId();
		struct sigaction action {};
		action.sa_handler = [](int) {
			if (GetCurrentThreadId() != main_thread) {
				_exit(44);
			}

			should_exit = true;
		};
		sigaction(event == CTRL_C_EVENT ? SIGINT : SIGQUIT, &action, nullptr);
	}

	const Thread keyboard([as_started] {
		pause_ms(300);
		_exit(GenerateConsoleCtrlEvent(event, 0) ? (pause_ms(as_started ? 1000 : 10000), 1) : 2);
	});

	while (!should_exit) {
		getchar();
	}

	_exit(43);
}

TEST(WindowsSignal, TheConsoleSendsThem)
{
	const struct {
		const char *name;
		int number;
	} keys[] {{"ctrl_c", SIGINT}, {"ctrl_break", SIGQUIT}};

	for (const auto &key : keys) {
		if (wine_version() != 0 && key.number == SIGQUIT) {
			continue; // Wine does not deliver this event
		}

		// GIVEN: a program that waits for a key, in a console of its own so that nobody else gets the event
		const std::string name = key.name;

		// THEN: Ctrl+C and Ctrl+Break end it, with the code of the signal or the one that Windows has for both
		const DWORD code = windows_exit_code("presses_a_key", name + " without_handler", CREATE_NO_WINDOW);
		EXPECT_TRUE(code == exit_code_of(key.number) || code == static_cast<DWORD>(STATUS_CONTROL_C_EXIT) || wine_version() == 9) << std::hex
				<< code;

		// THEN: a handler always runs in the main thread, as on Linux and macOS, and ends its wait for a key. In any
		// other thread (exit code 44) px4 would stay at its prompt
		for (int i = 0; i < 3; i++) {
			EXPECT_EQ(windows_exit_code("presses_a_key", name + " with_handler", CREATE_NO_WINDOW), 43u);
		}
	}
}

TEST(WindowsSignal, AHandlerTakesThePlaceOfAnInheritedIgnore)
{
	// GIVEN: a shell that starts its programs with Ctrl+C ignored, as MSYS2 does. Windows hands that down
	ASSERT_TRUE(SetConsoleCtrlHandler(nullptr, TRUE));

	// WHEN: somebody presses Ctrl+C in a program that has a handler, and in one that has none
	const DWORD with_handler = windows_exit_code("presses_a_key", "ctrl_c with_handler as_started", CREATE_NO_WINDOW);
	const DWORD without_handler = windows_exit_code("presses_a_key", "ctrl_c without_handler as_started", CREATE_NO_WINDOW);
	SetConsoleCtrlHandler(nullptr, FALSE);

	// THEN: the handler runs, as on POSIX after an inherited SIG_IGN, and the other program goes on until it ends itself
	EXPECT_EQ(with_handler, 43u);
	EXPECT_EQ(without_handler, 1u);
}

TEST(WindowsTimer, ThereIsALimit)
{
	std::vector<timer_t> timers;
	timer_t timer;
	sigevent event{};
	event.sigev_notify = SIGEV_NONE;

	while (timers.size() < 1000 && timer_create(CLOCK_MONOTONIC, &event, &timer) == 0) {
		timers.push_back(timer);
	}

	EXPECT_EQ(errno, EAGAIN);
	EXPECT_EQ(timers.size(), static_cast<size_t>(TIMER_MAX));

	for (timer_t each : timers) {
		EXPECT_EQ(timer_delete(each), 0);
	}

	// THEN: a deleted timer is known as such
	itimerspec value{};
	EXPECT_ERRNO(timer_delete(timers[0]), EINVAL);
	EXPECT_ERRNO(timer_gettime(timers[0], &value), EINVAL);
	EXPECT_ERRNO(timer_settime(timers[0], 0, &value, nullptr), EINVAL);
	EXPECT_ERRNO(timer_getoverrun(timers[0]), EINVAL);
	event.sigev_notify = 77;
	EXPECT_ERRNO(timer_create(CLOCK_MONOTONIC, &event, &timer), EINVAL);
}

TEST(WindowsClock, TheZoneIsThatOfTheControlPanel)
{
	unsetenv("TZ");
	tzset();
	TIME_ZONE_INFORMATION zone;
	ASSERT_NE(GetTimeZoneInformation(&zone), TIME_ZONE_ID_INVALID);
	EXPECT_EQ(timezone, (zone.Bias + zone.StandardBias) * 60);

	for (long long seconds = 1200000000; seconds < 2000000000; seconds += 12345678) {
		// GIVEN: what Windows says about a time
		const long long since_1601 = seconds * 10000000 + 116444736000000000;
		const FILETIME file_time{static_cast<DWORD>(since_1601), static_cast<DWORD>(since_1601 >> 32)};
		SYSTEMTIME utc, expected;
		ASSERT_TRUE(FileTimeToSystemTime(&file_time, &utc));
		ASSERT_TRUE(SystemTimeToTzSpecificLocalTime(nullptr, &utc, &expected));

		// THEN: localtime_r() says the same
		const time_t time = seconds;
		tm value{};
		ASSERT_EQ(localtime_r(&time, &value), &value);
		EXPECT_EQ(value.tm_mday, expected.wDay) << seconds;
		EXPECT_EQ(value.tm_hour, expected.wHour) << seconds;
		EXPECT_EQ(value.tm_min, expected.wMinute) << seconds;
	}
}
