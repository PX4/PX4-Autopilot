/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file signal.cpp
 *
 * Signals within the process.
 *
 * A signal that is sent goes into the set of a thread or of the process, and the threads that may take
 * it are woken (Wakeup::notify()). A thread looks at the sets while it waits, and when it changes its
 * mask. Then it runs the handler itself, as POSIX requires. The effect of a signal that has no handler
 * and ends the process does not wait for a thread: the sender ends the process.
 *
 * The runtime raises SIGABRT in abort(), and Windows reports faults of the program and the keys of the
 * console in its own ways. They are connected when the program first asks for one of these signals.
 */

// The names signal() and raise() are those of the runtime in this file
#define PX4_POSIX_RUNTIME_SIGNAL

#include "thread.h"

#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <algorithm>
#include <iterator>

#include <psapi.h>

extern "C" void (*signal(int, void (*)(int)))(int); // of the runtime

namespace px4_posix
{
namespace threads
{
namespace
{

SRWLOCK signals_lock = SRWLOCK_INIT; ///< guards the actions, all sets of pending signals and their queues
struct sigaction actions[NSIG];
PendingSignals process_pending;
QueuedSignal queue[SIGQUEUE_MAX];

constexpr sigset_t bit_of(int number) { return static_cast<sigset_t>(1) << (number - 1); }

constexpr sigset_t NEVER_BLOCKED = bit_of(SIGKILL) | bit_of(SIGSTOP);
constexpr sigset_t IGNORED_BY_DEFAULT = bit_of(SIGCHLD) | bit_of(SIGCONT) | bit_of(SIGURG) | bit_of(SIGWINCH);
constexpr sigset_t STOP_BY_DEFAULT = bit_of(SIGSTOP) | bit_of(SIGTSTP) | bit_of(SIGTTIN) | bit_of(SIGTTOU);

bool is_signal(int number) { return number > 0 && number < NSIG; }

// The caller of the following functions holds signals_lock

bool is_ignored(int number)
{
	return actions[number].sa_handler == SIG_IGN
	       || (actions[number].sa_handler == SIG_DFL && (IGNORED_BY_DEFAULT & bit_of(number)));
}

/**
 * Adds a signal to a set. Returns false if it needs a place in the queue and all are taken.
 *
 * @param reserved the place of a timer for its signal, or null
 */
bool add(PendingSignals &pending, const siginfo_t &info, QueuedSignal *reserved)
{
	const bool realtime = info.si_signo >= SIGRTMIN;

	if (!realtime && !reserved && (pending.set & bit_of(info.si_signo))) {
		return true; // an ordinary signal waits only once
	}

	QueuedSignal *entry = reserved ? reserved
	: std::find_if(std::begin(queue), std::end(queue), [](const QueuedSignal & e) { return !e.used; });

	if (entry != std::end(queue)) {
		entry->info = info;
		entry->next = nullptr;
		entry->used = true;
		QueuedSignal **end = &pending.first;

		while (*end) {
			end = &(*end)->next;
		}

		*end = entry;

	} else if (realtime || info.si_code == SI_QUEUE) {
		return false;
	}

	pending.set |= bit_of(info.si_signo);
	return true;
}

/** Takes the signal with the lowest number that is pending and wanted. Returns false if there is none. */
bool take(PendingSignals &pending, sigset_t wanted, siginfo_t &info)
{
	wanted &= pending.set;

	if (!wanted) {
		return false;
	}

	info = siginfo_t{};
	info.si_signo = 1;

	while (!(wanted & bit_of(info.si_signo))) {
		info.si_signo++;
	}

	const int number = info.si_signo;
	bool found = false;
	bool more = false;

	for (QueuedSignal **link = &pending.first; *link;) {
		QueuedSignal *entry = *link;

		if (entry->info.si_signo == number && !found) {
			info = entry->info;
			*link = entry->next;
			entry->used = false;
			entry->delivered_overruns = entry->overruns;
			found = true;

		} else {
			more |= entry->info.si_signo == number;
			link = &entry->next;
		}
	}

	if (!more) {
		pending.set &= ~bit_of(number);
	}

	return true;
}

void discard(PendingSignals &pending, int number)
{
	siginfo_t info;

	while (take(pending, bit_of(number), info)) {}
}

/** What a signal does that has no handler. */
[[noreturn]] void end_process(int number)
{
	TerminateProcess(GetCurrentProcess(), EXIT_BY_SIGNAL | number);
	abort(); // not reached
}

/**
 * The signals for the process that this thread leaves to the main thread, as Linux does: Ctrl+C has to end the
 * read() of the shell in main(). The caller holds threads_lock.
 */
sigset_t signals_of_main(const Thread &self)
{
	for (const Thread *thread = all_threads; thread; thread = thread->next) {
		if (is_main(*thread)) {
			return thread == &self || thread->ended ? 0 : ~thread->blocked;
		}
	}

	return 0;
}

/**
 * Sends a signal to a thread, or to the process if `id` is PTHREAD_NULL.
 *
 * For a signal to the process POSIX leaves the choice among the threads that do not block it or that wait
 * for it in sigwait(). This function wakes one of those in sigwait(), and otherwise the main thread, then the
 * calling thread, whose handler has then run when kill() returns, or all of them. The signal stays pending for
 * the process until one of them takes it, because the chosen thread may end or block it first.
 *
 * @return 0 or an error number
 */
int send(pthread_t id, const siginfo_t &info, QueuedSignal *reserved = nullptr)
{
	const int number = info.si_signo;
	const sigset_t bit = bit_of(number);
	Thread &self = current();
	{
		const LockGuard threads_guard(threads_lock);
		const LockGuard guard(signals_lock);
		Thread *target = id ? find(id) : nullptr;
		PendingSignals &pending = id && target ? target->pending : process_pending;

		if (id && (!target || target->ended)) {
			return target ? 0 : ESRCH; // the id of a thread that has ended is valid until it is joined
		}

		bool blocked = !(NEVER_BLOCKED & bit);
		Thread *main_thread = nullptr;

		for (Thread *thread = id ? target : all_threads; thread; thread = id ? nullptr : thread->next) {
			if (!thread->ended && !thread->is_service) {
				blocked &= (thread->blocked & bit) != 0;

				if (thread->awaited & bit) {
					target = thread;
				}

				if (is_main(*thread) && !(thread->blocked & bit)) {
					main_thread = thread;
				}
			}
		}

		if (!target) {
			target = main_thread;
		}

		if (!target && !(self.blocked & bit)) {
			target = &self;
		}

		const bool acts = !blocked && !(target && (target->awaited & bit));

		if (acts && is_ignored(number)) {
			return 0;
		}

		if (!acts || actions[number].sa_handler != SIG_DFL) {
			if (!add(pending, info, reserved)) {
				return EAGAIN;
			}

			if (target && (target->awaited & bit)) {
				target->awaited = 0; // it returns with this signal. The next one is for another thread that waits
			}

			for (Thread *thread = target ? target : all_threads; thread; thread = target ? nullptr : thread->next) {
				if (target || !(thread->blocked & bit)) {
					thread->wakeup.notify();
				}
			}

			return 0;
		}

		if (STOP_BY_DEFAULT & bit) {
			return EINVAL; // Windows cannot stop a process
		}
	}
	end_process(number);
}

/** Runs a handler with the signals blocked that its action names. */
void call_handler(Thread &self, const struct sigaction &action, siginfo_t &info)
{
	const sigset_t blocked = self.blocked;
	const sigset_t itself = action.sa_flags & SA_NODEFER ? 0 : bit_of(info.si_signo);
	self.blocked = (blocked | action.sa_mask | itself) & ~NEVER_BLOCKED;

	if (action.sa_flags & SA_RESETHAND) {
		actions[info.si_signo].sa_handler = SIG_DFL;
		actions[info.si_signo].sa_flags &= ~SA_SIGINFO;
	}

	if (action.sa_flags & SA_SIGINFO) {
		action.sa_sigaction(info.si_signo, &info, nullptr);

	} else {
		action.sa_handler(info.si_signo);
	}

	self.blocked = blocked;
}

siginfo_t make_info(int number, int code, union sigval value = {})
{
	siginfo_t info{};
	info.si_signo = number;
	info.si_code = code;
	info.si_pid = static_cast<pid_t>(GetCurrentProcessId());
	info.si_value = value;
	return info;
}

// What Windows reports in its own ways

/**
 * Takes back a signal that a thread could have taken by now. It may compute or wait in a function of Windows.
 * A signal that every thread blocks stays pending.
 */
bool take_back(int number, siginfo_t &info)
{
	const LockGuard threads_guard(threads_lock);
	const LockGuard guard(signals_lock);

	for (const Thread *thread = all_threads; thread; thread = thread->next) {
		if (!thread->ended && !(thread->blocked & bit_of(number))) {
			return take(process_pending, bit_of(number), info);
		}
	}

	return false;
}

/** Ctrl+C and the end of the console, on a thread that Windows makes for the purpose. */
BOOL WINAPI on_console_event(DWORD event)
{
	const int number = event == CTRL_C_EVENT ? SIGINT : event == CTRL_BREAK_EVENT ? SIGQUIT : event == CTRL_CLOSE_EVENT ? SIGHUP : SIGTERM;
	Thread &self = current();
	self.blocked = ~static_cast<sigset_t>(0);

	if (event == CTRL_C_EVENT) {
		on_interrupt_key();
	}

	if (send(PTHREAD_NULL, make_info(number, SI_USER)) != 0) {
		return FALSE;
	}

	Sleep(100); // the threads of the program come first
	siginfo_t info;

	if (take_back(number, info)) {
		{
			const LockGuard guard(signals_lock);
			add(self.pending, info, nullptr);
		}
		self.blocked = ~bit_of(number);
		run_signal_handlers(self);
	}

	if (event != CTRL_C_EVENT && event != CTRL_BREAK_EVENT) {
		// When this function returns, Windows ends the process. Until then no thread can call
		// SetConsoleCtrlHandler()
		Sleep(INFINITE);
	}

	return TRUE;
}

LPTOP_LEVEL_EXCEPTION_FILTER runtime_filter = nullptr; ///< of the C runtime: std::terminate() for an exception that is not caught

/** Adds a text to a line that ends in memory for at least as many characters. */
char *append(char *end, const char *text)
{
	return std::copy(text, text + strlen(text), end);
}

char *append(char *end, uintptr_t number)
{
	char digits[] = "0x0000000000000000";
	char *first = std::end(digits) - 1;

	do {
		*--first = "0123456789abcdef"[number & 0xf];
		number >>= 4;
	} while (number != 0);

	*--first = 'x';
	*--first = '0';
	return append(end, first);
}

/**
 * Writes a line about a fault that ends the process, as a shell does on other systems: "Segmentation fault: exception
 * 0xc0000005 at px4.exe+0x12ab34". The heap, the stack or a lock can be the cause, so it needs none of them.
 */
void report_fault(const char *name, const EXCEPTION_RECORD &record)
{
	static std::atomic<bool> is_reported{false}; // another thread may crash too, and Wine's debugger repeats the fault
	static wchar_t path[MAX_PATH];
	static char line[4 * MAX_PATH];

	if (is_reported.exchange(true)) {
		return;
	}

	char *end = append(append(append(line, name), ": exception "), record.ExceptionCode);
	MEMORY_BASIC_INFORMATION memory{};
	uintptr_t address = reinterpret_cast<uintptr_t>(record.ExceptionAddress);
	end = append(end, " at ");

	if (VirtualQuery(record.ExceptionAddress, &memory, sizeof(memory)) != 0 && memory.Type == MEM_IMAGE) {
		const DWORD length = K32GetMappedFileNameW(GetCurrentProcess(), memory.AllocationBase, path, MAX_PATH - 1);
		const wchar_t *file = path + length;

		while (file > path && file[-1] != L'\\') { file--; }

		end += WideCharToMultiByte(CP_UTF8, 0, file, static_cast<int>(path + length - file), end, MAX_PATH, nullptr, nullptr);
		end = append(end, "+");
		address -= reinterpret_cast<uintptr_t>(memory.AllocationBase);
	}

	end = append(append(end, address), "\n");
	DWORD written;
	WriteFile(GetStdHandle(STD_ERROR_HANDLE), line, static_cast<DWORD>(end - line), &written, nullptr);
}

/** Faults that no other handler has taken, on the thread that caused them. */
LONG WINAPI on_fault(EXCEPTION_POINTERS *exception)
{
	const EXCEPTION_RECORD &record = *exception->ExceptionRecord;
	siginfo_t info{};
	info.si_addr = record.ExceptionAddress;

	switch (record.ExceptionCode) {
	case EXCEPTION_ACCESS_VIOLATION:
		info.si_signo = SIGSEGV;
		info.si_code = SEGV_MAPERR;
		info.si_addr = reinterpret_cast<void *>(record.ExceptionInformation[1]);
		break;

	case EXCEPTION_IN_PAGE_ERROR:
		info.si_signo = SIGBUS;
		info.si_code = BUS_ADRERR;
		info.si_addr = reinterpret_cast<void *>(record.ExceptionInformation[1]);
		break;

	case EXCEPTION_DATATYPE_MISALIGNMENT:
		info.si_signo = SIGBUS;
		info.si_code = BUS_ADRALN;
		break;

	case EXCEPTION_ILLEGAL_INSTRUCTION:
		info.si_signo = SIGILL;
		info.si_code = ILL_ILLOPC;
		break;

	case EXCEPTION_PRIV_INSTRUCTION:
		info.si_signo = SIGILL;
		info.si_code = ILL_PRVOPC;
		break;

	case EXCEPTION_INT_DIVIDE_BY_ZERO:
		info.si_signo = SIGFPE;
		info.si_code = FPE_INTDIV;
		break;

	case EXCEPTION_INT_OVERFLOW:
		info.si_signo = SIGFPE;
		info.si_code = FPE_INTOVF;
		break;

	case EXCEPTION_FLT_DIVIDE_BY_ZERO:
		info.si_signo = SIGFPE;
		info.si_code = FPE_FLTDIV;
		break;

	case EXCEPTION_FLT_OVERFLOW:
		info.si_signo = SIGFPE;
		info.si_code = FPE_FLTOVF;
		break;

	case EXCEPTION_FLT_UNDERFLOW:
		info.si_signo = SIGFPE;
		info.si_code = FPE_FLTUND;
		break;

	case EXCEPTION_FLT_INEXACT_RESULT:
		info.si_signo = SIGFPE;
		info.si_code = FPE_FLTRES;
		break;

	case EXCEPTION_FLT_INVALID_OPERATION:
		info.si_signo = SIGFPE;
		info.si_code = FPE_FLTINV;
		break;

	case EXCEPTION_STACK_OVERFLOW: // no handler can run without a stack
		report_fault("Stack overflow", record);
		return EXCEPTION_CONTINUE_SEARCH;

	default:
		return runtime_filter ? runtime_filter(exception) : EXCEPTION_CONTINUE_SEARCH;
	}

	// Without a lock, which this thread may own. A fault cannot wait, so if the signal is blocked, for example
	// because the fault is in the handler itself, the process ends as well. Its exit code is that of the exception
	Thread &self = current();
	const struct sigaction action = actions[info.si_signo];

	if (action.sa_handler == SIG_DFL || action.sa_handler == SIG_IGN || (self.blocked & bit_of(info.si_signo))) {
		report_fault(px4_posix_strsignal(info.si_signo), record);
		return EXCEPTION_CONTINUE_SEARCH;
	}

	call_handler(self, action, info);
	return EXCEPTION_CONTINUE_EXECUTION; // the instruction runs again, as in POSIX
}

void on_abort(int) { px4_posix_abort(); } // for calls that go to the runtime, as those of the C++ library

/** Makes Windows and the runtime report what a program that uses signals wants to know. */
void connect_to_windows()
{
	static std::atomic<bool> connected{false};

	if (!connected.exchange(true)) {
		SetConsoleCtrlHandler(on_console_event, TRUE);
		runtime_filter = SetUnhandledExceptionFilter(on_fault);
		signal(SIGABRT, on_abort);
	}
}

/** Takes one of the signals or waits for it. Returns its number, or -1 with errno EAGAIN or EINTR. */
int wait_for_signal(sigset_t wanted, siginfo_t *info, const Deadline &deadline, bool ignore_handlers)
{
	Thread &self = current();
	pthread_testcancel();
	siginfo_t taken;
	int error = 0;

	for (;;) {
		const uint32_t seen = self.wakeup.notifications();
		{
			// While `awaited` is set, a sender gives this thread the signal. So the last look at the
			// pending signals and the end of the wait have to be one step
			const LockGuard guard(signals_lock);
			const bool found = take(self.pending, wanted, taken) || take(process_pending, wanted, taken);
			self.awaited = found || error ? 0 : wanted;

			if (found) {
				error = 0;
				break;
			}
		}

		if (error) {
			break;
		}

		if (is_cancelled(self)) {
			error = ECANCELED;

		} else if (run_signal_handlers(self) != Handled::nothing && !ignore_handlers) {
			error = EINTR;

		} else if (has_passed(deadline)) {
			error = EAGAIN;

		} else {
			self.wakeup.wait(seen, deadline);
		}
	}

	if (error == ECANCELED) {
		exit_thread(self, PTHREAD_CANCELED);
	}

	if (error) {
		return fail(error);
	}

	if (info) {
		*info = taken;
	}

	return taken.si_signo;
}

} // namespace

void send_signal_of_timer(QueuedSignal &signal, int expirations)
{
	{
		const LockGuard guard(signals_lock);

		if (signal.used) {
			signal.overruns = static_cast<int>(std::min<int64_t>(DELAYTIMER_MAX, static_cast<int64_t>(signal.overruns) + expirations));
			return;
		}

		signal.overruns = expirations - 1;
		signal.info.si_pid = static_cast<pid_t>(GetCurrentProcessId());
	}
	send(PTHREAD_NULL, signal.info, &signal);
}

int overruns_of_timer(const QueuedSignal &signal)
{
	const LockGuard guard(signals_lock);
	return signal.delivered_overruns;
}

bool is_waiting(const QueuedSignal &signal)
{
	const LockGuard guard(signals_lock);
	return signal.used;
}

/** Those of the pending signals that the calling thread has to handle. It holds threads_lock. */
static sigset_t signals_for(const Thread &self)
{
	return (self.pending.set | (process_pending.set & ~signals_of_main(self))) & ~self.blocked;
}

bool has_signals(const Thread &self)
{
	if (!((self.pending.set | process_pending.set) & ~self.blocked)) {
		return false; // nearly always, and without a lock
	}

	const LockGuard guard(threads_lock);
	return signals_for(self);
}

void look_for_signals_again()
{
	const LockGuard guard(threads_lock);

	for (Thread *thread = process_pending.set ? all_threads : nullptr; thread; thread = thread->next) {
		thread->wakeup.notify();
	}
}

Handled run_signal_handlers(Thread &self)
{
	Handled handled = Handled::nothing;

	while ((self.pending.set | process_pending.set) & ~self.blocked) {
		siginfo_t info;
		struct sigaction action;
		{
			const LockGuard threads_guard(threads_lock);
			const LockGuard guard(signals_lock);
			const sigset_t wanted = signals_for(self);

			if (!take(self.pending, wanted, info) && !take(process_pending, wanted, info)) {
				break; // another thread was faster, or has to take it
			}

			action = actions[info.si_signo];

			if (is_ignored(info.si_signo)) {
				continue;
			}
		}

		if (action.sa_handler == SIG_DFL) {
			end_process(info.si_signo);
		}

		call_handler(self, action, info);

		if (!(action.sa_flags & SA_RESTART)) {
			handled = Handled::interrupting;

		} else if (handled == Handled::nothing) {
			handled = Handled::restartable;
		}
	}

	return handled;
}

} // namespace threads
} // namespace px4_posix

using namespace px4_posix;
using namespace px4_posix::threads;

// Actions

int sigaction(int number, const struct sigaction *action, struct sigaction *old_action)
{
	if (!is_signal(number) || (action && (NEVER_BLOCKED & bit_of(number)))) {
		return fail(EINVAL);
	}

	connect_to_windows();

	if (number == SIGINT && action && action->sa_handler != SIG_DFL && action->sa_handler != SIG_IGN) {
		// A shell can start a program so that it ignores Ctrl+C, and MSYS2 does. A handler takes the place of that
		SetConsoleCtrlHandler(nullptr, FALSE);
	}

	const LockGuard threads_guard(threads_lock);
	const LockGuard guard(signals_lock);

	if (old_action) {
		*old_action = actions[number];
	}

	if (action) {
		actions[number] = *action;

		if (is_ignored(number)) { // POSIX: then a signal that is pending is discarded
			discard(process_pending, number);

			for (Thread *thread = all_threads; thread; thread = thread->next) {
				discard(thread->pending, number);
			}
		}
	}

	return 0;
}

void (*px4_posix_signal(int number, void (*handler)(int)))(int)
{
	struct sigaction action {};
	struct sigaction old_action {};
	action.sa_handler = handler;
	action.sa_flags = SA_RESTART; // as on Linux and macOS
	return sigaction(number, &action, &old_action) == 0 ? old_action.sa_handler : SIG_ERR;
}

// Sending

void px4_posix_abort(void)
{
	// The handler runs also if the signal is blocked, and the process ends whatever it does
	Thread &self = current();
	self.blocked &= ~bit_of(SIGABRT);
	send(self.id, make_info(SIGABRT, SI_USER));
	run_signal_handlers(self);
	end_process(SIGABRT);
}

int pthread_kill(pthread_t id, int number)
{
	if (number != 0 && !is_signal(number)) {
		return EINVAL;
	}

	if (number == 0) {
		const LockGuard guard(threads_lock);
		return find(id) ? 0 : ESRCH;
	}

	const int error = send(id, make_info(number, SI_USER));
	run_signal_handlers(current()); // POSIX: before the function returns, if the signal is for this thread
	return error;
}

int px4_posix_raise(int number)
{
	const int error = pthread_kill(pthread_self(), number);
	return error ? fail(error) : 0;
}

namespace
{

/** What kill() and sigqueue() have in common. */
int send_to_process(pid_t pid, int number, int code, union sigval value)
{
	if (number != 0 && !is_signal(number)) {
		return EINVAL;
	}

	// Windows has no process groups: a process is alone in its group
	const pid_t own = static_cast<pid_t>(GetCurrentProcessId());

	if (pid == 0 || pid == own || pid == -own) {
		const int error = number ? send(PTHREAD_NULL, make_info(number, code, value)) : 0;
		run_signal_handlers(current()); // POSIX: before the function returns, if this thread takes the signal
		return error;
	}

	if (pid < 0) {
		return pid == -1 ? EPERM : ESRCH;
	}

	const HANDLE process = OpenProcess(PROCESS_TERMINATE, FALSE, static_cast<DWORD>(pid));

	if (!process) {
		return GetLastError() == ERROR_ACCESS_DENIED ? EPERM : ESRCH;
	}

	int error = 0;

	if (number == SIGKILL || number == SIGTERM) {
		TerminateProcess(process, EXIT_BY_SIGNAL | number);

	} else if (number != 0) {
		error = EINVAL; // nothing else can reach another process
	}

	CloseHandle(process);
	return error;
}

} // namespace

int kill(pid_t pid, int number)
{
	const int error = send_to_process(pid, number, SI_USER, {});
	return error ? fail(error) : 0;
}

int sigqueue(pid_t pid, int number, union sigval value)
{
	const int error = send_to_process(pid, number, SI_QUEUE, value);
	return error ? fail(error) : 0;
}

// Masks

int pthread_sigmask(int how, const sigset_t *set, sigset_t *old_set)
{
	Thread &self = current();
	const sigset_t blocked = self.blocked;

	if (set) {
		if (how != SIG_BLOCK && how != SIG_UNBLOCK && how != SIG_SETMASK) {
			return EINVAL;
		}

		self.blocked = (how == SIG_BLOCK ? blocked | *set : how == SIG_UNBLOCK ? blocked & ~*set : *set) & ~NEVER_BLOCKED;
		run_signal_handlers(self); // POSIX: before the function returns

		if (is_main(self)) {
			look_for_signals_again();
		}
	}

	if (old_set) {
		*old_set = blocked;
	}

	return 0;
}

int sigprocmask(int how, const sigset_t *set, sigset_t *old_set)
{
	const int error = pthread_sigmask(how, set, old_set);
	return error ? fail(error) : 0;
}

int sigpending(sigset_t *set)
{
	const Thread &self = current();
	*set = (self.pending.set | process_pending.set) & self.blocked;
	return 0;
}

// Waiting

int sigsuspend(const sigset_t *set)
{
	wait_for(nullptr, 0, NEVER, Restart::never, set);
	return interrupted();
}

int pause(void)
{
	wait_for(nullptr, 0, NEVER, Restart::never);
	return interrupted();
}

int sigwait(const sigset_t *set, int *number)
{
	*number = wait_for_signal(*set, nullptr, NEVER, true);
	return 0;
}

int sigwaitinfo(const sigset_t *set, siginfo_t *info) { return wait_for_signal(*set, info, NEVER, false); }

int sigtimedwait(const sigset_t *set, siginfo_t *info, const struct timespec *timeout)
{
	if (timeout && !is_valid(timeout)) {
		return fail(EINVAL);
	}

	return wait_for_signal(*set, info, timeout ? deadline_after(deadline_at(CLOCK_MONOTONIC, *timeout).ns) : NEVER, false);
}

// Sets

int sigemptyset(sigset_t *set)
{
	*set = 0;
	return 0;
}

int sigfillset(sigset_t *set)
{
	*set = ~static_cast<sigset_t>(0);
	return 0;
}

int sigaddset(sigset_t *set, int number)
{
	if (!is_signal(number)) {
		return fail(EINVAL);
	}

	*set |= bit_of(number);
	return 0;
}

int sigdelset(sigset_t *set, int number)
{
	if (!is_signal(number)) {
		return fail(EINVAL);
	}

	*set &= ~bit_of(number);
	return 0;
}

int sigismember(const sigset_t *set, int number)
{
	if (!is_signal(number)) {
		return fail(EINVAL);
	}

	return (*set & bit_of(number)) != 0;
}

// Names

namespace
{

constexpr struct {
	int number;
	const char *name;
} NAMES[] {
	{SIGHUP, "HUP"}, {SIGINT, "INT"}, {SIGQUIT, "QUIT"}, {SIGILL, "ILL"}, {SIGTRAP, "TRAP"}, {SIGBUS, "BUS"},
	{SIGFPE, "FPE"}, {SIGKILL, "KILL"}, {SIGUSR1, "USR1"}, {SIGSEGV, "SEGV"}, {SIGUSR2, "USR2"}, {SIGPIPE, "PIPE"},
	{SIGALRM, "ALRM"}, {SIGTERM, "TERM"}, {SIGTTIN, "TTIN"}, {SIGCHLD, "CHLD"}, {SIGCONT, "CONT"}, {SIGSTOP, "STOP"},
	{SIGTSTP, "TSTP"}, {SIGABRT, "ABRT"}, {SIGURG, "URG"}, {SIGXCPU, "XCPU"}, {SIGXFSZ, "XFSZ"},
	{SIGVTALRM, "VTALRM"}, {SIGPROF, "PROF"}, {SIGWINCH, "WINCH"}, {SIGPOLL, "POLL"}, {SIGTTOU, "TTOU"},
	{SIGSYS, "SYS"}, {SIGRTMIN, "RTMIN"}, {SIGRTMAX, "RTMAX"}
};

} // namespace

int sig2str(int number, char *name)
{
	for (const auto &known : NAMES) {
		if (known.number == number) {
			snprintf(name, SIG2STR_MAX, "%s", known.name);
			return 0;
		}
	}

	if (number < SIGRTMIN || number > SIGRTMAX) {
		return -1;
	}

	const bool upper_half = number > (SIGRTMIN + SIGRTMAX) / 2;
	snprintf(name, SIG2STR_MAX, upper_half ? "RTMAX%+d" : "RTMIN%+d", number - (upper_half ? SIGRTMAX : SIGRTMIN));
	return 0;
}

int str2sig(const char *name, int *number)
{
	char candidate[SIG2STR_MAX];

	for (int i = 1; i < NSIG; i++) { // a name, or the number in decimal digits
		if ((sig2str(i, candidate) == 0 && strcmp(candidate, name) == 0)
		    || (snprintf(candidate, sizeof(candidate), "%d", i) > 0 && strcmp(candidate, name) == 0)) {
			*number = i;
			return 0;
		}
	}

	return -1;
}

void psignal(int number, const char *message)
{
	const bool has_message = message && *message;
	fprintf(stderr, "%s%s%s\n", has_message ? message : "", has_message ? ": " : "", strsignal(number));
}

void psiginfo(const siginfo_t *info, const char *message)
{
	const bool has_message = message && *message;
	fprintf(stderr, "%s%s%s (code %d, process %d, address %p)\n", has_message ? message : "", has_message ? ": " : "",
		strsignal(info->si_signo), info->si_code, static_cast<int>(info->si_pid), info->si_addr);
}
