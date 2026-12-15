/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file pthread.cpp
 *
 * POSIX threads on Win32.
 *
 * - pthread_t points to a thread record. Threads that pthread_create() did
 *   not start (the main thread, Gazebo transport threads) get a record the
 *   first time they need one.
 * - Mutexes are slim reader/writer locks plus an owner and a recursion count.
 * - Condition variables never wake up spuriously: PX4's semaphores and the
 *   lockstep scheduler wait once and treat every return as a signal.
 * - pthread_kill() cannot deliver signals: it wakes the thread from
 *   usleep()/nanosleep(), which is what PX4's work queues use SIGCONT for.
 * - SCHED_FIFO and SCHED_RR priorities map onto three Windows thread
 *   priorities (see windows_thread_priority()).
 * - pthread_cancel() does nothing. PX4 calls it when the client of a command
 *   goes away while the command runs (the command then runs to its end), and
 *   in px4_task_delete(), for a task that did not stop when asked to.
 */

#include "px4_windows_internal.h"

#include <process.h>
#include <pthread.h>
#include <sched.h>
#include <semaphore.h>
#include <signal.h>

#include <atomic>
#include <cerrno>
#include <cstring>
#include <new>

namespace
{

constexpr unsigned kDetached = 1;
constexpr unsigned kExited = 2;

// Sleeps (sleep_interruptible()): the high resolution timer wakes a thread a few hundred
// microseconds after its due time, so it is set this much early, and the sleep spins on the
// performance counter for the rest. Each thread learns its margin from how late its timer wakes.
constexpr long long kSleepMarginInitialNs = 500000;
constexpr long long kSleepMarginMinNs = 50000;
constexpr long long kSleepMarginMaxNs = 2000000;
constexpr long long kSleepMarginSlackNs = 100000;

struct Thread {
	HANDLE handle{nullptr};
	DWORD id{0};
	void *(*start)(void *) {nullptr};
	void *arg{nullptr};
	void *result{nullptr};
	std::atomic<unsigned> state{0};
	HANDLE wake_event{nullptr}; ///< set by pthread_kill(): interrupts sleeps
	HANDLE timer{nullptr}; ///< for sleeps shorter than the scheduler tick
	long long sleep_margin_ns{kSleepMarginInitialNs}; ///< how early the timer wakes this thread's sleeps
	bool foreign{false};
	int policy{SCHED_OTHER};
	int priority{0};
	char name[64] {};
	Thread *next_zombie{nullptr};
};

Thread *thread_new(bool foreign)
{
	Thread *thread = new (std::nothrow) Thread();

	if (thread == nullptr) {
		return nullptr;
	}

	thread->foreign = foreign;
	thread->wake_event = CreateEventW(nullptr, FALSE, FALSE, nullptr);
	thread->timer = CreateWaitableTimerExW(nullptr, nullptr, CREATE_WAITABLE_TIMER_HIGH_RESOLUTION, TIMER_ALL_ACCESS);

	if (thread->timer == nullptr) {
		// before Windows 10 1803
		thread->timer = CreateWaitableTimerExW(nullptr, nullptr, 0, TIMER_ALL_ACCESS);
	}

	return thread;
}

void thread_free(Thread *thread)
{
	if (thread->handle) { CloseHandle(thread->handle); }

	if (thread->wake_event) { CloseHandle(thread->wake_event); }

	if (thread->timer) { CloseHandle(thread->timer); }

	delete thread;
}

// Records of detached threads are freed once their thread has really gone,
// since thread-local destructors can still run after the start routine.
SRWLOCK zombie_lock = SRWLOCK_INIT;
Thread *zombies = nullptr;

void add_zombie(Thread *thread)
{
	AcquireSRWLockExclusive(&zombie_lock);
	thread->next_zombie = zombies;
	zombies = thread;
	ReleaseSRWLockExclusive(&zombie_lock);
}

void reap_zombies()
{
	AcquireSRWLockExclusive(&zombie_lock);
	Thread **link = &zombies;

	while (*link) {
		Thread *thread = *link;

		if (WaitForSingleObject(thread->handle, 0) == WAIT_OBJECT_0) {
			*link = thread->next_zombie;
			thread_free(thread);

		} else {
			link = &thread->next_zombie;
		}
	}

	ReleaseSRWLockExclusive(&zombie_lock);
}

thread_local Thread *self = nullptr;

// Frees the record of a thread pthread_create() did not start, when it exits.
struct ForeignRecord {
	Thread *thread{nullptr};
	~ForeignRecord()
	{
		if (thread) {
			add_zombie(thread);
		}
	}
};

thread_local ForeignRecord foreign_record;

Thread *current()
{
	if (self) {
		return self;
	}

	Thread *thread = thread_new(true);

	if (thread == nullptr) {
		abort();
	}

	thread->id = GetCurrentThreadId();
	DuplicateHandle(GetCurrentProcess(), GetCurrentThread(), GetCurrentProcess(), &thread->handle, 0, FALSE,
			DUPLICATE_SAME_ACCESS);
	thread->state = kDetached;
	self = thread;
	foreign_record.thread = thread;
	return thread;
}

void thread_finish(Thread *thread, void *result)
{
	thread->result = result;

	if (thread->state.fetch_or(kExited) & kDetached) {
		add_zombie(thread);
	}
}

unsigned __stdcall thread_start(void *arg)
{
	Thread *thread = static_cast<Thread *>(arg);
	self = thread;
	thread_finish(thread, thread->start(thread->arg));
	return 0;
}

// PX4 spreads its threads over Linux's real-time priorities, 1..99. Of the
// thread priorities a process of normal priority class has, the three middle
// ones are used: they run PX4's control loops before its logging, and before
// the threads of other programs (Gazebo's included), without starving those as
// HIGHEST or TIME_CRITICAL could.
int windows_thread_priority(int policy, int priority)
{
	if (policy != SCHED_FIFO && policy != SCHED_RR) {
		return THREAD_PRIORITY_NORMAL;
	}

	if (priority >= 75) {
		return THREAD_PRIORITY_ABOVE_NORMAL;
	}

	return priority >= 25 ? THREAD_PRIORITY_NORMAL : THREAD_PRIORITY_BELOW_NORMAL;
}

int set_priority(Thread *thread, int policy, int priority)
{
	if (!SetThreadPriority(thread->handle, windows_thread_priority(policy, priority))) {
		return EPERM;
	}

	thread->policy = policy;
	thread->priority = priority;
	return 0;
}

Thread *to_thread(pthread_t thread)
{
	return reinterpret_cast<Thread *>(thread);
}

PSRWLOCK srw(void **storage)
{
	return reinterpret_cast<PSRWLOCK>(storage);
}

} // namespace

namespace px4_windows
{

bool sleep_interruptible(long long duration_100ns)
{
	Thread *thread = current();

	if (duration_100ns <= 0) {
		SwitchToThread();
		return WaitForSingleObject(thread->wake_event, 0) != WAIT_OBJECT_0;
	}

	// Without the spin at the end, sleeps ran about 0.4 ms long (Windows 11, Core i5-12500H):
	// SIH, which paces its loop with usleep(), then ran 10 % slower than real time, and only
	// reached about 7 times real time when asked for 20 (PX4_SIM_SPEED_FACTOR).
	const long long start = clock_ns(CLOCK_MONOTONIC);
	const long long deadline = start + duration_100ns * 100;
	const long long timed_ns = duration_100ns * 100 - thread->sleep_margin_ns;

	if (timed_ns > 0) {
		bool waited = false;

		if (thread->timer) {
			LARGE_INTEGER due;
			due.QuadPart = -((timed_ns + 99) / 100); // relative, in 100 ns

			if (SetWaitableTimer(thread->timer, &due, 0, nullptr, nullptr, FALSE)) {
				HANDLE handles[2] {thread->wake_event, thread->timer};

				if (WaitForMultipleObjects(2, handles, FALSE, INFINITE) == WAIT_OBJECT_0) {
					CancelWaitableTimer(thread->timer);
					return false;
				}

				waited = true;
			}
		}

		if (!waited && WaitForSingleObject(thread->wake_event, static_cast<DWORD>((timed_ns + 999999) / 1000000)) == WAIT_OBJECT_0) {
			return false;
		}

		// how late the timer woke this thread, as a moving average, plus some slack for jitter
		const long long late = clock_ns(CLOCK_MONOTONIC) - (start + timed_ns);
		const long long target = (late > 0 ? late : 0) + kSleepMarginSlackNs;
		const long long margin = thread->sleep_margin_ns + (target - thread->sleep_margin_ns) / 8;
		thread->sleep_margin_ns = margin < kSleepMarginMinNs ? kSleepMarginMinNs : (margin > kSleepMarginMaxNs ? kSleepMarginMaxNs : margin);
	}

	for (unsigned i = 1; clock_ns(CLOCK_MONOTONIC) < deadline; i++) {
		if ((i % 64) == 0 && WaitForSingleObject(thread->wake_event, 0) == WAIT_OBJECT_0) {
			return false;
		}

		YieldProcessor();
	}

	return true;
}

} // namespace px4_windows

// threads

int pthread_create(pthread_t *thread, const pthread_attr_t *attr, void *(*start_routine)(void *), void *arg)
{
	reap_zombies();

	Thread *record = thread_new(false);

	if (record == nullptr) {
		return EAGAIN;
	}

	record->start = start_routine;
	record->arg = arg;

	size_t reserve = 1024 * 1024;
	// PX4 sets the priority in the attributes, mostly without
	// PTHREAD_EXPLICIT_SCHED, and expects it to apply (as on NuttX): use it.
	// Without attributes, the thread gets its creator's.
	const Thread *creator = current();
	int policy = creator->policy;
	int priority = creator->priority;

	if (attr) {
		// Windows code needs more stack than PX4's Linux-sized requests: only
		// the committed part costs memory.
		if (attr->stacksize * 4 > reserve) {
			reserve = attr->stacksize * 4;
		}

		if (attr->detachstate == PTHREAD_CREATE_DETACHED) {
			record->state = kDetached;
		}

		policy = attr->schedpolicy;
		priority = attr->schedparam.sched_priority;
	}

	unsigned id = 0;
	const uintptr_t handle = _beginthreadex(nullptr, static_cast<unsigned>(reserve), thread_start, record,
						CREATE_SUSPENDED | STACK_SIZE_PARAM_IS_A_RESERVATION, &id);

	if (handle == 0) {
		thread_free(record);
		return EAGAIN;
	}

	record->handle = reinterpret_cast<HANDLE>(handle);
	record->id = id;
	set_priority(record, policy, priority);
	*thread = reinterpret_cast<pthread_t>(record);
	ResumeThread(record->handle);
	return 0;
}

int pthread_join(pthread_t thread, void **retval)
{
	Thread *record = to_thread(thread);

	if (record == nullptr) {
		return ESRCH;
	}

	if (record == self) {
		return EDEADLK;
	}

	if (record->foreign || (record->state.load() & kDetached)) {
		return EINVAL;
	}

	WaitForSingleObject(record->handle, INFINITE);

	if (retval) {
		*retval = record->result;
	}

	thread_free(record);
	return 0;
}

int pthread_detach(pthread_t thread)
{
	Thread *record = to_thread(thread);

	if (record == nullptr) {
		return ESRCH;
	}

	const unsigned previous = record->state.fetch_or(kDetached);

	if (previous & kDetached) {
		return EINVAL;
	}

	if (previous & kExited) {
		add_zombie(record);
	}

	reap_zombies();
	return 0;
}

void pthread_exit(void *retval)
{
	Thread *record = current();

	if (record->foreign) {
		ExitThread(0);
	}

	thread_finish(record, retval);
	_endthreadex(0);
	__builtin_unreachable();
}

pthread_t pthread_self(void)
{
	return reinterpret_cast<pthread_t>(current());
}

int pthread_equal(pthread_t t1, pthread_t t2)
{
	return t1 == t2;
}

int pthread_kill(pthread_t thread, int sig)
{
	Thread *record = to_thread(thread);

	if (record == nullptr) {
		return ESRCH;
	}

	if (sig != 0) {
		SetEvent(record->wake_event);
	}

	return 0;
}

int pthread_cancel(pthread_t thread)
{
	(void)thread;
	return 0;
}

int pthread_setcancelstate(int state, int *oldstate)
{
	(void)state;

	if (oldstate) { *oldstate = PTHREAD_CANCEL_ENABLE; }

	return 0;
}

int pthread_setcanceltype(int type, int *oldtype)
{
	(void)type;

	if (oldtype) { *oldtype = PTHREAD_CANCEL_DEFERRED; }

	return 0;
}

void pthread_testcancel(void)
{
}

int pthread_setname_np(pthread_t thread, const char *name)
{
	Thread *record = to_thread(thread);

	if (record == nullptr || name == nullptr) {
		return EINVAL;
	}

	strncpy(record->name, name, sizeof(record->name) - 1);
	wchar_t wide[64];

	if (MultiByteToWideChar(CP_UTF8, 0, record->name, -1, wide, 64) > 0) {
		SetThreadDescription(record->handle, wide);
	}

	return 0;
}

int pthread_getname_np(pthread_t thread, char *name, size_t len)
{
	Thread *record = to_thread(thread);

	if (record == nullptr || name == nullptr || len == 0) {
		return EINVAL;
	}

	strncpy(name, record->name, len - 1);
	name[len - 1] = '\0';
	return 0;
}

int pthread_getschedparam(pthread_t thread, int *policy, struct sched_param *param)
{
	Thread *record = to_thread(thread);

	if (record == nullptr) {
		return ESRCH;
	}

	if (policy) { *policy = record->policy; }

	if (param) { param->sched_priority = record->priority; }

	return 0;
}

int pthread_setschedparam(pthread_t thread, int policy, const struct sched_param *param)
{
	Thread *record = to_thread(thread);

	if (record == nullptr || param == nullptr) {
		return EINVAL;
	}

	return set_priority(record, policy, param->sched_priority);
}

int pthread_setschedprio(pthread_t thread, int prio)
{
	Thread *record = to_thread(thread);

	if (record == nullptr) {
		return ESRCH;
	}

	return set_priority(record, record->policy, prio);
}

// thread attributes

int pthread_attr_init(pthread_attr_t *attr)
{
	memset(attr, 0, sizeof(*attr));
	attr->detachstate = PTHREAD_CREATE_JOINABLE;
	attr->inheritsched = PTHREAD_INHERIT_SCHED;
	attr->schedpolicy = SCHED_OTHER;
	attr->scope = PTHREAD_SCOPE_SYSTEM;
	return 0;
}

int pthread_attr_destroy(pthread_attr_t *attr)
{
	(void)attr;
	return 0;
}

int pthread_attr_setstacksize(pthread_attr_t *attr, size_t stacksize)
{
	if (stacksize < PTHREAD_STACK_MIN) {
		return EINVAL;
	}

	attr->stacksize = stacksize;
	return 0;
}

int pthread_attr_getstacksize(const pthread_attr_t *attr, size_t *stacksize)
{
	*stacksize = attr->stacksize ? attr->stacksize : 1024 * 1024;
	return 0;
}

int pthread_attr_setdetachstate(pthread_attr_t *attr, int detachstate)
{
	attr->detachstate = detachstate;
	return 0;
}

int pthread_attr_getdetachstate(const pthread_attr_t *attr, int *detachstate)
{
	*detachstate = attr->detachstate;
	return 0;
}

int pthread_attr_setinheritsched(pthread_attr_t *attr, int inheritsched)
{
	attr->inheritsched = inheritsched;
	return 0;
}

int pthread_attr_getinheritsched(const pthread_attr_t *attr, int *inheritsched)
{
	*inheritsched = attr->inheritsched;
	return 0;
}

int pthread_attr_setschedpolicy(pthread_attr_t *attr, int policy)
{
	attr->schedpolicy = policy;
	return 0;
}

int pthread_attr_getschedpolicy(const pthread_attr_t *attr, int *policy)
{
	*policy = attr->schedpolicy;
	return 0;
}

int pthread_attr_setschedparam(pthread_attr_t *attr, const struct sched_param *param)
{
	attr->schedparam = *param;
	return 0;
}

int pthread_attr_getschedparam(const pthread_attr_t *attr, struct sched_param *param)
{
	*param = attr->schedparam;
	return 0;
}

int pthread_attr_setscope(pthread_attr_t *attr, int scope)
{
	attr->scope = scope;
	return 0;
}

int pthread_attr_getscope(const pthread_attr_t *attr, int *scope)
{
	*scope = attr->scope;
	return 0;
}

// mutexes

int pthread_mutexattr_init(pthread_mutexattr_t *attr)
{
	memset(attr, 0, sizeof(*attr));
	attr->type = PTHREAD_MUTEX_DEFAULT;
	return 0;
}

int pthread_mutexattr_destroy(pthread_mutexattr_t *attr)
{
	(void)attr;
	return 0;
}

int pthread_mutexattr_settype(pthread_mutexattr_t *attr, int type)
{
	if (type < PTHREAD_MUTEX_NORMAL || type > PTHREAD_MUTEX_ERRORCHECK) {
		return EINVAL;
	}

	attr->type = type;
	return 0;
}

int pthread_mutexattr_gettype(const pthread_mutexattr_t *attr, int *type)
{
	*type = attr->type;
	return 0;
}

int pthread_mutexattr_setpshared(pthread_mutexattr_t *attr, int pshared)
{
	if (pshared != PTHREAD_PROCESS_PRIVATE) {
		return ENOTSUP;
	}

	attr->pshared = pshared;
	return 0;
}

int pthread_mutexattr_setprotocol(pthread_mutexattr_t *attr, int protocol)
{
	attr->protocol = protocol;
	return 0;
}

int pthread_mutex_init(pthread_mutex_t *mutex, const pthread_mutexattr_t *attr)
{
	memset(mutex, 0, sizeof(*mutex));
	mutex->type = attr ? attr->type : PTHREAD_MUTEX_DEFAULT;
	return 0;
}

int pthread_mutex_destroy(pthread_mutex_t *mutex)
{
	(void)mutex;
	return 0;
}

static unsigned long mutex_owner(const pthread_mutex_t *mutex)
{
	return __atomic_load_n(&mutex->owner, __ATOMIC_RELAXED);
}

int pthread_mutex_lock(pthread_mutex_t *mutex)
{
	const unsigned long thread_id = GetCurrentThreadId();

	if (mutex_owner(mutex) == thread_id) {
		if (mutex->type == PTHREAD_MUTEX_RECURSIVE) {
			mutex->count++;
			return 0;
		}

		if (mutex->type == PTHREAD_MUTEX_ERRORCHECK) {
			return EDEADLK;
		}
	}

	AcquireSRWLockExclusive(srw(&mutex->lock));
	__atomic_store_n(&mutex->owner, thread_id, __ATOMIC_RELAXED);
	mutex->count = 1;
	return 0;
}

int pthread_mutex_trylock(pthread_mutex_t *mutex)
{
	const unsigned long thread_id = GetCurrentThreadId();

	if (mutex_owner(mutex) == thread_id && mutex->type == PTHREAD_MUTEX_RECURSIVE) {
		mutex->count++;
		return 0;
	}

	if (!TryAcquireSRWLockExclusive(srw(&mutex->lock))) {
		return EBUSY;
	}

	__atomic_store_n(&mutex->owner, thread_id, __ATOMIC_RELAXED);
	mutex->count = 1;
	return 0;
}

int pthread_mutex_timedlock(pthread_mutex_t *mutex, const struct timespec *abstime)
{
	// POSIX: an error-checking mutex the caller holds fails at once with EDEADLK
	if (mutex->type == PTHREAD_MUTEX_ERRORCHECK && mutex_owner(mutex) == GetCurrentThreadId()) {
		return EDEADLK;
	}

	for (;;) {
		const int result = pthread_mutex_trylock(mutex);

		if (result != EBUSY) {
			return result;
		}

		// POSIX: EINVAL for an invalid abstime, needed only when the mutex is not free
		if (abstime == nullptr || abstime->tv_nsec < 0 || abstime->tv_nsec >= 1000000000L) {
			return EINVAL;
		}

		if (px4_windows::ms_until(CLOCK_REALTIME, abstime) == 0) {
			return ETIMEDOUT;
		}

		Sleep(1);
	}
}

int pthread_mutex_unlock(pthread_mutex_t *mutex)
{
	if (mutex_owner(mutex) != GetCurrentThreadId()) {
		if (mutex->type != PTHREAD_MUTEX_NORMAL) {
			return EPERM;
		}

		if (mutex_owner(mutex) == 0) {
			return EPERM;
		}
	}

	if (--mutex->count > 0) {
		return 0;
	}

	__atomic_store_n(&mutex->owner, 0UL, __ATOMIC_RELAXED);
	ReleaseSRWLockExclusive(srw(&mutex->lock));
	return 0;
}

// condition variables

int pthread_condattr_init(pthread_condattr_t *attr)
{
	attr->clock = CLOCK_REALTIME;
	attr->pshared = PTHREAD_PROCESS_PRIVATE;
	return 0;
}

int pthread_condattr_destroy(pthread_condattr_t *attr)
{
	(void)attr;
	return 0;
}

int pthread_condattr_setclock(pthread_condattr_t *attr, clockid_t clock_id)
{
	// POSIX: EINVAL for the CPU-time clocks; like glibc, only these two can time a wait
	if (clock_id != CLOCK_REALTIME && clock_id != CLOCK_MONOTONIC) {
		return EINVAL;
	}

	attr->clock = clock_id;
	return 0;
}

int pthread_condattr_getclock(const pthread_condattr_t *attr, clockid_t *clock_id)
{
	*clock_id = attr->clock;
	return 0;
}

int pthread_condattr_setpshared(pthread_condattr_t *attr, int pshared)
{
	if (pshared != PTHREAD_PROCESS_PRIVATE) {
		return ENOTSUP;
	}

	attr->pshared = pshared;
	return 0;
}

int pthread_cond_init(pthread_cond_t *cond, const pthread_condattr_t *attr)
{
	memset(cond, 0, sizeof(*cond));
	cond->clock = attr ? attr->clock : CLOCK_REALTIME;
	return 0;
}

int pthread_cond_destroy(pthread_cond_t *cond)
{
	(void)cond;
	return 0;
}

// Every waiter queues a record of its own, in the order they came, and
// pthread_cond_signal() hands its wakeup to the first one: a thread that starts
// waiting later cannot take it (with a shared wakeup count it could, and the
// waiter it was meant for stayed blocked), and a waiter returns only when
// signaled or timed out. cond->cv holds the head of the circular queue, and the
// internal lock protects the queue and the records.
struct CondWaiter {
	CondWaiter *next{nullptr};
	CondWaiter *prev{nullptr};
	CONDITION_VARIABLE wake{};
	bool signaled{false};
};

static void cond_enqueue(pthread_cond_t *cond, CondWaiter *waiter)
{
	CondWaiter *head = static_cast<CondWaiter *>(cond->cv);

	if (head == nullptr) {
		waiter->next = waiter;
		waiter->prev = waiter;
		cond->cv = waiter;

	} else {
		waiter->next = head;
		waiter->prev = head->prev;
		head->prev->next = waiter;
		head->prev = waiter;
	}
}

static void cond_remove(pthread_cond_t *cond, CondWaiter *waiter)
{
	if (waiter->next == waiter) {
		cond->cv = nullptr;

	} else {
		waiter->prev->next = waiter->next;
		waiter->next->prev = waiter->prev;

		if (cond->cv == waiter) {
			cond->cv = waiter->next;
		}
	}

	waiter->next = nullptr;
	waiter->prev = nullptr;
}

static int cond_wait(pthread_cond_t *cond, pthread_mutex_t *mutex, const struct timespec *abstime)
{
	PSRWLOCK lock = srw(&cond->lock);
	CondWaiter waiter;

	AcquireSRWLockExclusive(lock);
	cond_enqueue(cond, &waiter);
	cond->waiters++;

	// Release the caller's mutex only once queued: a signal sent after
	// another thread takes it already counts this waiter.
	const int unlock_result = pthread_mutex_unlock(mutex);

	if (unlock_result != 0) {
		cond_remove(cond, &waiter);
		cond->waiters--;
		ReleaseSRWLockExclusive(lock);
		return unlock_result;
	}

	int result = 0;

	while (!waiter.signaled) {
		DWORD timeout = INFINITE;

		if (abstime) {
			timeout = px4_windows::ms_until(cond->clock, abstime);

			if (timeout == 0) {
				cond_remove(cond, &waiter);
				result = ETIMEDOUT;
				break;
			}
		}

		SleepConditionVariableSRW(&waiter.wake, lock, timeout, 0);
	}

	cond->waiters--;
	ReleaseSRWLockExclusive(lock);
	pthread_mutex_lock(mutex);
	return result;
}

int pthread_cond_wait(pthread_cond_t *cond, pthread_mutex_t *mutex)
{
	return cond_wait(cond, mutex, nullptr);
}

int pthread_cond_timedwait(pthread_cond_t *cond, pthread_mutex_t *mutex, const struct timespec *abstime)
{
	if (abstime == nullptr || abstime->tv_nsec < 0 || abstime->tv_nsec >= 1000000000) {
		return EINVAL;
	}

	return cond_wait(cond, mutex, abstime);
}

static int cond_wake(pthread_cond_t *cond, bool all)
{
	PSRWLOCK lock = srw(&cond->lock);
	AcquireSRWLockExclusive(lock);

	while (CondWaiter *waiter = static_cast<CondWaiter *>(cond->cv)) {
		cond_remove(cond, waiter);
		waiter->signaled = true;
		// still under the lock: the waiter cannot return yet, so its record stays valid
		WakeConditionVariable(&waiter->wake);

		if (!all) {
			break;
		}
	}

	ReleaseSRWLockExclusive(lock);
	return 0;
}

int pthread_cond_signal(pthread_cond_t *cond)
{
	return cond_wake(cond, false);
}

int pthread_cond_broadcast(pthread_cond_t *cond)
{
	return cond_wake(cond, true);
}

// reader/writer locks

int pthread_rwlock_init(pthread_rwlock_t *rwlock, const pthread_rwlockattr_t *attr)
{
	(void)attr;
	rwlock->lock = nullptr;
	rwlock->exclusive = 0;
	return 0;
}

int pthread_rwlock_destroy(pthread_rwlock_t *rwlock)
{
	(void)rwlock;
	return 0;
}

int pthread_rwlock_rdlock(pthread_rwlock_t *rwlock)
{
	AcquireSRWLockShared(srw(&rwlock->lock));
	return 0;
}

int pthread_rwlock_tryrdlock(pthread_rwlock_t *rwlock)
{
	return TryAcquireSRWLockShared(srw(&rwlock->lock)) ? 0 : EBUSY;
}

int pthread_rwlock_wrlock(pthread_rwlock_t *rwlock)
{
	AcquireSRWLockExclusive(srw(&rwlock->lock));
	rwlock->exclusive = 1;
	return 0;
}

int pthread_rwlock_trywrlock(pthread_rwlock_t *rwlock)
{
	if (!TryAcquireSRWLockExclusive(srw(&rwlock->lock))) {
		return EBUSY;
	}

	rwlock->exclusive = 1;
	return 0;
}

int pthread_rwlock_unlock(pthread_rwlock_t *rwlock)
{
	// only the writer sets 'exclusive', and readers cannot hold the lock with it
	if (rwlock->exclusive) {
		rwlock->exclusive = 0;
		ReleaseSRWLockExclusive(srw(&rwlock->lock));

	} else {
		ReleaseSRWLockShared(srw(&rwlock->lock));
	}

	return 0;
}

// thread-specific data
//
// POSIX: pthread_key_delete() calls no destructors, and a destructor that sets a
// value again is called again, up to PTHREAD_DESTRUCTOR_ITERATIONS times. An FLS
// slot per key cannot do either (FlsFree() calls the callback for every thread,
// and it runs once), so one FLS slot holds a table of the thread's values, and its
// callback runs the destructors when the thread exits. A key's generation changes
// when it is deleted, which drops the values set before.

namespace
{

constexpr int kDestructorIterations = 4; // PTHREAD_DESTRUCTOR_ITERATIONS of Linux

struct Key {
	void (*destructor)(void *) {nullptr};
	unsigned generation{0};
	bool used{false};
};

struct KeyValues {
	struct {
		void *value;
		unsigned generation;
	} slot[PTHREAD_KEYS_MAX];
};

SRWLOCK key_lock = SRWLOCK_INIT;
Key keys[PTHREAD_KEYS_MAX];
thread_local KeyValues *exiting_values = nullptr; ///< the table whose destructors run on this thread

void WINAPI run_key_destructors(void *data)
{
	KeyValues *values = static_cast<KeyValues *>(data);
	exiting_values = values; // the destructors may get and set values

	for (int pass = 0; pass < kDestructorIterations; pass++) {
		bool called = false;

		for (unsigned key = 0; key < PTHREAD_KEYS_MAX; key++) {
			void *value = values->slot[key].value;

			if (value == nullptr) {
				continue;
			}

			AcquireSRWLockShared(&key_lock);
			void (*destructor)(void *) = (keys[key].used && keys[key].generation == values->slot[key].generation) ?
						     keys[key].destructor : nullptr;
			ReleaseSRWLockShared(&key_lock);
			values->slot[key].value = nullptr; // POSIX: the value is NULL when the destructor runs

			if (destructor) {
				destructor(value);
				called = true;
			}
		}

		if (!called) {
			break;
		}
	}

	exiting_values = nullptr;
	delete values;
}

KeyValues *thread_values(bool create)
{
	if (exiting_values) {
		return exiting_values;
	}

	static const DWORD slot = FlsAlloc(run_key_destructors);

	if (slot == FLS_OUT_OF_INDEXES) {
		return nullptr;
	}

	KeyValues *values = static_cast<KeyValues *>(FlsGetValue(slot));

	if (values == nullptr && create) {
		values = new (std::nothrow) KeyValues();

		if (values && !FlsSetValue(slot, values)) {
			delete values;
			values = nullptr;
		}
	}

	return values;
}

} // namespace

int pthread_key_create(pthread_key_t *key, void (*destructor)(void *))
{
	AcquireSRWLockExclusive(&key_lock);

	for (unsigned index = 0; index < PTHREAD_KEYS_MAX; index++) {
		if (!keys[index].used) {
			keys[index].used = true;
			keys[index].destructor = destructor;
			ReleaseSRWLockExclusive(&key_lock);
			*key = index;
			return 0;
		}
	}

	ReleaseSRWLockExclusive(&key_lock);
	return EAGAIN;
}

int pthread_key_delete(pthread_key_t key)
{
	AcquireSRWLockExclusive(&key_lock);
	const bool valid = key < PTHREAD_KEYS_MAX && keys[key].used;

	if (valid) {
		keys[key].used = false;
		keys[key].destructor = nullptr;
		keys[key].generation++;
	}

	ReleaseSRWLockExclusive(&key_lock);
	return valid ? 0 : EINVAL;
}

void *pthread_getspecific(pthread_key_t key)
{
	KeyValues *values = key < PTHREAD_KEYS_MAX ? thread_values(false) : nullptr;

	if (values == nullptr) {
		return nullptr;
	}

	AcquireSRWLockShared(&key_lock);
	void *value = (keys[key].used && keys[key].generation == values->slot[key].generation) ? values->slot[key].value :
		      nullptr;
	ReleaseSRWLockShared(&key_lock);
	return value;
}

int pthread_setspecific(pthread_key_t key, const void *value)
{
	if (key >= PTHREAD_KEYS_MAX) {
		return EINVAL;
	}

	AcquireSRWLockShared(&key_lock);
	const bool used = keys[key].used;
	const unsigned generation = keys[key].generation;
	ReleaseSRWLockShared(&key_lock);

	if (!used) {
		return EINVAL;
	}

	KeyValues *values = thread_values(true);

	if (values == nullptr) {
		return ENOMEM;
	}

	values->slot[key].value = const_cast<void *>(value);
	values->slot[key].generation = generation;
	return 0;
}

static BOOL CALLBACK once_trampoline(PINIT_ONCE once, PVOID parameter, PVOID *context)
{
	(void)once;
	(void)context;
	reinterpret_cast<void (*)(void)>(parameter)();
	return TRUE;
}

int pthread_once(pthread_once_t *once_control, void (*init_routine)(void))
{
	InitOnceExecuteOnce(reinterpret_cast<PINIT_ONCE>(&once_control->state), once_trampoline,
			    reinterpret_cast<PVOID>(init_routine), nullptr);
	return 0;
}

// scheduling

int sched_get_priority_max(int policy)
{
	return (policy == SCHED_FIFO || policy == SCHED_RR) ? 99 : 0;
}

int sched_get_priority_min(int policy)
{
	return (policy == SCHED_FIFO || policy == SCHED_RR) ? 1 : 0;
}

int sched_yield(void)
{
	SwitchToThread();
	return 0;
}

// unnamed semaphores

int sem_init(sem_t *sem, int pshared, unsigned int value)
{
	if (pshared || value > SEM_VALUE_MAX) {
		errno = pshared ? ENOSYS : EINVAL;
		return -1;
	}

	pthread_mutex_init(&sem->lock, nullptr);
	pthread_cond_init(&sem->wait, nullptr);
	sem->value = static_cast<int>(value);
	return 0;
}

int sem_destroy(sem_t *sem)
{
	(void)sem;
	return 0;
}

int sem_wait(sem_t *sem)
{
	pthread_mutex_lock(&sem->lock);

	while (sem->value == 0) {
		pthread_cond_wait(&sem->wait, &sem->lock);
	}

	sem->value--;
	pthread_mutex_unlock(&sem->lock);
	return 0;
}

int sem_trywait(sem_t *sem)
{
	pthread_mutex_lock(&sem->lock);
	const bool available = sem->value > 0;

	if (available) {
		sem->value--;
	}

	pthread_mutex_unlock(&sem->lock);

	if (!available) {
		errno = EAGAIN;
		return -1;
	}

	return 0;
}

int sem_timedwait(sem_t *sem, const struct timespec *abstime)
{
	pthread_mutex_lock(&sem->lock);
	int result = 0;

	while (sem->value == 0 && result == 0) {
		result = pthread_cond_timedwait(&sem->wait, &sem->lock, abstime);
	}

	if (sem->value > 0) {
		sem->value--;
		result = 0;
	}

	pthread_mutex_unlock(&sem->lock);

	if (result != 0) {
		errno = result;
		return -1;
	}

	return 0;
}

int sem_post(sem_t *sem)
{
	pthread_mutex_lock(&sem->lock);
	sem->value++;
	pthread_cond_signal(&sem->wait);
	pthread_mutex_unlock(&sem->lock);
	return 0;
}

int sem_getvalue(sem_t *sem, int *sval)
{
	pthread_mutex_lock(&sem->lock);
	*sval = sem->value;
	pthread_mutex_unlock(&sem->lock);
	return 0;
}
