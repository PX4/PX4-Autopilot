/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file thread.cpp
 *
 * Threads: their records, start and end, cancellation, attributes, names, and data by key.
 *
 *
 * Records
 *
 * Every thread that uses the layer has a record. TlsAlloc() keeps the pointer to it and not
 * thread_local, because MinGW GCC emulates thread_local with pthread keys, whose memory is gone before
 * the last destructor of a thread has run.
 *
 * A pthread_t is a number that is given out once. Calls look it up in the list of records, so the id of
 * a thread whose lifetime has ended gives ESRCH and never reaches another thread.
 *
 * A record lives until pthread_join() or, for a detached thread, until Windows reports that the thread
 * is gone. Its memory is then kept for the next thread and never freed, see Wakeup.
 *
 *
 * The end of a thread
 *
 *  1. pthread_exit() and a cancellation run the cleanup handlers, and after all of them the destructors
 *     of the objects on the stack (with glibc a handler runs before the destructors of older objects).
 *     Microsoft's longjmp() calls the destructors. With MinGW an exception of the layer runs through the
 *     functions of the thread. A forced unwinding, which glibc uses, does not work there: it is lost
 *     after the first destructor, because _Unwind_Resume() of libgcc does not know it on Windows.
 *  2. The destructors of thread_local objects run, with no lock held: ~TimedWait() of the lockstep
 *     scheduler sleeps until another thread has done something, and that thread may want to start or
 *     end a third one. Microsoft's compilers run these destructors later, from a callback of Windows
 *     that holds the loader lock, and offer no documented way to do it earlier.
 *  3. The destructors of pthread_key_create() run.
 */

#include "thread.h"

#include <errno.h>
#include <limits.h>
#include <process.h>
#include <stdlib.h>
#include <string.h>

#include <algorithm>
#include <new>

#ifndef _MSC_VER
#include <cxxabi.h>
#endif

#ifdef __MINGW32__
extern "C" WINBASEAPI HRESULT WINAPI SetThreadDescription(HANDLE thread, PCWSTR description); // since mingw-w64 12
#endif

namespace px4_posix
{
namespace threads
{

SRWLOCK threads_lock = SRWLOCK_INIT;
Thread *all_threads = nullptr;

namespace
{

Thread *unused = nullptr;     ///< records of threads that are gone
pthread_t last_id = 0;
std::atomic<int> alive{1};    ///< threads of the program: the main thread and those of pthread_create()

DWORD main_thread_id()
{
	static std::atomic<DWORD> id{0};
	DWORD known = id.load();

	if (!known && id.compare_exchange_strong(known, GetCurrentThreadId())) {
		known = GetCurrentThreadId();
	}

	return known;
}

const DWORD known_before_main = main_thread_id(); // while constructors run, there is only the main thread

struct Key {
	std::atomic<unsigned int> version{0}; ///< odd while the key exists. Goes up with every create and delete
	unsigned int age{0};                  ///< a later key has a higher number
	void (*destructor)(void *) {nullptr};
};

SRWLOCK keys_lock = SRWLOCK_INIT;
Key keys[PTHREAD_KEYS_MAX];
unsigned int last_age = 0;

void destroy_thread_local_objects(Thread &self)
{
	while (ObjectDestructor *entry = self.objects) { // a destructor may make another object
		self.objects = entry->next;
		entry->destroy(entry->object);
		free(entry);
	}
}

/**
 * Runs the destructors for the data of a thread, the newest key first.
 *
 * GCC emulates thread_local for MinGW up to version 15 and keeps the memory under a key of its own. It
 * creates this key early, so the memory outlives most other data.
 */
void destroy_specific(Thread &self)
{
	for (int pass = 0; pass < PTHREAD_DESTRUCTOR_ITERATIONS; pass++) {
		bool found = false;
		destroy_thread_local_objects(self);

		for (unsigned int below = UINT_MAX;;) {
			void *value = nullptr;
			void (*destructor)(void *) = nullptr;
			{
				const LockGuard guard(keys_lock);
				unsigned int newest = 0;

				for (int i = 0; i < PTHREAD_KEYS_MAX; i++) {
					if (self.specific[i].value && self.specific[i].version == keys[i].version && keys[i].destructor
					    && keys[i].age < below && keys[i].age > newest) {
						newest = keys[i].age;
						value = self.specific[i].value;
						destructor = keys[i].destructor;
					}
				}

				for (int i = 0; destructor && i < PTHREAD_KEYS_MAX; i++) {
					if (keys[i].age == newest) {
						self.specific[i].value = nullptr;
					}
				}

				below = newest;
			}

			if (!destructor) {
				break;
			}

			destructor(value);
			found = true;
		}

		if (!found) {
			return;
		}
	}
}

/** Everything that has to happen before the thread is gone, see "The end of a thread" above. */
void finish(Thread &self)
{
	self.exiting = true;
	destroy_specific(self);
	abandon_robust_mutexes(self);
	{
		const LockGuard guard(threads_lock);
		self.ended = true;
	}

	if (is_main(self)) {
		look_for_signals_again();
	}
}

/** The process ends with its last thread, when the main thread has called pthread_exit(). */
void leave_process(const Thread &self)
{
	const bool counts = (self.start && !self.is_service) || is_main(self);

	if (counts && alive.fetch_sub(1) == 1) {
		exit(0);
	}
}

/** Windows calls this in a thread that has a record and that pthread_create() did not make. */
void WINAPI foreign_thread_ends(void *record)
{
	// exit() does not run the destructors of pthread_key_create(). It has stopped all other threads
	// at any point of their work, so nothing may be locked here
	Thread &self = *static_cast<Thread *>(record);

	if (!is_alone() && !self.ended) {
		finish(self);
	}
}

/** An index of TlsAlloc() or FlsAlloc(), which the first caller creates. It works before any constructor has run. */
template<typename Allocate, typename Free>
DWORD index_of(std::atomic<DWORD> &index, Allocate allocate, Free free_index)
{
	DWORD current_index = index.load();

	if (current_index == TLS_OUT_OF_INDEXES) {
		const DWORD created = allocate();

		if (index.compare_exchange_strong(current_index, created)) {
			return created;
		}

		free_index(created); // another thread was faster
	}

	return current_index;
}

std::atomic<DWORD> tls_index{TLS_OUT_OF_INDEXES};
std::atomic<DWORD> fls_index{FLS_OUT_OF_INDEXES};

DWORD record_index() { return index_of(tls_index, TlsAlloc, TlsFree); }
DWORD exit_hook() { return index_of(fls_index, [] { return FlsAlloc(foreign_thread_ends); }, FlsFree); }

/** Takes a record out of the list and keeps it for another thread. The caller holds threads_lock. */
void recycle(Thread *thread)
{
	for (Thread **link = &all_threads; *link; link = &(*link)->next) {
		if (*link == thread) {
			*link = thread->next;
			break;
		}
	}

	CloseHandle(thread->handle);
	thread->next = unused;
	unused = thread;
}

/** A record for a new thread, not yet in the list. Null if there is no memory. */
Thread *new_record()
{
	const LockGuard guard(threads_lock);

	// Detached threads that are gone by now
	for (Thread *thread = all_threads; thread;) {
		Thread *next = thread->next;

		if (thread->detached && thread->ended && WaitForSingleObject(thread->handle, 0) == WAIT_OBJECT_0) {
			recycle(thread);
		}

		thread = next;
	}

	Thread *thread = unused;

	if (!thread) {
		return new (std::nothrow) Thread;
	}

	unused = thread->next;
	new (static_cast<ThreadState *>(thread)) ThreadState; // all but `wakeup`
	return thread;
}

void add_to_list(Thread &thread)
{
	const LockGuard guard(threads_lock);
	thread.id = ++last_id;
	thread.next = all_threads;
	all_threads = &thread;
}

/** A thread that has just called the layer for the first time: the main thread or one of a library. */
Thread &adopt_calling_thread()
{
	Thread *self = new_record();

	if (!self) {
		abort();
	}

	self->system_id = GetCurrentThreadId();
	self->detached = !is_main(*self);
	DuplicateHandle(GetCurrentProcess(), GetCurrentThread(), GetCurrentProcess(), &self->handle, 0, FALSE, DUPLICATE_SAME_ACCESS);
	add_to_list(*self);
	TlsSetValue(record_index(), self);
	FlsSetValue(exit_hook(), self);
	return *self;
}

#ifdef _MSC_VER

[[noreturn]] void leave_stack(Thread &self) { longjmp(self.base, 1); }

#pragma warning(disable: 4611) // setjmp() and destructors: this function has no object that needs one

void call_start(Thread &self)
{
	if (setjmp(self.base) == 0) {
		self.result = self.start(self.argument);
	}
}

#else

[[noreturn]] void leave_stack(Thread &self)
{
	// A catch (...) that does not throw it again destroys the exception at its closing brace. It goes on from there
	self.unwinding.exception_cleanup = [](_Unwind_Reason_Code, struct _Unwind_Exception *) { leave_stack(current()); };
	_Unwind_RaiseException(&self.unwinding);
	abort(); // there is a frame without a way out
}

void call_start(Thread &self)
{
	try {
		self.result = self.start(self.argument);

	} catch (abi::__foreign_exception &) { // one of C++ is not caught here and ends the program where it is thrown
		self.unwinding.exception_cleanup = nullptr;
	}
}

#endif

unsigned __stdcall run(void *record)
{
	Thread &self = *static_cast<Thread *>(record);
	TlsSetValue(record_index(), &self);
	call_start(self);
	finish(self);
	leave_process(self);
	return 0;
}

} // namespace

Thread &current()
{
	Thread *self = static_cast<Thread *>(TlsGetValue(record_index()));
	return self ? *self : adopt_calling_thread();
}

bool is_main(const Thread &thread) { return thread.system_id == main_thread_id(); }

Thread *find(pthread_t id)
{
	for (Thread *thread = all_threads; thread; thread = thread->next) {
		if (thread->id == id) {
			return thread->detached && thread->ended ? nullptr : thread;
		}
	}

	return nullptr;
}

static void run_cleanup_handlers(Thread &self)
{
	self.exiting = true;

	while (px4_posix_cleanup_t *entry = self.cleanup) {
		self.cleanup = entry->next;
		entry->routine(entry->argument);
	}
}

/** Ends the thread in the function that it is in. */
[[noreturn]] static void end_thread(Thread &self)
{
	finish(self);
	leave_process(self);
	_endthreadex(0); // and not ExitThread(): the runtime has data for each of its threads
	abort(); // not reached
}

void exit_thread(Thread &self, void *result)
{
	self.result = result;
	run_cleanup_handlers(self);

	if (self.start) {
		leave_stack(self);
	}

	end_thread(self);
}

} // namespace threads
} // namespace px4_posix

using namespace px4_posix;
using namespace px4_posix::threads;

// Threads

namespace
{

int create(pthread_t *id, const pthread_attr_t &attr, void *(*start)(void *), void *argument, bool is_service)
{
	if (attr.inherit_sched == PTHREAD_EXPLICIT_SCHED && attr.policy != SCHED_OTHER) {
		return EPERM; // px4_task_spawn_cmd() tries again without attributes, as on Linux without the privilege
	}

	const Thread &self = current();
	Thread *created = new_record();

	if (!created) {
		return EAGAIN;
	}

	created->start = start;
	created->argument = argument;
	created->detached = attr.detach_state == PTHREAD_CREATE_DETACHED;
	created->is_service = is_service;
	created->blocked = is_service ? ~static_cast<sigset_t>(0) : self.blocked.load();
	memcpy(created->name, self.name, sizeof(self.name)); // as on Linux. It stays if PX4's own name is too long

	// The sizes that PX4 asks for are those of NuttX. The libraries of Windows need more. Address space
	// is only reserved here, memory is used as far as the stack grows
	constexpr size_t MINIMUM = 1024 * 1024;
	constexpr size_t OWN_USE = 64 * 1024; // guard page and what Windows puts on the stack itself
	const size_t reserved = std::max(MINIMUM, attr.stack_size + OWN_USE);
	uintptr_t handle = 0;
	unsigned int system_id = 0;

	if (reserved <= UINT_MAX) {
		handle = _beginthreadex(nullptr, static_cast<unsigned int>(reserved), run, created,
					CREATE_SUSPENDED | STACK_SIZE_PARAM_IS_A_RESERVATION, &system_id);
	}

	if (!handle) {
		const LockGuard guard(threads_lock);
		created->next = unused;
		unused = created;
		return EAGAIN;
	}

	created->handle = reinterpret_cast<HANDLE>(handle);
	created->system_id = system_id;
	add_to_list(*created);
	*id = created->id; // before the thread runs: px4_task_exit() looks for its id in this variable

	if (!is_service) {
		alive.fetch_add(1);
	}

	ResumeThread(created->handle);
	return 0;
}

} // namespace

Thread *px4_posix::threads::create_service_thread(void *(*start)(void *))
{
	pthread_attr_t attr;
	pthread_attr_init(&attr);
	pthread_t id;

	if (create(&id, attr, start, nullptr, true) != 0) {
		return nullptr;
	}

	const LockGuard guard(threads_lock);
	return find(id); // it never ends, so the record stays
}

int pthread_create(pthread_t *thread, const pthread_attr_t *attr, void *(*start)(void *), void *argument)
{
	pthread_attr_t defaults;
	pthread_attr_init(&defaults);
	return create(thread, attr ? *attr : defaults, start, argument, false);
}

int pthread_join(pthread_t id, void **result)
{
	Thread &self = current();
	pthread_testcancel();
	Thread *thread;
	{
		const LockGuard guard(threads_lock);
		thread = find(id);

		if (!thread) {
			return ESRCH;
		}

		if (thread == &self || thread->joins == &self) {
			return EDEADLK;
		}

		if (thread->detached || thread->joined) {
			return EINVAL;
		}

		thread->joined = true;
		self.joins = thread;
	}

	int waited;

	do { // POSIX: pthread_join() does not return EINTR
		waited = wait_for(&thread->handle, 1, NEVER, Restart::allowed);
	} while (waited != 0 && !is_cancelled(self));

	{
		const LockGuard guard(threads_lock);
		self.joins = nullptr;
		thread->joined = false;

		if (waited == 0) {
			if (result) {
				*result = thread->result;
			}

			recycle(thread);
			return 0;
		}
	}

	exit_thread(self, PTHREAD_CANCELED); // the other thread can still be joined
}

int pthread_detach(pthread_t id)
{
	const LockGuard guard(threads_lock);
	Thread *thread = find(id);

	if (!thread) {
		return ESRCH;
	}

	if (thread->detached || thread->joined) {
		return EINVAL;
	}

	thread->detached = true; // new_record() looks for it
	return 0;
}

void pthread_exit(void *result) { exit_thread(current(), result); }

pthread_t pthread_self(void) { return current().id; }

int pthread_equal(pthread_t a, pthread_t b) { return a == b; }

int pthread_num_processors_np(void) { return static_cast<int>(GetActiveProcessorCount(ALL_PROCESSOR_GROUPS)); }

int pthread_setname_np(pthread_t id, const char *name)
{
	const LockGuard guard(threads_lock);
	Thread *thread = find(id);

	if (!thread) {
		return ESRCH;
	}

	const size_t length = strlen(name);

	if (length >= sizeof(thread->name)) {
		return ERANGE;
	}

	memcpy(thread->name, name, length + 1);

	// for debuggers
	wchar_t wide[sizeof(thread->name)];
	MultiByteToWideChar(CP_UTF8, 0, name, -1, wide, sizeof(thread->name));
	SetThreadDescription(thread->handle, wide);
	return 0;
}

int pthread_getname_np(pthread_t id, char *name, size_t size)
{
	const LockGuard guard(threads_lock);
	const Thread *thread = find(id);

	if (!thread) {
		return ESRCH;
	}

	const size_t length = strlen(thread->name);

	if (length >= size) {
		return ERANGE;
	}

	memcpy(name, thread->name, length + 1);
	return 0;
}

// Cancellation

int pthread_cancel(pthread_t id)
{
	const LockGuard guard(threads_lock);
	Thread *thread = find(id);

	if (!thread) {
		return ESRCH;
	}

	thread->cancelled.store(true);
	thread->wakeup.notify();
	return 0;
}

int pthread_setcancelstate(int state, int *old_state)
{
	if (state != PTHREAD_CANCEL_ENABLE && state != PTHREAD_CANCEL_DISABLE) {
		return EINVAL;
	}

	Thread &self = current();

	if (old_state) {
		*old_state = self.cancel_enabled ? PTHREAD_CANCEL_ENABLE : PTHREAD_CANCEL_DISABLE;
	}

	self.cancel_enabled = state == PTHREAD_CANCEL_ENABLE;
	return 0;
}

int pthread_setcanceltype(int type, int *old_type)
{
	if (type != PTHREAD_CANCEL_DEFERRED) {
		return EINVAL;
	}

	if (old_type) {
		*old_type = PTHREAD_CANCEL_DEFERRED;
	}

	return 0;
}

void pthread_testcancel(void)
{
	Thread &self = current();

	if (is_cancelled(self)) {
		exit_thread(self, PTHREAD_CANCELED);
	}
}

void px4_posix_cleanup_push(px4_posix_cleanup_t *entry, void (*routine)(void *), void *argument)
{
	Thread &self = current();
	entry->routine = routine;
	entry->argument = argument;
	entry->next = self.cleanup;
	self.cleanup = entry;
}

void px4_posix_cleanup_pop(px4_posix_cleanup_t *entry, int execute)
{
	current().cleanup = entry->next;

	if (execute) {
		entry->routine(entry->argument);
	}
}

/** Runs a handler if an exception leaves the block between its push and pop, as with glibc. Otherwise it is not in the list any more. */
void px4_posix_cleanup_leave(px4_posix_cleanup_t *entry)
{
	for (const px4_posix_cleanup_t *other = current().cleanup; other; other = other->next) {
		if (other == entry) {
			px4_posix_cleanup_pop(entry, 1);
			return;
		}
	}
}

// Attributes

int pthread_attr_init(pthread_attr_t *attr)
{
	*attr = pthread_attr_t{};
	attr->stack_size = 1024 * 1024;
	attr->guard_size = 4096;
	return 0;
}

int pthread_attr_destroy(pthread_attr_t *) { return 0; }

int pthread_attr_getdetachstate(const pthread_attr_t *attr, int *state)
{
	*state = attr->detach_state;
	return 0;
}

int pthread_attr_setdetachstate(pthread_attr_t *attr, int state)
{
	if (state != PTHREAD_CREATE_JOINABLE && state != PTHREAD_CREATE_DETACHED) {
		return EINVAL;
	}

	attr->detach_state = static_cast<unsigned char>(state);
	return 0;
}

int pthread_attr_getguardsize(const pthread_attr_t *attr, size_t *size)
{
	*size = attr->guard_size;
	return 0;
}

int pthread_attr_setguardsize(pthread_attr_t *attr, size_t size)
{
	attr->guard_size = size;
	return 0;
}

int pthread_attr_setinheritsched(pthread_attr_t *attr, int inherit)
{
	if (inherit != PTHREAD_INHERIT_SCHED && inherit != PTHREAD_EXPLICIT_SCHED) {
		return EINVAL;
	}

	attr->inherit_sched = static_cast<unsigned char>(inherit);
	return 0;
}

int pthread_attr_getschedparam(const pthread_attr_t *attr, struct sched_param *param)
{
	param->sched_priority = attr->priority;
	return 0;
}

int pthread_attr_setschedparam(pthread_attr_t *attr, const struct sched_param *param)
{
	if (param->sched_priority < sched_get_priority_min(attr->policy)
	    || param->sched_priority > sched_get_priority_max(attr->policy)) {
		return EINVAL;
	}

	attr->priority = param->sched_priority;
	return 0;
}

int pthread_attr_setschedpolicy(pthread_attr_t *attr, int policy)
{
	if (policy != SCHED_OTHER && policy != SCHED_FIFO && policy != SCHED_RR) {
		return EINVAL;
	}

	attr->policy = static_cast<unsigned char>(policy);
	return 0;
}

int pthread_attr_setscope(pthread_attr_t *, int scope)
{
	return scope == PTHREAD_SCOPE_SYSTEM ? 0 : scope == PTHREAD_SCOPE_PROCESS ? ENOTSUP : EINVAL;
}

int pthread_attr_getstacksize(const pthread_attr_t *attr, size_t *size)
{
	*size = attr->stack_size;
	return 0;
}

int pthread_attr_setstacksize(pthread_attr_t *attr, size_t size)
{
	if (size < PTHREAD_STACK_MIN) {
		return EINVAL;
	}

	attr->stack_size = size;
	return 0;
}

// Scheduling

int pthread_getschedparam(pthread_t id, int *policy, struct sched_param *param)
{
	const LockGuard guard(threads_lock);
	const Thread *thread = find(id);

	if (!thread) {
		return ESRCH;
	}

	*policy = SCHED_OTHER;
	param->sched_priority = 0;
	return 0;
}

namespace
{

/** Whether a policy and its priority may be set: 0, EINVAL or EPERM. */
int check_policy(int policy, const struct sched_param *param)
{
	const int lowest = sched_get_priority_min(policy); // -1 for an unknown policy

	if (lowest < 0 || param->sched_priority < lowest || param->sched_priority > sched_get_priority_max(policy)) {
		return EINVAL;
	}

	return policy == SCHED_OTHER ? 0 : EPERM;
}

/** Whether there is a process with this id. Otherwise errno is ESRCH. */
bool process_exists(pid_t pid)
{
	if (pid < 0 || (pid > 0 && kill(pid, 0) != 0 && errno != EPERM)) {
		errno = ESRCH;
		return false;
	}

	return true;
}

} // namespace

int pthread_setschedparam(pthread_t id, int policy, const struct sched_param *param)
{
	const LockGuard guard(threads_lock);
	return find(id) ? check_policy(policy, param) : ESRCH;
}

int sched_get_priority_max(int policy)
{
	if (policy != SCHED_OTHER && policy != SCHED_FIFO && policy != SCHED_RR) {
		errno = EINVAL;
		return -1;
	}

	return policy == SCHED_OTHER ? 0 : 99; // Linux has these numbers, and PX4 computes with them
}

int sched_get_priority_min(int policy)
{
	const int highest = sched_get_priority_max(policy);
	return highest > 0 ? 1 : highest;
}

int sched_getparam(pid_t pid, struct sched_param *param)
{
	param->sched_priority = 0;
	return process_exists(pid) ? 0 : -1;
}

int sched_setscheduler(pid_t pid, int policy, const struct sched_param *param)
{
	if (!process_exists(pid)) {
		return -1;
	}

	const int error = check_policy(policy, param);
	return error ? fail(error) : SCHED_OTHER; // the one before
}

int sched_setparam(pid_t pid, const struct sched_param *param) { return sched_setscheduler(pid, SCHED_OTHER, param); }

int sched_yield(void)
{
	run_signal_handlers(current());
	SwitchToThread();
	return 0;
}

// Data by key

int pthread_key_create(pthread_key_t *key, void (*destructor)(void *))
{
	const LockGuard guard(keys_lock);

	for (unsigned int i = 0; i < PTHREAD_KEYS_MAX; i++) {
		if (keys[i].version % 2 == 0) {
			keys[i].destructor = destructor;
			keys[i].age = ++last_age;
			keys[i].version++;
			*key = i;
			return 0;
		}
	}

	return EAGAIN;
}

int pthread_key_delete(pthread_key_t key)
{
	const LockGuard guard(keys_lock);

	if (key >= PTHREAD_KEYS_MAX || keys[key].version % 2 == 0) {
		return EINVAL;
	}

	keys[key].version++; // makes the values of all threads invalid
	return 0;
}

void *pthread_getspecific(pthread_key_t key)
{
	// Emulated TLS calls this for every access to a thread_local variable, also in code that wants to
	// call GetLastError() next
	const DWORD last_error = GetLastError();
	const Thread &self = current();
	SetLastError(last_error);

	return key < PTHREAD_KEYS_MAX && self.specific[key].version == keys[key].version.load() ? self.specific[key].value : nullptr;
}

int pthread_setspecific(pthread_key_t key, const void *value)
{
	const DWORD last_error = GetLastError();
	Thread &self = current();
	SetLastError(last_error);

	const unsigned int version = key < PTHREAD_KEYS_MAX ? keys[key].version.load() : 0;

	if (version % 2 == 0) {
		return EINVAL;
	}

	self.specific[key].value = const_cast<void *>(value);
	self.specific[key].version = version;
	return 0;
}

#ifdef __MINGW32__

// GCC calls this for every thread_local object that has a destructor. libstdc++ and mingw-w64 have it
// as well, each in a library member of its own, so this definition comes first

static void destroy_objects_of_exiting_thread()
{
	destroy_thread_local_objects(current());
}

extern "C" int __cxa_thread_atexit(void (*destroy)(void *), void *object, void *) noexcept
{
	static std::atomic<bool> is_registered{false};

	if (!is_registered.exchange(true)) {
		atexit(destroy_objects_of_exiting_thread); // the thread that calls exit() does not come to finish()
	}

	ObjectDestructor *entry = static_cast<ObjectDestructor *>(malloc(sizeof(ObjectDestructor)));

	if (!entry) {
		return -1;
	}

	Thread &self = current();
	*entry = {destroy, object, self.objects};
	self.objects = entry;
	return 0;
}

#endif
