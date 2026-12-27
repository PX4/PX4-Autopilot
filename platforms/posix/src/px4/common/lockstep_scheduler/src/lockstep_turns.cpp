/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

#include <lockstep_scheduler/lockstep_turns.h>

#include <px4_platform_common/log.h>
#include <px4_platform_common/tasks.h>

#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <cstring>

thread_local LockstepTurns::Thread LockstepTurns::_this_thread;

/** @return "" as well for a variable that is not set */
static const char *variable(const char *name)
{
	const char *const value = getenv(name);
	return (value != nullptr) ? value : "";
}

LockstepTurns *LockstepTurns::create()
{
	if (strcmp(variable("PX4_SIM_REPEAT"), "1") != 0) {
		return nullptr;
	}

	// The first thread asks before hrt_init(), so px4_lockstep_has_program() does not know it yet
	if (*variable("PX4_SIM_FD") == '\0' && *variable("PX4_SIM_PORT") == '\0') {
		px4_log_raw(_PX4_LOG_LEVEL_ERROR, "ERROR [lockstep] PX4_SIM_REPEAT has no effect, because no program steps PX4\n");
		return nullptr;
	}

	// Never destroyed, because other threads still run while the process ends
	LockstepTurns *const turns = new LockstepTurns{};
	pthread_t thread;

	if (pthread_create(&thread, nullptr, watch_forever, turns) == 0) {
		pthread_detach(thread);
	}

	return turns;
}

void *LockstepTurns::watch_forever(void *turns)
{
	while (true) {
		system_sleep(1);
		static_cast<LockstepTurns *>(turns)->watch();
	}

	return nullptr;
}

LockstepTurns::Thread &LockstepTurns::this_thread()
{
	_this_thread.turns = this;
	return _this_thread;
}

struct LockstepTurns::Start {
	LockstepTurns &turns;
	void *(*const function)(void *);
	void *const argument;
	Thread &creator;
	bool is_queued;
};

int LockstepTurns::create_thread(pthread_t *id, const pthread_attr_t *attributes, void *(*function)(void *), void *argument)
{
	int cancel_state{0};
	pthread_setcancelstate(PTHREAD_CANCEL_DISABLE, &cancel_state); // pthread_create() does not end a cancelled thread either

	pthread_mutex_lock(&_mutex);
	Start start{*this, function, argument, this_thread(), false};
	const int ret = pthread_create(id, attributes, run, &start);

	// The place of the new thread must not depend on how long the operating system takes to start it
	while (ret == 0 && !start.is_queued) {
		pthread_cond_wait(&start.creator.wakeup, &_mutex);
	}

	pthread_mutex_unlock(&_mutex);
	pthread_setcancelstate(cancel_state, &cancel_state);
	return ret;
}

void *LockstepTurns::run(void *argument)
{
	Start *const start = static_cast<Start *>(argument); // gone as soon as the mutex is unlocked
	LockstepTurns &turns = start->turns;
	void *(*const function)(void *) = start->function;
	void *const function_argument = start->argument;

	pthread_mutex_lock(&turns._mutex);
	Thread &self = turns.this_thread();
	self.created_here = true;
	self.outside = 0;
	turns._ready.push(&self);
	start->is_queued = true;
	pthread_cond_signal(&start->creator.wakeup);
	turns.suspend(self);
	pthread_mutex_unlock(&turns._mutex);

	return function(function_argument);
}

/** A thread can end anywhere: with its function, with px4_task_exit(), or cancelled while it waits */
LockstepTurns::Thread::~Thread()
{
	if (turns != nullptr) {
		pthread_mutex_lock(&turns->_mutex);
		turns->_ready.remove(this);
		turns->_waiting.remove(this);
		turns->_last.remove(this);

		if (turns->_running == this) {
			turns->_running = nullptr;
			turns->give_next_turn();
		}

		pthread_mutex_unlock(&turns->_mutex);
	}

	pthread_cond_destroy(&wakeup);
}

int LockstepTurns::wait(pthread_cond_t *condition, pthread_mutex_t *mutex, uint64_t deadline)
{
	pthread_mutex_lock(&_mutex);

	if (deadline <= _time_us) {
		pthread_mutex_unlock(&_mutex);
		return ETIMEDOUT;
	}

	Thread &self = this_thread();
	self.condition = condition;
	self.deadline = deadline;
	_waiting.push(&self);
	pthread_mutex_unlock(mutex); // who locks it from now on finds this thread waiting

	suspend(self);
	const bool timed_out = self.timed_out;
	pthread_mutex_unlock(&_mutex);

	pthread_mutex_lock(mutex);
	return timed_out ? ETIMEDOUT : 0;
}

void LockstepTurns::signal(pthread_cond_t *condition)
{
	pthread_mutex_lock(&_mutex);

	for (Thread *thread : _waiting) {
		if (thread->condition == condition) {
			end_wait(*thread, false);
			give_next_turn();
			break;
		}
	}

	pthread_mutex_unlock(&_mutex);
}

void LockstepTurns::set_time(uint64_t time_us)
{
	pthread_mutex_lock(&_mutex);
	_time_us = time_us;
	end_waits_until(time_us);
	give_next_turn();
	pthread_mutex_unlock(&_mutex);
}

void LockstepTurns::enter()
{
	pthread_mutex_lock(&_mutex);
	Thread &self = this_thread();

	if (--self.outside == 0) {
		_last.push(&self);
		suspend(self);
	}

	pthread_mutex_unlock(&_mutex);
}

void LockstepTurns::leave()
{
	pthread_mutex_lock(&_mutex);
	Thread &self = this_thread();

	if (self.outside++ == 0) {
		give_turn_away(self);
	}

	pthread_mutex_unlock(&_mutex);
}

void LockstepTurns::wait_for_others()
{
	enter(); // does nothing if this thread takes part already

	pthread_mutex_lock(&_mutex);
	Thread &self = this_thread();
	_last.push(&self);
	suspend(self);
	pthread_mutex_unlock(&_mutex);

	leave();
}

static void unlock(void *mutex)
{
	pthread_mutex_unlock(static_cast<pthread_mutex_t *>(mutex));
}

void LockstepTurns::suspend(Thread &self)
{
	self.goes_on = false;
	give_turn_away(self);

	pthread_cleanup_push(unlock, &_mutex); // for a thread that is cancelled here

	while (!self.goes_on) {
		pthread_cond_wait(&self.wakeup, &_mutex);
	}

	pthread_cleanup_pop(0);
}

void LockstepTurns::end_wait(Thread &thread, bool timed_out)
{
	_waiting.remove(&thread);
	thread.timed_out = timed_out;

	if (thread.outside > 0) {
		thread.goes_on = true;
		pthread_cond_signal(&thread.wakeup);

	} else {
		_ready.push(&thread);
	}
}

void LockstepTurns::end_waits_until(uint64_t time_us)
{
	Thread *next;

	do {
		next = nullptr;

		for (Thread *thread : _waiting) {
			if (thread->deadline <= time_us && (next == nullptr || thread->deadline < next->deadline)) {
				next = thread;
			}
		}

		if (next != nullptr) {
			end_wait(*next, true);
		}
	} while (next != nullptr);
}

void LockstepTurns::give_turn_away(const Thread &self)
{
	if (_running == &self) {
		if (!self.created_here) {
			// Time stands still in the boot. Who sleeps there goes on whenever the startup script gives its turn away
			end_waits_until(FIRST_STEP);
		}

		_running = nullptr;
	}

	give_next_turn();
}

void LockstepTurns::give_next_turn()
{
	if (_running == nullptr) {
		_running = _ready.empty() ? _last.pop() : _ready.pop();

		if (_running != nullptr) {
			_turn++;
			_running->goes_on = true;
			pthread_cond_signal(&_running->wakeup);
		}
	}
}

void LockstepTurns::watch()
{
	pthread_mutex_lock(&_mutex);

	if (_running == nullptr || _turn != _watched_turn) {
		_watched_turn = _turn;
		_watched_s = 0;

	} else if (++_watched_s % 5 == 0) {
		char name[32] {"a command"}; // of the startup script, or of a person

		if (_running->created_here) {
			pthread_getname_np(_running->id, name, sizeof(name));
		}

		// Not PX4_ERR(), because uORB can need the turn
		px4_log_raw(_PX4_LOG_LEVEL_ERROR, "ERROR [lockstep] %s has kept its turn for %u s. "
			    "It may wait for a mutex whose owner waits for its turn\n", name, _watched_s);
		fflush(stdout);
	}

	pthread_mutex_unlock(&_mutex);
}
