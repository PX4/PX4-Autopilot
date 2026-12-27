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

#pragma once

#include <containers/IntrusiveQueue.hpp>

#include <cstdint>
#include <pthread.h>

/**
 * @class LockstepTurns
 * Lets one thread of PX4 run at a time, so that a flight repeats (PX4_SIM_REPEAT=1).
 *
 * In lockstep it does not matter how long a thread takes. The order in which the threads run still does, and the operating
 * system decides about it. Here one thread has the turn and keeps it until it waits, for a semaphore, a topic or the time.
 * The next turn is for the thread that has been ready for the longest time. What makes a thread ready is what another one
 * does in its turn, or the simulated clock, so the order is the same in every flight.
 *
 * A thread that PX4 has not created takes no part and runs beside the others, unless it calls enter().
 */
class LockstepTurns
{
public:
	static constexpr uint64_t FIRST_STEP{2}; ///< [us] a step can't be earlier, because the clock stands at 0 or 1 in the boot

	LockstepTurns() = default;
	~LockstepTurns() { _this_thread.turns = nullptr; } ///< in a test only, PX4's own one stays until the process ends
	LockstepTurns(const LockstepTurns &) = delete;
	LockstepTurns &operator=(const LockstepTurns &) = delete;

	/** @return nullptr unless a program steps PX4 and has set PX4_SIM_REPEAT=1 */
	static LockstepTurns *instance()
	{
		static LockstepTurns *const turns = create();
		return turns;
	}

	/** As pthread_create(), for a thread that takes turns */
	int create_thread(pthread_t *id, const pthread_attr_t *attributes, void *(*function)(void *), void *argument);

	/** @return true in a thread of create_thread() */
	static bool has_created_this_thread() { return _this_thread.created_here; }

	/** @return true in a thread that is between enter() and leave(), or that create_thread() has created */
	static bool this_thread_takes_part() { return _this_thread.outside <= 0; }

	/** As pthread_cond_timedwait() in simulated time [us], and as pthread_cond_wait() without a deadline */
	int wait(pthread_cond_t *condition, pthread_mutex_t *mutex, uint64_t deadline = NEVER);

	/** As pthread_cond_signal(). It wakes the thread that has waited for the longest time */
	void signal(pthread_cond_t *condition);

	/** Everybody whose deadline has come is ready, the earliest deadline first */
	void set_time(uint64_t time_us);

	/** Take part from now on, see px4_lockstep_enter(). Returns when all others wait */
	void enter();

	/** Take no part any more, see px4_lockstep_leave() */
	void leave();

	/** The end of a step: returns when all others wait */
	void wait_for_others();

	/** Call this every second of wall time. It names a thread in the log that keeps its turn for 5 s, because nothing goes on then */
	void watch();

private:
	static constexpr uint64_t NEVER{UINT64_MAX};

	struct Thread : public IntrusiveQueueNode<Thread *> {
		~Thread();

		LockstepTurns *turns{nullptr};
		const pthread_t id{pthread_self()};
		bool created_here{false};
		int outside{1};                     ///< takes part unless it is positive. Counts, because leave() and enter() nest

		bool goes_on{false};
		pthread_cond_t wakeup = PTHREAD_COND_INITIALIZER;

		const pthread_cond_t *condition{nullptr}; ///< that it waits for
		uint64_t deadline{NEVER};
		bool timed_out{false};
	};

	struct Start;

	static LockstepTurns *create();
	static void *run(void *start);
	static void *watch_forever(void *turns);

	Thread &this_thread();
	void suspend(Thread &self);
	void end_wait(Thread &thread, bool timed_out);
	void end_waits_until(uint64_t time_us);
	void give_turn_away(const Thread &self);
	void give_next_turn();

	static thread_local Thread _this_thread;

	pthread_mutex_t _mutex = PTHREAD_MUTEX_INITIALIZER; ///< protects all of the following and every Thread
	uint64_t _time_us{0};
	Thread *_running{nullptr};           ///< has the turn
	unsigned _turn{0};                   ///< its number
	unsigned _watched_turn{0};
	unsigned _watched_s{0};              ///< time that watch() has seen it
	IntrusiveQueue<Thread *> _ready{};
	IntrusiveQueue<Thread *> _waiting{};
	IntrusiveQueue<Thread *> _last{};    ///< get the turn when nobody is ready
};
