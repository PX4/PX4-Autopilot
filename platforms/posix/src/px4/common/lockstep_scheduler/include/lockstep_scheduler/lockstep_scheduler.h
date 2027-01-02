/****************************************************************************
 *
 *   Copyright (c) 2020 PX4 Development Team. All rights reserved.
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

#include <cstdint>
#include <mutex>
#include <vector>
#include <memory>
#include <atomic>
#include <pthread.h>
#include <unistd.h>

#include "lockstep_components.h"

class LockstepScheduler
{
public:
	~LockstepScheduler();

	void set_absolute_time(uint64_t time_us);
	inline uint64_t get_absolute_time() const { return _time_us; }

	/** The clock stands at this time until the simulation starts. It should not be 0 if PX4 boots meanwhile: that means "never" */
	void set_boot_time(uint64_t time_us) { _boot_time_us = time_us; _time_us = time_us; }
	bool has_boot_time() const { return _boot_time_us > 0; }

	/** The simulation has moved the time */
	bool has_started() const { return _time_us > _boot_time_us; }

	int cond_timedwait(pthread_cond_t *cond, pthread_mutex_t *lock, uint64_t time_us, int *component = nullptr);

	/** @param component unregistered while the thread sleeps, and registered again by set_absolute_time() when the time comes */
	int usleep_until(uint64_t timed_us, int *component = nullptr);

	LockstepComponents &components() { return _components; }

private:
	struct TimedWait {
		~TimedWait()
		{
			// If a thread quickly exits after a cond_timedwait(), the
			// thread_local object can still be in the linked list.
			if (!removed) {
				scheduler->remove(*this);
			}
		}

		LockstepScheduler *scheduler{nullptr}; ///< set while in the linked list
		pthread_cond_t *passed_cond{nullptr};
		pthread_mutex_t *passed_lock{nullptr};
		uint64_t time_us{0};
		int *component{nullptr};
		std::atomic<bool> timeout{false};
		std::atomic<bool> done{false};
		std::atomic<bool> removed{true};

		TimedWait *next{nullptr}; ///< linked list
		TimedWait *signal_next{nullptr}; ///< temporary list used by set_absolute_time() to signal outside _timed_waits_mutex
	};

	void remove(TimedWait &timed_wait);
	static void wait_cancelled(void *arg);

	LockstepComponents _components;

	std::atomic<uint64_t> _boot_time_us{0};
	std::atomic<uint64_t> _time_us{0};

	TimedWait *_timed_waits{nullptr}; ///< head of linked list
	std::mutex _timed_waits_mutex;
	std::mutex
	_signaling_mutex; ///< held by set_absolute_time() across its signal phase; waiters block on it during the dance to prevent use-after-free of their stack-local passed_lock/passed_cond
	std::atomic<bool> _setting_time{false}; ///< true if set_absolute_time() is currently being executed
};
