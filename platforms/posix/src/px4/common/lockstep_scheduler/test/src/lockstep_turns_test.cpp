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
#include <gtest/gtest.h>

#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstdlib>
#include <functional>
#include <list>
#include <string>
#include <thread>
#include <vector>

using namespace std::chrono_literals;

namespace
{

/** What px4_sem_t does with the scheduler */
class Semaphore
{
public:
	explicit Semaphore(LockstepTurns &turns) : _turns(turns) {}

	int wait(uint64_t deadline = UINT64_MAX)
	{
		pthread_mutex_lock(&_mutex);
		int ret = 0;

		if (--_value < 0) {
			ret = _turns.wait(&_condition, &_mutex, deadline);
			EXPECT_EQ(pthread_mutex_trylock(&_mutex), EBUSY); // it has the mutex again
		}

		pthread_mutex_unlock(&_mutex);
		return ret;
	}

	void post()
	{
		pthread_mutex_lock(&_mutex);

		if (++_value <= 0) {
			_turns.signal(&_condition);
		}

		pthread_mutex_unlock(&_mutex);
	}

private:
	LockstepTurns &_turns;
	pthread_mutex_t _mutex = PTHREAD_MUTEX_INITIALIZER;
	pthread_cond_t _condition = PTHREAD_COND_INITIALIZER;
	int _value{0};
};

class LockstepTurnsTest : public ::testing::Test
{
protected:
	~LockstepTurnsTest() override
	{
		for (pthread_t &thread : _threads) {
			pthread_join(thread, nullptr);
		}
	}

	/** A thread of PX4 */
	pthread_t start(std::function<void()> function)
	{
		pthread_t thread;
		_functions.push_back(std::move(function));
		EXPECT_EQ(turns.create_thread(&thread, nullptr, run, &_functions.back()), 0);
		_threads.push_back(thread);
		return thread;
	}

	void sleep_until(uint64_t time_us)
	{
		pthread_mutex_t mutex = PTHREAD_MUTEX_INITIALIZER;
		pthread_cond_t condition = PTHREAD_COND_INITIALIZER;
		pthread_mutex_lock(&mutex);
		EXPECT_EQ(turns.wait(&condition, &mutex, time_us), ETIMEDOUT);
		pthread_mutex_unlock(&mutex);
	}

	/** What the simulator does in a step */
	void step(uint64_t time_us)
	{
		turns.enter();
		turns.set_time(time_us);
		turns.wait_for_others();
		turns.leave();
	}

	LockstepTurns turns{};

private:
	static void *run(void *function)
	{
		(*static_cast<std::function<void()> *>(function))();
		return nullptr;
	}

	std::list<std::function<void()>> _functions;
	std::vector<pthread_t> _threads;
};

} // namespace

TEST(LockstepTurnsInstance, NeedsAProgramThatStepsPx4)
{
	// GIVEN: a px4 with the variable for repeated flights, and nobody who steps it
	setenv("PX4_SIM_REPEAT", "1", 1);
	setenv("PX4_SIM_PORT", "", 1);

	// WHEN: it asks for the scheduler
	testing::internal::CaptureStdout();
	const LockstepTurns *const none = LockstepTurns::instance();

	// THEN: there is none, and px4 says why
	EXPECT_EQ(none, nullptr);
	const std::string text = testing::internal::GetCapturedStdout();
	EXPECT_NE(text.find("no program steps PX4"), std::string::npos) << text;
}

TEST_F(LockstepTurnsTest, OneThreadRunsAtATime)
{
	// GIVEN: threads that wake up at the same time and take a while
	std::atomic<int> running{0};
	std::atomic<int> most{0};

	for (int i = 0; i < 8; i++) {
		start([&]() {
			for (uint64_t time_us = 1000; time_us <= 10000; time_us += 1000) {
				sleep_until(time_us);
				most = std::max(most.load(), ++running);
				std::this_thread::sleep_for(100us);
				running--;
			}
		});
	}

	// WHEN: time goes on
	for (uint64_t time_us = 1000; time_us <= 10000; time_us += 1000) {
		step(time_us);

		// THEN: each step ends when all of them are done, and never two of them have run at once
		EXPECT_EQ(running, 0);
	}

	EXPECT_EQ(most, 1);
}

TEST_F(LockstepTurnsTest, EarliestDeadlineRunsFirst)
{
	// GIVEN: threads that wait for different times, two of them for the same one
	std::string order;
	start([&]() { sleep_until(3000); order += 'c'; });
	start([&]() { sleep_until(1000); order += 'a'; });
	start([&]() { sleep_until(4000); order += 'd'; });
	start([&]() { sleep_until(3000); order += 'C'; });
	start([&]() { sleep_until(2000); order += 'b'; });

	// WHEN: a step passes some of them
	step(3000);

	// THEN: they have run in the order of the times, and for the same time in the order in which they have waited
	EXPECT_EQ(order, "abcC");
	step(4000);
	EXPECT_EQ(order, "abcCd");
}

TEST_F(LockstepTurnsTest, StepEndsAfterEverythingThatFollowsFromIt)
{
	// GIVEN: a chain of threads, each of which wakes the next one
	Semaphore first{turns};
	Semaphore second{turns};
	std::string order;
	start([&]() { second.wait(); order += 'c'; });
	start([&]() { first.wait(); order += 'b'; std::this_thread::sleep_for(10ms); second.post(); });
	start([&]() { sleep_until(1000); order += 'a'; first.post(); std::this_thread::sleep_for(10ms); });

	// WHEN: the step wakes the first one
	step(1000);

	// THEN: the last one is done as well
	EXPECT_EQ(order, "abc");
}

TEST_F(LockstepTurnsTest, PostWakesWhoHasWaitedLongest)
{
	// GIVEN: three threads that wait for the same semaphore
	Semaphore semaphore{turns};
	std::string order;
	start([&]() { semaphore.wait(); order += 'b'; });
	start([&]() { semaphore.wait(); order += 'c'; });
	start([&]() { semaphore.wait(); order += 'd'; });

	// WHEN: a thread starts, and then there is a post
	turns.enter();
	start([&]() { order += 'a'; });
	semaphore.post();
	turns.leave();
	step(1000);

	// THEN: one of them wakes up, and runs behind the new one, which has been ready before
	EXPECT_EQ(order, "ab");

	// WHEN: there are two posts in one turn
	start([&]() { semaphore.post(); semaphore.post(); });
	step(2000);

	// THEN: the others run in the order in which they have waited
	EXPECT_EQ(order, "abcd");
}

TEST_F(LockstepTurnsTest, NoPostIsLost)
{
	// GIVEN: two threads that wait for each other all the time, and one that waits for this one, which takes no part
	static constexpr int ROUNDS = 5000;
	Semaphore ping{turns};
	Semaphore pong{turns};
	Semaphore outside{turns};
	int done = 0;
	std::atomic<int> answers{0};
	start([&]() { for (int i = 0; i < ROUNDS; i++) { ping.wait(); pong.post(); } });
	start([&]() { for (int i = 0; i < ROUNDS; i++) { ping.post(); pong.wait(); done++; } });
	start([&]() { for (int i = 0; i < ROUNDS; i++) { outside.wait(); answers++; } });

	// GIVEN: a scheduler so busy that everybody has to queue for it in the middle of what they do
	std::atomic<bool> is_over{false};
	std::thread busy([&]() {
		pthread_cond_t nobody = PTHREAD_COND_INITIALIZER;

		while (!is_over) { turns.signal(&nobody); }
	});

	// WHEN: this one posts, each time when the other one is just about to wait
	for (int i = 1; i <= ROUNDS; i++) {
		outside.post();

		// THEN: every post wakes it, although there is no step
		while (answers < i) { std::this_thread::yield(); }
	}

	is_over = true;
	busy.join();
	step(1000);
	EXPECT_EQ(done, ROUNDS);
}

TEST_F(LockstepTurnsTest, WaitEndsWithAPostOrWithTime)
{
	// GIVEN: a thread that waits for a semaphore until a time
	Semaphore semaphore{turns};
	std::vector<int> results;
	start([&]() {
		results.push_back(semaphore.wait(2000));
		results.push_back(semaphore.wait(2000));
		results.push_back(semaphore.wait(2000)); // over already
	});

	// WHEN: there is a post first, and then the time comes
	step(1000);
	EXPECT_TRUE(results.empty());
	start([&]() { semaphore.post(); });
	step(1500);
	EXPECT_EQ(results, (std::vector<int> {0}));
	step(2000);

	// THEN: the thread knows which of the two it was
	EXPECT_EQ(results, (std::vector<int> {0, ETIMEDOUT, ETIMEDOUT}));
}

TEST_F(LockstepTurnsTest, ThreadThatEndsGivesItsTurnAway)
{
	// GIVEN: threads in every state in which a thread can end
	Semaphore semaphore{turns};
	std::string order;
	start([&]() { sleep_until(1000); order += 'a'; });
	start([&]() { sleep_until(1000); order += 'b'; pthread_exit(nullptr); });
	const pthread_t waiting = start([&]() { semaphore.wait(); order += '!'; });
	start([&]() { semaphore.wait(); order += 'e'; });
	const pthread_t ready = start([&]() { sleep_until(1000); order += '!'; });
	start([&]() { sleep_until(1000); order += 'c'; });
	start([&]() { sleep_until(2000); order += 'd'; });

	turns.enter();
	const pthread_t last = start([&]() { turns.wait_for_others(); order += '!'; });
	turns.wait_for_others();

	// WHEN: three of them are cancelled, and the others end by themselves
	turns.set_time(1000);
	pthread_cancel(waiting);
	pthread_cancel(ready);
	pthread_cancel(last);
	std::this_thread::sleep_for(100ms);
	turns.wait_for_others();
	turns.leave();

	// THEN: everybody else goes on
	EXPECT_EQ(order, "abc");
	step(2000);
	EXPECT_EQ(order, "abcd");
	start([&]() { semaphore.post(); });
	step(3000);
	EXPECT_EQ(order, "abcde");
}

TEST_F(LockstepTurnsTest, CancelledThreadStillCreatesAnother)
{
	// GIVEN: a client of px4 that has gone, so that the thread of its command ends as soon as it can
	std::string order;
	turns.enter();
	start([&]() {
		pthread_cancel(pthread_self());

		// WHEN: the command starts a module
		start([&]() { order += 'b'; });
		order += 'a';
		pthread_testcancel();
		order += '!';
	});
	turns.leave();
	step(1000);

	// THEN: the module runs, and the command has ended behind it
	EXPECT_EQ(order, "ab");
}

TEST_F(LockstepTurnsTest, StepDoesNotWaitForAThreadThatHasLeft)
{
	// GIVEN: a thread that waits for something outside of PX4, in two nested pairs
	std::atomic<bool> answer{false};
	std::atomic<bool> is_back{false};
	std::string order;
	start([&]() {
		turns.leave();
		turns.leave();

		while (!answer) { std::this_thread::sleep_for(1ms); }

		turns.enter(); // still outside
		turns.enter();
		order += 'b';
		is_back = true;
		sleep_until(3000);
		order += 'd';
	});
	start([&]() { sleep_until(1000); order += 'a'; sleep_until(2000); order += 'c'; });

	// WHEN: steps are made
	step(1000);
	EXPECT_EQ(order, "a");

	// THEN: the thread is back when it has its answer, and takes part as before
	answer = true;

	while (!is_back) { std::this_thread::sleep_for(1ms); }

	step(2000);
	step(3000);
	EXPECT_EQ(order, "abcd");
}

TEST_F(LockstepTurnsTest, ThreadFromOutsideEntersWhenAllOthersWait)
{
	// GIVEN: a thread that is busy, and one that waits for it
	Semaphore semaphore{turns};
	std::string order;
	std::atomic<bool> busy{false};
	start([&]() { semaphore.wait(); order += 'b'; });
	start([&]() { busy = true; std::this_thread::sleep_for(50ms); order += 'a'; semaphore.post(); });

	while (!busy) { std::this_thread::sleep_for(1ms); }

	// WHEN: a thread that PX4 has not created enters, in two nested pairs, and starts another one
	turns.enter();
	start([&]() { order += 'd'; });
	turns.enter();
	order += 'c';
	turns.leave();
	order += 'C';
	turns.leave();
	turns.enter();
	turns.leave();

	// THEN: it has the turn between the outer ones, and nobody else
	EXPECT_EQ(order, "abcCd");
}

TEST_F(LockstepTurnsTest, ThreadFromOutsideNeedsNoTurn)
{
	// GIVEN: a thread that takes no part and waits for one of PX4
	Semaphore semaphore{turns};
	std::atomic<bool> goes_on{false};
	std::thread outside{[&]() { semaphore.wait(); goes_on = true; }};
	std::this_thread::sleep_for(20ms);

	// WHEN: that one posts, and keeps its turn
	start([&]() { semaphore.post(); while (!goes_on) { std::this_thread::sleep_for(1ms); } });

	// THEN: the thread from outside goes on beside it
	outside.join();

	// GIVEN: a thread of PX4 that sleeps
	std::atomic<bool> is_awake{false};
	start([&]() { sleep_until(1000); is_awake = true; });
	turns.wait_for_others();

	// WHEN: time goes on without a step, as it does while px4 ends
	turns.set_time(1000);

	// THEN: it wakes up
	while (!is_awake) { std::this_thread::sleep_for(1ms); }
}

TEST_F(LockstepTurnsTest, SleepInTheBootEndsWithTheNextCommand)
{
	// GIVEN: a thread of PX4 that polls while no step has come
	int polls = 0;
	std::atomic<bool> stop{false};
	start([&]() { while (!stop) { polls++; sleep_until(LockstepTurns::FIRST_STEP); } });
	turns.enter();
	EXPECT_EQ(polls, 1);
	turns.leave();

	// WHEN: the startup script goes from command to command
	for (int command = 2; command < 10; command++) {
		turns.enter();

		// THEN: the thread has run once for each of them
		EXPECT_EQ(polls, command);
		turns.leave();
	}

	stop = true;
	step(1000);
}

TEST_F(LockstepTurnsTest, ThreadThatKeepsItsTurnIsNamed)
{
	// GIVEN: a thread that waits for something outside of PX4 and has not left
	Semaphore semaphore{turns};
	std::atomic<bool> answer{false};
	std::atomic<bool> waits{false};
	start([&]() { semaphore.wait(); });
	start([&]() {
#ifdef __APPLE__
		pthread_setname_np("forgetful");
#else
		pthread_setname_np(pthread_self(), "forgetful");
#endif
		waits = true;

		while (!answer) { std::this_thread::sleep_for(1ms); }

		semaphore.post();
	});

	while (!waits) { std::this_thread::sleep_for(1ms); }

	// WHEN: seconds pass
	testing::internal::CaptureStdout();

	for (int second = 0; second <= 4; second++) { turns.watch(); }

	const std::string after_4_seconds = testing::internal::GetCapturedStdout();
	testing::internal::CaptureStdout();
	turns.watch();
	const std::string after_5_seconds = testing::internal::GetCapturedStdout();

	// THEN: it is named after five of them
	EXPECT_EQ(after_4_seconds, "");
	EXPECT_NE(after_5_seconds.find("forgetful has kept its turn for 5 s"), std::string::npos) << after_5_seconds;

	// WHEN: it goes on, and so do the others
	answer = true;
	step(1000);
	testing::internal::CaptureStdout();

	for (int second = 0; second <= 10; second++) { turns.watch(); }

	// THEN: a px4 in which everybody waits is fine
	EXPECT_EQ(testing::internal::GetCapturedStdout(), "");

	// WHEN: a command does not end
	turns.enter();
	testing::internal::CaptureStdout();

	for (int second = 0; second <= 5; second++) { turns.watch(); }

	const std::string command = testing::internal::GetCapturedStdout();
	turns.leave();

	// THEN: it is said as well
	EXPECT_NE(command.find("a command has kept its turn for 5 s"), std::string::npos) << command;
}
