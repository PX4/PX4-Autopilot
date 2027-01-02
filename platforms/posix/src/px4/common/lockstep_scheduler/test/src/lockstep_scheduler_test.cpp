#include <lockstep_scheduler/lockstep_scheduler.h>
#include <lockstep_scheduler/lockstep_turns.h>
#include <gtest/gtest.h>
#include <thread>
#include <atomic>
#include <random>
#include <iostream>
#include <chrono>
#include <cstdlib>

constexpr uint64_t some_time_us = 12345678;

void test_absolute_time()
{
	LockstepScheduler ls;
	ls.set_absolute_time(some_time_us);
	EXPECT_EQ(ls.get_absolute_time(),  some_time_us);
}

void test_condition_timing_out()
{
	// Create locked condition.
	pthread_cond_t cond;
	pthread_cond_init(&cond, NULL);

	// And a lock which needs to be locked
	pthread_mutex_t lock;
	pthread_mutex_init(&lock, NULL);

	LockstepScheduler ls;
	ls.set_absolute_time(some_time_us);

	std::atomic<bool> should_have_timed_out{false};

	// The thread that calls cond_timedwait must also lock the mutex,
	// otherwise set_absolute_time() would re-lock the main thread's
	// own mutex in its broadcast phase, causing a deadlock.
	std::thread thread([&ls, &cond, &lock, &should_have_timed_out]() {
		pthread_mutex_lock(&lock);
		EXPECT_EQ(ls.cond_timedwait(&cond, &lock, some_time_us + 1000), ETIMEDOUT);
		EXPECT_TRUE(should_have_timed_out);
		// It should be re-locked afterwards, so we should be able to unlock it.
		EXPECT_EQ(pthread_mutex_unlock(&lock), 0);
	});

	ls.set_absolute_time(some_time_us + 500);
	should_have_timed_out = true;
	ls.set_absolute_time(some_time_us + 1500);

	thread.join();

	pthread_mutex_destroy(&lock);
	pthread_cond_destroy(&cond);

}

void test_locked_semaphore_getting_unlocked()
{
	// Create locked condition.
	pthread_cond_t cond;
	pthread_cond_init(&cond, NULL);

	// And a lock which needs to be locked
	pthread_mutex_t lock;
	pthread_mutex_init(&lock, NULL);

	LockstepScheduler ls;
	ls.set_absolute_time(some_time_us);

	std::atomic<bool> thread_locked{false};

	// The thread locks the mutex itself (POSIX requires the calling thread
	// to own the mutex passed to pthread_cond_wait).
	std::thread thread([&ls, &cond, &lock, &thread_locked]() {
		pthread_mutex_lock(&lock);
		thread_locked = true;
		ls.set_absolute_time(some_time_us + 500);
		EXPECT_EQ(ls.cond_timedwait(&cond, &lock, some_time_us + 1000), 0);
		// It should be re-locked afterwards, so we should be able to unlock it.
		EXPECT_EQ(pthread_mutex_unlock(&lock), 0);
	});

	// Wait until thread has locked the mutex. Our pthread_mutex_lock below
	// will then block until cond_timedwait releases it via pthread_cond_wait.
	while (!thread_locked) {
		std::this_thread::yield();
	}

	pthread_mutex_lock(&lock);
	pthread_cond_broadcast(&cond);
	pthread_mutex_unlock(&lock);

	thread.join();

	pthread_mutex_destroy(&lock);
	pthread_cond_destroy(&cond);
}

class TestCase
{
public:
	TestCase(unsigned timeout, unsigned unlocked_after, LockstepScheduler &ls) :
		_timeout(timeout + some_time_us),
		_unlocked_after(unlocked_after + some_time_us),
		_ls(ls)
	{
		pthread_mutex_init(&_lock, NULL);
		pthread_cond_init(&_cond, NULL);
	}

	~TestCase()
	{
		EXPECT_TRUE(_is_done);
		pthread_mutex_destroy(&_lock);
		pthread_cond_destroy(&_cond);
	}

	void run()
	{
		_thread = std::make_shared<std::thread>([this]() {
			pthread_mutex_lock(&_lock);
			_thread_ready = true;
			_result = _ls.cond_timedwait(&_cond, &_lock, _timeout);
			pthread_mutex_unlock(&_lock);
		});
	}

	void wait_until_ready()
	{
		// Block until the worker thread has locked its mutex and is about to wait
		// on the condition. Otherwise advancing virtual time could pass this case's
		// timeout before the thread even starts, so check() (which early-returns on
		// !_thread_ready) would never complete it and its thread would be left
		// joinable at destruction.
		while (!_thread_ready) {
			std::this_thread::yield();
		}
	}

	void check()
	{
		if (_is_done || !_thread_ready) {
			return;
		}

		uint64_t time_us = _ls.get_absolute_time();

		const bool unlock_reached = (time_us >= _unlocked_after);
		const bool unlock_is_before_timeout = (_unlocked_after <= _timeout);
		const bool timeout_reached = (time_us >= _timeout);

		if (unlock_reached && unlock_is_before_timeout && !(timeout_reached)) {
			pthread_mutex_lock(&_lock);
			pthread_cond_broadcast(&_cond);
			pthread_mutex_unlock(&_lock);
			_is_done = true;
			// We can be sure that this triggers.
			_thread->join();
			EXPECT_EQ(_result, 0);
		}

		else if (timeout_reached) {
			_is_done = true;
			_thread->join();
			EXPECT_EQ(_result, ETIMEDOUT);
		}
	}
private:
	static constexpr int INITIAL_RESULT = 42;

	unsigned _timeout;
	unsigned _unlocked_after;
	pthread_cond_t _cond;
	pthread_mutex_t _lock;
	LockstepScheduler &_ls;
	std::atomic<bool> _is_done{false};
	std::atomic<bool> _thread_ready{false};
	std::atomic<int> _result {INITIAL_RESULT};
	std::shared_ptr<std::thread> _thread{};
};

int random_number(int min, int max)
{
	// We want predictable test results, so we always
	// start with the seed 0.
	static int iteration = 0;

	std::seed_seq seed{iteration++};
	std::default_random_engine engine{seed};
	std::uniform_int_distribution<> distribution(min, max);

	const int random_number = distribution(engine);
	return random_number;
}

void test_multiple_semaphores_waiting()
{

	LockstepScheduler ls;
	ls.set_absolute_time(some_time_us);

	// Use different timeouts in random order.
	std::vector<std::shared_ptr<TestCase>> test_cases{};

	test_cases.push_back(
		std::make_shared<TestCase>(
			11111, 11111, ls));

	test_cases.push_back(
		std::make_shared<TestCase>(
			20000, 20000, ls));

	test_cases.push_back(
		std::make_shared<TestCase>(
			0, 20000, ls));

	test_cases.push_back(
		std::make_shared<TestCase>(
			20000, 10000, ls));

	test_cases.push_back(
		std::make_shared<TestCase>(
			0, 0, ls));

	const int num_additional_threads = random_number(1, 20);

	for (int i = 0; i < num_additional_threads; ++i) {
		const unsigned timeout = random_number(1, 20000);
		const unsigned unlocked_after = random_number(1, 20000);
		test_cases.push_back(
			std::make_shared<TestCase>(
				timeout, unlocked_after, ls));
	}

	for (auto &test_case : test_cases) {
		test_case->run();
	}

	// Make sure every thread has started and is waiting before we advance virtual
	// time, so the loop below can't skip past a case's timeout before it registers.
	for (auto &test_case : test_cases) {
		test_case->wait_until_ready();
	}

	const int min_step_size = 1;
	const int max_step_size = 100;

	// We need to go until the max plus max step size to make sure we trigger
	// all timeouts or semaphores.
	for (unsigned time_us = 1;
	     time_us <= (20000 + max_step_size);
	     time_us += random_number(min_step_size, max_step_size)) {

		ls.set_absolute_time(some_time_us + time_us);

		for (auto &test_case : test_cases) {
			test_case->check();
		}
	}

	test_cases.clear();
}

#define WAIT_FOR(condition_) \
	while (!(condition_)) { \
		std::this_thread::yield(); \
	}

void test_usleep()
{
	LockstepScheduler ls;
	ls.set_absolute_time(some_time_us);

	enum class Step {
		Init,
		ThreadStarted,
		BeforeUsleep,
		UsleepNotTriggeredYet,
		UsleepTriggered
	};

	std::atomic<Step> step{Step::Init};

	std::thread thread([&step, &ls]() {
		step = Step::ThreadStarted;

		WAIT_FOR(step == Step::BeforeUsleep);

		step = Step::UsleepNotTriggeredYet;
		ls.set_absolute_time(some_time_us + 500);

		step = Step::UsleepTriggered;
		ls.set_absolute_time(some_time_us + 1500);
	});

	WAIT_FOR(step == Step::ThreadStarted);

	step = Step::BeforeUsleep;

	EXPECT_EQ(ls.usleep_until(some_time_us + 1000), 0);
	EXPECT_EQ(step, Step::UsleepTriggered);
	thread.join();
}

TEST(LockstepSchedulerTurns, AreOffByDefault) // the first test, because px4 looks at the variable only once
{
	// GIVEN: a px4 that a program steps, without PX4_SIM_REPEAT
	setenv("PX4_SIM_PORT", "1", 1);

	// WHEN: its threads wait and wake each other
	// THEN: nobody gives them turns
	EXPECT_EQ(LockstepTurns::instance(), nullptr);
}

TEST(LockstepScheduler, All)
{
	for (unsigned iteration = 1; iteration <= 100; ++iteration) {
		//std::cout << "Test iteration: " << iteration << "\n";
		test_absolute_time();
		test_condition_timing_out();
		test_locked_semaphore_getting_unlocked();
		test_usleep();
		test_multiple_semaphores_waiting();
	}
}

// Threads that have waited have to be able to end while the time stands still
class LockstepSchedulerThreadEnd : public ::testing::Test
{
public:
	void SetUp() override
	{
		_ls.set_absolute_time(some_time_us);

		// GIVEN: a thread that waits with a timeout
		_thread = std::thread([this]() {
			pthread_mutex_lock(&_lock);
			_thread_locked = true;
			_ls.cond_timedwait(&_cond, &_lock, some_time_us + 1000);
			pthread_mutex_unlock(&_lock);
		});

		WAIT_FOR(_thread_locked);
		pthread_mutex_lock(&_lock); // the thread holds it until it waits
		pthread_mutex_unlock(&_lock);
	}

	bool thread_ends()
	{
		std::atomic<bool> ended{false};
		std::thread joiner([&]() {
			_thread.join();
			ended = true;
		});

		for (int i = 0; i < 2000 && !ended; ++i) {
			std::this_thread::sleep_for(std::chrono::milliseconds(1));
		}

		const bool ret = ended;
		_ls.set_absolute_time(some_time_us + 2000); // lets the thread go if it could not end
		joiner.join();
		return ret;
	}

	LockstepScheduler _ls;
	std::thread _thread;
	std::atomic<bool> _thread_locked{false};
	pthread_cond_t _cond = PTHREAD_COND_INITIALIZER;
	pthread_mutex_t _lock = PTHREAD_MUTEX_INITIALIZER;
};

TEST_F(LockstepSchedulerThreadEnd, AfterTimeout)
{
	// WHEN: the time reaches the timeout and then stands still
	_ls.set_absolute_time(some_time_us + 1000);

	// THEN: the thread can end
	EXPECT_TRUE(thread_ends());
}

TEST_F(LockstepSchedulerThreadEnd, AfterCancellation)
{
	// WHEN: the thread is cancelled while it waits
	pthread_cancel(_thread.native_handle());

	// THEN: the thread can end, and nobody has to wait for its mutex
	EXPECT_TRUE(thread_ends());
	EXPECT_EQ(pthread_mutex_trylock(&_lock), 0);
	pthread_mutex_unlock(&_lock);
}

TEST(LockstepSchedulerBoot, StartsWithTheFirstTimeOfTheSimulation)
{
	// GIVEN: a clock that nobody has set yet
	LockstepScheduler ls;
	EXPECT_EQ(ls.get_absolute_time(), 0u);
	EXPECT_FALSE(ls.has_boot_time());
	EXPECT_FALSE(ls.has_started());

	// WHEN: the simulation says that the time is 0
	ls.set_absolute_time(0);

	// THEN: it has not started
	EXPECT_FALSE(ls.has_started());

	// WHEN: it goes on
	ls.set_absolute_time(some_time_us);

	// THEN: it has started
	EXPECT_TRUE(ls.has_started());
}

TEST(LockstepSchedulerBoot, StandsAtTheBootTime)
{
	// GIVEN: a clock with a boot time that can be told from "never"
	LockstepScheduler ls;
	ls.set_boot_time(1);
	EXPECT_TRUE(ls.has_boot_time());
	EXPECT_EQ(ls.get_absolute_time(), 1u);
	EXPECT_FALSE(ls.has_started());

	// WHEN: the simulation makes its first step
	ls.set_absolute_time(4000);

	// THEN: the time is that of the step
	EXPECT_EQ(ls.get_absolute_time(), 4000u);
	EXPECT_TRUE(ls.has_started());
}

TEST(LockstepSchedulerSleep, StepEndsWhenTheThreadSleepsAgain)
{
	// GIVEN: a thread whose work belongs to the step that wakes it up
	static constexpr int steps = 1000;
	LockstepScheduler ls;
	ls.set_absolute_time(some_time_us);
	int component = ls.components().register_component(); // until the thread sleeps for the first time
	std::atomic<int> done{0};
	std::thread thread([&]() {
		for (int step = 1; step <= steps; ++step) {
			EXPECT_EQ(ls.usleep_until(some_time_us + step * 1000, &component), 0);
			std::this_thread::yield();
			done = step;
		}

		ls.components().unregister_component(component);
	});
	ls.components().wait_for_components();

	for (int step = 1; step <= steps; ++step) {
		// WHEN: the simulator sets the time and waits
		ls.set_absolute_time(some_time_us + step * 1000);
		ls.components().wait_for_components();

		// THEN: the thread has done its work
		ASSERT_EQ(done, step);
	}

	thread.join();
}

TEST(LockstepSchedulerSleep, KeepsItsComponentIfTheTimeHasPassed)
{
	// GIVEN: a thread that belongs to a step
	LockstepScheduler ls;
	ls.set_absolute_time(some_time_us);
	int component = ls.components().register_component();
	const int registered = component;

	// WHEN: it wants to sleep until now
	EXPECT_EQ(ls.usleep_until(some_time_us, &component), 0);

	// THEN: it goes on, and the step still waits for it
	EXPECT_EQ(component, registered);
	ls.components().unregister_component(component);
	ls.components().wait_for_components();
}
