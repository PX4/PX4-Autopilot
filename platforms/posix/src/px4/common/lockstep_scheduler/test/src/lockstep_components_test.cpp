#include <lockstep_scheduler/lockstep_components.h>
#include <gtest/gtest.h>
#include <atomic>
#include <chrono>
#include <thread>

using namespace std::chrono_literals;

namespace
{

class Waiter
{
public:
	explicit Waiter(LockstepComponents &components)
		: _thread([this, &components]() { components.wait_for_components(); _returned = true; })
	{}

	~Waiter() { _thread.join(); }

	bool returned_within(std::chrono::milliseconds timeout)
	{
		const auto deadline = std::chrono::steady_clock::now() + timeout;

		while (!_returned && std::chrono::steady_clock::now() < deadline) {
			std::this_thread::sleep_for(1ms);
		}

		return _returned;
	}

private:
	std::atomic<bool> _returned{false};
	std::thread _thread;
};

} // namespace

TEST(LockstepComponents, EarlierReleaseDoesNotPassABusyComponent)
{
	LockstepComponents components;

	// GIVEN: a work queue that picked up and finished work while nothing was waiting, as before the simulator
	// engages lockstep, and that has just picked up new work
	for (int i = 0; i < 10; ++i) {
		components.unregister_component(components.register_component());
	}

	const int busy = components.register_component();

	// WHEN: the simulator waits
	Waiter waiter(components);

	// THEN: it waits until the new work is done
	EXPECT_FALSE(waiter.returned_within(100ms));
	components.unregister_component(busy);
	EXPECT_TRUE(waiter.returned_within(5s));
}

TEST(LockstepComponents, WorkHandedOverIsWaitedFor)
{
	LockstepComponents components;

	// GIVEN: the simulator waits for a publisher
	const int publisher = components.register_component();
	Waiter waiter(components);

	// WHEN: the publisher registers a component on behalf of a subscriber, and is done itself
	const int subscriber = components.register_component();
	components.unregister_component(publisher);

	// THEN: the simulator waits until the subscriber is done as well
	EXPECT_FALSE(waiter.returned_within(100ms));
	components.unregister_component(subscriber);
	EXPECT_TRUE(waiter.returned_within(5s));
}
