/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file uORBDeviceMasterTest.cpp
 *
 * Modules that subscribe to a topic in the moment in which another thread creates it
 */

#include <gtest/gtest.h>

#include <px4_platform_common/posix.h>
#include <uORB/SubscriptionCallback.hpp>
#include <uORB/topics/uORBTopics.hpp>
#include <uORB/uORB.h>
#include <uORB/uORBUtils.hpp>

#include <chrono>
#include <thread>
#include <unistd.h>

namespace uORB
{
namespace test
{

/**
 * Let another thread create each topic, and call subscribe() as soon as the path is there. This is for a process of its own: it can create
 * each topic only once, and a thread that hangs ends with it. The exit code is 0 if subscribe() returns true for each topic.
 */
[[noreturn]] static void create_topics(bool (*subscribe)(const orb_metadata *topic))
{
#ifdef _WIN32
	// Windows has no alarm(). Give each child a minute to finish all its topics.
	std::thread([]() { std::this_thread::sleep_for(std::chrono::seconds{60}); _exit(1); }).detach();
#endif
	bool is_good = uorb_start() == 0;

	for (size_t i = 0; i < orb_topics_count(); i++) {
#ifndef _WIN32
		alarm(30); // for each topic, because a build with sanitizers can need longer for all of them
#endif
		const orb_metadata *const topic = orb_get_topics()[i];
		char path[orb_maxpath];
		is_good = uORB::Utils::node_mkpath(path, topic) == PX4_OK && is_good;
		std::thread publisher{[topic]() { orb_advertise(topic, nullptr); }};

		while (px4_access(path, F_OK) != 0) { std::this_thread::yield(); }

		is_good = subscribe(topic) && is_good;
		publisher.join();
	}

	_exit(is_good ? 0 : 1);
}

/** The critical moment is about a microsecond long. One process in three meets it, for one of its topics */
static constexpr int PROCESSES = 10;

class Callback : public uORB::SubscriptionCallback
{
public:
	using SubscriptionCallback::SubscriptionCallback;

	~Callback() override { unregisterCallback(); }

	void call(unsigned generation) override {}
};

TEST(uORBDeviceMasterTest, RegisterACallbackWhileAnotherThreadCreatesTheTopic)
{
	for (int i = 0; i < PROCESSES; i++) {
		// WHEN: a module registers a callback for each topic while another thread creates it
		// THEN: it gets all of them. Without its callback a module runs at a fixed rate, or not at all
		ASSERT_EXIT(create_topics([](const orb_metadata * topic) { return Callback{topic}.registerCallback(); }), ::testing::ExitedWithCode(0), "");
	}
}

TEST(uORBDeviceMasterTest, PollATopicWhileAnotherThreadCreatesIt)
{
	const auto poll = [](const orb_metadata * topic) {
		px4_pollfd_struct_t file{};
		file.fd = orb_subscribe(topic);
		file.events = POLLIN;
		return px4_poll(&file, 1, 0) == 0 && orb_unsubscribe(file.fd) == 0;
	};

	for (int i = 0; i < PROCESSES; i++) {
		// WHEN: a module subscribes to each topic while another thread creates it, and polls it
		// THEN: px4_poll() returns
		ASSERT_EXIT(create_topics(poll), ::testing::ExitedWithCode(0), "");
	}
}

} // namespace test
} // namespace uORB
