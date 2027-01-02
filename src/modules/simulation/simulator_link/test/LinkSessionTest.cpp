/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file LinkSessionTest.cpp
 *
 * Every turn that a program can send, and what PX4 answers. All tests share the clock and the topics of one process, so each one
 * goes on from the time that it finds.
 */

#include "LinkSession.hpp"
#include "LinkTest.hpp"

#include <lib/parameters/param.h>
#include <px4_platform_common/px4_work_queue/ScheduledWorkItem.hpp>
#include <px4_platform_common/px4_work_queue/WorkQueueManager.hpp>
#include <px4_platform_common/time.h>
#include <uORB/Publication.hpp>
#include <uORB/SubscriptionCallback.hpp>
#include <uORB/topics/actuator_outputs.h>
#include <uORB/topics/cellular_status.h>
#include <uORB/topics/esc_status.h>
#include <uORB/topics/estimator_fusion_control.h>
#include <uORB/topics/failure_injection.h>
#include <uORB/topics/orb_test.h>
#include <uORB/topics/orb_test_medium.h>
#include <uORB/topics/sensor_accel.h>
#include <uORB/topics/sensor_accel_fifo.h>
#include <uORB/topics/sensor_gnss.h>
#include <uORB/topics/sensor_gyro.h>
#include <uORB/topics/sensor_gyro_fifo.h>
#include <uORB/topics/vehicle_attitude.h>
#include <uORB/topics/vehicle_odometry.h>

#include <atomic>
#include <functional>
#include <memory>
#include <thread>

using namespace simulator_link;
using ::testing::Test;

class LinkSessionTest : public Test
{
protected:
	LinkSessionTest()
	{
		LinkSession::set_booted();
		param_control_autosave(false);
		param_reset_all();
		set_function(1, 101);
		restart();
	}

	/** Another program, or the same one once more */
	void restart()
	{
		_session = std::make_unique<LinkSession>();
		_sequence = 0;
	}

	/** The function of a simulated output: 101 is motor 1, 0 is none. Counts for the next session */
	static void set_function(int output, int32_t function)
	{
		param_set_no_notification(param_find(("PWM_MAIN_FUNC" + std::to_string(output)).c_str()), &function);
	}

	/** Send a turn that has the right number */
	Answer say(Turn turn = {}, uint64_t time = 0)
	{
		const Bytes &bytes = turn.end(++_sequence, time);
		return Answer{_session->answer(bytes.data(), bytes.size())};
	}

	/** The number of the topic that this turn has opened */
	uint16_t open(Access access, const std::string &topic, uint8_t instance = 0)
	{
		const Answer answer = say(Turn{}.want(access, topic, instance));
		EXPECT_TRUE(answer.is_ok);
		EXPECT_EQ(answer.topics.size(), 1u);
		return answer.topics.empty() ? 0 : answer.topics.begin()->first;
	}

	static uint64_t next() { return hrt_absolute_time() + 4000; }

	std::unique_ptr<LinkSession> _session{};
	uint32_t _sequence{0};
};

/** Without the padding at the end, as it goes over the link */
static size_t size_of(const orb_metadata *topic) { return topic->o_size_no_padding; }

TEST(LinkSessionInTheBootTest, TheModulesWaitForTheTopicsOfTheProgram)
{
	// GIVEN: a program that has not said anything yet. This has to be the first test
	LinkSession session;
	EXPECT_FALSE(LinkSession::has_topics_of_program());
	EXPECT_FALSE(LinkSession::is_booted());

	// WHEN: its first turn is a step already
	const uint64_t now = hrt_absolute_time();
	const Bytes step = Turn{}.want(Access::Write, "orb_test").end(1, now + 4000);
	const Answer answer{session.answer(step.data(), step.size())};

	// THEN: PX4 refuses it, or else the startup script would wait for the next step, and that one for the script
	EXPECT_FALSE(answer.is_ok);
	ASSERT_EQ(answer.texts.size(), 1u);
	EXPECT_EQ(answer.texts[0], "the first turn is no step, because time stands still while PX4 boots");
	EXPECT_EQ(hrt_absolute_time(), now);

	// THEN: but the modules can start
	EXPECT_TRUE(LinkSession::has_topics_of_program());

	// WHEN: the startup script has ended
	LinkSession::set_booted();

	// THEN: the program can make steps
	EXPECT_TRUE(LinkSession::is_booted());
	const Bytes next_step = Turn{}.end(2, now + 4000);
	EXPECT_TRUE(Answer{session.answer(next_step.data(), next_step.size())}.is_ok);
	EXPECT_EQ(hrt_absolute_time(), now + 4000);
}

TEST_F(LinkSessionTest, GreetsWithTheVersions)
{
	// WHEN: a program connects
	const Answer greeting{_session->greet(), true};

	// THEN: it learns which PX4 this is, and which protocol it speaks
	EXPECT_TRUE(greeting.is_complete);
	EXPECT_TRUE(greeting.is_ok);
	EXPECT_EQ(greeting.infos.count("uint32_t ver_sw_release"), 1u);
	const uint32_t version = PROTOCOL_VERSION;
	EXPECT_EQ(greeting.infos.at("uint32_t link_version"), std::string(reinterpret_cast<const char *>(&version), sizeof(version)));
	bool has_version = false;

	for (const auto &info : greeting.infos) {
		has_version |= info.first == "char[" + std::to_string(info.second.size()) + "] ver_sw" && !info.second.empty();
	}

	EXPECT_TRUE(has_version);
}

TEST_F(LinkSessionTest, DescribesEveryTopic)
{
	// GIVEN: a program that wants all topics of PX4
	const size_t count = orb_topics_count();
	Turn turn;

	for (size_t i = 0; i < count; i++) {
		turn.want(Access::Read, orb_get_topics()[i]->o_name);
	}

	// WHEN: it asks for them
	const Answer answer = say(turn);

	// THEN: they come in this order, and the description of each has the size of the topic, up to the padding at its end
	EXPECT_TRUE(answer.is_complete);
	EXPECT_TRUE(answer.is_ok);
	EXPECT_TRUE(answer.texts.empty());
	ASSERT_EQ(answer.topics.size(), count);

	for (size_t i = 0; i < count; i++) {
		const orb_metadata *const topic = orb_get_topics()[i];
		EXPECT_EQ(answer.topics.at(i).name, topic->o_name);
		ASSERT_EQ(answer.formats.count(topic->o_name), 1u) << topic->o_name;
		const std::string &fields = answer.formats.at(topic->o_name);
		EXPECT_EQ(fields.compare(0, 19, "uint64_t timestamp;"), 0) << topic->o_name;
		EXPECT_EQ(size_in(fields, answer.formats), topic->o_size) << topic->o_name;

		// PX4 fills in a sample time that is 0, and relies on its place
		if (fields.find("timestamp_sample;") != std::string::npos) {
			EXPECT_EQ(fields.compare(0, 45, "uint64_t timestamp;uint64_t timestamp_sample;"), 0) << topic->o_name;
		}
	}
}

TEST_F(LinkSessionTest, DescribesATopicOnce)
{
	// GIVEN: a topic that the program knows
	EXPECT_EQ(say(Turn{}.want(Access::Read, "orb_test")).formats.count("orb_test"), 1u);

	// WHEN: it asks for the topic once more, for another purpose
	const Answer answer = say(Turn{}.want(Access::Write, "orb_test"));

	// THEN: it gets the next number and no second description
	EXPECT_TRUE(answer.formats.empty());
	ASSERT_EQ(answer.topics.size(), 1u);
	EXPECT_EQ(answer.topics.begin()->first, 1u);
}

TEST_F(LinkSessionTest, DescribesTheMessagesInsideOfATopic)
{
	// WHEN: a program asks for a topic that contains other messages, and for nothing else
	const Answer answer = say(Turn{}.want(Access::Read, "esc_status"));

	// THEN: it can read all of it
	EXPECT_EQ(answer.formats.count("esc_report"), 1u);
	EXPECT_EQ(size_in(answer.formats.at("esc_status"), answer.formats), sizeof(esc_status_s));
}

TEST_F(LinkSessionTest, NamesTheTopicThatItDoesNotHave)
{
	// WHEN: the program asks for a topic that this PX4 does not have, between two others
	const Answer answer = say(Turn{}.want(Access::Read, "orb_test").want(Access::Read, "sensor_gps").want(Access::Read, "orb_test_medium"));

	// THEN: it learns which one, and the others are open
	EXPECT_TRUE(answer.is_ok);
	ASSERT_EQ(answer.texts.size(), 1u);
	EXPECT_EQ(answer.texts[0], "no topic sensor_gps");
	ASSERT_EQ(answer.topics.size(), 2u);
	EXPECT_EQ(answer.topics.at(0).name, "orb_test");
	EXPECT_EQ(answer.topics.at(1).name, "orb_test_medium");
}

TEST_F(LinkSessionTest, NamesTheTopicWithoutAFreeInstance)
{
	// GIVEN: programs that write as many instances of two topics as there can be, a sensor and an ordinary one
	Turn turn;

	for (int i = 0; i < ORB_MULTI_MAX_INSTANCES; i++) {
		turn.want(Access::WriteInstance, "sensor_mag").want(Access::WriteInstance, "orb_multitest");
	}

	const Answer full = say(turn);
	EXPECT_TRUE(full.texts.empty());

	for (const auto &topic : full.topics) {
		EXPECT_EQ(topic.second.instance, topic.first / 2);
	}

	// WHEN: it asks for one more
	const Answer answer = say(Turn{}.want(Access::WriteInstance, "sensor_mag").want(Access::WriteInstance, "orb_multitest"));

	// THEN: it learns that there is none
	EXPECT_TRUE(answer.topics.empty());
	ASSERT_EQ(answer.texts.size(), 2u);
	EXPECT_EQ(answer.texts[0], "no instance left of sensor_mag");
	EXPECT_EQ(answer.texts[1], "no instance left of orb_multitest");
}

TEST_F(LinkSessionTest, RefusesToWaitForMotorsThatTheAirframeDoesNotHave)
{
	// GIVEN: an airframe for Gazebo, whose motors have parameters of their own
	set_function(1, 0);
	restart();
	setenv("PX4_SIM_MODEL", "gz_x500", 1);

	// WHEN: the program wants to read the motors
	const Answer answer = say(Turn{}.want(Access::Read, "orb_test").want(Access::Read, "actuator_outputs_sim"));

	// THEN: it learns why they would never move
	EXPECT_FALSE(answer.is_ok);
	ASSERT_EQ(answer.texts.size(), 1u);
	EXPECT_EQ(answer.texts[0],
		  "gz_x500: no simulated motors, PWM_MAIN_FUNC1 to 16 are 0. PX4_PARAM_PWM_MAIN_FUNC1=101 and so on gives it some");

	// WHEN: nobody knows the name of the airframe
	unsetenv("PX4_SIM_MODEL");

	// THEN: the sentence is still one
	EXPECT_EQ(say(Turn{}.want(Access::Read, "actuator_outputs_sim")).texts.at(0).compare(0, 15, "this airframe: "), 0);

	// WHEN: the program does not need them
	// THEN: any airframe will do
	EXPECT_TRUE(say(Turn{}.want(Access::Read, "vehicle_attitude")).is_ok);

	// WHEN: the last output has a function
	set_function(16, 101);
	restart();

	// THEN: the motors can be read
	EXPECT_TRUE(say(Turn{}.want(Access::Read, "actuator_outputs_sim")).is_ok);
}

TEST_F(LinkSessionTest, ReportsTheMotorsAsTheirEscs)
{
	// GIVEN: an airframe with a servo between its two motors, the first and the last output there is
	set_function(2, 201);
	set_function(16, 102);
	restart();
	uORB::Publication<actuator_outputs_s> outputs_pub{ORB_ID(actuator_outputs_sim)};
	uORB::Publication<failure_injection_s> failure_pub{ORB_ID(failure_injection)};
	uORB::Subscription esc_status_sub{ORB_ID(esc_status)};
	actuator_outputs_s outputs{};
	outputs.output[0] = .5f;
	outputs.output[1] = -1.f;
	outputs.output[15] = .25f;
	esc_status_s status{};

	// WHEN: PX4 drives them and the program makes a step
	outputs_pub.publish(outputs);
	const uint64_t time = next();
	EXPECT_TRUE(say({}, time).is_ok);

	// THEN: there are two ESCs, which say how fast the motors turn
	ASSERT_TRUE(esc_status_sub.update(&status));
	EXPECT_EQ(status.timestamp, time);
	EXPECT_EQ(status.esc_count, 2);
	EXPECT_EQ(status.esc_online_flags, 3);
	EXPECT_EQ(status.esc_armed_flags, 3);
	EXPECT_EQ(status.esc[0].actuator_function, 101);
	EXPECT_EQ(status.esc[0].timestamp, time);
	EXPECT_EQ(status.esc[0].esc_rpm, 3000);
	EXPECT_EQ(status.esc[1].actuator_function, 102);
	EXPECT_EQ(status.esc[1].esc_rpm, 1500);

	// WHEN: the first one fails
	failure_injection_s failure{};
	failure.count = 1;
	failure.unit[0] = failure_injection_s::FAILURE_UNIT_SYSTEM_ESC;
	failure.instance_mask[0] = 1;
	failure.failure_type[0] = failure_injection_s::FAILURE_TYPE_OFF;
	failure_pub.publish(failure);
	outputs_pub.publish(outputs);
	EXPECT_TRUE(say({}, next()).is_ok);

	// THEN: only the second one is there
	ASSERT_TRUE(esc_status_sub.update(&status));
	EXPECT_EQ(status.esc_online_flags, 2);
	failure_pub.publish({});

	// WHEN: PX4 has no new outputs
	EXPECT_TRUE(say({}, next()).is_ok);

	// THEN: there is no new report
	EXPECT_FALSE(esc_status_sub.updated());

	// WHEN: somebody else has published the ESCs before, as SIH does
	restart();
	outputs_pub.publish(outputs);
	EXPECT_TRUE(say({}, next()).is_ok);

	// THEN: the link leaves that to them
	EXPECT_FALSE(esc_status_sub.updated());
}

TEST_F(LinkSessionTest, GivesItsInstancesBack)
{
	uORB::Subscription first{ORB_ID(orb_test_medium_multi), 0};

	{
		// GIVEN: a program that writes an instance of a topic
		LinkSession session;
		const Bytes turn = Turn{}.want(Access::WriteInstance, "orb_test_medium_multi").end(1);
		EXPECT_EQ(Answer{session.answer(turn.data(), turn.size())}.topics.at(0).instance, 0);
		EXPECT_TRUE(first.advertised());
	}

	// WHEN: it is gone
	// THEN: nobody waits for more of it
	EXPECT_FALSE(first.advertised());
}

TEST_F(LinkSessionTest, AStepMovesTheTimeAndThenPublishesInTheGivenOrder)
{
	// GIVEN: a program that writes two topics
	const uint16_t medium = open(Access::Write, "orb_test_medium_queue"), small = open(Access::Write, "orb_test");
	uORB::Subscription medium_sub{ORB_ID(orb_test_medium_queue)}, small_sub{ORB_ID(orb_test)};
	orb_test_medium_s sample{};
	const size_t size = size_of(ORB_ID(orb_test_medium_queue));
	Turn turn;

	for (sample.val = 1; sample.val <= 3; sample.val++) {
		turn.data(medium, sample, size);
	}

	orb_test_s other{};
	other.timestamp = 77;
	other.val = 4;

	// WHEN: it makes a step
	const uint64_t time = next();
	const Answer answer = say(turn.data(small, other, size_of(ORB_ID(orb_test))), time);

	// THEN: the time is that of the step, and the samples are there, one after the other
	EXPECT_TRUE(answer.is_ok);
	EXPECT_EQ(answer.time, time);
	EXPECT_EQ(answer.sequence, _sequence);
	EXPECT_EQ(hrt_absolute_time(), time);

	for (int val = 1; val <= 3; val++) {
		ASSERT_TRUE(medium_sub.update(&sample));
		EXPECT_EQ(sample.val, val);
		EXPECT_EQ(sample.timestamp, time) << "0 stands for the time of the step";
	}

	ASSERT_TRUE(small_sub.update(&other));
	EXPECT_EQ(other.val, 4);
	EXPECT_EQ(other.timestamp, 77u) << "any other time stays";
}

/** Looks at the accelerometer when there is a new sample of the gyroscope, as PX4 does to integrate the IMU */
class Imu : public uORB::SubscriptionCallback
{
public:
	Imu() : SubscriptionCallback(ORB_ID(sensor_gyro)) { registerCallback(); }

	void call(unsigned) override
	{
		sensor_accel_s sample{};
		_accel_sub.copy(&sample);
		accel_x = sample.x;
	}

	float accel_x{0.f};

private:
	uORB::Subscription _accel_sub{ORB_ID(sensor_accel)};
};

TEST_F(LinkSessionTest, AStepPublishesTheGyroscopeLast)
{
	// GIVEN: a program that writes an IMU
	const uint16_t gyro = open(Access::Write, "sensor_gyro"), accel = open(Access::Write, "sensor_accel");
	Imu imu;
	const sensor_gyro_s gyro_sample{};
	sensor_accel_s accel_sample{};
	accel_sample.x = 7.f;

	// WHEN: a turn has the gyroscope first
	EXPECT_TRUE(say(Turn{}.data(gyro, gyro_sample, size_of(ORB_ID(sensor_gyro)))
			.data(accel, accel_sample, size_of(ORB_ID(sensor_accel))), next()).is_ok);

	// THEN: PX4 has the accelerometer of the same step when it integrates the two
	EXPECT_FLOAT_EQ(imu.accel_x, 7.f);
}

/** @param count of samples, at equal distances until the end of a step */
static Turn gyroscope(uint16_t topic, int count, uint64_t begin, uint64_t end)
{
	Turn turn;

	for (int i = 1; i <= count; i++) {
		sensor_gyro_s sample{};
		sample.timestamp_sample = begin + (end - begin) * i / count;
		turn.data(topic, sample, size_of(ORB_ID(sensor_gyro)));
	}

	return turn;
}

TEST_F(LinkSessionTest, TakesAsManySamplesAsPX4Integrates)
{
	// GIVEN: a gyroscope that is faster than the steps, in a PX4 that integrates it over 4 ms, and in one that does so over 16.1 ms
	const uint16_t gyro = open(Access::WriteInstance, "sensor_gyro");

	for (const auto &[rate, step] : std::vector<std::pair<int32_t, uint64_t>> {{250, 4000}, {62, 16000}}) {
		param_set_no_notification(param_find("IMU_INTEG_RATE"), &rate);
		const uint64_t now = hrt_absolute_time();

		// WHEN: a step has 8 samples and is not longer than that
		// THEN: PX4 takes it
		EXPECT_TRUE(say(gyroscope(gyro, 8, now, now + step), now + step).is_ok) << rate;
	}
}

TEST_F(LinkSessionTest, ASampleTimeOfZeroIsTheTimeOfTheStep)
{
	// GIVEN: a program that writes odometry, a true attitude for the log, and GNSS
	const uint16_t odometry = open(Access::Write, "vehicle_visual_odometry"), attitude = open(Access::Write, "vehicle_attitude_groundtruth"),
		       gnss = open(Access::WriteInstance, "sensor_gnss");
	uORB::Subscription odometry_sub{ORB_ID(vehicle_visual_odometry)}, attitude_sub{ORB_ID(vehicle_attitude_groundtruth)}, gnss_sub{ORB_ID(sensor_gnss)};
	vehicle_odometry_s odometry_sample{};
	vehicle_attitude_s attitude_sample{};
	sensor_gnss_s gnss_sample{};

	// WHEN: none of the samples says when it was taken
	const uint64_t time = next();
	EXPECT_TRUE(say(Turn{}.data(odometry, odometry_sample, size_of(ORB_ID(vehicle_visual_odometry)))
			.data(attitude, attitude_sample, size_of(ORB_ID(vehicle_attitude_groundtruth)))
			.data(gnss, gnss_sample, size_of(ORB_ID(sensor_gnss))), time).is_ok);

	// THEN: it was the step, but for GNSS it is not known
	ASSERT_TRUE(odometry_sub.update(&odometry_sample) && attitude_sub.update(&attitude_sample) && gnss_sub.update(&gnss_sample));
	EXPECT_EQ(odometry_sample.timestamp_sample, time);
	EXPECT_EQ(attitude_sample.timestamp_sample, time);
	EXPECT_EQ(gnss_sample.timestamp, time);
	EXPECT_EQ(gnss_sample.timestamp_sample, 0u);
}

TEST_F(LinkSessionTest, ABoolIsTrueForEveryNumberButZero)
{
	// GIVEN: a program that writes topics with one bool and with arrays of them
	const uint8_t gnss = static_cast<uint8_t>(open(Access::WriteInstance, "sensor_gnss"));
	const uint8_t fusion = static_cast<uint8_t>(open(Access::Write, "estimator_fusion_control"));
	uORB::Subscription gnss_sub{ORB_ID(sensor_gnss)}, fusion_sub{ORB_ID(estimator_fusion_control)};

	for (const uint8_t number : {0, 1, 2, 152, 255}) {
		// WHEN: its language has no bool, and it writes a number into every field
		Bytes gnss_data(2 + size_of(ORB_ID(sensor_gnss))), fusion_data(2 + size_of(ORB_ID(estimator_fusion_control)), number);
		gnss_data[0] = gnss;
		gnss_data[2 + offsetof(sensor_gnss_s, vel_ned_valid)] = number;
		fusion_data[0] = fusion;
		std::fill_n(fusion_data.begin() + 1, 1 + sizeof(uint64_t), 0); // the rest of its number, and the time
		EXPECT_TRUE(say(Turn{}.message('D', gnss_data).message('D', fusion_data), next()).is_ok);

		// THEN: PX4 gets real ones, and all other fields as they are
		sensor_gnss_s gnss_sample{};
		estimator_fusion_control_s fusion_sample{};
		ASSERT_TRUE(gnss_sub.update(&gnss_sample) && fusion_sub.update(&fusion_sample));
		uint8_t received[1 + sizeof(fusion_sample.agp_intended)];
		memcpy(received, &gnss_sample.vel_ned_valid, 1);
		memcpy(received + 1, fusion_sample.agp_intended, sizeof(fusion_sample.agp_intended));

		for (const uint8_t value : received) { EXPECT_EQ(value, number != 0 ? 1 : 0); }
	}
}

TEST_F(LinkSessionTest, AnswersWithEverySampleInTheQueue)
{
	// GIVEN: a program that reads a topic with a queue of 16 and one without
	uORB::Publication<orb_test_medium_s> medium_pub{ORB_ID(orb_test_medium_queue_poll)};
	uORB::Publication<orb_test_s> small_pub{ORB_ID(orb_test)};
	medium_pub.advertise();
	small_pub.advertise();
	const uint16_t medium = open(Access::Read, "orb_test_medium_queue_poll"), small = open(Access::Read, "orb_test");
	say();

	// WHEN: PX4 publishes 18 samples of the first one and 3 of the second one
	for (int val = 1; val <= 18; val++) {
		medium_pub.publish({0, val, {}});
	}

	for (int val = 1; val <= 3; val++) {
		small_pub.publish({0, val, {}});
	}

	const Answer answer = say();

	// THEN: the program gets what the queues still have, the oldest first, and learns how many it has missed
	const auto samples = answer.of<orb_test_medium_s>(medium);
	ASSERT_EQ(samples.size(), 16u);

	for (int i = 0; i < 16; i++) {
		EXPECT_EQ(samples[i].val, i + 3);
	}

	EXPECT_EQ(answer.lost.at(medium), 2u);
	ASSERT_EQ(answer.of<orb_test_s>(small).size(), 1u);
	EXPECT_EQ(answer.of<orb_test_s>(small)[0].val, 3);
	EXPECT_EQ(answer.lost.at(small), 2u);

	// WHEN: nothing new comes
	const Answer second = say();

	// THEN: it gets nothing twice
	EXPECT_TRUE(second.samples.empty());
	EXPECT_TRUE(second.lost.empty());
}

TEST_F(LinkSessionTest, MissesNothingOfATopicThatAppearsLater)
{
	// GIVEN: a program that reads two topics which nobody has ever published
	const uint16_t medium = open(Access::Read, "orb_test_medium_wrap_around"), small = open(Access::Read, "cellular_status");
	EXPECT_TRUE(say().samples.empty());

	// WHEN: they appear, with several samples at once
	uORB::Publication<orb_test_medium_s> medium_pub{ORB_ID(orb_test_medium_wrap_around)};
	uORB::Publication<cellular_status_s> small_pub{ORB_ID(cellular_status)};

	for (int val = 1; val <= 3; val++) {
		medium_pub.publish({0, val, {}});
		small_pub.publish({});
	}

	const Answer answer = say();

	// THEN: all of the topic with a queue arrive, and the program learns how many of the other one it has missed
	const auto samples = answer.of<orb_test_medium_s>(medium);
	ASSERT_EQ(samples.size(), 3u);
	EXPECT_EQ(samples[0].val, 1);
	EXPECT_EQ(answer.lost.count(medium), 0u);
	EXPECT_EQ(answer.of<cellular_status_s>(small).size(), 1u);
	EXPECT_EQ(answer.lost.at(small), 2u);
}

/** Lets time go on while it exists. The work queues need that at their start and at their end */
class RunningClock
{
public:
	RunningClock() : _thread([this]()
	{
		while (!_should_stop) {
			timespec now;
			abstime_to_ts(&now, hrt_absolute_time() + 4000);
			px4_clock_settime(CLOCK_MONOTONIC, &now);
			system_usleep(1000);
		}
	}) {}

	~RunningClock()
	{
		_should_stop = true;
		_thread.join();
	}

private:
	std::atomic<bool> _should_stop{false};
	std::thread _thread;
};

/** Those of PX4, as long as this exists */
struct WorkQueues {
	WorkQueues()
	{
		RunningClock clock;
		px4::WorkQueueManagerStart();
	}

	~WorkQueues()
	{
		RunningClock clock;
		px4::WorkQueueManagerStop();
	}
};

/** Works for a while with each sample and then publishes, as a controller does */
class Worker : public px4::ScheduledWorkItem
{
public:
	Worker() : ScheduledWorkItem("worker", px4::wq_configurations::test1) { _sub.registerCallback(); }
	~Worker() override { ScheduleClear(); }

private:
	void Run() override
	{
		orb_test_s sample{};

		if (_sub.update(&sample)) {
			system_usleep(20000);
			sample.timestamp = hrt_absolute_time();
			sample.val *= 2;
			_pub.publish(sample);
		}
	}

	uORB::SubscriptionCallbackWorkItem _sub{this, ORB_ID(orb_test)};
	uORB::Publication<orb_test_s> _pub{ORB_ID(orb_multitest)};
};

TEST_F(LinkSessionTest, AStepWaitsForTheWorkQueues)
{
	// GIVEN: a module on a work queue that needs 20 ms for each sample
	const WorkQueues queues;
	const Worker worker;
	const uint16_t in = open(Access::Write, "orb_test"), out = open(Access::Read, "orb_multitest");
	say();
	orb_test_s sample{};
	sample.val = 21;

	// WHEN: the program makes a step with a sample for it
	const uint64_t time = next();
	const Answer answer = say(Turn{}.data(in, sample, size_of(ORB_ID(orb_test))), time);

	// THEN: the answer has what the module has made of it
	ASSERT_EQ(answer.of<orb_test_s>(out).size(), 1u);
	EXPECT_EQ(answer.of<orb_test_s>(out)[0].val, 42);
	EXPECT_EQ(answer.of<orb_test_s>(out)[0].timestamp, time);
}

TEST_F(LinkSessionTest, AStepWaitsForWorkFromBeforeIt)
{
	// GIVEN: a module on a work queue that is busy with something from outside, such as a command of a ground station
	const WorkQueues queues;
	const Worker worker;
	uORB::Subscription results{ORB_ID(orb_multitest)};
	orb_test_s result{};
	results.update(&result);
	const uint64_t before = hrt_absolute_time();
	uORB::Publication<orb_test_s> outside{ORB_ID(orb_test)};
	outside.publish({});

	// WHEN: the program makes a step
	EXPECT_TRUE(say({}, before + 4000).is_ok);

	// THEN: the module has finished before the time has moved
	ASSERT_TRUE(results.update(&result));
	EXPECT_EQ(result.timestamp, before);
}

struct Mistake {
	const char *name;
	std::function<Bytes(uint32_t sequence, uint64_t now)> turn;
	const char *text;
	bool uses_up_the_number{true};
};

class LinkSessionRefusal : public LinkSessionTest, public ::testing::WithParamInterface<Mistake> {};

// Topic 0 is orb_test, to write. 1 is orb_test_medium, to read. 2 is sensor_accel_fifo, 3 is sensor_accel, 4 is sensor_gyro, 5 is sensor_gyro_fifo
static Turn sample_for(uint16_t topic, int difference = 0, uint64_t timestamp = 0)
{
	const orb_test_s sample{timestamp, 13, {}};
	return Turn{}.data(topic, sample, static_cast<size_t>(size_of(ORB_ID(orb_test)) + difference));
}

static Turn accelerometer(uint64_t timestamp_sample, float x)
{
	sensor_accel_s sample{};
	sample.timestamp_sample = timestamp_sample;
	sample.x = x;
	return Turn{}.data(3, sample, size_of(ORB_ID(sensor_accel)));
}

static Turn two_fast_gyroscopes(uint64_t begin, uint64_t end)
{
	sensor_gyro_fifo_s sample{};
	sample.samples = 32;
	sample.dt = (end - begin) / 64.f;
	sample.scale = .001f;
	sample.timestamp_sample = (begin + end) / 2;
	Turn turn = Turn{}.data(5, sample, size_of(ORB_ID(sensor_gyro_fifo)));
	sample.timestamp_sample = end;
	return turn.data(5, sample, size_of(ORB_ID(sensor_gyro_fifo)));
}

static Turn wants(size_t count)
{
	Turn turn;

	for (size_t i = 0; i < count; i++) {
		turn.want(Access::Read, "orb_test");
	}

	return turn;
}

static const Mistake MISTAKES[] {
	{"TheSameNumberTwice", [](uint32_t n, uint64_t now) { return sample_for(0).end(n - 1, now + 4000); }, "this turn is not the next one", false},
	{"ANumberIsMissing", [](uint32_t n, uint64_t now) { return sample_for(0).end(n + 1, now + 4000); }, "this turn is not the next one", false},
	{"AnEndWithoutContents", [](uint32_t, uint64_t) { return sample_for(0).message('s', {}).end(0); }, "incomplete end", false},
	{"TheSameTime", [](uint32_t n, uint64_t now) { return sample_for(0).end(n, now); }, "time has to move forward"},
	{"BackInTime", [](uint32_t n, uint64_t now) { return sample_for(0).end(n, now - 1); }, "time has to move forward"},
	{"MoreThanASecond", [](uint32_t n, uint64_t now) { return sample_for(0).end(n, now + 1000001); }, "a step is at most 1 s long, and time starts at 0 when PX4 starts"},
	{"TheLastTimeThereIs", [](uint32_t n, uint64_t) { return sample_for(0).end(n, UINT64_MAX); }, "a step is at most 1 s long, and time starts at 0 when PX4 starts"},
	{"DataWithoutAStep", [](uint32_t n, uint64_t) { return sample_for(0).end(n); }, "orb_test: data needs a step"},
	{"DataWithoutATopic", [](uint32_t n, uint64_t now) { return Turn{}.message('D', {0}).end(n, now + 4000); }, "data for a topic that is not open for writing"},
	{"DataForATopicThatIsNotOpen", [](uint32_t n, uint64_t now) { return sample_for(6).end(n, now + 4000); }, "data for a topic that is not open for writing"},
	{"DataForATopicToRead", [](uint32_t n, uint64_t now) { return sample_for(1).end(n, now + 4000); }, "data for a topic that is not open for writing"},
	{"AByteTooFew", [](uint32_t n, uint64_t now) { return sample_for(0, -1).end(n, now + 4000); }, "orb_test: data with another size than the topic"},
	{"AByteTooMany", [](uint32_t n, uint64_t now) { return sample_for(0, 1).end(n, now + 4000); }, "orb_test: data with another size than the topic"},
	{"ATimeStampInTheFuture", [](uint32_t n, uint64_t now) { return sample_for(0, 0, now + 4001).end(n, now + 4000); }, "orb_test: a time that is later than the step"},
	{"ASampleTimeInTheFuture", [](uint32_t n, uint64_t now) { return accelerometer(now + 4001, 0.f).end(n, now + 4000); }, "sensor_accel: a time that is later than the step"},
	{"AnAccelerationThatIsNotANumber", [](uint32_t n, uint64_t now) { return accelerometer(0, NAN).end(n, now + 4000); }, "sensor_accel: x is not a number"},
	{"TwoSamplesForAQueueOfOne", [](uint32_t n, uint64_t now) { const orb_test_s sample{}; return sample_for(0).data(0, sample, size_of(ORB_ID(orb_test))).end(n, now + 4000); }, "orb_test: 2 samples in one step, its queue holds 1"},
	{"NineSamplesForAQueueOfEight", [](uint32_t n, uint64_t now) { return gyroscope(4, 9, now, now + 4000).end(n, now + 4000); }, "sensor_gyro: 9 samples in one step, its queue holds 8"},
	{"TwoSamplesAtTheSameTime", [](uint32_t n, uint64_t now) { return gyroscope(4, 2, now, now).end(n, now + 4000); }, "sensor_gyro: each sample of a step needs a later timestamp_sample than the one before"},
	{"MoreThanPX4Integrates", [](uint32_t n, uint64_t now) { return gyroscope(4, 2, now, now + 5001).end(n, now + 5001); }, "sensor_gyro: 2 samples in a step of 5.0 ms, use one sensor_gyro_fifo or set IMU_INTEG_RATE to 199"},
	{"MoreThanPX4IntegratesAtAnyRate", [](uint32_t n, uint64_t now) { return gyroscope(4, 2, now, now + 33000).end(n, now + 33000); }, "sensor_gyro: 2 samples in a step of 33.0 ms, use one sensor_gyro_fifo"},
	{"MoreMessagesThanPX4Integrates", [](uint32_t n, uint64_t now) { return two_fast_gyroscopes(now, now + 8000).end(n, now + 8000); }, "sensor_gyro_fifo: 2 samples in a step of 8.0 ms, use one sensor_gyro_fifo or set IMU_INTEG_RATE to 125"},
	{"ASampleThatTheSensorCannotUse", [](uint32_t n, uint64_t now) { const sensor_accel_fifo_s empty{}; return Turn{}.data(2, empty, size_of(ORB_ID(sensor_accel_fifo))).end(n, now + 4000); }, "sensor_accel_fifo: samples has to be 1 to 32"},
	{"ARequestWithoutContents", [](uint32_t n, uint64_t) { return Turn{}.message('w', {'r'}).end(n); }, "incomplete request for a topic"},
	{"ARequestWithoutAccess", [](uint32_t n, uint64_t) { return Turn{}.message('w', {0, 0, 'o'}).end(n); }, "incomplete request for a topic"},
	{"ARequestWithAnUnknownAccess", [](uint32_t n, uint64_t) { return Turn{}.message('w', {'x', 0, 'o'}).end(n); }, "incomplete request for a topic"},
	{"MoreThan500Topics", [](uint32_t n, uint64_t) { return wants(495).end(n); }, "too many topics"},
};

TEST_P(LinkSessionRefusal, ChangesNothingAndSaysWhy)
{
	// GIVEN: a program in flight
	const Answer topics = say(Turn{}.want(Access::Write, "orb_test").want(Access::Read, "orb_test_medium")
				  .want(Access::WriteInstance, "sensor_accel_fifo").want(Access::WriteInstance, "sensor_accel")
				  .want(Access::WriteInstance, "sensor_gyro").want(Access::WriteInstance, "sensor_gyro_fifo"));
	ASSERT_EQ(topics.topics.size(), 6u);
	uORB::Subscription subscription{ORB_ID(orb_test)};
	orb_test_s sample{};
	subscription.update(&sample);
	ASSERT_TRUE(say(sample_for(0), next()).is_ok);
	ASSERT_TRUE(subscription.update(&sample));
	const uint64_t now = hrt_absolute_time();

	// WHEN: it makes a mistake
	const Bytes turn = GetParam().turn(_sequence + 1, now);
	_sequence += GetParam().uses_up_the_number;
	const Answer answer{_session->answer(turn.data(), turn.size())};

	// THEN: it is told which one, and nothing of the turn has happened
	EXPECT_TRUE(answer.is_complete);
	EXPECT_FALSE(answer.is_ok);
	ASSERT_EQ(answer.texts.size(), 1u);
	EXPECT_EQ(answer.texts[0], GetParam().text);
	EXPECT_TRUE(answer.topics.empty());
	EXPECT_TRUE(answer.samples.empty());
	EXPECT_EQ(hrt_absolute_time(), now);
	EXPECT_FALSE(subscription.updated());

	// WHEN: it goes on in the right way
	const Answer right = say(sample_for(0), now + 4000);

	// THEN: PX4 does, too
	EXPECT_TRUE(right.is_ok);
	EXPECT_TRUE(subscription.update(&sample));
	EXPECT_EQ(hrt_absolute_time(), now + 4000);
}

INSTANTIATE_TEST_SUITE_P(Every, LinkSessionRefusal, ::testing::ValuesIn(MISTAKES),
[](const ::testing::TestParamInfo<Mistake> &mistake) { return std::string{mistake.param.name}; });

TEST_F(LinkSessionTest, TakesTheLongestStepAndAsManyTopicsAsThereCanBe)
{
	// WHEN: a program asks for 500 topics, and then goes on by a whole second
	EXPECT_EQ(say(wants(500)).topics.size(), 500u);
	const uint64_t time = hrt_absolute_time() + 1000000;

	// THEN: PX4 does both
	EXPECT_TRUE(say({}, time).is_ok);
	EXPECT_EQ(hrt_absolute_time(), time);
}

TEST_F(LinkSessionTest, SkipsMessagesOfANewerProgram)
{
	// WHEN: a turn has messages that this PX4 does not know
	const uint64_t time = next();
	const Answer answer = say(Turn{}.message('?', {1, 2, 3}).message(0xff, {}), time);

	// THEN: it does the rest
	EXPECT_TRUE(answer.is_ok);
	EXPECT_EQ(answer.time, time);
}

TEST_F(LinkSessionTest, CountsNothingAsLostWhileATopicAppears)
{
	for (size_t i = 0; i < orb_topics_count(); i++) {
		const orb_metadata *const topic = orb_get_topics()[i];

		if (uORB::Manager::orb_device_node_exists(static_cast<ORB_ID>(topic->o_id), 0)) { continue; } // another test has published it

		// GIVEN: a program that looks at a topic all the time, and nobody has ever published it
		restart();
		Turn turn;

		for (int reader = 0; reader < 100; reader++) { turn.want(Access::Read, topic->o_name); }

		EXPECT_TRUE(say(turn).is_ok);

		// WHEN: another thread of PX4 begins with it
		orb_advert_t publication = nullptr;
		std::thread publisher{[&]() { publication = orb_advertise(topic, Bytes(topic->o_size).data()); }};

		// THEN: the program gets the sample, and hears of no other one
		for (size_t samples = 0; samples < 100;) {
			const Answer answer = say();
			samples += answer.samples.size();
			EXPECT_TRUE(answer.lost.empty()) << topic->o_name;
		}

		publisher.join();
		orb_unadvertise(publication);
	}
}
