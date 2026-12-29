/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include <topics.hpp>

#include <gtest/gtest.h>

#include <cstring>

using namespace px4_sitl;

namespace
{

constexpr char FIELDS[] = "uint64_t timestamp;", OTHER_FIELDS[] = "uint32_t device_id;float x;";

} // namespace

TEST(TopicsTest, FindATopicThatIsNamedAgain)
{
	// GIVEN: a program that has named four topics
	Topics topics;
	const int accel = topics.add("sensor_accel", Access::WriteInstance, 0, FIELDS, 8), second = topics.add("sensor_accel",
			  Access::WriteInstance, 1, FIELDS, 8);
	const int status = topics.add("vehicle_status", Access::Read, 0, FIELDS, 8), command = topics.add("vehicle_command", Access::Write, 0,
			   FIELDS, 8);

	// WHEN: it names them again before the next flight
	// THEN: they are the same topics, and PX4 gets no sensor that nobody writes
	EXPECT_EQ(topics.add("sensor_accel", Access::WriteInstance, 0, FIELDS, 8), accel);
	EXPECT_EQ(topics.add("sensor_accel", Access::WriteInstance, 1, FIELDS, 8), second);
	EXPECT_EQ(topics.add("vehicle_status", Access::Read, 0, FIELDS, 8), status);
	EXPECT_EQ(topics.add("vehicle_command", Access::Write, 0, FIELDS, 8), command);
	EXPECT_EQ(topics.size(), 4u);
	EXPECT_EQ(topics.find_mistake(), "");
}

TEST(TopicsTest, AreReadWithSeveralStructs)
{
	// GIVEN: a part of a program that reads a topic
	Topics topics;
	const int first = topics.add("sensor_accel", Access::Read, 0, FIELDS, 8);

	// WHEN: another part reads it with a struct of its own, and a third one writes it
	const int second = topics.add("sensor_accel", Access::Read, 0, OTHER_FIELDS, 8), writer = topics.add("sensor_accel", Access::Write, 0,
			   FIELDS, 8);

	// THEN: these are three topics, and none is a mistake
	EXPECT_NE(first, second);
	EXPECT_NE(first, writer);
	EXPECT_EQ(topics.find_mistake(), "");
	EXPECT_TRUE(topics.is_written("sensor_accel"));
	EXPECT_FALSE(topics.is_written("sensor_gyro"));
}

TEST(TopicsTest, KnowTheirNumbers)
{
	// GIVEN: one topic
	Topics topics;
	const int number = topics.add("sensor_accel", Access::Read, 0, FIELDS, 8);

	// WHEN: somebody asks for numbers around it
	// THEN: only its own one is a topic
	EXPECT_EQ(topics.find(number)->name, "sensor_accel");
	EXPECT_EQ(topics.find(-1), nullptr);
	EXPECT_EQ(topics.find(number + 1), nullptr);
}

TEST(TopicsTest, ForgetWhatPx4HasSent)
{
	// GIVEN: a topic with a sample and a gap from a flight
	Topics topics;
	Topic &topic = *topics.find(topics.add("vehicle_status", Access::Read, 0, FIELDS, 8));
	Layout layout;
	ASSERT_TRUE(layout.read(FIELDS));
	std::vector<std::string> problems;
	topic.meet_px4(3, layout, problems);
	const uint64_t sample = 4000;
	ASSERT_TRUE(topic.take_from_px4(reinterpret_cast<const uint8_t *>(&sample), sizeof(sample)));
	topic.count_lost(2);

	// WHEN: the next PX4 starts
	topic.forget_px4();

	// THEN: nothing of that is left
	EXPECT_FALSE(topic.is_known_to_px4());
	EXPECT_EQ(topic.received(), 0);
	EXPECT_EQ(*static_cast<const uint64_t *>(topic.latest()), 0u);
	EXPECT_EQ(topic.lost(), 0u);
}

TEST(TopicsTest, SendZeroForWhatTheProgramDoesNotHave)
{
	// GIVEN: a program that writes x, and a PX4 that also has y
	Topics topics;
	Topic &topic = *topics.find(topics.add("sensor_accel", Access::WriteInstance, 0, "float x;", 4));
	Layout one, other;
	ASSERT_TRUE(one.read("float x;float y;") && other.read("float y;float x;"));
	std::vector<std::string> problems;
	const float x = 1.f;
	topic.meet_px4(0, one, problems);
	(void)topic.to_px4(&x);

	// WHEN: the next PX4 has them in another order
	topic.meet_px4(0, other, problems);
	const std::vector<uint8_t> message = topic.to_px4(&x);

	// THEN: y is 0 and not the x of before
	float y_and_x[2];
	ASSERT_EQ(message.size(), sizeof(y_and_x));
	std::memcpy(y_and_x, message.data(), sizeof(y_and_x));
	EXPECT_EQ(y_and_x[0], 0.f);
	EXPECT_EQ(y_and_x[1], 1.f);
}

struct Mistake {
	const char *text;
	void (*make)(Topics &topics);
	const char *problem;
};

class TopicMistakesTest : public testing::TestWithParam<Mistake> {};

TEST_P(TopicMistakesTest, AreToldByName)
{
	// GIVEN: a program with a mistake in the names of its topics
	Topics topics;
	GetParam().make(topics);

	// WHEN: it starts PX4
	const std::string problem = topics.find_mistake();

	// THEN: it learns which topic is wrong, and why. PX4 would start, and never be ready to fly
	EXPECT_EQ(problem, GetParam().problem);
}

INSTANTIATE_TEST_SUITE_P(TopicsTest, TopicMistakesTest, testing::Values(
				 Mistake{"TwoStructsWriteIt", [](Topics & topics)
{
	topics.add("sensor_accel", Access::WriteInstance, 0, FIELDS, 8);
	topics.add("sensor_accel", Access::WriteInstance, 0, OTHER_FIELDS, 8);
}, "sensor_accel, instance 0: this program writes it with two different structs"},
Mistake{"TwoWaysToWriteIt", [](Topics & topics)
{
	topics.add("sensor_accel", Access::WriteInstance, 0, FIELDS, 8);
	topics.add("sensor_accel", Access::Write, 0, FIELDS, 8);
}, "sensor_accel, instance 0: this program writes it with two different structs"},
Mistake{"TheFirstMistakeCounts", [](Topics & topics)
{
	topics.add("vehicle_command", Access::Write, 1, FIELDS, 8);
	topics.add("sensor_accel", Access::WriteInstance, 300, FIELDS, 8);
}, "vehicle_command, instance 1: PX4 has no such instance"},
Mistake{"NegativeInstance", [](Topics & topics) { topics.add("sensor_accel", Access::Read, -1, FIELDS, 8); }, "sensor_accel, instance -1: PX4 has no such instance"},
Mistake{"InstanceAbove255", [](Topics & topics) { topics.add("sensor_accel", Access::Read, 256, FIELDS, 8); }, "sensor_accel, instance 256: PX4 has no such instance"},
Mistake{"SecondWithoutFirst", [](Topics & topics)
{
	topics.add("sensor_accel", Access::Read, 0, FIELDS, 8);
	topics.add("sensor_accel", Access::WriteInstance, 1, FIELDS, 8);
}, "sensor_accel: there is an instance 1 and none before it. They count up from 0"},
Mistake{"DescriptionOfAnotherSize", [](Topics & topics) { EXPECT_EQ(topics.add("sensor_accel", Access::Read, 0, FIELDS, 12), -1); },
"sensor_accel, instance 0: \"uint64_t timestamp;\" does not describe a struct of 12 bytes"},
Mistake{"EmptyDescription", [](Topics & topics) { EXPECT_EQ(topics.add("sensor_accel", Access::Read, 0, "", 0), -1); },
"sensor_accel, instance 0: \"\" does not describe a struct of 0 bytes"},
Mistake{"FieldInTheWrongPlace", [](Topics & topics) { EXPECT_EQ(topics.add("sensor_accel", Access::Read, 0, "bool a;float b;uint8_t[3] _padding0;", 8), -1); },
"sensor_accel, instance 0: \"bool a;float b;uint8_t[3] _padding0;\" does not describe a struct of 8 bytes"}
			 ), [](const testing::TestParamInfo<Mistake> &test) { return test.param.text; });
