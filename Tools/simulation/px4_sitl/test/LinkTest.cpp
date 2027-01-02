/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "fake_px4.hpp"

#include <link.hpp>

#include <gtest/gtest.h>

#include <functional>

#if !defined(_WIN32)
#include <sys/resource.h>
#endif

using namespace px4_sitl;

namespace
{

struct Accel {
	uint64_t timestamp{};
	float x{};
	uint8_t _padding0[4] {};

	static constexpr char topic[] = "sensor_accel";
	static constexpr char fields[] = "uint64_t timestamp;float x;uint8_t[4] _padding0;";
};

struct WrongAccel {
	uint64_t timestamp{};
	float force{};
	int16_t temperature{};
	uint8_t _padding0[2] {};

	static constexpr char topic[] = "sensor_accel";
	static constexpr char fields[] = "uint64_t timestamp;float force;int16_t temperature;uint8_t[2] _padding0;";
};

struct SensorGps {
	uint64_t timestamp{};

	static constexpr char topic[] = "sensor_gps";
	static constexpr char fields[] = "uint64_t timestamp;";
};

struct EscStatus {
	uint64_t timestamp{};

	static constexpr char topic[] = "esc_status";
	static constexpr char fields[] = "uint64_t timestamp;";
};

/** Hands the turns to a PX4 in the same function */
class FakeConnection final : public Connection
{
public:
	FakePx4 px4{};
	Event event{Event::Answer};              ///< what comes out of the next call. After that there are answers again
	std::function<void(Bytes &)> change{};   ///< what happens to the next answer

	void send(const Bytes &turn) override { _turn = turn; }

	Event receive(Deadline, const uint8_t *&answer, std::size_t &size) override
	{
		if (event != Event::Answer) { return std::exchange(event, Event::Answer); }

		_answer = _turn.empty() ? px4.greet() : px4.answer(_turn);

		if (change) { std::exchange(change, nullptr)(_answer); }

		answer = _answer.data();
		size = _answer.size();
		return Event::Answer;
	}

private:
	Bytes _turn{};
	Bytes _answer{};
};

} // namespace

class LinkTest : public testing::Test
{
protected:
	template<typename Message>
	Topic &name(Access access, int instance = 0)
	{
		return *topics.find(topics.add(Message::topic, access, instance, Message::fields, sizeof(Message)));
	}

	Result step(uint64_t time_us)
	{
		const Result result = link.begin_step(time_us);
		return (result == Result::Ok) ? link.finish_step(Deadline::max()) : result;
	}

	static float x_of(const Topic &topic) { return static_cast<const Accel *>(topic.latest())->x; }

	FakeConnection &connection{*new FakeConnection}; ///< belongs to the link
	Topics topics{};
	Link link{std::unique_ptr<Connection>{&connection}, topics};
};

TEST_F(LinkTest, CarriesSamplesWithEachStep)
{
	// GIVEN: a program that writes a topic and reads it back, and a PX4 that has booted
	Topic &writer = name<Accel>(Access::WriteInstance), &reader = name<Accel>(Access::Read);
	ASSERT_EQ(link.open(Deadline::max()), Result::Ok);
	EXPECT_EQ(link.px4_version(), "v1.19.0");
	EXPECT_EQ(link.time_us(), 0u);

	// WHEN: it writes two samples, and one of them says when it has been taken
	const Accel first{3000, 1.5f, {}}, second{0, 2.5f, {}};
	link.write(writer, &first);
	link.write(writer, &second);
	ASSERT_EQ(step(4000), Result::Ok);

	// THEN: both arrive in their order, and the other one has the time of the step
	ASSERT_EQ(reader.received(), 2);
	const Accel *const samples = static_cast<const Accel *>(reader.samples());
	EXPECT_EQ(samples[0].x, 1.5f);
	EXPECT_EQ(samples[0].timestamp, 3000u);
	EXPECT_EQ(samples[1].timestamp, 4000u);
	EXPECT_EQ(link.time_us(), 4000u);

	// WHEN: a step brings nothing
	ASSERT_EQ(step(8000), Result::Ok);

	// THEN: the last sample is still there
	EXPECT_EQ(reader.received(), 0);
	EXPECT_EQ(x_of(reader), 2.5f);
}

TEST_F(LinkTest, NamesTopicsInTheOrderOfTheirInstances)
{
	// GIVEN: a program that names its second accelerometer first
	name<Accel>(Access::WriteInstance, 1);
	name<Accel>(Access::WriteInstance, 0);

	// WHEN: PX4 starts, which counts sensors in the order in which it gets them
	ASSERT_EQ(link.open(Deadline::max()), Result::Ok);

	// THEN: each sensor has the number that the program has given it
	ASSERT_EQ(connection.px4.topics.size(), 2u);
	EXPECT_EQ(connection.px4.topics[0].instance, 0);
	EXPECT_EQ(connection.px4.topics[1].instance, 1);
}

TEST_F(LinkTest, SendsWhatIsWrittenBeforeTheStartWithTheFirstStep)
{
	// GIVEN: a program that writes three samples before PX4 runs
	Topic &writer = name<Accel>(Access::WriteInstance), &reader = name<Accel>(Access::Read);

	for (const float x : {1.f, 2.f, 3.f}) {
		const Accel sample{0, x, {}};
		writer.keep(&sample);
	}

	// WHEN: PX4 starts and makes two steps
	ASSERT_EQ(link.open(Deadline::max()), Result::Ok);
	ASSERT_EQ(step(4000), Result::Ok);
	const int first = reader.received();
	ASSERT_EQ(step(8000), Result::Ok);

	// THEN: the last one comes with the first step, once
	EXPECT_EQ(first, 1);
	EXPECT_EQ(reader.received(), 0);
	EXPECT_EQ(x_of(reader), 3.f);
}

TEST_F(LinkTest, BringsWhatPx4HasSaidInItsBoot)
{
	// GIVEN: a PX4 that publishes a topic twice while it boots
	Topic &reader = name<Accel>(Access::Read);
	const auto publish = [](Bytes & answer) {
		Bytes sample;
		simulator_link::Writer<Bytes> {sample} .add(simulator_link::Type::Data, simulator_link::Data{}, Bytes(40, uint8_t{1}).data(), 40);
		answer.insert(answer.end() - static_cast<std::ptrdiff_t>(sizeof(simulator_link::EndOfTurn)), sample.begin(), sample.end());
	};
	connection.change = [&](Bytes &) { // the greeting
		connection.change = [&](Bytes & answer) { // the topics
			publish(answer);
			connection.change = publish; // the end of the boot
		};
	};

	// WHEN: a program starts it
	ASSERT_EQ(link.open(Deadline::max()), Result::Ok) << link.problem();

	// THEN: it can read both samples until the first step
	EXPECT_EQ(reader.received(), 2);
	ASSERT_EQ(step(4000), Result::Ok);
	EXPECT_EQ(reader.received(), 0);
}

TEST_F(LinkTest, TellsAllThatPx4DoesNotHave)
{
	// GIVEN: a program for another version of PX4
	name<SensorGps>(Access::Read);
	name<WrongAccel>(Access::WriteInstance);
	name<EscStatus>(Access::Read);

	// WHEN: it meets this one
	const Result result = link.open(Deadline::max());

	// THEN: it learns every reason at once, with names
	EXPECT_EQ(result, Result::Refused);
	EXPECT_EQ(link.problem(),
		  "sensor_accel: PX4 v1.19.0 has no field force; sensor_accel: PX4 v1.19.0 has temperature as float and not as int16_t; "
		  "esc_status: PX4 v1.19.0 has other messages inside of it, and no program can use those; sensor_gps: PX4 v1.19.0 has no such topic");
}

TEST_F(LinkTest, TellsThatPx4HasNoRoomForASensor)
{
	// GIVEN: a PX4 whose accelerometers are all in use
	name<Accel>(Access::WriteInstance);
	connection.px4.formats.clear();
	connection.px4.text = "no instance left of sensor_accel";

	// WHEN: a program wants one more
	const Result result = link.open(Deadline::max());

	// THEN: that is the reason, and not that there is no such topic
	EXPECT_EQ(result, Result::Refused);
	EXPECT_EQ(link.problem(), "sensor_accel: PX4 v1.19.0 has no instance left");
}

TEST_F(LinkTest, TellsThatPx4HasTheSensorItself)
{
	// GIVEN: a PX4 that writes the first accelerometer itself
	name<Accel>(Access::WriteInstance);
	connection.px4.first_instance = 1;

	// WHEN: a program wants to be the first one
	const Result result = link.open(Deadline::max());

	// THEN: it learns that, because PX4 would fly with the wrong one
	EXPECT_EQ(result, Result::Refused);
	EXPECT_EQ(link.problem(), "sensor_accel: PX4 v1.19.0 has made it instance 1 and not 0, because there is one already");
}

TEST_F(LinkTest, RefusesAPx4WithAnotherLink)
{
	// GIVEN: a PX4 of a later version
	connection.px4.link_version = 2;

	// WHEN: a program starts it
	const Result result = link.open(Deadline::max());

	// THEN: it learns what fits
	EXPECT_EQ(result, Result::Refused);
	EXPECT_EQ(link.problem(), "PX4 v1.19.0 speaks version 2 of the link, and this program version 1: build it with the px4_sitl of that PX4");
}

TEST_F(LinkTest, TellsWhyPx4DoesNotStart)
{
	// GIVEN: a PX4 whose airframe does not fit
	connection.px4.refusal = "gz_x500: no simulated motors";

	// WHEN: a program starts it
	const Result result = link.open(Deadline::max());

	// THEN: it learns PX4's reason
	EXPECT_EQ(result, Result::Refused);
	EXPECT_EQ(link.problem(), "PX4 refuses to start: gz_x500: no simulated motors");
}

TEST_F(LinkTest, TellsWhyPx4RefusesAStep)
{
	// GIVEN: a flight, and a sample that PX4 does not take
	name<Accel>(Access::WriteInstance);
	ASSERT_EQ(link.open(Deadline::max()), Result::Ok);
	ASSERT_EQ(step(4000), Result::Ok);
	connection.px4.refusal = "sensor_accel: x is not a number";
	connection.change = [](Bytes & answer) {
		Bytes text;
		simulator_link::Writer<Bytes> {text} .add(simulator_link::Type::Text, simulator_link::Text{}, "sensor_gyro too", 15);
		answer.insert(answer.begin() + static_cast<std::ptrdiff_t>(sizeof(simulator_link::Sync)), text.begin(), text.end());
	};

	// WHEN: the program steps
	const Result result = step(8000);

	// THEN: it learns all that PX4 says, time stands still, and the flight can go on
	EXPECT_EQ(result, Result::Refused);
	EXPECT_EQ(link.problem(), "PX4 refuses the step: sensor_gyro too; sensor_accel: x is not a number");
	EXPECT_EQ(link.time_us(), 4000u);
	EXPECT_EQ(step(8000), Result::Ok);
}

TEST_F(LinkTest, RefusesATimeThatCannotBe)
{
	// GIVEN: a flight at 8000 us
	Topic &writer = name<Accel>(Access::WriteInstance), &reader = name<Accel>(Access::Read);
	ASSERT_EQ(link.open(Deadline::max()), Result::Ok);
	ASSERT_EQ(step(8000), Result::Ok);

	for (const auto &[time, problem] : std::map<uint64_t, std::string> {
	{4000, "time has to move forward, not from 8000 to 4000 us"},
	{8000, "time has to move forward, not from 8000 to 8000 us"},
	{1008001, "a step has at most a second, not from 8000 to 1008001 us. Time counts from the start of PX4"}
}) {
		// WHEN: the program writes a sample and steps to a wrong time
		const Accel sample{0, 1.f, {}};
		link.write(writer, &sample);
		const Result result = link.begin_step(time);

		// THEN: it learns what is wrong
		EXPECT_EQ(result, Result::Refused);
		EXPECT_EQ(link.problem(), problem);
	}

	// WHEN: it goes on with the right time, up to the longest step
	ASSERT_EQ(step(1008000), Result::Ok);

	// THEN: the samples of the refused steps are gone, because it has written them again
	EXPECT_EQ(reader.received(), 0);
}

TEST_F(LinkTest, RefusesHalvesOfStepsInTheWrongOrder)
{
	// GIVEN: a PX4 that waits for the first step
	Topic &writer = name<Accel>(Access::WriteInstance), &reader = name<Accel>(Access::Read);
	ASSERT_EQ(link.open(Deadline::max()), Result::Ok);

	// WHEN: a program finishes a step that it has not begun
	// THEN: it learns that
	EXPECT_EQ(link.finish_step(Deadline::max()), Result::Refused);
	EXPECT_EQ(link.problem(), "there is no step to finish");

	// WHEN: it writes the samples of the next step and begins that one before it has finished the first one
	ASSERT_EQ(link.begin_step(4000), Result::Ok);
	const Accel sample{0, 1.f, {}};
	link.write(writer, &sample);
	EXPECT_EQ(link.begin_step(8000), Result::Refused);
	EXPECT_EQ(link.problem(), "the step to 4000 us is not finished, finish_step() comes first");

	// THEN: the first one can still be finished, and the samples wait for the second one
	EXPECT_EQ(link.finish_step(Deadline::max()), Result::Ok);
	EXPECT_EQ(reader.received(), 0);
	EXPECT_EQ(step(8000), Result::Ok);
	EXPECT_EQ(reader.received(), 1);
}

TEST_F(LinkTest, GoesOnWaitingForALateStep)
{
	// GIVEN: a PX4 that takes longer than the program wants to wait
	ASSERT_EQ(link.open(Deadline::max()), Result::Ok);
	connection.event = Connection::Event::Late;

	// WHEN: the program steps
	const Result result = step(4000);

	// THEN: the step is late, and nothing of it is lost
	EXPECT_EQ(result, Result::Late);
	EXPECT_EQ(link.problem(), "PX4 has not finished the step to 4000 us");
	EXPECT_EQ(link.time_us(), 0u);
	EXPECT_EQ(link.finish_step(Deadline::max()), Result::Ok);
	EXPECT_EQ(link.time_us(), 4000u);
}

TEST_F(LinkTest, CountsSamplesThatPx4HasOverwritten)
{
	// GIVEN: a program that reads a topic
	Topic &reader = name<Accel>(Access::Read);
	ASSERT_EQ(link.open(Deadline::max()), Result::Ok);

	// WHEN: PX4 publishes more than its queue holds, in two steps
	connection.px4.lost = 3;
	ASSERT_EQ(step(4000), Result::Ok);
	connection.px4.lost = 4;
	ASSERT_EQ(step(8000), Result::Ok);

	// THEN: the program knows how many it has not seen
	EXPECT_EQ(reader.lost(), 7u);
}

TEST_F(LinkTest, KeepsTheMemoryOfAProgramThatNeverSteps)
{
	// GIVEN: a flight
	Topic &writer = name<Accel>(Access::WriteInstance);
	ASSERT_EQ(link.open(Deadline::max()), Result::Ok);

	// WHEN: the program writes a million samples before it steps
	const Accel sample{0, 1.f, {}};
#if !defined(_WIN32)
	rusage before {}, after {};
	getrusage(RUSAGE_SELF, &before);
#endif

	for (int i = 0; i < 1000000; i++) { link.write(writer, &sample); }

#if !defined(_WIN32)
	getrusage(RUSAGE_SELF, &after);
#if defined(__APPLE__)
	const long megabyte = 1 << 20; // ru_maxrss has bytes there
#else
	const long megabyte = 1 << 10;
#endif
	EXPECT_LT(after.ru_maxrss - before.ru_maxrss, 20 * megabyte); // without a limit the samples need more than 60
#endif

	// THEN: the step is refused, and the next one is all right
	EXPECT_EQ(step(4000), Result::Refused);
	EXPECT_EQ(link.problem(), "there are more samples than a step can carry");
	EXPECT_EQ(step(4000), Result::Ok);
}

TEST_F(LinkTest, SkipsMessagesOfALaterVersion)
{
	// GIVEN: a PX4 that also sends messages that this program does not know
	ASSERT_EQ(link.open(Deadline::max()), Result::Ok);
	connection.change = [](Bytes & answer) {
		const uint8_t message[] {2, 0, 'Q', 1, 2};
		answer.insert(answer.begin() + static_cast<std::ptrdiff_t>(sizeof(simulator_link::Sync)), std::begin(message), std::end(message));
	};

	// WHEN: the program steps
	// THEN: that is no problem
	EXPECT_EQ(step(4000), Result::Ok);
}

/** Where PX4 ends: in the greeting, after the names of the topics, in the startup script, in a step */
class LinkEndTest : public LinkTest, public testing::WithParamInterface<int> {};

TEST_P(LinkEndTest, IsNoticed)
{
	// GIVEN: a PX4 that ends after some answers
	int answers = GetParam();
	std::function<void(Bytes &)> count = [&](Bytes &) {
		if (answers-- == 0) { connection.event = Connection::Event::Closed; }

		else { connection.change = count; }
	};

	if (answers-- == 0) { connection.event = Connection::Event::Closed; }

	connection.change = count;

	// WHEN: a program starts it and flies
	Result result = link.open(Deadline::max());

	for (uint64_t time = 4000; result == Result::Ok; time += 4000) { result = step(time); }

	// THEN: it learns that, and who has started PX4 finds out why
	EXPECT_EQ(result, Result::Ended);
	EXPECT_EQ(link.problem(), "");
}

INSTANTIATE_TEST_SUITE_P(LinkTest, LinkEndTest, testing::Values(0, 1, 2, 3, 5));

namespace
{

using MessageType = simulator_link::Type;
using Answer = simulator_link::Writer<Bytes>;

void end(Answer &answer, uint64_t time, uint32_t sequence)
{
	simulator_link::EndOfTurn message{};
	message.time = time;
	message.sequence = sequence;
	answer.add(MessageType::EndOfTurn, message);
}

struct Short {
	simulator_link::Header header;
};

} // namespace

/** An answer that no PX4 gives, with one mistake */
struct Nonsense {
	const char *text;
	int answer; ///< 0: greeting, 1: to the names of the topics, 3: to the first step
	std::function<void(Answer &)> write;
	bool has_end{true};
};

class LinkNonsenseTest : public LinkTest, public testing::WithParamInterface<Nonsense> {};

TEST_P(LinkNonsenseTest, IsNoticed)
{
	// GIVEN: a program that writes one topic and reads another one
	name<Accel>(Access::WriteInstance);
	name<Accel>(Access::Read);
	int answers = GetParam().answer;
	std::function<void(Bytes &)> change = [&](Bytes & answer) {
		if (answers-- > 0) {
			connection.change = change;
			return;
		}

		const std::size_t begin = (GetParam().answer == 0) ? sizeof(simulator_link::FileHeader) : sizeof(simulator_link::Sync);
		Bytes nonsense{answer.begin(), answer.begin() + static_cast<std::ptrdiff_t>(begin)};
		Answer writer{nonsense};
		GetParam().write(writer);

		if (GetParam().has_end) { end(writer, GetParam().answer == 3 ? 4000 : 1, static_cast<uint32_t>(GetParam().answer)); }

		answer = nonsense;
	};
	connection.change = change;

	// WHEN: the other side answers something that is no answer
	Result result = link.open(Deadline::max());

	if (result == Result::Ok) { result = step(4000); }

	// THEN: nothing of it is used, and the program learns that
	EXPECT_EQ(result, Result::Ended);
	EXPECT_EQ(link.problem(), "this is not PX4, or it has answered something else than what it was asked");
}

INSTANTIATE_TEST_SUITE_P(LinkTest, LinkNonsenseTest, testing::Values(
Nonsense{"NoEnd", 0, [](Answer &) {}, false},
Nonsense{"ShortInfo", 0, [](Answer & answer) { answer.add(MessageType::Info, Short{}); }},
Nonsense{"InfoWithALongKey", 0, [](Answer & answer) { simulator_link::KeyValue key{}; key.key_length = 22; answer.add(MessageType::Info, key, "uint32_t", 8); }},
Nonsense{"FormatWithoutName", 1, [](Answer & answer) { answer.add(MessageType::Format, Short{}, "float x;", 8); }},
Nonsense{"ShortTopic", 1, [](Answer & answer) { answer.add(MessageType::AddTopic, Short{}); }},
Nonsense{"TopicThatNobodyWants", 1, [](Answer & answer) { answer.add(MessageType::AddTopic, simulator_link::AddTopic{}, "sensor_gyro", 11); }},
Nonsense{"SampleOfANumberInBetween", 1, [](Answer & answer)
{
	simulator_link::AddTopic topic{}; topic.id = 5; answer.add(MessageType::Format, Short{}, "sensor_accel:float x;", 21);
	answer.add(MessageType::AddTopic, topic, "sensor_accel", 12); answer.add(MessageType::Data, simulator_link::Data{});
}},
Nonsense{"ShortSample", 3, [](Answer & answer) { answer.add(MessageType::Data, Short{}); }},
Nonsense{"ShortCount", 3, [](Answer & answer) { answer.add(MessageType::Lost, Short{}); }},
Nonsense{"SampleOfNoTopic", 3, [](Answer & answer) { simulator_link::Data data{}; data.id = 7; answer.add(MessageType::Data, data); }},
Nonsense{"SampleOfAnotherSize", 3, [](Answer & answer) { simulator_link::Data data{}; data.id = 1; answer.add(MessageType::Data, data, "x", 1); }},
Nonsense{"SampleOfATopicOfTheProgram", 3, [](Answer & answer) { answer.add(MessageType::Data, simulator_link::Data{}, Bytes(44).data(), 44); }},
Nonsense{"ShortEnd", 3, [](Answer & answer) { answer.add(MessageType::EndOfTurn, Short{}); }, false},
Nonsense{"AnotherSequence", 3, [](Answer & answer) { end(answer, 4000, 2); }, false},
Nonsense{"AnotherTime", 3, [](Answer & answer) { end(answer, 8000, 3); }, false}
			 ), [](const testing::TestParamInfo<Nonsense> &test) { return test.param.text; });
