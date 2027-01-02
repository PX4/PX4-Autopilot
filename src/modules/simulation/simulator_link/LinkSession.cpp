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

#include "LinkSession.hpp"

#include <algorithm>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <lib/mathlib/mathlib.h>
#include <lib/parameters/param.h>
#include <lib/version/version.h>
#include <px4_platform_common/atomic.h>
#include <px4_platform_common/time.h>
#include <uORB/topics/sensor_gnss.h>
#include <uORB/topics/sensor_gyro.h>
#include <uORB/topics/sensor_gyro_fifo.h>
#include <uORB/uORBMessageFields.hpp>

using namespace simulator_link;
using namespace time_literals;

// Longer jumps are a mistake in the time base, such as UTC. Timers would run once for every period in between.
static constexpr hrt_abstime LONGEST_STEP = 1_s;

static constexpr size_t MOST_TOPICS = 500;

namespace
{

px4::atomic<bool> has_topics{false};
px4::atomic<bool> booted{false};
px4::atomic<bool> waiting{false};

} // namespace

/** @param fields as in a ULog file, "uint64_t timestamp;bool[2] valid;". @return the places of all bool, up to a message inside of this one */
static std::vector<size_t> find_bools(const char *fields)
{
	static constexpr struct {
		const char *name;
		size_t size;
	} TYPES[] {{"bool", 1}, {"char", 1}, {"int8_t", 1}, {"uint8_t", 1}, {"int16_t", 2}, {"uint16_t", 2}, {"int32_t", 4}, {"uint32_t", 4},
		{"float", 4}, {"int64_t", 8}, {"uint64_t", 8}, {"double", 8}
	};
	std::vector<size_t> places;

	for (size_t place = 0; *fields != '\0'; fields = strchr(fields, ';') + 1) {
		const size_t length = strcspn(fields, " [");
		const auto type = std::find_if(std::begin(TYPES), std::end(TYPES), [&](const auto & known) {
			return strlen(known.name) == length && strncmp(known.name, fields, length) == 0;
		});

		if (type == std::end(TYPES)) {
			break;
		}

		for (long i = (fields[length] == '[') ? strtol(&fields[length + 1], nullptr, 10) : 1; i > 0; i--) {
			if (type == std::begin(TYPES)) {
				places.push_back(place);
			}

			place += type->size;
		}
	}

	return places;
}

static bool is_gyroscope(const orb_metadata *topic) { return topic == ORB_ID(sensor_gyro) || topic == ORB_ID(sensor_gyro_fifo); }

bool LinkSession::has_topics_of_program() { return has_topics.load(); }
void LinkSession::set_waiting() { waiting.store(true); }
bool LinkSession::is_waiting() { return waiting.load(); }
void LinkSession::set_booted() { booted.store(true); }
bool LinkSession::is_booted() { return booted.load(); }

LinkSession::LinkSession()
{
	for (int i = 0; i < actuator_outputs_s::NUM_ACTUATOR_OUTPUTS; i++) {
		char name[17];
		snprintf(name, sizeof(name), "PWM_MAIN_FUNC%d", i + 1);
		param_get(param_find(name), &_output_functions[i]);
	}
}

LinkSession::~LinkSession()
{
	for (const auto &topic : _topics) {
		if (topic->owns_instance && topic->publication != nullptr) { // others may publish on instance 0 too
			orb_unadvertise(topic->publication);
		}
	}
}

const LinkSession::Bytes &LinkSession::greet()
{
	_answer.clear();
	FileHeader file_header{};
	file_header.timestamp = hrt_absolute_time();
	_writer.append(&file_header, sizeof(file_header));

	struct {
		Header header;
		uint8_t flags[40];
	} flag_bits {}; // a ULog file has to have it, all bits are zero
	static_assert(sizeof(flag_bits) == sizeof(Header) + 40, "no padding, it goes out as it is");
	_writer.add(Type::FlagBits, flag_bits);

	char key[40];
	const char *const version = px4_firmware_version_string();
	snprintf(key, sizeof(key), "char[%zu] ver_sw", strlen(version));
	add_info(key, version, strlen(version));
	const uint32_t release = px4_firmware_version();
	add_info("uint32_t ver_sw_release", &release, sizeof(release));
	add_info("uint32_t link_version", &PROTOCOL_VERSION, sizeof(PROTOCOL_VERSION));
	end_turn(Status::Ok);
	return _answer;
}

const LinkSession::Bytes &LinkSession::answer(const uint8_t *turn, size_t size)
{
	_answer.clear();
	_writer.add(Type::Sync, Sync{});

	if (const char *const problem = check(turn, size)) {
		add_text('3', problem);
		end_turn(Status::Refused);

	} else {
		apply(turn, size);
		end_turn(Status::Ok);
	}

	has_topics.store(true);
	return _answer;
}

const char *LinkSession::check(const uint8_t *turn, size_t size)
{
	_end = {};

	for (Reader reader{turn, size}; reader.next();) {
		if (reader.type() == Type::EndOfTurn && !reader.get(_end)) {
			return "incomplete end";
		}
	}

	if (_end.sequence != _sequence + 1) {
		return "this turn is not the next one";
	}

	_sequence = _end.sequence; // also if it is refused for another reason
	const hrt_abstime now = hrt_absolute_time();

	if (_end.time != 0 && !is_booted()) { // the startup script would wait for the next step, and that one for the script
		return "the first turn is no step, because time stands still while PX4 boots";
	}

	if (_end.time != 0 && _end.time <= now) {
		return "time has to move forward";
	}

	if (_end.time > now + LONGEST_STEP) {
		return "a step is at most 1 s long, and time starts at 0 when PX4 starts";
	}

	for (const auto &topic : _topics) {
		topic->samples = 0;
	}

	size_t topics = _topics.size();

	for (Reader reader{turn, size}; reader.next();) {
		if (reader.type() == Type::Data) {
			if (const char *const problem = check_data(reader)) {
				return problem;
			}

		} else if (reader.type() == Type::Want) {
			Want want{};

			if (!reader.get(want) || want.access == 0 || strchr("rwi", want.access) == nullptr) {
				return "incomplete request for a topic";
			}

			if (++topics > MOST_TOPICS) {
				return "too many topics";
			}

			static constexpr char OUTPUTS[] = "actuator_outputs_sim";
			const bool is_outputs = reader.rest_size<Want>() == strlen(OUTPUTS) && memcmp(reader.rest<Want>(), OUTPUTS, strlen(OUTPUTS)) == 0;

			// Without a function for any output pwm_out_sim publishes nothing, and the program would wait for its motors
			if (is_outputs && std::count(std::begin(_output_functions), std::end(_output_functions), 0) == actuator_outputs_s::NUM_ACTUATOR_OUTPUTS) {
				const char *const airframe = getenv("PX4_SIM_MODEL");
				snprintf(_problem, sizeof(_problem), "%s: no simulated motors, PWM_MAIN_FUNC1 to 16 are 0. "
					 "PX4_PARAM_PWM_MAIN_FUNC1=101 and so on gives it some", airframe ? airframe : "this airframe");
				return _problem;
			}
		}
	}

	for (const auto &topic : _topics) {
		if (const char *const problem = check_number_of_samples(*topic)) {
			return problem;
		}
	}

	return nullptr;
}

/** Those that PX4 cannot use would be lost without a word */
const char *LinkSession::check_number_of_samples(const Topic &topic)
{
	if (topic.samples > topic.meta->o_queue) {
		snprintf(_problem, sizeof(_problem), "%s: %d samples in one step, its queue holds %d", topic.meta->o_name, topic.samples,
			 topic.meta->o_queue);
		return _problem;
	}

	if (is_gyroscope(topic.meta) && topic.samples > 1) {
		// The IMU gets integrated over this time, and in a step that is longer there would be more than the one integral that PX4 makes
		int32_t rate = 0;
		param_get(param_find("IMU_INTEG_RATE"), &rate);
		const hrt_abstime step = _end.time - hrt_absolute_time();

		if (step * rate > 1_s) {
			char other_way[40] = "";

			if (step <= 20_ms) { // VehicleIMU takes no rate below 50 Hz
				snprintf(other_way, sizeof(other_way), " or set IMU_INTEG_RATE to %d", static_cast<int>(1_s / step));
			}

			snprintf(_problem, sizeof(_problem), "%s: %d samples in a step of %.1f ms, use one sensor_gyro_fifo%s",
				 topic.meta->o_name, topic.samples, step / 1e3, other_way);
			return _problem;
		}
	}

	return nullptr;
}

const char *LinkSession::check_data(const Reader &message)
{
	Data data{};

	if (!message.get(data) || data.id >= _topics.size()
	    || (_topics[data.id]->sensor == nullptr && _topics[data.id]->publication == nullptr)) {
		return "data for a topic that is not open for writing";
	}

	Topic &topic = *_topics[data.id];
	const bool has_right_size = message.rest_size<Data>() == topic.meta->o_size_no_padding;
	const Times times = has_right_size ? load(message, topic) : Times{};
	const bool is_newer = ++topic.samples == 1 || times.timestamp_sample > topic.last_sample_time;
	topic.last_sample_time = times.timestamp_sample;
	const char *problem = nullptr;

	if (!has_right_size) {
		problem = "data with another size than the topic";

	} else if (_end.time == 0) {
		problem = "data needs a step";

	} else if (times.timestamp > _end.time || times.timestamp_sample > _end.time) {
		problem = "a time that is later than the step";

	} else if (topic.sensor != nullptr) {
		problem = is_newer ? topic.sensor->check(_sample.data()) : "each sample of a step needs a later timestamp_sample than the one before";
	}

	if (problem == nullptr) {
		return nullptr;
	}

	snprintf(_problem, sizeof(_problem), "%s: %s", topic.meta->o_name, problem);
	return _problem;
}

void LinkSession::apply(const uint8_t *turn, size_t size)
{
	const size_t known_topics = _topics.size();

	for (Reader reader{turn, size}; reader.next();) {
		if (reader.type() == Type::Want) {
			open_topic(reader);
		}
	}

	add_formats();
	add_topics(known_topics);

	if (_end.time > 0) {
		step(turn, size);
	}

	add_new_samples();
}

void LinkSession::open_topic(const Reader &message)
{
	Want want{};
	message.get(want);
	const char *const name = reinterpret_cast<const char *>(message.rest<Want>());
	const size_t length = message.rest_size<Want>();
	const orb_metadata *const *const all = orb_get_topics();
	const orb_metadata *const *const end = all + orb_topics_count();
	const orb_metadata *const *const found = std::find_if(all, end, [&](const orb_metadata * meta) {
		return strlen(meta->o_name) == length && memcmp(meta->o_name, name, length) == 0;
	});
	char text[100];

	if (found == end) {
		snprintf(text, sizeof(text), "no topic %.*s", static_cast<int>(length), name);
		add_text('4', text);
		return;
	}

	const orb_metadata *const meta = *found;
	const Access access = static_cast<Access>(want.access);
	bool is_open = access == Access::Read;
	std::unique_ptr<Topic> topic{new Topic{
			meta, want.instance, access == Access::WriteInstance, TopicReader{is_open ? meta : nullptr, want.instance}, nullptr, nullptr
		}};

	if (!is_open) {
		topic->sensor = SensorInput::make(meta);

		if (topic->sensor != nullptr) {
			topic->instance = topic->sensor->get_instance();
			is_open = topic->instance >= 0;

		} else {
			topic->instance = 0;
			topic->publication = orb_advertise_multi(meta, nullptr, topic->owns_instance ? &topic->instance : nullptr);
			is_open = topic->publication != nullptr;
		}
	}

	if (!is_open) {
		snprintf(text, sizeof(text), "no instance left of %s", meta->o_name);
		add_text('4', text);
		return;
	}

	if (!_known_formats[meta->o_id]) {
		_new_formats.set(meta->o_id);
		_known_formats.set(meta->o_id);
	}

	_topics.push_back(std::move(topic));
}

/** In the order in which the program has asked for them */
void LinkSession::add_topics(size_t first)
{
	for (size_t id = first; id < _topics.size(); id++) {
		const Topic &topic = *_topics[id];
		AddTopic message{};
		message.instance = static_cast<uint8_t>(topic.instance);
		message.id = static_cast<uint16_t>(id);
		_writer.add(Type::AddTopic, message, topic.meta->o_name, strlen(topic.meta->o_name));
	}
}

void LinkSession::add_formats()
{
	if (_new_formats.count() == 0) {
		return;
	}

	static constexpr char BOTH_TIMES[] = "uint64_t timestamp;uint64_t timestamp_sample;";
	char buffer[uORB::orb_untokenized_fields_max_length + 200]; // the logger needs up to 150 more than the longest format
	uORB::MessageFormatReader reader{buffer, sizeof(buffer)};

	for (auto state = reader.readMore(); state != uORB::MessageFormatReader::State::Complete
	     && state != uORB::MessageFormatReader::State::Failure; state = reader.readMore()) {

		if (state != uORB::MessageFormatReader::State::FormatComplete) {
			continue;
		}

		const unsigned leftover = reader.moveLeftoverToBufferEnd();
		int length = 0;

		for (const orb_id_size_t id : reader.orbIDs()) {
			if (!_new_formats[id]) {
				continue;
			}

			if (length == 0) { // the same for all of them
				length = uORB::MessageFormatReader::expandMessageFormat(buffer, reader.formatLength(), sizeof(buffer) - leftover);
			}

			for (const orb_id_size_t nested : reader.orbIDsDependencies()) { // they come later in the list
				_new_formats.set(nested);
				_known_formats.set(nested);
			}

			_new_formats.set(id, false);
			_has_sample_time.set(id, strncmp(buffer, BOTH_TIMES, sizeof(BOTH_TIMES) - 1) == 0);
			_bools[id] = find_bools(buffer);

			Bytes format;
			Writer<Bytes> text{format};
			const char *const name = get_orb_meta(static_cast<ORB_ID>(id))->o_name;
			text.append(name, strlen(name));
			text.append(":", 1);
			text.append(buffer, std::max(length, 0));

			struct {
				Header header;
			} message{};
			_writer.add(Type::Format, message, format.data(), format.size());
		}

		reader.clearFormatAndRestoreLeftover();
	}
}

void LinkSession::step(const uint8_t *turn, size_t size)
{
	// Threads that belong to the step can still be busy with the boot, or with something from outside
	px4_lockstep_wait_for_components();

	struct timespec ts;
	abstime_to_ts(&ts, _end.time);
	px4_clock_settime(CLOCK_MONOTONIC, &ts);
	publish_esc_status();

	// The gyroscopes last. PX4 integrates the IMU when they come, and what is not there by then has to wait for the next step
	for (const bool is_last : {false, true}) {
		for (Reader reader{turn, size}; reader.next();) {
			if (reader.type() != Type::Data) {
				continue;
			}

			Data data{};
			reader.get(data);
			const Topic &topic = *_topics[data.id];

			if (is_gyroscope(topic.meta) != is_last) {
				continue;
			}

			load(reader, topic);

			if (topic.sensor != nullptr) {
				topic.sensor->publish(_sample.data());

			} else {
				orb_publish(topic.meta, topic.publication, _sample.data());
			}
		}
	}

	px4_lockstep_wait_for_components();
}

/** What ESCs say about the last outputs, as in simulator_mavlink. `failure esc` acts on it */
void LinkSession::publish_esc_status()
{
	actuator_outputs_s outputs{};

	if (!_outputs_sub.update(&outputs) || (!_esc_status_pub.advertised() && orb_exists(ORB_ID(esc_status), 0) == PX4_OK)) {
		return; // nothing new, or somebody else has the ESCs
	}

	esc_status_s status{};
	status.timestamp = hrt_absolute_time();

	for (int i = 0; i < actuator_outputs_s::NUM_ACTUATOR_OUTPUTS; i++) {
		const int motor = _output_functions[i] - esc_report_s::ACTUATOR_FUNCTION_MOTOR1;

		if (motor >= 0 && motor < esc_status_s::CONNECTED_ESC_MAX) {
			status.esc[motor].timestamp = status.timestamp;
			status.esc[motor].actuator_function = static_cast<uint8_t>(_output_functions[i]);
			status.esc[motor].esc_rpm = static_cast<int32_t>(outputs.output[i] * 6000.f);
			status.esc_count = math::max(status.esc_count, static_cast<uint8_t>(motor + 1));
			status.esc_online_flags |= 1u << motor;
		}
	}

	status.esc_armed_flags = status.esc_online_flags;
	_failures.update();
	_esc_status_pub.publish(failure_injection::process_esc(_failures, status));
}

/**
 * Copy the sample of a data message to _sample. A time of 0 becomes that of the step, except for the measurement of a GNSS
 * receiver: there it means that the delay is not known (SENS_GNSS0_DELAY).
 */
LinkSession::Times LinkSession::load(const Reader &message, const Topic &topic)
{
	_sample.assign(topic.meta->o_size, 0);
	memcpy(_sample.data(), message.rest<Data>(), topic.meta->o_size_no_padding);

	for (const size_t place : _bools[topic.meta->o_id]) {
		_sample[place] = _sample[place] != 0; // the compiler relies on 0 and 1, and a program without bool can write anything
	}

	Times times{};
	const size_t size = _has_sample_time[topic.meta->o_id] ? sizeof(times) : sizeof(times.timestamp);
	memcpy(&times, _sample.data(), size);
	times.timestamp = (times.timestamp != 0) ? times.timestamp : _end.time;
	times.timestamp_sample = (times.timestamp_sample != 0 || topic.meta == ORB_ID(sensor_gnss)) ? times.timestamp_sample : _end.time;
	memcpy(_sample.data(), &times, size);
	return times;
}

void LinkSession::add_new_samples()
{
	for (size_t id = 0; id < _topics.size(); id++) {
		Topic &topic = *_topics[id];
		_sample.resize(topic.meta->o_size);
		unsigned lost = 0;

		while (topic.reader.read(_sample.data(), lost)) {
			if (lost > 0) {
				Lost report{};
				report.id = static_cast<uint16_t>(id);
				report.count = lost;
				_writer.add(Type::Lost, report);
			}

			Data data{};
			data.id = static_cast<uint16_t>(id);
			_writer.add(Type::Data, data, _sample.data(), topic.meta->o_size_no_padding);
		}
	}
}

bool LinkSession::TopicReader::read(void *sample, unsigned &lost)
{
	if (!valid()) {
		if (!subscribe()) { // update() would try it again, and find a topic that another thread has just made
			return false;
		}

		_last_generation = 0; // the program has asked for it before it existed, so all of it is new
	}

	const unsigned last = _last_generation;

	if (!update(sample)) {
		return false;
	}

	lost = _last_generation - last - 1;
	return true;
}

void LinkSession::add_info(const char *key, const void *value, size_t size)
{
	Bytes rest;
	Writer<Bytes> writer{rest};
	writer.append(key, strlen(key));
	writer.append(value, size);
	KeyValue info{};
	info.key_length = static_cast<uint8_t>(strlen(key));
	_writer.add(Type::Info, info, rest.data(), rest.size());
}

void LinkSession::add_text(char level, const char *text)
{
	Text message{};
	message.level = level;
	message.timestamp = hrt_absolute_time();
	_writer.add(Type::Text, message, text, strlen(text));
}

void LinkSession::end_turn(Status status)
{
	EndOfTurn end{};
	end.time = hrt_absolute_time();
	end.sequence = _end.sequence;
	end.status = static_cast<uint8_t>(status);
	_writer.add(Type::EndOfTurn, end);
}
