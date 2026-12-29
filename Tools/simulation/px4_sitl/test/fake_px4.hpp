/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file fake_px4.hpp
 *
 * PX4's side of the link without PX4. It knows a few topics, and what a program writes comes back to those who read the same topic.
 */
#pragma once

#include <link_protocol.hpp>

#include <algorithm>
#include <cstring>
#include <map>
#include <string>
#include <vector>

using Bytes = std::vector<uint8_t>;

class FakePx4
{
public:
	// What a test can change
	uint32_t link_version{simulator_link::PROTOCOL_VERSION};
	std::map<std::string, std::string> formats{
		{"sensor_accel", "uint64_t timestamp;uint64_t timestamp_sample;uint32_t device_id;float x;float y;float z;float temperature;uint32_t error_count;"},
		{"sensor_baro", "uint64_t timestamp;uint64_t timestamp_sample;uint32_t device_id;float pressure;float temperature;uint32_t error_count;"},
		{"vehicle_status", "uint64_t timestamp;uint64_t armed_time;uint8_t arming_state;uint8_t[7] _padding0;"},
		{"esc_status", "uint64_t timestamp;esc_report[8] esc;"},
	};
	std::string refusal{};     ///< why it refuses the next turn
	std::string text{};        ///< that it says in the next turn
	uint32_t lost{0};          ///< samples of each topic, in the next step
	uint8_t first_instance{0}; ///< that a sensor of the program gets

	// What a test can look at
	struct Topic {
		std::string name;
		char access;
		int instance;
		Bytes last; ///< sample that the program has written
	};
	std::vector<Topic> topics{}; ///< in the order in which the program has named them

	Bytes greet() const
	{
		Bytes bytes;
		Writer writer{bytes};
		const simulator_link::FileHeader file{};
		writer.append(&file, sizeof(file));
		add_info(writer, "uint32_t link_version", &link_version, sizeof(link_version));
		add_info(writer, "char[5] sys_name", "PX4  ", 5);
		const uint32_t version = 0x011300FF;
		add_info(writer, "uint32_t ver_sw_release", &version, sizeof(version));
		simulator_link::EndOfTurn end{};
		end.time = _time;
		writer.add(Type::EndOfTurn, end);
		return bytes;
	}

	Bytes answer(const Bytes &turn)
	{
		Bytes bytes, samples;
		Writer writer{bytes}, sample_writer{samples};
		writer.add(Type::Sync, simulator_link::Sync{});
		simulator_link::EndOfTurn end{};

		for (simulator_link::Reader message{turn.data(), turn.size()}; message.next();) {
			if (message.type() == Type::EndOfTurn) { message.get(end); }
		}

		const bool is_refused = !refusal.empty();
		_time = (end.time > 0 && !is_refused) ? end.time : _time;

		for (simulator_link::Reader message{turn.data(), turn.size()}; message.next() && !is_refused;) {
			if (message.type() == Type::Want) { meet(message, writer); }

			if (message.type() == Type::Data) { publish(message, sample_writer); }
		}

		for (std::size_t i = 0; i < topics.size() && lost > 0; i++) {
			simulator_link::Lost message{};
			message.id = static_cast<uint16_t>(i);
			message.count = lost;

			if (topics[i].access == 'r') { writer.add(Type::Lost, message); }
		}

		const std::string words = refusal + text;

		if (!words.empty()) { writer.add(Type::Text, simulator_link::Text{}, words.data(), words.size()); }

		writer.append(samples.data(), samples.size());
		end.time = _time;
		end.status = static_cast<uint8_t>(is_refused ? simulator_link::Status::Refused : simulator_link::Status::Ok);
		writer.add(Type::EndOfTurn, end);
		refusal.clear();
		text.clear();
		lost = 0;
		return bytes;
	}

private:
	using Type = simulator_link::Type;
	using Writer = simulator_link::Writer<Bytes>;

	static void add_info(Writer &writer, const std::string &key, const void *value, std::size_t size)
	{
		simulator_link::KeyValue info{};
		info.key_length = static_cast<uint8_t>(key.size());
		const std::string rest = key + std::string{static_cast<const char *>(value), size};
		writer.add(Type::Info, info, rest.data(), rest.size());
	}

	void meet(const simulator_link::Reader &message, Writer &writer)
	{
		simulator_link::Want want{};
		message.get(want);
		const std::string name{reinterpret_cast<const char *>(message.rest<simulator_link::Want>()), message.rest_size<simulator_link::Want>()};

		if (formats.count(name) == 0) { return; }

		struct Format {
			simulator_link::Header header;
		};

		const std::string format = name + ':' + formats[name];

		writer.add(Type::Format, Format{}, format.data(), format.size());

		simulator_link::AddTopic topic{};
		topic.id = static_cast<uint16_t>(topics.size());
		topic.instance = static_cast<uint8_t>(want.instance + (want.access == 'i' ? first_instance : 0));
		writer.add(Type::AddTopic, topic, name.data(), name.size());
		topics.push_back({name, static_cast<char>(want.access), want.instance, {}});
	}

	/** A sample without a time gets that of the step */
	void publish(const simulator_link::Reader &message, Writer &writer)
	{
		simulator_link::Data data{};
		message.get(data);
		Topic &topic = topics.at(data.id);
		topic.last.assign(message.rest<simulator_link::Data>(), message.rest<simulator_link::Data>() + message.rest_size<simulator_link::Data>());

		if (std::count(topic.last.begin(), topic.last.begin() + 8, uint8_t{0}) == 8) { std::memcpy(topic.last.data(), &_time, sizeof(_time)); }

		for (std::size_t i = 0; i < topics.size(); i++) {
			data.id = static_cast<uint16_t>(i);

			if (topics[i].access == 'r' && topics[i].name == topic.name && topics[i].instance == topic.instance) {
				writer.add(Type::Data, data, topic.last.data(), topic.last.size());
			}
		}
	}

	uint64_t _time{1}; ///< [us] it does not stand at 0 in the boot
};
