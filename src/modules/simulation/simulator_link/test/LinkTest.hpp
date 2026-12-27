/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file LinkTest.hpp
 *
 * The side of the simulation program: what it says to PX4, and what it reads in the answers.
 */

#pragma once

#include <link_protocol.hpp>

#include <gtest/gtest.h>

#include <algorithm>
#include <map>
#include <string>
#include <vector>

namespace simulator_link
{

using Bytes = std::vector<uint8_t>;

/** Builds a turn of the program */
class Turn
{
public:
	Turn() { add(Type::Sync, Sync{}); }

	Turn &want(Access access, const std::string &topic, uint8_t instance = 0)
	{
		Want message{};
		message.access = static_cast<uint8_t>(access);
		message.instance = instance;
		add(Type::Want, message, topic.data(), topic.size());
		return *this;
	}

	/** @param size without the padding at the end, as PX4 has it in its description */
	template<typename Sample>
	Turn &data(uint16_t topic, const Sample &sample, size_t size)
	{
		Data message{};
		message.id = topic;
		add(Type::Data, message, &sample, size);
		return *this;
	}

	/** Anything, with a header in front of it */
	Turn &message(uint8_t type, const Bytes &content)
	{
		struct {
			Header header;
		} message{};
		add(static_cast<Type>(type), message, content.data(), content.size());
		return *this;
	}

	/** @param time [us] to go to, 0 if this turn is no step */
	const Bytes &end(uint32_t sequence, uint64_t time = 0)
	{
		EndOfTurn message{};
		message.time = time;
		message.sequence = sequence;
		add(Type::EndOfTurn, message);
		return _bytes;
	}

private:
	template<typename Message>
	void add(Type type, const Message &message, const void *rest = nullptr, size_t size = 0) { Writer<Bytes> {_bytes}.add(type, message, rest, size); }

	Bytes _bytes{};
};

/** @return the bytes of a message in the words of its description, with the messages inside of it */
inline size_t size_in(const std::string &fields, const std::map<std::string, std::string> &formats)
{
	static const std::map<std::string, size_t> sizes{{"uint8_t", 1}, {"int8_t", 1}, {"bool", 1}, {"char", 1}, {"uint16_t", 2}, {"int16_t", 2},
		{"uint32_t", 4}, {"int32_t", 4}, {"float", 4}, {"uint64_t", 8}, {"int64_t", 8}, {"double", 8}};
	size_t total = 0;

	for (size_t begin = 0; begin < fields.size();) {
		std::string type = fields.substr(begin, fields.find(' ', begin) - begin);
		size_t count = 1;

		if (type.back() == ']') {
			count = std::stoul(type.substr(type.find('[') + 1));
			type = type.substr(0, type.find('['));
		}

		if (sizes.count(type) > 0) {
			total += count * sizes.at(type);

		} else if (formats.count(type) > 0) {
			total += count * size_in(formats.at(type), formats);

		} else {
			ADD_FAILURE() << "no description of " << type;
		}

		begin = fields.find(';', begin) + 1;
	}

	return total;
}

/** What PX4 says in a turn */
struct Answer {
	struct Topic {
		std::string name;
		int instance;
	};

	struct Sample {
		uint16_t topic;
		Bytes data;

		template<typename Message>
		Message as() const
		{
			Message message{};
			EXPECT_LE(data.size(), sizeof(message));
			memcpy(&message, data.data(), std::min(data.size(), sizeof(message)));
			return message;
		}
	};

	bool is_complete{false}; ///< from the first byte to the last one
	bool is_ok{false};
	uint32_t sequence{0};
	uint64_t time{0};
	std::map<std::string, std::string> infos{};
	std::map<std::string, std::string> formats{};
	std::map<uint16_t, Topic> topics{};
	std::vector<Sample> samples{};
	std::map<uint16_t, uint32_t> lost{};
	std::vector<std::string> texts{};

	explicit Answer(const Bytes &bytes, bool is_greeting = false)
	{
		is_complete = !bytes.empty()
			      && (is_greeting ? greeting_size(bytes.data(), bytes.size()) : turn_size(bytes.data(), bytes.size())) == bytes.size();
		const size_t begin = is_greeting ? sizeof(FileHeader) : 0;

		for (Reader reader{bytes.data() + begin, bytes.size() - begin}; is_complete && reader.next();) {
			read(reader);
		}
	}

	/** All samples of a topic, the oldest first */
	template<typename Message>
	std::vector<Message> of(uint16_t topic) const
	{
		std::vector<Message> found;

		for (const Sample &sample : samples) {
			if (sample.topic == topic) { found.push_back(sample.as<Message>()); }
		}

		return found;
	}

private:
	template<typename Message>
	static std::string text_behind(const Reader &reader)
	{
		return {reinterpret_cast<const char *>(reader.rest<Message>()), reader.rest_size<Message>()};
	}

	void read(const Reader &reader)
	{
		switch (reader.type()) {
		case Type::Info: {
				KeyValue message{};
				EXPECT_TRUE(reader.get(message));
				const std::string text = text_behind<KeyValue>(reader);
				infos[text.substr(0, message.key_length)] = text.substr(message.key_length);
				break;
			}

		case Type::Format: {
				struct {
					Header header;
				} message{};
				EXPECT_TRUE(reader.get(message));
				const std::string text = text_behind<Header>(reader);
				formats[text.substr(0, text.find(':'))] = text.substr(text.find(':') + 1);
				break;
			}

		case Type::AddTopic: {
				AddTopic message{};
				EXPECT_TRUE(reader.get(message));
				const uint16_t id = message.id; // the messages are packed, so a reference to it would not be aligned
				EXPECT_EQ(topics.count(id), 0u) << "two topics with one number";
				topics[id] = {text_behind<AddTopic>(reader), message.instance};
				break;
			}

		case Type::Data: {
				Data message{};
				EXPECT_TRUE(reader.get(message));
				samples.push_back({message.id, Bytes(reader.rest<Data>(), reader.rest<Data>() + reader.rest_size<Data>())});
				break;
			}

		case Type::Lost: {
				Lost message{};
				EXPECT_TRUE(reader.get(message));
				const uint16_t id = message.id;
				lost[id] += message.count;
				break;
			}

		case Type::Text: {
				Text message{};
				EXPECT_TRUE(reader.get(message));
				texts.push_back(text_behind<Text>(reader));
				break;
			}

		case Type::EndOfTurn: {
				EndOfTurn message{};
				EXPECT_TRUE(reader.get(message));
				is_ok = message.status == static_cast<uint8_t>(Status::Ok);
				sequence = message.sequence;
				time = message.time;
				break;
			}

		case Type::FlagBits:
		case Type::Sync:
		case Type::Want:
			break;
		}
	}
};

} // namespace simulator_link
