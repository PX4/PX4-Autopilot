/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file BadTurns.hpp
 *
 * What a program can say that breaks the rules of the link.
 */

#pragma once

#include "LinkTest.hpp"

#include <random>
#include <utility>

namespace simulator_link
{

/** What the program writes. Its samples are full of noise */
static constexpr const char *SENSORS[] {"sensor_accel", "sensor_gyro", "sensor_mag", "sensor_baro", "sensor_accel_fifo", "sensor_gyro_fifo",
	"distance_sensor", "sensor_gnss", "differential_pressure", "vehicle_visual_odometry"
};

/** Bad turns, always the same ones and in the same order */
class BadTurns
{
public:
	/** @param sizes of the sensors, whose numbers are 0 and so on */
	explicit BadTurns(std::vector<size_t> sizes) : _sizes(std::move(sizes)) {}

	/**
	 * @param next the number that the turn should have
	 * @param now  the time of PX4
	 */
	Bytes make(uint32_t next, uint64_t now)
	{
		const Bytes turn = make(below(14), next, now);
		const bool has_no_beginning = below(10) == 0;
		return has_no_beginning ? Bytes(turn.begin() + sizeof(Sync), turn.end()) : turn;
	}

private:
	uint32_t below(uint32_t limit) { return static_cast<uint32_t>(_random() % limit); }

	Bytes noise(size_t size)
	{
		Bytes bytes(size);

		for (uint8_t &byte : bytes) { byte = static_cast<uint8_t>(_random()); }

		return bytes;
	}

	Bytes make(uint32_t kind, uint32_t next, uint64_t now)
	{
		static const std::vector<std::string> topics{"sensor_accel", "vehicle_command", "actuator_outputs_sim", "vehicle_status", "no_such_topic", "",
				std::string(300, 'x'), std::string("sensor_accel\0", 13), "../../etc"};
		Turn turn;

		switch (kind) {
		case 0: { // noise in the middle. It can have the size of a message that never ends
				Bytes bytes = turn.end(next);
				const Bytes middle = noise(1 + below(5000));
				bytes.insert(bytes.begin() + sizeof(Sync), middle.begin(), middle.end());
				return bytes;
			}

		case 1: { // a size that lies
				Bytes bytes = turn.message('D', {'s', 'h', 'o', 'r', 't'}).end(next);
				bytes[sizeof(Sync)] = bytes[sizeof(Sync) + 1] = 0xff;
				return bytes;
			}

		case 2: // data that nobody has asked for, at any time
			return turn.message('D', noise(2 + below(200))).end(next, (static_cast<uint64_t>(_random()) << 31) + 1);

		case 3: // up to 40 topics, some of them there are
			for (uint32_t i = 1 + below(39); i > 0; i--) {
				const uint8_t access[] {'r', 'w', 'i', 0, 0xff};
				turn.want(static_cast<Access>(access[below(5)]), topics[below(static_cast<uint32_t>(topics.size()))], static_cast<uint8_t>(_random()));
			}

			return turn.end(next);

		case 4: // a message that is too short
			return turn.message(static_cast<uint8_t>("wDFAI"[below(5)]), noise(below(3))).end(next);

		case 5: // messages of another version
			return turn.message('P', noise(1 + below(40))).end(next);

		case 6: // what only PX4 says
			return turn.message('A', noise(20)).message('L', noise(20)).message('l', noise(6)).message('B', noise(40)).end(next);

		case 7: // a wrong number
			return turn.end(static_cast<uint32_t>(_random()));

		case 8: { // a wrong time
				const uint64_t times[] {1, now, now - 1, now + 1000001, 1ull << 40, UINT64_MAX};
				return turn.end(next, times[below(6)]);
			}

		case 9: // an end without contents
			return turn.message('s', {}).end(next);

		case 10: // 200 messages of any kind
			for (int i = 0; i < 200; i++) {
				turn.message(static_cast<uint8_t>(_random()), noise(below(30)));
			}

			return turn.end(next);

		case 11: { // two turns at once
				Bytes bytes = turn.end(next);
				const Bytes second = Turn{}.end(next + 1);
				bytes.insert(bytes.end(), second.begin(), second.end());
				return bytes;
			}

		case 12: { // a good step but for its samples, which have good times and are noise otherwise
				const uint8_t topic = static_cast<uint8_t>(below(static_cast<uint32_t>(_sizes.size())));
				const uint32_t count = 1 + below(5) * below(4);

				for (uint32_t i = 1; i <= count; i++) {
					Bytes data = noise(2 + _sizes[topic]);
					data[0] = topic;
					data[1] = 0;
					const uint64_t times[2] {0, now + 4000 * i / count};
					memcpy(&data[2], times, sizeof(times));
					turn.message('D', data);
				}

				return turn.end(next, now + 4000);
			}

		default: { // the beginning of a message, and then nothing more
				Bytes bytes = turn.end(next);
				bytes.resize(sizeof(Sync) + 1 + below(2));
				return bytes;
			}
		}
	}

	const std::vector<size_t> _sizes;
	std::mt19937 _random{1};
};

} // namespace simulator_link
