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

/**
 * @file LinkSession.hpp
 *
 * PX4's side of the link: gets a turn of the simulation program, does what it says and returns the answer. It has no
 * thread and no connection of its own, so it is the same for a socket and a function call.
 */

#pragma once

#include "SensorInput.hpp"
#include "link_protocol.hpp"

#include <map>
#include <memory>
#include <vector>

#include <drivers/drv_hrt.h>
#include <containers/Bitset.hpp>
#include <lib/failure_injection/FailureInjection.hpp>
#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/topics/actuator_outputs.h>
#include <uORB/topics/esc_status.h>
#include <uORB/topics/uORBTopics.hpp>

class LinkSession
{
public:
	using Bytes = std::vector<uint8_t>;

	LinkSession();
	~LinkSession(); ///< px4 keeps its session until it ends, but a test has one after the other

	LinkSession(const LinkSession &) = delete;
	LinkSession &operator=(const LinkSession &) = delete;

	/** The first turn: who speaks here */
	const Bytes &greet();

	/**
	 * Answer a complete turn. It takes effect as a whole or not at all.
	 * With a step this returns when the work queues and the logger have nothing left to do at the new time. Threads that sleep until
	 * a time, such as commander and navigator, can still be at work then, and so can what a timer has started.
	 */
	const Bytes &answer(const uint8_t *turn, size_t size);

	/*
	 * The boot. The first turn of the program says which sensors it brings, and only then do the modules start. The second
	 * turn is answered when the startup script has ended. So PX4 starts from the same state over every connection.
	 */

	/** The first turn has been answered: the modules can start */
	static bool has_topics_of_program();

	/** `simulator_link start` waits for the first turn, or has got it. A program that has PX4 inside sends it now */
	static void set_waiting();
	static bool is_waiting();

	/** The startup script has ended. Whoever calls answer() waits for this before the second turn */
	static void set_booted();
	static bool is_booted();

private:
	/** Gives every sample that is still in the queue of a topic, the oldest first */
	class TopicReader : public uORB::Subscription
	{
	public:
		using uORB::Subscription::Subscription;

		/** @param lost samples that were overwritten in between. @return false if there is no new one */
		bool read(void *sample, unsigned &lost);
	};

	struct Topic {
		const orb_metadata *meta;
		int instance;
		bool owns_instance;
		TopicReader reader;                  ///< of a topic that the program reads
		std::unique_ptr<SensorInput> sensor; ///< of one that it writes, if that is a sensor
		orb_advert_t publication;            ///< and if not
		int samples{0};                      ///< in the turn
		uint64_t last_sample_time{0};        ///< of the last one of them
	};

	/** The beginning of a sample. Not every topic has the second one */
	struct Times {
		uint64_t timestamp;
		uint64_t timestamp_sample;
	};

	/** @return why the turn cannot be done, or nullptr */
	const char *check(const uint8_t *turn, size_t size);
	const char *check_data(const simulator_link::Reader &message);
	const char *check_number_of_samples(const Topic &topic);
	void apply(const uint8_t *turn, size_t size);

	void open_topic(const simulator_link::Reader &message);
	void add_formats();
	void add_topics(size_t first);
	void step(const uint8_t *turn, size_t size);
	void publish_esc_status();
	Times load(const simulator_link::Reader &message, const Topic &topic);
	void add_new_samples();
	void add_info(const char *key, const void *value, size_t size);
	void add_text(char level, const char *text);
	void end_turn(simulator_link::Status status);

	Bytes _answer{};
	Bytes _sample{};
	simulator_link::Writer<Bytes> _writer{_answer};
	std::vector<std::unique_ptr<Topic>> _topics{};
	px4::Bitset<ORB_TOPICS_COUNT> _new_formats{};
	px4::Bitset<ORB_TOPICS_COUNT> _known_formats{};
	px4::Bitset<ORB_TOPICS_COUNT> _has_sample_time{}; ///< timestamp_sample, which is always the second field
	std::map<orb_id_size_t, std::vector<size_t>> _bools{}; ///< where a topic has them
	int32_t _output_functions[actuator_outputs_s::NUM_ACTUATOR_OUTPUTS] {}; ///< of actuator_outputs_sim, 101 is motor 1
	uORB::Subscription _outputs_sub{ORB_ID(actuator_outputs_sim)};
	uORB::Publication<esc_status_s> _esc_status_pub{ORB_ID(esc_status)};
	failure_injection::Config _failures{};
	simulator_link::EndOfTurn _end{}; ///< of the program's turn
	uint32_t _sequence{0};            ///< of the last turn in the right order
	char _problem[160] {};            ///< why a turn is refused, if the text needs a name
};
