/****************************************************************************
 *
 *   Copyright (c) 2016 PX4 Development Team. All rights reserved.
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
 * @file mavlink_ulog.cpp
 * ULog data streaming via MAVLink
 *
 * @author Beat Küng <beat-kueng@gmx.net>
 */

#include "mavlink_ulog.h"
#include <px4_platform_common/log.h>
#include <errno.h>
#include <mathlib/mathlib.h>

bool MavlinkULog::_init = false;
MavlinkULog *MavlinkULog::_instance = nullptr;
px4_sem_t MavlinkULog::_lock;


MavlinkULog::MavlinkULog(int datarate, float max_rate_factor, uint32_t target_system, uint8_t target_component)
	: _target_system(target_system), _target_component(target_component),
	  _max_rate_factor(max_rate_factor),
	  _max_num_messages(math::max(1, (int)ceilf((_rate_calculation_delta_t / 1e6f) * _max_rate_factor * datarate /
				      (MAVLINK_MSG_ID_LOGGING_DATA_LEN + MAVLINK_NUM_NON_PAYLOAD_BYTES)))),
	  _current_rate_factor(max_rate_factor)
{
	// make sure we won't read any old messages
	while (_ulog_stream_sub.update()) {

	}

	_waiting_for_initial_ack = true;
	_last_sent_time = hrt_absolute_time(); //(ab)use this timestamp during initialization
	_next_rate_check = _last_sent_time + _rate_calculation_delta_t;
}

MavlinkULog::~MavlinkULog()
{
	perf_free(_msg_missed_ulog_stream_perf);
}

void MavlinkULog::start_ack_received()
{
	if (_waiting_for_initial_ack) {
		_last_sent_time = 0;
		_waiting_for_initial_ack = false;
		PX4_DEBUG("got logger ack");
	}
}

int MavlinkULog::handle_update(mavlink_channel_t channel)
{
	static_assert(sizeof(ulog_stream_s::data) == MAVLINK_MSG_LOGGING_DATA_FIELD_DATA_LEN,
		      "Invalid uorb ulog_stream.data length");
	static_assert(sizeof(ulog_stream_s::data) == MAVLINK_MSG_LOGGING_DATA_ACKED_FIELD_DATA_LEN,
		      "Invalid uorb ulog_stream.data length");

	if (_waiting_for_initial_ack) {
		if (hrt_elapsed_time(&_last_sent_time) > 3e5) {
			PX4_WARN("no ack from logger (is it running?)");
			return -1;
		}

		return 0;
	}

	// check if we're waiting for an ACK
	if (_last_sent_time) {
		bool check_for_updates = false;

		bool ack_received = false;
		lock();
		ack_received = _ack_received;
		unlock();

		if (ack_received) {
			_last_sent_time = 0;
			check_for_updates = true;

		} else {

			if (hrt_elapsed_time(&_last_sent_time) > ulog_stream_ack_s::ACK_TIMEOUT * 1000) {
				if (++_sent_tries > ulog_stream_ack_s::ACK_MAX_TRIES) {
					return -ETIMEDOUT;

				} else {
					PX4_DEBUG("re-sending ulog mavlink message (try=%i)", _sent_tries);
					_last_sent_time = hrt_absolute_time();

					const ulog_stream_s &ulog_data = _ulog_stream_sub.get();

					mavlink_logging_data_acked_t msg;
					msg.sequence = ulog_data.msg_sequence;
					msg.length = ulog_data.length;
					msg.first_message_offset = ulog_data.first_message_offset;
					msg.target_component = _target_component;
					memcpy(msg.data, ulog_data.data, sizeof(msg.data));
					mavlink_msg_send_struct_target(channel, LOGGING_DATA_ACKED, &msg, _target_system);
				}
			}
		}

		if (!check_for_updates) {
			return 0;
		}
	}


	while ((_current_num_msgs < _max_num_messages) && _ulog_stream_sub.updated()) {
		const unsigned last_generation = _ulog_stream_sub.get_last_generation();
		_ulog_stream_sub.update();

		if (_ulog_stream_sub.get_last_generation() != last_generation + 1) {
			perf_count(_msg_missed_ulog_stream_perf);
		}

		const ulog_stream_s &ulog_data = _ulog_stream_sub.get();

		if (ulog_data.timestamp > 0) {
			if (ulog_data.flags & ulog_stream_s::FLAGS_NEED_ACK) {
				_sent_tries = 1;
				_last_sent_time = hrt_absolute_time();
				lock();
				_wait_for_ack_sequence = ulog_data.msg_sequence;
				_ack_received = false;
				unlock();

				mavlink_logging_data_acked_t msg;
				msg.sequence = ulog_data.msg_sequence;
				msg.length = ulog_data.length;
				msg.first_message_offset = ulog_data.first_message_offset;
				msg.target_component = _target_component;
				memcpy(msg.data, ulog_data.data, sizeof(msg.data));
				mavlink_msg_send_struct_target(channel, LOGGING_DATA_ACKED, &msg, _target_system);

			} else {
				mavlink_logging_data_t msg;
				msg.sequence = ulog_data.msg_sequence;
				msg.length = ulog_data.length;
				msg.first_message_offset = ulog_data.first_message_offset;
				msg.target_component = _target_component;
				memcpy(msg.data, ulog_data.data, sizeof(msg.data));
				mavlink_msg_send_struct_target(channel, LOGGING_DATA, &msg, _target_system);
			}
		}

		++_current_num_msgs;
	}

	//need to update the rate?
	hrt_abstime t = hrt_absolute_time();

	if (t > _next_rate_check) {
		const float current_rate_factor = (_current_num_msgs < _max_num_messages)
						  ? _max_rate_factor * (float)_current_num_msgs / _max_num_messages
						  : _max_rate_factor;

		// display_status() copies this value on the caller's thread; serialize
		// the update with the same lock that protects the object's lifetime.
		lock();
		_current_rate_factor = current_rate_factor;
		unlock();

		_current_num_msgs = 0;
		_next_rate_check = t + _rate_calculation_delta_t;
		PX4_DEBUG("current rate=%.3f (max=%i msgs in %.3fs)", (double)current_rate_factor, _max_num_messages,
			  (double)(_rate_calculation_delta_t / 1e6));
	}

	return 0;
}

void MavlinkULog::initialize()
{
	if (_init) {
		return;
	}

	px4_sem_init(&_lock, 1, 1);
	_init = true;
}

MavlinkULog *MavlinkULog::try_start(int datarate, float max_rate_factor, uint32_t target_system,
				    uint8_t target_component)
{
	MavlinkULog *ret = nullptr;
	bool failed = false;
	lock();

	if (!_instance) {
		ret = _instance = new MavlinkULog(datarate, max_rate_factor, target_system, target_component);

		if (!_instance) {
			failed = true;
		}
	}

	unlock();

	if (failed) {
		PX4_ERR("alloc failed");
	}

	return ret;
}

void MavlinkULog::stop(MavlinkULog *stream)
{
	lock();

	if (stream && stream == _instance) {
		delete _instance;
		_instance = nullptr;
	}

	unlock();
}

void MavlinkULog::handle_ack(MavlinkULog *stream, const mavlink_logging_ack_t &ack)
{
	lock();

	// Make sure the caller's pointer still refers to the live singleton: stop()
	// may have deleted this link's stream and another link may have started one.
	if (stream && stream == _instance && stream->_wait_for_ack_sequence == ack.sequence) {
		stream->_ack_received = true;
		stream->publish_ack(ack.sequence);
	}

	unlock();
}

MavlinkULog *MavlinkULog::get_live_instance(const MavlinkULog *stream)
{
	lock();
	MavlinkULog *ret = (stream != nullptr && stream == _instance) ? _instance : nullptr;
	unlock();
	return ret;
}

void MavlinkULog::start_ack(MavlinkULog *stream)
{
	lock();

	if (stream != nullptr && stream == _instance) {
		stream->start_ack_received();
	}

	unlock();
}

bool MavlinkULog::get_data_rates(const MavlinkULog *stream, float &current_data_rate, float &maximum_data_rate)
{
	lock();

	// _lock also protects deletion in stop(), so the dereference below cannot
	// race with the object being freed.
	const bool valid = stream && stream == _instance;

	if (valid) {
		current_data_rate = stream->_current_rate_factor;
		maximum_data_rate = stream->_max_rate_factor;
	}

	unlock();
	return valid;
}

void MavlinkULog::publish_ack(uint16_t sequence)
{
	ulog_stream_ack_s ack;
	ack.timestamp = hrt_absolute_time();
	ack.msg_sequence = sequence;

	_ulog_stream_ack_pub.publish(ack);
}
