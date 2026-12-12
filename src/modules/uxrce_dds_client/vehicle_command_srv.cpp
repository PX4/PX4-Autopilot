/****************************************************************************
 *
 *   Copyright (c) 2023 PX4 Development Team. All rights reserved.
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

#include "vehicle_command_srv.h"
#include <uORB/ucdr/vehicle_command.h>
#include <uORB/ucdr/vehicle_command_ack.h>

VehicleCommandSrv::VehicleCommandSrv(uxrSession *session, uxrStreamId reliable_out_stream_id,
				     uxrStreamId input_stream_id, uxrObjectId participant_id, const char *client_namespace, const uint8_t index) :
	SrvBase(session, reliable_out_stream_id, input_stream_id, participant_id)
{
	uint16_t queue_depth = orb_get_queue_size(ORB_ID(vehicle_command)) * 2; // use a bit larger queue size than internal
	create_replier(input_stream_id, participant_id, index, client_namespace, "vehicle_command", "VehicleCommand",
		       queue_depth);
};

VehicleCommandSrv::~VehicleCommandSrv()
{

};

bool VehicleCommandSrv::process_request(ucdrBuffer *ub, const int64_t time_offset_us, const SampleIdentity *sample_id,
					size_t length)
{
	// The generated deserializer reads fixed offsets without checking bounds.
	// Micro-CDR can copy the request across reliable-stream fragments.
	uint8_t request_data[ucdr_topic_size_vehicle_command()] {};

	if (length < sizeof(request_data) || !ucdr_deserialize_array_uint8_t(ub, request_data, sizeof(request_data))) {
		return false;
	}

	ucdrBuffer request_buffer;
	ucdr_init_buffer(&request_buffer, request_data, sizeof(request_data));
	vehicle_command_s data{};

	if (!ucdr_deserialize_vehicle_command(request_buffer, data, time_offset_us)) {
		return false;
	}

	// Drain older ACKs before adding a request, including equal-time SITL samples.
	process_reply();
	const hrt_abstime now = hrt_absolute_time();

	if (pending_count_ == vehicle_command_ack_s::ORB_QUEUE_LENGTH) {
		vehicle_command_ack_s ack{};
		ack.timestamp = now;
		ack.command = data.command;
		ack.target_system = data.source_system;
		ack.target_component = data.source_component;
		ack.result = vehicle_command_ack_s::VEHICLE_CMD_RESULT_TEMPORARILY_REJECTED;

		if (!send_reply(*sample_id, ack)) {
			PX4_WARN("vehicle_command rejection could not be buffered");
		}

		return false;
	}

	PendingRequest &pending = pending_requests_[pending_count_++];
	pending.sample_id = *sample_id;
	pending.command = data.command;
	pending.source_system = data.source_system;
	pending.source_component = data.source_component;
	// Capture this before publishing: an ACK can be produced immediately.
	pending.sent_timestamp = now;
	pending.reply_ready = false;
	vehicle_command_pub_.publish(data);
	return false;
}

bool VehicleCommandSrv::process_reply()
{
	// Replies that could not enter a full reliable stream stay in their slots.
	unsigned i = 0;

	while (i < pending_count_) {
		if (pending_requests_[i].reply_ready
		    && send_reply(pending_requests_[i].sample_id, pending_requests_[i].reply)) {
			remove_pending_request(i);

		} else {
			++i;
		}
	}

	vehicle_command_ack_s ack{};

	while (vehicle_command_ack_sub_.update(&ack)) {
		for (unsigned index = 0; index < pending_count_; ++index) {
			PendingRequest &pending = pending_requests_[index];

			if (!pending.reply_ready && ack.command == pending.command && ack.timestamp >= pending.sent_timestamp
			    && ack.target_system == pending.source_system && ack.target_component == pending.source_component) {
				// A ROS 2 service has one reply: forward the first ACK, including IN_PROGRESS.
				// Later ACKs are ambiguous if another request has the same command and source.
				pending.reply = ack;
				pending.reply_ready = true;

				if (send_reply(pending.sample_id, pending.reply)) {
					remove_pending_request(index);
				}

				break;
			}
		}
	}

	remove_expired_requests(hrt_absolute_time());
	return false;
}

void VehicleCommandSrv::remove_pending_request(unsigned index)
{
	for (unsigned i = index + 1; i < pending_count_; ++i) {
		pending_requests_[i - 1] = pending_requests_[i];
	}

	--pending_count_;
}

void VehicleCommandSrv::remove_expired_requests(hrt_abstime now)
{
	unsigned i = 0;

	while (i < pending_count_) {
		if (!pending_requests_[i].reply_ready && now >= pending_requests_[i].sent_timestamp
		    && now - pending_requests_[i].sent_timestamp >= REQUEST_TIMEOUT) {
			remove_pending_request(i);

		} else {
			++i;
		}
	}
}

bool VehicleCommandSrv::send_reply(const SampleIdentity &sample_id, const vehicle_command_ack_s &ack)
{
	ucdrBuffer reply_ub;
	uint8_t reply_buffer[ucdr_topic_size_vehicle_command_ack()] {};
	const int64_t time_offset_us = session_->time_offset / 1000; // ns -> us
	ucdr_init_buffer(&reply_ub, reply_buffer, sizeof(reply_buffer));
	ucdr_serialize_vehicle_command_ack(&ack, reply_ub, time_offset_us);
	SampleIdentity reply_id = sample_id;
	return uxr_buffer_reply(session_, reliable_out_stream_id_, replier_id_, &reply_id, reply_buffer,
				sizeof(reply_buffer)) != UXR_INVALID_REQUEST_ID;
}
