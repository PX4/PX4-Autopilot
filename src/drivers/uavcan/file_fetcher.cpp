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

#include "file_fetcher.hpp"

#include <string.h>

#include <px4_platform_common/log.h>

UavcanFileFetcher::UavcanFileFetcher(uavcan::INode &node) :
	_info_client(node),
	_read_client(node),
	_delete_client(node)
{
}

int UavcanFileFetcher::init()
{
	_info_client.setCallback(GetInfoCbBinder(this, &UavcanFileFetcher::get_info_cb));
	_read_client.setCallback(ReadCbBinder(this, &UavcanFileFetcher::read_cb));
	_delete_client.setCallback(DeleteCbBinder(this, &UavcanFileFetcher::delete_cb));

	// the bus belongs to the actuators: the transfers of the fetcher are of the lowest priority
	_info_client.setPriority(uavcan::TransferPriority::OneHigherThanLowest);
	_read_client.setPriority(uavcan::TransferPriority::OneHigherThanLowest);
	_delete_client.setPriority(uavcan::TransferPriority::OneHigherThanLowest);
	return 0;
}

void UavcanFileFetcher::set_state(State state)
{
	_state = state;
	_retries = 0;
}

bool UavcanFileFetcher::fetch(uint8_t node_id, const char *remote_path, Sink &sink, bool delete_after)
{
	if (_state != State::Idle || node_id >= kNumNodes || hrt_absolute_time() < _cooldown_until[node_id]) {
		return false;
	}

	_node_id = node_id;
	strncpy(_remote_path, remote_path, sizeof(_remote_path) - 1);
	_remote_path[sizeof(_remote_path) - 1] = '\0';
	_sink = &sink;
	_sink_open = false;
	_delete_after = delete_after;
	_offset = 0;

	set_state(State::GetInfo);
	send_request();
	return true;
}

void UavcanFileFetcher::send_request()
{
	uavcan::protocol::file::Path path;
	path.path = _remote_path;
	int res = -1;

	switch (_state) {
	case State::GetInfo: {
			FileGetInfo::Request req;
			req.path = path;
			res = _info_client.call(_node_id, req);
			break;
		}

	case State::Read: {
			FileRead::Request req;
			req.path = path;
			req.offset = _offset;
			res = _read_client.call(_node_id, req);
			break;
		}

	case State::Delete: {
			FileDelete::Request req;
			req.path = path;
			res = _delete_client.call(_node_id, req);
			break;
		}

	case State::WaitSink: // nothing to send, update() waits for the sink
	case State::Storing:
	case State::Idle:
		return;
	}

	_retry_pending = res < 0; // not sent: update() tries again, otherwise wait for the callback
	_retry_at = hrt_absolute_time() + kRetryInterval;
}

void UavcanFileFetcher::update()
{
	if (_state == State::Storing) {
		poll_store();

		if (_state == State::Storing && hrt_absolute_time() > _sink_deadline) {
			PX4_WARN("file fetch: the sink of node %u does not store the file", _node_id);
			abort_fetch(kCooldownStorageError);
		}

		return;
	}

	if (_state == State::WaitSink) {
		if (_sink->store_result() == Sink::StoreResult::Failed) {
			abort_fetch(kCooldownStorageError);

		} else if (_sink->ready()) {
			_state = State::Read;
			send_request(); // the next chunk

		} else if (hrt_absolute_time() > _sink_deadline) {
			PX4_WARN("file fetch: the sink of node %u is stuck", _node_id);
			abort_fetch(kCooldownStorageError);
		}

		return;
	}

	if (_state == State::Idle || hrt_absolute_time() < _retry_at) {
		return;
	}

	// nothing came back (the client calls the callback with a failure on timeout), or sending failed
	if (_retry_pending) {
		send_request();
	}
}

void UavcanFileFetcher::retry_or_abort()
{
	if (++_retries > kMaxRetries) {
		PX4_WARN("file fetch: node %u does not answer", _node_id);
		abort_fetch();
		return;
	}

	_retry_pending = true;
	_retry_at = hrt_absolute_time() + kRetryInterval;
}

void UavcanFileFetcher::abort_fetch(hrt_abstime cooldown)
{
	// the file stays on the node, whoever starts fetches decides when to try again
	if (_sink_open) {
		_sink->abort();
		_sink_open = false;
	}

	done(cooldown);
}

void UavcanFileFetcher::done(hrt_abstime cooldown)
{
	_retry_pending = false;
	_cooldown_until[_node_id] = hrt_absolute_time() + cooldown;
	_state = State::Idle;
}

void UavcanFileFetcher::get_info_cb(const uavcan::ServiceCallResult<FileGetInfo> &result)
{
	if (_state != State::GetInfo) {
		return;
	}

	if (!result.isSuccessful()) { // no answer: try again
		retry_or_abort();
		return;
	}

	if (result.getResponse().error.value != 0) { // the node answered, it just has no such file: nothing to retry
		done();
		return;
	}

	if (!_sink->begin(_node_id, result.getResponse().size)) {
		done(kCooldownStorageError);
		return;
	}

	_sink_open = true;
	_offset = 0;
	_file_size = result.getResponse().size;
	set_state(State::Read);
	send_request();
}

void UavcanFileFetcher::read_cb(const uavcan::ServiceCallResult<FileRead> &result)
{
	if (_state != State::Read) {
		return;
	}

	if (!result.isSuccessful() || result.getResponse().error.value != 0) {
		retry_or_abort();
		return;
	}

	const auto &data = result.getResponse().data;
	_sink->write(data.begin(), data.size());
	_offset += data.size();
	_retries = 0;

	if (data.size() < data.capacity()) { // a short chunk is the end of the file
		if (_offset != _file_size) { // the node delivered less or more than it announced
			PX4_WARN("file fetch: node %u delivered %" PRIu32 " bytes, announced %" PRIu64, _node_id, _offset, _file_size);
			abort_fetch(); // the node keeps the file, it is requested again later
			return;
		}

		finish_read();
		return;
	}

	if (_sink->ready()) {
		send_request(); // the next chunk

	} else {
		_state = State::WaitSink; // update() asks the next chunk when the sink is done with this one
		_sink_deadline = hrt_absolute_time() + kSinkTimeout;
	}
}

void UavcanFileFetcher::delete_cb(const uavcan::ServiceCallResult<FileDelete> &result)
{
	if (_state != State::Delete) {
		return;
	}

	// NOT_FOUND: an earlier delete got through and only its response was lost, the node has dropped the file
	if (!result.isSuccessful()
	    || (result.getResponse().error.value != 0 && result.getResponse().error.value != FileError::NOT_FOUND)) {
		retry_or_abort(); // the file is stored, the node keeps it if the delete never arrives
		return;
	}

	done();
}

void UavcanFileFetcher::finish_read()
{
	_sink_open = false; // commit() takes over, it discards the data itself if it fails

	if (!_sink->commit()) {
		done(kCooldownStorageError);
		return;
	}

	_state = State::Storing;
	_sink_deadline = hrt_absolute_time() + kSinkTimeout;
	poll_store();
}

void UavcanFileFetcher::poll_store()
{
	switch (_sink->store_result()) {
	case Sink::StoreResult::Pending:
		return;

	case Sink::StoreResult::Failed:
		done(kCooldownStorageError);
		return;

	case Sink::StoreResult::Stored:
		break;
	}

	if (!_delete_after) {
		done();
		return;
	}

	// only now the node may drop it
	set_state(State::Delete);
	send_request();
}
