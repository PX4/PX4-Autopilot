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

/**
 * @file DatamanClient.cpp
 */

#include <dataman_client/DatamanClient.hpp>

#include <px4_platform_common/atomic.h>
#include <unistd.h>

namespace
{

// Simulated time may stand still between operations, including two writes to the same item.
void assignRequestId(dataman_request_s &request)
{
	static px4::atomic<uint32_t> next_id{1};
	uint32_t id = next_id.fetch_add(1);

	if (id == 0) {
		id = next_id.fetch_add(1);
	}

	static_assert(sizeof(request.request_id) == sizeof(id));
	memcpy(request.request_id, &id, sizeof(id));
}

bool matches(const dataman_request_s &request, const dataman_response_s &response)
{
	if ((request.request_type & ~dataman_request_s::RETRY) != response.request_type ||
	    request.item != response.item || request.index != response.index ||
	    memcmp(request.request_id, response.request_id, sizeof(request.request_id)) != 0) {
		return false;
	}

	if (response.request_type == DM_GET_ID) {
		return memcmp(&request.timestamp, response.data, sizeof(request.timestamp)) == 0;
	}

	return response.client_id == request.client_id;
}

constexpr hrt_abstime retryInterval(uint8_t type)
{
	switch (type & ~dataman_request_s::RETRY) {
	case DM_GET_ID:
		return 100_ms;

	case DM_READ:
		return 250_ms;

	default:
		return 1_s;
	}
}

} // namespace

DatamanClient::DatamanClient()
{
	_sync_perf = perf_alloc(PC_ELAPSED, "DatamanClient: sync");

	_dataman_request_pub.advertise();
	_dataman_response_sub = orb_subscribe(ORB_ID(dataman_response));

	if (!orb_sub_valid(_dataman_response_sub)) {
		PX4_ERR("Failed to subscribe (%i)", errno);

	} else {
		// make sure we don't get any stale response by doing an orb_copy
		dataman_response_s response{};
		orb_copy(ORB_ID(dataman_response), _dataman_response_sub, &response);

		_fds.fd = _dataman_response_sub;
		_fds.events = POLLIN;

		hrt_abstime timestamp = hrt_absolute_time();

		dataman_request_s request{};
		request.timestamp = timestamp;
		request.request_type = DM_GET_ID;
		// Different processes can start their request counters at the same time.
		request.index = static_cast<uint32_t>(getpid());
		request.client_id = CLIENT_ID_NOT_SET;

		bool success = syncHandler(request, response, timestamp, 1000_ms);

		if (success && (response.client_id > CLIENT_ID_NOT_SET)) {

			_client_id = response.client_id;

		} else {
			PX4_ERR("Failed to get client ID!");
		}
	}
}

DatamanClient::~DatamanClient()
{
	perf_free(_sync_perf);

	if (orb_sub_valid(_dataman_response_sub)) {
		orb_unsubscribe(_dataman_response_sub);
	}
}

bool DatamanClient::nextResponse(dataman_response_s &response)
{
	bool updated = false;
	return orb_check(_dataman_response_sub, &updated) == 0 && updated
	       && orb_copy(ORB_ID(dataman_response), _dataman_response_sub, &response) == 0;
}

bool DatamanClient::syncHandler(dataman_request_s &request, dataman_response_s &response,
				const hrt_abstime &start_time, hrt_abstime timeout)
{
	perf_begin(_sync_perf);
	assignRequestId(request);
	const hrt_abstime interval = retryInterval(request.request_type);
	hrt_abstime last_request = hrt_absolute_time();
	_dataman_request_pub.publish(request);

	for (;;) {
		// This client can have an asynchronous cache read outstanding on the same subscription.
		for (int i = 0; i < dataman_response_s::ORB_QUEUE_LENGTH && nextResponse(response); i++) {
			if (matches(request, response)) {
				perf_end(_sync_perf);
				return true;
			}

			handleAsyncResponse(response);
		}

		const hrt_abstime elapsed = hrt_elapsed_time(&start_time);

		if (elapsed >= timeout) {
			PX4_ERR("timeout after %" PRIu32 " ms!", static_cast<uint32_t>(timeout / 1000));
			break;
		}

		// A reply for another client must not restart the interval or extend the caller's deadline.
		const hrt_abstime waited = hrt_elapsed_time(&last_request);

		if (waited >= interval) {
			request.request_type |= dataman_request_s::RETRY;
			last_request = hrt_absolute_time();
			_dataman_request_pub.publish(request);
			continue;
		}

		const hrt_abstime remaining = timeout - elapsed;
		const hrt_abstime until_retry = interval - waited;
		const int timeout_ms = static_cast<int>(((remaining < until_retry ? remaining : until_retry) + 999) / 1000);

		if (px4_poll(&_fds, 1, timeout_ms) < 0 && errno != EINTR) {
			PX4_ERR("px4_poll failed (%i)", errno);
			break;
		}
	}

	perf_end(_sync_perf);
	return false;
}

bool DatamanClient::readSync(dm_item_t item, uint32_t index, uint8_t *buffer, uint32_t length, hrt_abstime timeout)
{
	if (_client_id == CLIENT_ID_NOT_SET || static_cast<unsigned>(item) >= DM_KEY_NUM_KEYS) {
		return false;
	}

	if (length && !buffer) {
		return false;
	}

	if (length > g_per_item_size[item]) {
		PX4_ERR("Length  %" PRIu32 " can't fit in data size for item  %" PRIi8, length, static_cast<uint8_t>(item));
		return false;
	}

	hrt_abstime timestamp = hrt_absolute_time();

	dataman_request_s request{};
	request.timestamp = timestamp;
	request.index = index;
	request.data_length = length;
	request.client_id = _client_id;
	request.request_type = DM_READ;
	request.item = static_cast<uint8_t>(item);

	dataman_response_s response{};
	bool success = syncHandler(request, response, timestamp, timeout);

	if (success) {

		if (response.status != dataman_response_s::STATUS_SUCCESS) {

			success = false;
			PX4_ERR("readSync failed! status=%" PRIu8 ", item=%" PRIu8 ", index=%" PRIu32 ", length=%" PRIu32,
				response.status, static_cast<uint8_t>(item), index, length);

		} else if (length) {
			memcpy(buffer, response.data, length);
		}
	}

	return success;
}

bool DatamanClient::writeSync(dm_item_t item, uint32_t index, uint8_t *buffer, uint32_t length, hrt_abstime timeout)
{
	if (_client_id == CLIENT_ID_NOT_SET || static_cast<unsigned>(item) >= DM_KEY_NUM_KEYS) {
		return false;
	}

	if (length == 0 || !buffer) {
		return false;
	}

	if (length > g_per_item_size[item]) {
		PX4_ERR("Length  %" PRIu32 " can't fit in data size for item  %" PRIi8, length, static_cast<uint8_t>(item));
		return false;
	}

	hrt_abstime timestamp = hrt_absolute_time();

	dataman_request_s request{};
	request.timestamp = timestamp;
	request.index = index;
	request.data_length = length;
	request.client_id = _client_id;
	request.request_type = DM_WRITE;
	request.item = static_cast<uint8_t>(item);

	memcpy(request.data, buffer, length);

	dataman_response_s response{};
	bool success = syncHandler(request, response, timestamp, timeout);

	if (success) {

		if (response.status != dataman_response_s::STATUS_SUCCESS) {

			success = false;
			PX4_ERR("writeSync failed! status=%" PRIu8 ", item=%" PRIu8 ", index=%" PRIu32 ", length=%" PRIu32,
				response.status, static_cast<uint8_t>(item), index, length);
		}
	}

	return success;
}

bool DatamanClient::clearSync(dm_item_t item, hrt_abstime timeout)
{
	if (_client_id == CLIENT_ID_NOT_SET || static_cast<unsigned>(item) >= DM_KEY_NUM_KEYS) {
		return false;
	}

	hrt_abstime timestamp = hrt_absolute_time();

	dataman_request_s request{};
	request.timestamp = timestamp;
	request.client_id = _client_id;
	request.request_type = DM_CLEAR;
	request.item = static_cast<uint8_t>(item);

	dataman_response_s response{};
	bool success = syncHandler(request, response, timestamp, timeout);

	if (success) {

		if (response.status != dataman_response_s::STATUS_SUCCESS) {

			success = false;
			PX4_ERR("clearSync failed! status=%" PRIu8 ", item=%" PRIu8,
				response.status, static_cast<uint8_t>(item));
		}
	}

	return success;
}

bool DatamanClient::readAsync(dm_item_t item, uint32_t index, uint8_t *buffer, uint32_t length)
{
	return startAsync(DM_READ, item, index, buffer, length);
}

bool DatamanClient::writeAsync(dm_item_t item, uint32_t index, uint8_t *buffer, uint32_t length)
{
	return startAsync(DM_WRITE, item, index, buffer, length);
}

bool DatamanClient::clearAsync(dm_item_t item)
{
	return startAsync(DM_CLEAR, item, 0, nullptr, 0);
}

bool DatamanClient::startAsync(dm_function_t type, dm_item_t item, uint32_t index, uint8_t *buffer, uint32_t length)
{
	if (_client_id == CLIENT_ID_NOT_SET || _state != State::Idle || (type == DM_WRITE && length == 0)
	    || static_cast<unsigned>(item) >= DM_KEY_NUM_KEYS || length > g_per_item_size[item] || (length && !buffer)) {
		return false;
	}

	_active_request = {};
	_active_request.timestamp = hrt_absolute_time();
	_active_request.index = index;
	_active_request.data_length = length;
	_active_request.client_id = _client_id;
	_active_request.request_type = type;
	_active_request.item = item;
	assignRequestId(_active_request);

	// Retrying must send the original bytes even if the caller reuses its buffer.
	if (type == DM_WRITE) {
		memcpy(_active_request.data, buffer, length);
	}

	_read_buffer = type == DM_READ ? buffer : nullptr;
	_last_retry = _active_request.timestamp;
	_state = State::RequestSent;
	_dataman_request_pub.publish(_active_request);
	return true;
}

void DatamanClient::handleAsyncResponse(const dataman_response_s &response)
{
	if (_state != State::RequestSent || !matches(_active_request, response)) {
		return;
	}

	_response_status = response.status;

	if (_response_status != dataman_response_s::STATUS_SUCCESS) {
		PX4_ERR("Async request type %" PRIu8 " failed! status=%" PRIu8 " item=%" PRIu8 " index=%" PRIu32,
			response.request_type, response.status, response.item, response.index);

	} else if (_read_buffer) {
		memcpy(_read_buffer, response.data, _active_request.data_length);
	}

	_state = State::ResponseReceived;
}

void DatamanClient::update()
{
	if (_state != State::RequestSent) {
		return;
	}

	dataman_response_s response;

	for (int i = 0; i < dataman_response_s::ORB_QUEUE_LENGTH && nextResponse(response); i++) {
		handleAsyncResponse(response);

		if (_state == State::ResponseReceived) {
			return;
		}
	}

	const bool read = (_active_request.request_type & ~dataman_request_s::RETRY) == DM_READ;
	const hrt_abstime &last_request = read ? _active_request.timestamp : _last_retry;

	if (!read && hrt_elapsed_time(&_active_request.timestamp) >= 5_s) {
		_response_status = dataman_response_s::STATUS_FAILURE_UNCERTAIN;
		_state = State::ResponseReceived;

	} else if (hrt_elapsed_time(&last_request) >= retryInterval(_active_request.request_type)) {
		_last_retry = hrt_absolute_time();

		if (read) {
			_active_request.timestamp = _last_retry;

		} else {
			_active_request.request_type |= dataman_request_s::RETRY;
		}

		_dataman_request_pub.publish(_active_request);
	}
}

bool DatamanClient::lastOperationCompleted(bool &success)
{
	bool completed = false;
	success = false;

	if (_state == State::ResponseReceived) {

		if (_response_status == dataman_response_s::STATUS_SUCCESS) {
			success = true;
		}

		_state = State::Idle;
		completed = true;
	}

	return completed;
}

void DatamanClient::abortCurrentOperation()
{
	_state = State::Idle;
}

DatamanCache::DatamanCache(const char *cache_miss_perf_counter_name, uint32_t num_items)
	: _cache_miss_perf(perf_alloc(PC_COUNT, cache_miss_perf_counter_name))
{
	if (num_items == 0) {
		return;
	}

	_items = new Item[num_items] {};

	if (_items != nullptr) {
		_num_items = num_items;

	} else {
		PX4_ERR("alloc failed");
	}
}

DatamanCache::~DatamanCache()
{
	_client.abortCurrentOperation();
	delete[] _items;
	perf_free(_cache_miss_perf);
}

void DatamanCache::resize(uint32_t num_items)
{
	if (num_items == 0) {
		// Allow callers to explicitly disable caching while leaving the DatamanClient usable.
		_client.abortCurrentOperation();
		delete[] _items;
		_items = nullptr;
		resetCacheState();
		_num_items = 0;
		return;
	}

	Item *new_items = new Item[num_items] {};

	if (new_items != nullptr) {
		_client.abortCurrentOperation();

		uint32_t num_min = num_items < _num_items ? num_items : _num_items;

		for (uint32_t i = 0; i < num_min; ++i) {
			new_items[i] = _items[i];

			if (new_items[i].cache_state == State::RequestSent) {
				new_items[i].cache_state = State::RequestPrepared;
			}
		}

		delete[] _items;
		_items = new_items;
		_num_items = num_items;

		// ensure new bounds are respected after resize
		_load_index = (_load_index < _num_items) ? _load_index : 0;
		_update_index = (_update_index < _num_items) ? _update_index : 0;
		_item_counter = (_item_counter < _num_items) ? _item_counter : _num_items;

	} else {
		PX4_ERR("alloc failed");
	}
}

DatamanCache::Item *DatamanCache::findItem(dm_item_t item, uint32_t index)
{
	for (uint32_t i = 0; i < _num_items; ++i) {
		Item &entry = _items[i];

		if (entry.cache_state != State::Idle && entry.cache_state != State::Error
		    && entry.response.item == item && entry.response.index == index) {
			return &entry;
		}
	}

	return nullptr;
}

void DatamanCache::completeItem(Item &entry, const uint8_t *data, uint32_t length)
{
	// The synchronous result supersedes a prefetch, even if its reply arrived while we waited.
	if (entry.cache_state == State::RequestSent) {
		_client.abortCurrentOperation();
	}

	// A successful read or write covers the stored record. A previous, longer one may have used this slot.
	memcpy(entry.response.data, data, length);
	memset(entry.response.data + length, 0, sizeof(entry.response.data) - length);
	entry.cache_state = State::ResponseReceived;
}

bool DatamanCache::load(dm_item_t item, uint32_t index)
{
	bool success = false;

	if (static_cast<unsigned>(item) < DM_KEY_NUM_KEYS && _item_counter < _num_items && !findItem(item, index)) {

		_items[_load_index].cache_state = State::RequestPrepared;
		_items[_load_index].response.item = item;
		_items[_load_index].response.index = index;

		_load_index = (_load_index + 1) % _num_items;

		++_item_counter;

		success = true;
	}

	return success;
}

bool DatamanCache::loadWait(dm_item_t item, uint32_t index, uint8_t *buffer, uint32_t length, hrt_abstime timeout)
{
	if (static_cast<unsigned>(item) >= DM_KEY_NUM_KEYS || !buffer || length > g_per_item_size[item]) {
		return false;
	}

	Item *entry = findItem(item, index);

	if (entry && entry->cache_state == State::ResponseReceived) {
		memcpy(buffer, entry->response.data, length);
		return true;
	}

	perf_count(_cache_miss_perf);

	if (timeout == 0 || !_client.readSync(item, index, buffer, length, timeout)) {
		return false;
	}

	if (!entry && _item_counter < _num_items) {
		entry = &_items[_load_index];
		entry->response.item = item;
		entry->response.index = index;
		_load_index = (_load_index + 1) % _num_items;
		++_item_counter;
	}

	if (entry) {
		completeItem(*entry, buffer, length);
	}

	return true;
}

bool DatamanCache::writeWait(dm_item_t item, uint32_t index, uint8_t *buffer, uint32_t length, hrt_abstime timeout)
{
	if (static_cast<unsigned>(item) >= DM_KEY_NUM_KEYS || !buffer || length == 0 || length > g_per_item_size[item]) {
		return false;
	}

	const bool success = _client.writeSync(item, index, buffer, length, timeout);

	if (Item *entry = findItem(item, index)) {
		if (success) {
			completeItem(*entry, buffer, length);

		} else {
			// A lost acknowledgement leaves the stored value unknown. Do not serve an older copy.
			if (entry->cache_state == State::RequestSent) {
				_client.abortCurrentOperation();
			}

			entry->response.status = dataman_response_s::STATUS_FAILURE_UNCERTAIN;
			entry->cache_state = State::Error;
		}
	}

	return success;
}

bool DatamanCache::updateCachedItem(dm_item_t item, uint32_t index, const uint8_t *buffer, uint32_t length)
{
	if (static_cast<unsigned>(item) >= DM_KEY_NUM_KEYS || !buffer || length > g_per_item_size[item]) {
		return false;
	}

	Item *entry = findItem(item, index);

	if (entry && entry->cache_state == State::ResponseReceived) {
		memcpy(entry->response.data, buffer, length);
		return true;
	}

	// The owner changed the stored value while the old read was in progress.
	if (entry && entry->cache_state == State::RequestSent) {
		_client.abortCurrentOperation();
		entry->cache_state = State::RequestPrepared;
	}

	return false;
}

void DatamanCache::update()
{
	if (_item_counter > 0) {

		// Keep the same slot until its response or error is consumed. Advancing twice
		// would skip the next load when the ring wraps.
		Item &entry = _items[_update_index];
		_client.update();

		bool success = false;
		bool response_success = false;

		switch (entry.cache_state) {
		case State::Idle:
			break;

		case State::ResponseReceived:
			// Skip it
			changeUpdateIndex();
			break;

		case State::RequestPrepared:

			success = _client.readAsync(static_cast<dm_item_t>(entry.response.item),
						    entry.response.index,
						    entry.response.data,
						    g_per_item_size[entry.response.item]);

			if (success) {
				entry.cache_state = State::RequestSent;

			} else {
				entry.response.status = dataman_response_s::STATUS_FAILURE_READ_FAILED;
				entry.cache_state = State::Error;
			}

			break;

		case State::RequestSent:

			if (_client.lastOperationCompleted(response_success)) {

				if (response_success) {

					entry.cache_state = State::ResponseReceived;
					changeUpdateIndex();

				} else {
					entry.response.status = dataman_response_s::STATUS_FAILURE_READ_FAILED;
					entry.cache_state = State::Error;
				}
			}

			break;

		case State::Error:
			// Handled below
			break;
		}

		if (entry.cache_state == State::Error) {
			PX4_ERR("Caching: item %" PRIu8 ", index %" PRIu32", status %" PRIu8,
				entry.response.item, entry.response.index,
				entry.response.status);

			entry.cache_state = State::Idle;
			changeUpdateIndex();
		}

	}
}

void DatamanCache::resetCacheState()
{
	_update_index = 0;
	_item_counter = 0;
	_load_index = 0;
}

void DatamanCache::invalidate()
{
	for (uint32_t i = 0; i < _num_items; ++i) {
		_items[i].cache_state = State::Idle;
	}

	resetCacheState();
	_client.abortCurrentOperation();
}

inline void DatamanCache::changeUpdateIndex()
{
	if (_num_items == 0) {
		_update_index = 0;
		_item_counter = 0;
		return;
	}

	_update_index = (_update_index + 1) % _num_items;

	if (_item_counter > 0) {
		--_item_counter;
	}
}
