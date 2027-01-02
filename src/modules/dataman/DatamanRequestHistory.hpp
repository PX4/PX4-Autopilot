/****************************************************************************
 * Copyright (c) 2027 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 ****************************************************************************/

#pragma once

#include "dataman.h"
#include <uORB/topics/dataman_request.h>
#include <uORB/topics/dataman_response.h>

/**
 * Repeating a slow write can undo a newer write from another client. Keep the
 * results of recent mutations and ID allocations, even on failure.
 * Only the dataman task accesses this history.
 */
class DatamanRequestHistory
{
public:
	// A restart can switch files or clear the RAM backend. Old receipts no longer describe it.
	void reset(uint64_t now)
	{
		_count = 0;
		_next = 0;
		_retired_through = now;
		_retired = true;
	}

	/** Prepare the reply. Return true only if dataman must execute the operation. */
	bool prepare(dataman_request_s &request, dataman_response_s &response) const
	{
		const bool retry = request.request_type & dataman_request_s::RETRY;
		request.request_type &= ~dataman_request_s::RETRY;
		response.client_id = request.client_id;
		response.request_type = request.request_type;
		response.item = request.item;
		response.index = request.index;
		response.status = dataman_response_s::STATUS_FAILURE_UNCERTAIN;
		memcpy(response.request_id, request.request_id, sizeof(response.request_id));

		if (request.request_type == DM_READ) {
			return true;
		}

		if (request.request_type == DM_GET_ID) {
			memcpy(response.data, &request.timestamp, sizeof(request.timestamp));

		} else if (request.request_type == DM_WRITE && (request.data_length == 0 || request.data_length > sizeof(request.data))) {
			response.status = dataman_response_s::STATUS_FAILURE_WRITE_FAILED;
			return false;
		}

		// An untagged request has no identity. Independent clients may send two different writes
		// with a zero token and the same simulated time. Never reuse a receipt for them.
		const uint8_t untagged[sizeof(request.request_id)] {};

		if (memcmp(request.request_id, untagged, sizeof(untagged)) == 0) {
			return !retry;
		}

		bool uncertain = _retired && request.timestamp <= _retired_through;

		for (unsigned i = 0; i < _count; ++i) {
			const Entry &entry = _entries[i];
			const dataman_request_s &prior = entry.request;

			// For a client without an ID yet, index is the originating process.
			if (prior.client_id == request.client_id && (request.client_id != 0 || prior.index == request.index)
			    && memcmp(prior.request_id, request.request_id, sizeof(prior.request_id)) == 0) {
				if (prior.timestamp == request.timestamp && prior.request_type == request.request_type
				    && prior.index == request.index && prior.item == request.item && prior.data_length == request.data_length
				    && (request.request_type != DM_WRITE || memcmp(prior.data, request.data, request.data_length) == 0)) {
					response.status = entry.status;
					response.client_id = entry.client_id;
				}

				return false;
			}

			// A lost first attempt can still be performed unless something has since touched
			// the same slot. A clear touches every index of the item.
			if (prior.request_type != DM_GET_ID && request.request_type != DM_GET_ID
			    && entry.completed >= request.timestamp && prior.item == request.item
			    && (prior.index == request.index || prior.request_type == DM_CLEAR || request.request_type == DM_CLEAR)) {
				uncertain = true;
			}
		}

		return !retry || !uncertain;
	}

	void remember(const dataman_request_s &request, const dataman_response_s &response)
	{
		if (request.request_type == DM_READ) {
			return;
		}

		Entry &entry = _entries[_next];

		if (_count == Capacity) {
			_retired = true;

			// Never reapply a retry if its first attempt might have fallen out of the history.
			if (entry.completed > _retired_through) {
				_retired_through = entry.completed;
			}

		} else {
			_count++;
		}

		entry.request = request;
		entry.completed = response.timestamp;
		entry.client_id = response.client_id;
		entry.status = response.status;
		_next = (_next + 1) % Capacity;
	}

private:
	struct Entry {
		dataman_request_s request;
		uint64_t completed;
		uint16_t client_id;
		uint8_t status;
	};

	// Retain the preceding batch while a full queue of new requests is being served.
	static constexpr unsigned Capacity = 2 * dataman_request_s::ORB_QUEUE_LENGTH;
	Entry _entries[Capacity] {};
	uint64_t _retired_through{};
	bool _retired{};
	uint8_t _next{};
	uint8_t _count{};
};
