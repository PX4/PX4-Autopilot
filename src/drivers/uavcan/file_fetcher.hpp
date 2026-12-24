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

#pragma once

#include <uavcan/uavcan.hpp>
#include <uavcan/protocol/file/GetInfo.hpp>
#include <uavcan/protocol/file/Read.hpp>
#include <uavcan/protocol/file/Delete.hpp>

#include <drivers/drv_hrt.h>
#include <stddef.h>
#include <stdint.h>

using namespace time_literals;

/**
 * Fetches a file from a DroneCAN node with the standard file services
 * (uavcan.protocol.file.GetInfo, Read and optionally Delete) and hands the bytes to a Sink.
 * What the data is and where it goes (file name, format) is up to the Sink.
 * One file is fetched at a time.
 *
 * With delete_after the node is told to delete the file once the Sink has stored it
 * (Sink::store_result() says Stored). Nothing is lost if the transfer fails before that.
 */
class UavcanFileFetcher
{
public:
	class Sink
	{
	public:
		virtual ~Sink() = default;

		/** The node has the file, size is its size. Return false if it can not be stored. */
		virtual bool begin(uint8_t node_id, uint64_t size) = 0;

		/** The next bytes of the file, in order (at most 256). The sink may store them later, in
		 *  another thread; the fetcher asks the next chunk only when ready() is true again. */
		virtual void write(const uint8_t *data, size_t len) = 0;

		/** The last write() is processed, the next chunk can be requested. */
		virtual bool ready() { return true; }

		/** The file has been fetched successfully. The sink makes the file permanent, which
		 *  it may do later in another thread. (The fetcher polls store_result())
		 *
		 *  If return false, the file will not be deleted on the node. */
		virtual bool commit() = 0;

		enum class StoreResult { Pending, Stored, Failed };

		/** The file is deleted on the node only once this says Stored after commit().
		 *  Failed at any time ends the fetch, the file stays on the node. */
		virtual StoreResult store_result() { return StoreResult::Stored; }

		/** The transfer failed after begin(): discard what was written. Not called after commit(). */
		virtual void abort() = 0;
	};

	explicit UavcanFileFetcher(uavcan::INode &node);

	int init();

	/**
	 * Start fetching remote_path from node_id into sink. The sink must stay valid until the fetch is over.
	 * Returns false if another fetch is running or this node was fetched from just now, call it again later.
	 */
	bool fetch(uint8_t node_id, const char *remote_path, Sink &sink, bool delete_after);

	/** Call periodically for retries. */
	void update();

private:
	typedef uavcan::protocol::file::GetInfo FileGetInfo;
	typedef uavcan::protocol::file::Read FileRead;
	typedef uavcan::protocol::file::Delete FileDelete;
	typedef uavcan::protocol::file::Error FileError;

	typedef uavcan::MethodBinder<UavcanFileFetcher *,
		void (UavcanFileFetcher::*)(const uavcan::ServiceCallResult<FileGetInfo> &)> GetInfoCbBinder;
	typedef uavcan::MethodBinder<UavcanFileFetcher *,
		void (UavcanFileFetcher::*)(const uavcan::ServiceCallResult<FileRead> &)> ReadCbBinder;
	typedef uavcan::MethodBinder<UavcanFileFetcher *,
		void (UavcanFileFetcher::*)(const uavcan::ServiceCallResult<FileDelete> &)> DeleteCbBinder;

	enum class State {
		Idle,
		GetInfo,  // asking for the size, proves that the node still has the file
		Read,     // reading file chunk by chunk
		WaitSink, // a chunk is received, waiting until the sink has processed it before the next one
		Storing,  // all received, waiting until the sink has stored it
		Delete,   // stored, telling the node to drop it
	};

	static constexpr size_t kPathMax = 128;

	static constexpr hrt_abstime kSinkTimeout = 10_s; // the sink does not get ready or does not store the file

	static constexpr int kMaxRetries = 5;
	static constexpr hrt_abstime kRetryInterval = 1_s;
	static constexpr hrt_abstime kCooldownDefault = 5_s;        // before the same node is fetched from again
	static constexpr hrt_abstime kCooldownStorageError = 60_s;  // the FMU could not store the file, no use to try soon
	static constexpr size_t kNumNodes = 128;                    // node ids 0..127

	void get_info_cb(const uavcan::ServiceCallResult<FileGetInfo> &result);
	void read_cb(const uavcan::ServiceCallResult<FileRead> &result);
	void delete_cb(const uavcan::ServiceCallResult<FileDelete> &result);

	void send_request();
	void retry_or_abort();
	void abort_fetch(hrt_abstime cooldown = kCooldownDefault);
	void finish_read();
	void poll_store();
	void set_state(State state);
	void done(hrt_abstime cooldown = kCooldownDefault);

	uavcan::ServiceClient<FileGetInfo, GetInfoCbBinder> _info_client;
	uavcan::ServiceClient<FileRead, ReadCbBinder> _read_client;
	uavcan::ServiceClient<FileDelete, DeleteCbBinder> _delete_client;

	State _state{State::Idle};
	hrt_abstime _cooldown_until[kNumNodes] {}; // per node, so a node without a file does not block the others

	uint8_t _node_id{0};
	char _remote_path[kPathMax] {};
	Sink *_sink{nullptr};
	bool _sink_open{false};
	bool _delete_after{false}; // make file-delete request after it's stored

	bool _retry_pending{false}; // the request is sent (again) by update() once _retry_at has passed
	hrt_abstime _retry_at{0};
	int _retries{0};

	uint32_t _offset{0}; // file-offset to read from the node
	uint64_t _file_size{0}; // size the node reported in GetInfo
	hrt_abstime _sink_deadline{0};
};
