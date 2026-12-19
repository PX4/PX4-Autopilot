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

#include "file_fetcher.hpp"

#include <stdint.h>
#include <stdio.h>

#include <px4_platform_common/atomic.h>
#include <px4_platform_common/px4_work_queue/ScheduledWorkItem.hpp>

/**
 * Stores a file fetched with the UavcanFileFetcher in the storage directory, byte for byte, as
 * <prefix><node id>_<time>[_<n>].<extension>. A fault_*.log blocks arming (arming check).
 *
 * The file is written from the low priority work queue, so the uavcan work queue never waits for the storage.
 */
class UavcanFileSink : public UavcanFileFetcher::Sink, public px4::ScheduledWorkItem
{
public:
	/** @param prefix start of the file name (e.g. "fault_node"), @param extension without the dot.
	 *  Both must stay valid (string literals). */
	UavcanFileSink(const char *prefix, const char *extension) :
		px4::ScheduledWorkItem("uavcan_file_store", px4::wq_configurations::lp_default),
		_prefix(prefix), _extension(extension) {}
	~UavcanFileSink() override;

	bool begin(uint8_t node_id, uint64_t size) override;
	void write(const uint8_t *data, size_t len) override;
	// pending flags too: a request may have been set while Run() was about to clear _busy
	bool ready() override { return !_busy.load() && _chunk_pending.load() == 0 && _commit_pending.load() == 0; }
	bool commit() override;
	StoreResult store_result() override { return static_cast<StoreResult>(_result.load()); }
	void abort() override;

private:
	static constexpr size_t kPathMax = 96;
	static constexpr size_t kChunkMax = 256;    // the most a file.Read returns
	static constexpr uint64_t kMaxFileSize = 65536;

	void Run() override; // on the low priority work queue
	bool open_file();
	void store_file();
	bool close_file();
	void discard();
	void fail();

	const char *const _prefix;
	const char *const _extension;
	uint8_t _node_id{0};

	// handed over by the fetcher, processed by Run()
	uint8_t _chunk[kChunkMax] {};
	size_t _chunk_len{0};
	px4::atomic<int> _chunk_pending{0};
	px4::atomic<int> _commit_pending{0};
	px4::atomic<int> _abort_pending{0};
	px4::atomic<bool> _busy{false}; // a chunk, the commit or the clean-up is not done yet
	px4::atomic<int> _result{static_cast<int>(StoreResult::Stored)};

	// only used by Run()
	char _path_incomplete[kPathMax] {};
	char _path_final[kPathMax] {};
	FILE *_file{nullptr};
};
