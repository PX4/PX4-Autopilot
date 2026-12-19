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


#include "file_sink.hpp"

#include <inttypes.h>
#include <string.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#include <px4_platform_common/defines.h>
#include <px4_platform_common/log.h>

UavcanFileSink::~UavcanFileSink()
{
	ScheduleClear();
	close_file();
}

bool UavcanFileSink::begin(uint8_t node_id, uint64_t size)
{
	if (_busy.load()) { // the last file is still cleaned up
		return false;
	}

	if (size == 0 || size > kMaxFileSize) {
		PX4_ERR("file of node %u has a size of %" PRIu64 " bytes", node_id, size);
		return false;
	}

	_node_id = node_id;
	_chunk_len = 0;
	_path_incomplete[0] = '\0';
	_result.store(static_cast<int>(StoreResult::Pending));
	return true;
}

void UavcanFileSink::write(const uint8_t *data, size_t len)
{
	if (len == 0) {
		return;
	}

	if (len > kChunkMax) {
		_result.store(static_cast<int>(StoreResult::Failed));
		return;
	}

	memcpy(_chunk, data, len);
	_chunk_len = len;
	_busy.store(true);
	_chunk_pending.store(1);
	ScheduleNow(); // the file is written from the low priority work queue
}

bool UavcanFileSink::commit()
{
	_busy.store(true);
	_commit_pending.store(1);
	ScheduleNow();
	return true;
}

void UavcanFileSink::abort()
{
	_busy.store(true);
	_abort_pending.store(1);
	ScheduleNow();
}

void UavcanFileSink::Run()
{
	if (_abort_pending.fetch_and(0)) {
		discard();
		_busy.store(false);
		return;
	}

	if (_chunk_pending.fetch_and(0) && _result.load() != static_cast<int>(StoreResult::Failed)) {
		if ((_file == nullptr && !open_file()) || fwrite(_chunk, 1, _chunk_len, _file) != _chunk_len) {
			fail();
		}
	}

	if (_commit_pending.fetch_and(0)) {
		store_file();
	}

	if (_abort_pending.load() == 0) { // otherwise the run that is already queued cleans up
		_busy.store(false);
	}
}

bool UavcanFileSink::open_file()
{
	// The time can repeat (no valid clock, two files in a second): never overwrite a stored file.
	const uint32_t t = (uint32_t)time(nullptr);
	struct stat st;

	for (unsigned n = 0;; n++) {
		if (n == 0) {
			snprintf(_path_final, sizeof(_path_final), "%s/%s%u_%" PRIu32 ".%s", PX4_STORAGEDIR, _prefix, _node_id, t,
				 _extension);

		} else {
			snprintf(_path_final, sizeof(_path_final), "%s/%s%u_%" PRIu32 "_%u.%s", PX4_STORAGEDIR, _prefix, _node_id, t, n,
				 _extension);
		}

		if (stat(_path_final, &st) != 0 || n >= 99) {
			break;
		}
	}

	snprintf(_path_incomplete, sizeof(_path_incomplete), "%s/%s%u_%" PRIu32 "_incomplete.%s", PX4_STORAGEDIR, _prefix,
		 _node_id, t, _extension);

	_file = fopen(_path_incomplete, "wb");

	if (_file == nullptr) {
		PX4_ERR("can't open %s", _path_incomplete);
		return false;
	}

	return true;
}

bool UavcanFileSink::close_file()
{
	if (_file == nullptr) {
		return false;
	}

	bool ok = (fflush(_file) == 0);
	ok = (fsync(fileno(_file)) == 0) && ok;
	ok = (fclose(_file) == 0) && ok;
	_file = nullptr;
	return ok;
}

void UavcanFileSink::discard()
{
	close_file();

	if (_path_incomplete[0] != '\0') {
		unlink(_path_incomplete);
		_path_incomplete[0] = '\0';
	}
}

void UavcanFileSink::fail()
{
	PX4_ERR("file of node %u could not be stored", _node_id);
	discard();
	_result.store(static_cast<int>(StoreResult::Failed));
}

void UavcanFileSink::store_file()
{
	if (_result.load() == static_cast<int>(StoreResult::Failed)) { // failed before, already cleaned up
		return;
	}

	if (_file == nullptr) {
		fail();
		return;
	}

	if (!close_file()) {
		fail();
		return;
	}

	if (rename(_path_incomplete, _path_final) != 0) {
		PX4_WARN("can't rename %s", _path_incomplete); // data is stored, keep it as is

	} else {
		PX4_INFO("file of node %u stored: %s", _node_id, _path_final);
	}

	_path_incomplete[0] = '\0';
	_result.store(static_cast<int>(StoreResult::Stored));
}
