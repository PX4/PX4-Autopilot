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
 * @file FileExportServer.hpp
 *
 * Serves data that the node keeps in RAM as read-only files with the standard DroneCAN file services
 * (uavcan.protocol.file.GetInfo / Read / Delete, with uavcan::FileServer), so that the FMU can fetch it. Whatever wants to be
 * fetched registers an Entry: a name, the bytes, and how to tell that the data is valid and how to
 * release it. The FMU deletes a file once it has stored it, which releases the entry.
 */

#pragma once

#include <string.h>

#include <uavcan/protocol/file_server.hpp>

namespace uavcannode
{

class FileExportServer : public uavcan::IFileServerBackend
{
public:
	struct Entry {
		const char *name;        // path the FMU asks for
		const uint8_t *data;
		size_t size;
		bool (*present)();       // the data is valid, only then the file exists
		void (*release)();       // the FMU has stored the file, the data may be dropped
		bool critical;           // the node reports health CRITICAL while the entry is present
	};

	explicit FileExportServer(uavcan::INode &node) : _server(node, *this) {}

	int start() { return _server.start(); }

	/** Entry must stay valid for the lifetime of the server. */
	bool add(const Entry &entry)
	{
		if (_num_entries >= kMaxEntries) {
			return false;
		}

		_entries[_num_entries++] = &entry;
		return true;
	}

	/** True while a present entry is marked critical, the node has to report that in its health. */
	bool critical_present() const
	{
		for (size_t i = 0; i < _num_entries; i++) {
			if (_entries[i]->critical && _entries[i]->present()) {
				return true;
			}
		}

		return false;
	}

private:
	typedef uavcan::protocol::file::Error FileError;

	static constexpr size_t kMaxEntries = 4;

	const Entry *find(const Path &path) const
	{
		for (size_t i = 0; i < _num_entries; i++) {
			if (path == _entries[i]->name && _entries[i]->present()) {
				return _entries[i];
			}
		}

		return nullptr;
	}

	int16_t getInfo(const Path &path, uint64_t &out_size, EntryType &out_type) override
	{
		const Entry *entry = find(path);

		if (entry == nullptr) {
			return FileError::NOT_FOUND;
		}

		out_size = entry->size;
		out_type.flags = EntryType::FLAG_FILE | EntryType::FLAG_READABLE;
		return FileError::OK;
	}

	int16_t read(const Path &path, const uint64_t offset, uint8_t *out_buffer, uint16_t &inout_size) override
	{
		const Entry *entry = find(path);

		if (entry == nullptr) {
			return FileError::NOT_FOUND;
		}

		if (offset >= entry->size) {
			inout_size = 0;
			return FileError::OK;
		}

		const size_t remaining = entry->size - (size_t)offset;

		if (inout_size > remaining) {
			inout_size = (uint16_t)remaining;
		}

		memcpy(out_buffer, entry->data + offset, inout_size);
		return FileError::OK;
	}

	int16_t remove(const Path &path) override
	{
		const Entry *entry = find(path);

		if (entry == nullptr) {
			return FileError::NOT_FOUND;
		}

		entry->release();
		return FileError::OK;
	}

	const Entry *_entries[kMaxEntries] {};
	size_t _num_entries{0};

	uavcan::FileServer _server; // GetInfo, Read and Delete call the backend functions above
};

} // namespace uavcannode
