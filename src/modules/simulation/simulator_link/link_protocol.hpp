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
 * @file link_protocol.hpp
 *
 * What a simulation program and PX4 say to each other. Both sides include this file, it needs nothing of PX4.
 *
 * The two take turns. A turn is a row of messages from Sync to EndOfTurn. PX4 begins with a greeting. After that the
 * program has a turn, PX4 answers it with one of its own, and so on. Nobody speaks out of turn, so no message can get
 * lost between two buffers or meet another one on the way.
 *
 * Messages look like those of a ULog file (docs/en/dev_log/ulog_file_format.md): little endian, without padding, behind
 * a header of 3 bytes. Types with capital letters mean what they mean there: definitions of topics, data, parameters,
 * text. A recorded link is therefore a log that every ULog tool reads. The small letters belong to the link; a reader
 * skips types that it does not know.
 */

#pragma once

#include <cstddef>
#include <cstdint>
#include <cstring>

namespace simulator_link
{

static constexpr uint32_t PROTOCOL_VERSION = 1; ///< "uint32_t link_version" in the greeting
static constexpr size_t MAX_TURN_SIZE = 1 << 20; ///< bytes. More is an error of the other side, not a reason for more memory

enum class Type : uint8_t {
	// as in a ULog file
	FlagBits = 'B',  ///< in the greeting, which starts with FileHeader in place of Sync
	Format = 'F',    ///< "topic:type field;type field;", of a topic before its first AddTopic
	Info = 'I',
	AddTopic = 'A',  ///< from PX4: the number of a topic, for Data in both directions
	Data = 'D',      ///< a sample, in the layout of PX4's Format
	Text = 'L',      ///< from PX4: why it has refused something
	Sync = 'S',      ///< begins every turn, so that a side that says something else is noticed at once

	// of the link
	Want = 'w',      ///< from the program: I want to read or write this topic. PX4 answers with Format and AddTopic
	Lost = 'l',      ///< from PX4: samples of a topic were overwritten before this turn
	EndOfTurn = 's',
};

enum class Access : uint8_t {
	Read = 'r',          ///< every new sample
	Write = 'w',         ///< as one more publisher of the topic, for example of vehicle_command
	WriteInstance = 'i', ///< as a new instance of the topic, for example a second sensor_accel
};

enum class Status : uint8_t {
	Ok = 0,
	Refused = 1, ///< nothing of the turn has happened, Text says why
};

#pragma pack(push, 1)

struct FileHeader { ///< the greeting starts with it, as a file does
	uint8_t magic[8] {'U', 'L', 'o', 'g', 0x01, 0x12, 0x35, 1};
	uint64_t timestamp{0};
};

struct Header {
	uint16_t size; ///< without the header
	uint8_t type;
};

struct Sync {
	Header header;
	uint8_t magic[8] {0x2F, 0x73, 0x13, 0x20, 0x25, 0x0C, 0xBB, 0x12};
};

struct Want {
	Header header;
	uint8_t access;
	uint8_t instance; ///< to read from
	// char topic[], not terminated
};

struct AddTopic {
	Header header;
	uint8_t instance;
	uint16_t id;
	// char topic[]
};

struct Data {
	Header header;
	uint16_t id;
	// the message without padding at its end. A timestamp of 0 stands for the time of the step
};

struct Lost {
	Header header;
	uint16_t id;
	uint32_t count;
};

struct Text {
	Header header;
	uint8_t level; ///< '3' error, '4' warning, '6' info
	uint64_t timestamp;
	// char text[]
};

struct KeyValue { ///< Info
	Header header;
	uint8_t key_length;
	// char key[key_length], "uint32_t link_version", and the value
};

struct EndOfTurn {
	Header header;
	uint64_t time;     ///< [us] simulated time since PX4 has started. From the program: go there, or 0 if this turn is no step. The first turn is no step
	uint32_t sequence; ///< of this turn, counts up from 1, refused turns included. The answer has the same number
	uint8_t status;    ///< Status, from PX4
};

#pragma pack(pop)

/** Goes through the messages in a buffer. Never looks behind its end, whatever the messages say about their size. */
class Reader
{
public:
	Reader(const uint8_t *data, size_t size) : _next(data), _end(data + size) {}

	/** @return false at the end, also if the next message is not complete */
	bool next()
	{
		if (static_cast<size_t>(_end - _next) < sizeof(Header)) { return false; }

		Header header;
		memcpy(&header, _next, sizeof(header));

		if (static_cast<size_t>(_end - _next) < sizeof(header) + header.size) { return false; }

		_message = _next;
		_type = static_cast<Type>(header.type);
		_size = sizeof(header) + header.size;
		_next += _size;
		return true;
	}

	Type type() const { return _type; }

	/** @return false if the message is shorter than its type */
	template<typename Message>
	bool get(Message &message) const
	{
		if (_size < sizeof(message)) { return false; }

		memcpy(&message, _message, sizeof(message));
		return true;
	}

	/** What follows the fixed part */
	template<typename Message> const uint8_t *rest() const { return _message + sizeof(Message); }
	template<typename Message> size_t rest_size() const { return _size - sizeof(Message); }

	const uint8_t *position() const { return _next; }

private:
	const uint8_t *_next;
	const uint8_t *_end;
	const uint8_t *_message{nullptr};
	size_t _size{0};
	Type _type{};
};

static constexpr size_t BROKEN = SIZE_MAX;

/** @return size of the first turn in the buffer, 0 if it is not complete yet, BROKEN if this is no turn */
inline size_t turn_size(const uint8_t *data, size_t size)
{
	if (size == 0) { return 0; }

	Sync sync{};
	sync.header.size = sizeof(sync.magic);
	sync.header.type = static_cast<uint8_t>(Type::Sync);

	if (memcmp(data, &sync, (size < sizeof(sync)) ? size : sizeof(sync)) != 0 || size > MAX_TURN_SIZE) {
		return BROKEN;
	}

	Reader reader{data, size};

	while (reader.next()) {
		if (reader.type() == Type::EndOfTurn) {
			return static_cast<size_t>(reader.position() - data);
		}
	}

	return 0;
}

/** The same for the greeting, which starts as a file does */
inline size_t greeting_size(const uint8_t *data, size_t size)
{
	const FileHeader file_header{};

	if (memcmp(data, file_header.magic, (size < sizeof(file_header.magic)) ? size : sizeof(file_header.magic)) != 0) {
		return BROKEN;
	}

	if (size < sizeof(file_header)) { return 0; }

	Reader reader{data + sizeof(file_header), size - sizeof(file_header)};

	while (reader.next()) {
		if (reader.type() == Type::EndOfTurn) {
			return static_cast<size_t>(reader.position() - data);
		}
	}

	return 0;
}

/** Appends messages to a buffer such as std::vector<uint8_t> */
template<typename Buffer>
class Writer
{
public:
	explicit Writer(Buffer &buffer) : _buffer(buffer) {}

	/** @param message its header gets filled in */
	template<typename Message>
	void add(Type type, Message message, const void *rest = nullptr, size_t rest_size = 0)
	{
		message.header.size = static_cast<uint16_t>(sizeof(message) - sizeof(Header) + rest_size);
		message.header.type = static_cast<uint8_t>(type);
		append(&message, sizeof(message));
		append(rest, rest_size);
	}

	void append(const void *data, size_t size)
	{
		const uint8_t *bytes = static_cast<const uint8_t *>(data);
		_buffer.insert(_buffer.end(), bytes, bytes + size);
	}

private:
	Buffer &_buffer;
};

} // namespace simulator_link
