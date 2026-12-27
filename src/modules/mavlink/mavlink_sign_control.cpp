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
 * @file mavlink_sign_control.cpp
 * Mavlink messages signing control helpers implementation.
 *
 * @author Yulian oifa <yulian.oifa@mobius-software.com>
 */

#include "mavlink_sign_control.h"
#include <containers/LockGuard.hpp>
#include <sys/stat.h>

// Shared by all instances so that a signed message cannot be replayed on another link.
// Guarded by _streams_mutex.
static mavlink_signing_streams_t global_mavlink_signing_streams = {};

pthread_mutex_t MavlinkSignControl::_streams_mutex = PTHREAD_MUTEX_INITIALIZER;
pthread_mutex_t MavlinkSignControl::_file_mutex = PTHREAD_MUTEX_INITIALIZER;
uint64_t MavlinkSignControl::_saved_timestamp = 0;

// Messages accepted without signing on every link, per MAVLink spec recommendation.
// HEARTBEAT is required for link discovery/interop but allows spoofed phantom vehicles on GCS.
static const uint32_t unsigned_messages[] = {
	MAVLINK_MSG_ID_HEARTBEAT,
	MAVLINK_MSG_ID_RADIO_STATUS
};

// Traffic messages, accepted without signing only on a link configured for a traffic
// receiver. Receivers generally cannot sign, but anyone on another link could use these
// to inject phantom aircraft into traffic avoidance.
static const uint32_t unsigned_traffic_messages[] = {
	MAVLINK_MSG_ID_ADSB_VEHICLE,
	MAVLINK_MSG_ID_COLLISION
};

MavlinkSignControl::MavlinkSignControl()
{
}

MavlinkSignControl::~MavlinkSignControl()
{
}

void MavlinkSignControl::start(int instance_id, mavlink_status_t *mavlink_status,
			       mavlink_accept_unsigned_t accept_unsigned_callback)
{
	_mavlink_status = mavlink_status;
	_mavlink_signing.link_id = instance_id;
	_mavlink_signing.accept_unsigned_callback = accept_unsigned_callback;
	_is_signing_initialized = false;

	int mkdir_ret = mkdir(MAVLINK_FOLDER_PATH, S_IRWXU);

	if (mkdir_ret != 0 && errno != EEXIST) {
		PX4_ERR("failed creating module storage dir: %s (%i)", MAVLINK_FOLDER_PATH, errno);

	} else {
		int fd = ::open(MAVLINK_SECRET_FILE, O_RDONLY);

		if (fd == -1) {
			if (errno != ENOENT) {
				PX4_ERR("failed opening mavlink secret key file: %s (%i)", MAVLINK_SECRET_FILE, errno);
			}

		} else {
			ssize_t bytes_read = ::read(fd, _mavlink_signing.secret_key, MAVLINK_SECRET_KEY_LENGTH);

			if (bytes_read == MAVLINK_SECRET_KEY_LENGTH) {
				bytes_read = ::read(fd, &_mavlink_signing.timestamp, MAVLINK_SECRET_KEY_TIMESTAMP_LENGTH);

				if (bytes_read == MAVLINK_SECRET_KEY_TIMESTAMP_LENGTH) {
					// An all-zero key authenticates nothing, whatever the timestamp. Earlier firmware
					// wrote such a file on boards that never enabled signing.
					if (!is_array_all_zeros(_mavlink_signing.secret_key, MAVLINK_SECRET_KEY_LENGTH)) {
						_is_signing_initialized = true;

						{
							LockGuard lg{_file_mutex};
							_saved_timestamp = _mavlink_signing.timestamp;
						}

						// The library accepts the first message of a sender up to MAVLINK_SIGNING_TIMESTAMP_LIMIT
						// seconds behind our time. Start that far ahead (in 10 us), plus SAVE_MARGIN, by which an
						// accepted message can be newer than the stored time, so that it has to be newer than both.
						_mavlink_signing.timestamp += MAVLINK_SIGNING_TIMESTAMP_LIMIT * 100000ULL + SAVE_MARGIN + 1;
					}
				}
			}

			close(fd);
		}
	}

	if (!_is_signing_initialized) {
		memset(_mavlink_signing.secret_key, 0, MAVLINK_SECRET_KEY_LENGTH);
		_mavlink_signing.timestamp = 0;
	}

	_update_signing_state();
}

MavlinkSignControl::SetupSigningResult MavlinkSignControl::check_for_signing(const mavlink_message_t *msg)
{
	if (msg->msgid != MAVLINK_MSG_ID_SETUP_SIGNING) {
		return NOT_SETUP_SIGNING;
	}

	mavlink_setup_signing_t setup_signing;
	mavlink_msg_setup_signing_decode(msg, &setup_signing);

	// An all-zero key disables signing whatever the timestamp, as it would authenticate nothing.
	bool new_key_blank = is_array_all_zeros(setup_signing.secret_key, MAVLINK_SECRET_KEY_LENGTH);

	if (new_key_blank) {
		// Disable signing: only allowed if signing is active and the message is signed
		if (!_is_signing_initialized) {
			// Already disabled, nothing to do
			return SIGNING_DISABLED;
		}

		bool msg_is_signed = (msg->incompat_flags & MAVLINK_IFLAG_SIGNED);

		if (!msg_is_signed) {
			PX4_WARN("SETUP_SIGNING blank key rejected: message must be signed");
			return BLANK_KEY_REJECTED;
		}

		memset(_mavlink_signing.secret_key, 0, MAVLINK_SECRET_KEY_LENGTH);
		_mavlink_signing.timestamp = 0;
		_is_signing_initialized = false;

		_update_signing_state();
		write_key_and_timestamp();

		return SIGNING_DISABLED;
	}

	if (memcmp(_mavlink_signing.secret_key, setup_signing.secret_key, MAVLINK_SECRET_KEY_LENGTH) != 0) {
		memcpy(_mavlink_signing.secret_key, setup_signing.secret_key, MAVLINK_SECRET_KEY_LENGTH);
		_mavlink_signing.timestamp = 0;
	}

	// If it is the same key again, the time must not go back: that makes older messages valid again.
	_mavlink_signing.timestamp = math::max(_mavlink_signing.timestamp, (uint64_t)setup_signing.initial_timestamp);
	_is_signing_initialized = true;

	_update_signing_state();
	write_key_and_timestamp();

	return KEY_ACCEPTED;
}

void MavlinkSignControl::reload_key()
{
	if (_mavlink_status == nullptr) {
		return;
	}

	_is_signing_initialized = false;

	int fd = ::open(MAVLINK_SECRET_FILE, O_RDONLY);

	if (fd != -1) {
		ssize_t bytes_read = ::read(fd, _mavlink_signing.secret_key, MAVLINK_SECRET_KEY_LENGTH);

		if (bytes_read == MAVLINK_SECRET_KEY_LENGTH) {
			bytes_read = ::read(fd, &_mavlink_signing.timestamp, MAVLINK_SECRET_KEY_TIMESTAMP_LENGTH);

			if (bytes_read == MAVLINK_SECRET_KEY_TIMESTAMP_LENGTH) {
				// An all-zero key does not enable signing, as in start().
				if (!is_array_all_zeros(_mavlink_signing.secret_key, MAVLINK_SECRET_KEY_LENGTH)) {
					_is_signing_initialized = true;
				}
			}
		}

		close(fd);
	}

	if (!_is_signing_initialized) {
		memset(_mavlink_signing.secret_key, 0, MAVLINK_SECRET_KEY_LENGTH);
		_mavlink_signing.timestamp = 0;
	}

	_update_signing_state();
}

void MavlinkSignControl::_update_signing_state()
{
	if (_is_signing_initialized) {
		_mavlink_signing.flags = MAVLINK_SIGNING_FLAG_SIGN_OUTGOING;
		_mavlink_status->signing = &_mavlink_signing;
		_mavlink_status->signing_streams = &global_mavlink_signing_streams;

	} else {
		_mavlink_signing.flags = 0;
		_mavlink_status->signing = nullptr;
		_mavlink_status->signing_streams = nullptr;
	}
}

void MavlinkSignControl::write_key_and_timestamp()
{
	LockGuard lg{_file_mutex};

	// Overwrite in place, without O_TRUNC: a power cut must not leave an empty file, which disables signing.
	int fd = ::open(MAVLINK_SECRET_FILE, O_CREAT | O_WRONLY, PX4_O_MODE_600);

	if (fd == -1) {
		if (errno != ENOENT) {
			PX4_ERR("failed opening mavlink secret key file for writing: %s (%i)", MAVLINK_SECRET_FILE, errno);
		}

	} else {
		ssize_t bytes_write = ::write(fd, _mavlink_signing.secret_key, MAVLINK_SECRET_KEY_LENGTH);

		if (bytes_write == MAVLINK_SECRET_KEY_LENGTH) {
			bytes_write = ::write(fd, &_mavlink_signing.timestamp, MAVLINK_SECRET_KEY_TIMESTAMP_LENGTH);

			if (bytes_write == MAVLINK_SECRET_KEY_TIMESTAMP_LENGTH) {
				_saved_timestamp = _mavlink_signing.timestamp;
			}
		}

		::fsync(fd);
		close(fd);
	}
}

uint64_t MavlinkSignControl::get_latest_timestamp(uint8_t key[]) const
{
	memcpy(key, _mavlink_signing.secret_key, MAVLINK_SECRET_KEY_LENGTH);

	uint64_t latest = 0;
	lock_streams();

	for (const auto &stream : global_mavlink_signing_streams.stream) {
		// Anybody can send our own messages back to us, and they have our own time
		if (stream.sysid == mavlink_system.sysid && stream.compid == mavlink_system.compid) {
			continue;
		}

		uint64_t timestamp = 0;
		memcpy(&timestamp, stream.timestamp_bytes, sizeof(stream.timestamp_bytes));
		latest = math::max(latest, timestamp);
	}

	unlock_streams();

	// Our own time alone would be wrong: it is ahead of all messages after a start. But the table can
	// have later times from an earlier key, which our own time does not include.
	return math::min(latest, _mavlink_signing.timestamp);
}

MavlinkSignControl::SaveResult MavlinkSignControl::save_timestamp(const uint8_t key[], uint64_t timestamp)
{
	// All instances save at the same time. Try again later instead of waiting, so that a slow SD card
	// stops one link and not all of them.
	if (pthread_mutex_trylock(&_file_mutex) != 0) {
		return SaveResult::Busy;
	}

	SaveResult result = SaveResult::Done;

	// Up to SAVE_MARGIN past the stored time, a message is rejected after a start without a save.
	if (timestamp > SAVE_MARGIN && timestamp - SAVE_MARGIN > _saved_timestamp) {
		result = SaveResult::Failed;

		// Keep the lock from reading to writing: FAT writes back the whole sector that it has read, with the key.
		int fd = ::open(MAVLINK_SECRET_FILE, O_RDWR); // don't create it again: deleting the file disables signing

		if (fd != -1) {
			struct {
				uint8_t key[MAVLINK_SECRET_KEY_LENGTH];
				uint64_t timestamp;
			} stored;

			if (::read(fd, &stored, sizeof(stored)) == sizeof(stored)) {
				if (memcmp(stored.key, key, sizeof(stored.key)) != 0) {
					// Another instance has changed the key, and this one reloads it
					result = SaveResult::Done;

				} else if (stored.timestamp >= timestamp) {
					// Another instance has stored a later time
					_saved_timestamp = stored.timestamp;
					result = SaveResult::Done;

				} else if (::lseek(fd, sizeof(stored.key), SEEK_SET) >= 0
					   && ::write(fd, &timestamp, sizeof(timestamp)) == sizeof(timestamp)
					   && ::fsync(fd) == 0) {
					_saved_timestamp = timestamp;
					result = SaveResult::Done;
				}
			}

			close(fd);
		}
	}

	pthread_mutex_unlock(&_file_mutex);
	return result;
}

bool MavlinkSignControl::accept_unsigned(uint32_t message_id, bool traffic_link)
{
	if (!_is_signing_initialized) {
		return true;
	}

	for (unsigned i = 0; i < sizeof(unsigned_messages) / sizeof(unsigned_messages[0]); i++) {
		if (unsigned_messages[i] == message_id) {
			return true;
		}
	}

	if (traffic_link) {
		for (unsigned i = 0; i < sizeof(unsigned_traffic_messages) / sizeof(unsigned_traffic_messages[0]); i++) {
			if (unsigned_traffic_messages[i] == message_id) {
				return true;
			}
		}
	}

	return false;
}

bool MavlinkSignControl::is_array_all_zeros(uint8_t arr[], size_t size)
{
	for (size_t i = 0; i < size; ++i) {
		if (arr[i] != 0) {
			return false;
		}
	}

	return true;
}
