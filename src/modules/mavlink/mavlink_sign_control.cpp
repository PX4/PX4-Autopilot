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
#include <drivers/drv_sensor.h>
#include <lib/drivers/device/Device.hpp>
#include <uORB/topics/vehicle_gnss.h>
#include <sys/stat.h>

// Shared by all instances so that a signed message cannot be replayed on another link.
// Guarded by _streams_mutex.
static mavlink_signing_streams_t global_mavlink_signing_streams = {};

pthread_mutex_t MavlinkSignControl::_streams_mutex = PTHREAD_MUTEX_INITIALIZER;
pthread_mutex_t MavlinkSignControl::_file_mutex = PTHREAD_MUTEX_INITIALIZER;
uint64_t MavlinkSignControl::_first_timestamp = 0;
MavlinkSignControl::KeyFile MavlinkSignControl::_stored{};
hrt_abstime MavlinkSignControl::_next_save = 0;
unsigned MavlinkSignControl::_save_failures = 0;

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

static constexpr uint64_t signing_epoch_s = 1420070400ULL; // 2015-01-01 UTC
static constexpr uint64_t usec_per_tick = 10;
// Leave room for the restart margin in a 48-bit timestamp.
static constexpr uint64_t signing_limit_us = ((1ULL << 48) - 1 - MavlinkSignControl::SAVE_MARGIN) * usec_per_tick;

hrt_abstime MavlinkSigningClock::monotonic_time()
{
#if defined(ENABLE_LOCKSTEP_SCHEDULER)
	// The RTC and the ground station follow host time even if the simulation runs faster.
	timespec ts{};
	return system_clock_gettime(CLOCK_MONOTONIC, &ts) == 0 ? ts_to_abstime(&ts) : 0;
#else
	return hrt_absolute_time();
#endif
}

void MavlinkSigningClock::init(const timespec &utc, hrt_abstime now)
{
	if (now != 0 && utc.tv_sec > 0 && static_cast<uint64_t>(utc.tv_sec) <= signing_epoch_s + signing_limit_us / 1000000
	    && utc.tv_nsec >= 0 && utc.tv_nsec < 1000000000L) {
		advance(static_cast<uint64_t>(utc.tv_sec) * 1000000 + utc.tv_nsec / 1000, now);
	}
}

void MavlinkSigningClock::advance(uint64_t unix_usec, hrt_abstime sample_time)
{
	constexpr uint64_t epoch = signing_epoch_s * 1000000;

	if (unix_usec > epoch && unix_usec - epoch > sample_time
	    && unix_usec - epoch < signing_limit_us) {
		_utc_offset_us = math::max(_utc_offset_us, unix_usec - epoch - sample_time);
	}
}

void MavlinkSigningClock::update(const vehicle_gnss_s &sample, hrt_abstime now, hrt_abstime sensor_now)
{
	const auto &gps = sample.receiver;
	device::Device::DeviceId id{};
	id.devid = gps.device_id;

	if (!sample.usable || gps.timestamp == 0 || gps.timestamp > sensor_now || sensor_now - gps.timestamp > 1000000
	    || gps.fix_type < sensor_gnss_s::FIX_TYPE_3D || gps.fix_type > sensor_gnss_s::FIX_TYPE_RTK_FIXED
	    || gps.spoofing_state == sensor_gnss_s::SPOOFING_STATE_DETECTED || gps.jamming_state == sensor_gnss_s::JAMMING_STATE_DETECTED
	    || gps.authentication_state == sensor_gnss_s::AUTHENTICATION_STATE_ERROR
	    || id.devid == 0 || id.devid_s.devtype == DRV_GPS_DEVTYPE_SIM
	    || id.devid_s.bus_type == device::Device::DeviceBusType_SIMULATION
	    || id.devid_s.bus_type == device::Device::DeviceBusType_MAVLINK) {
		return;
	}

	// The relative time is signed. Compute age in the sensor clock domain before applying it to host time.
	const int64_t age = static_cast<int64_t>(sensor_now - gps.timestamp) - gps.timestamp_time_relative;

	if (now != 0 && age >= 0 && age <= 2000000 && static_cast<uint64_t>(age) <= math::min(sensor_now, now)) {
		advance(gps.time_utc_usec, now - age);
	}
}

uint64_t MavlinkSigningClock::timestamp(hrt_abstime now) const
{
	if (now == 0 || _utc_offset_us == 0 || now >= signing_limit_us - _utc_offset_us) {
		return 0;
	}

	return (_utc_offset_us + now) / usec_per_tick;
}

void MavlinkSignControl::update_clock(hrt_abstime now, hrt_abstime sensor_now, const vehicle_gnss_s *sample)
{
	LockGuard lg{_streams_mutex};

	if (sample) {
		_clock.update(*sample, now, sensor_now);
	}

	if (_is_signing_initialized) {
		_mavlink_signing.timestamp = math::max(_mavlink_signing.timestamp, _clock.timestamp(now));
	}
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
		LockGuard lg{_file_mutex};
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

						// A message that was accepted before is at most SAVE_MARGIN newer than the stored time.
						const uint64_t stored_timestamp = _mavlink_signing.timestamp;
						_mavlink_signing.timestamp += SAVE_MARGIN + 1;

						// Only the first instance after a boot. Later ones, on USB for example, have the
						// table of senders for everything since then.
						if (is_array_all_zeros(_stored.key, sizeof(_stored.key))) {
							LockGuard streams_lg{_streams_mutex};
							_first_timestamp = _mavlink_signing.timestamp;
						}

						memcpy(_stored.key, _mavlink_signing.secret_key, sizeof(_stored.key));
						_stored.timestamp = stored_timestamp;
						_save_failures = 0;
						_next_save = 0;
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
		return write_key_and_timestamp() ? SIGNING_DISABLED : KEY_NOT_SAVED;
	}

	if (memcmp(_mavlink_signing.secret_key, setup_signing.secret_key, MAVLINK_SECRET_KEY_LENGTH) != 0) {
		memcpy(_mavlink_signing.secret_key, setup_signing.secret_key, MAVLINK_SECRET_KEY_LENGTH);
		_mavlink_signing.timestamp = 0;

		LockGuard lg{_streams_mutex};
		_first_timestamp = 0; // that was for messages with the old key
	}

	// If it is the same key again, the time must not go back: that makes older messages valid again.
	_mavlink_signing.timestamp = math::max(_mavlink_signing.timestamp, (uint64_t)setup_signing.initial_timestamp);
	_is_signing_initialized = true;

	_update_signing_state();
	return write_key_and_timestamp() ? KEY_ACCEPTED : KEY_NOT_SAVED;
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
		update_clock(MavlinkSigningClock::monotonic_time(), 0, nullptr);
		_mavlink_signing.flags = MAVLINK_SIGNING_FLAG_SIGN_OUTGOING;
		_mavlink_status->signing = &_mavlink_signing;
		_mavlink_status->signing_streams = &global_mavlink_signing_streams;

	} else {
		_mavlink_signing.flags = 0;
		_mavlink_status->signing = nullptr;
		_mavlink_status->signing_streams = nullptr;
	}
}

bool MavlinkSignControl::write_key_and_timestamp()
{
	LockGuard lg{_file_mutex};
	KeyFile file{};
	memcpy(file.key, _mavlink_signing.secret_key, sizeof(file.key));
	file.timestamp = _mavlink_signing.timestamp;

	// If it is the same key again, another instance can have stored a later time.
	if (memcmp(file.key, _stored.key, sizeof(file.key)) == 0) {
		file.timestamp = math::max(file.timestamp, _stored.timestamp);
	}

	// Overwrite in place, without O_TRUNC: a power cut must not leave an empty file, which disables signing.
	int fd = ::open(MAVLINK_SECRET_FILE, O_CREAT | O_WRONLY, PX4_O_MODE_600);

	if (fd == -1) {
		if (errno != ENOENT) {
			PX4_ERR("failed opening mavlink secret key file for writing: %s (%i)", MAVLINK_SECRET_FILE, errno);
		}

		return false;
	}

	// FAT writes the sector in fsync(), so that is the call that fails
	const bool success = ::write(fd, &file, sizeof(file)) == sizeof(file) && ::fsync(fd) == 0;

	if (success) {
		_stored = file;
		_save_failures = 0;
		_next_save = 0;
	}

	close(fd);
	return success;
}

uint64_t MavlinkSignControl::get_latest_timestamp(uint8_t key[]) const
{
	if (!_is_signing_initialized) {
		return 0;
	}

	memcpy(key, _mavlink_signing.secret_key, MAVLINK_SECRET_KEY_LENGTH);

	uint64_t latest = 0;
	pthread_mutex_lock(&_streams_mutex);

	for (const auto &stream : global_mavlink_signing_streams.stream) {
		// Anybody can send our own messages back to us, and they have our own time
		if (stream.sysid == mavlink_system.sysid && stream.compid == mavlink_system.compid) {
			continue;
		}

		uint64_t timestamp = 0;
		memcpy(&timestamp, stream.timestamp_bytes, sizeof(stream.timestamp_bytes));
		latest = math::max(latest, timestamp);
	}

	pthread_mutex_unlock(&_streams_mutex);

	// Our own time alone would be wrong: it is ahead of all messages after a start. But the table can
	// have later times from an earlier key, which our own time does not include.
	return math::min(latest, _mavlink_signing.timestamp);
}

bool MavlinkSignControl::save_timestamp(const uint8_t key[], uint64_t timestamp, hrt_abstime now)
{
	// Another instance is using the file. Try again in the next loop instead of waiting, so that a slow SD card
	// stops one link and not all of them.
	if (pthread_mutex_trylock(&_file_mutex) != 0) {
		return true;
	}

	bool report_failure = false;

	// Up to SAVE_MARGIN past the stored time, a message is rejected after a start without a save. With another key,
	// this instance has not loaded the one yet that another instance has set.
	if (memcmp(key, _stored.key, sizeof(_stored.key)) == 0
	    && timestamp > _stored.timestamp + SAVE_MARGIN && now >= _next_save) {
		const hrt_abstime start = hrt_absolute_time();

		if (!update_file(timestamp)) {
			// The telemetry of this link has stopped for that long: spend no more than 5 % of the time on it
			_next_save = now + math::max(SAVE_RETRY_INTERVAL, 20 * hrt_elapsed_time(&start));
			report_failure = ++_save_failures == 2;
		}
	}

	pthread_mutex_unlock(&_file_mutex);
	return !report_failure;
}

bool MavlinkSignControl::update_file(uint64_t timestamp)
{
	int fd = ::open(MAVLINK_SECRET_FILE, O_RDWR); // don't create it again: deleting the file disables signing

	if (fd == -1) {
		return false;
	}

	// The lock is held from reading to writing: FAT writes back the whole sector that it has read, with the key.
	KeyFile file;
	bool success = ::read(fd, &file, sizeof(file)) == sizeof(file)
		       && memcmp(file.key, _stored.key, sizeof(file.key)) == 0;

	if (success && file.timestamp < timestamp) {
		file.timestamp = timestamp;
		success = ::lseek(fd, sizeof(file.key), SEEK_SET) >= 0
			  && ::write(fd, &file.timestamp, sizeof(file.timestamp)) == sizeof(file.timestamp)
			  && ::fsync(fd) == 0;
	}

	if (success) {
		_stored.timestamp = file.timestamp;
		_save_failures = 0;
		_next_save = 0;
	}

	close(fd);
	return success;
}

uint64_t MavlinkSignControl::begin_signature_check()
{
	pthread_mutex_lock(&_streams_mutex);

	// The library accepts the first message of a sender up to MAVLINK_SIGNING_TIMESTAMP_LIMIT seconds behind our time
	// (in 10 us). Put it that far ahead, so that this message has to be newer than the ones from before the start. Do it
	// only for this check: stations adopt the time of our messages, and would then be ahead of all others.
	const uint64_t limit = MAVLINK_SIGNING_TIMESTAMP_LIMIT * 100000ULL;
	const uint64_t own_timestamp = _mavlink_signing.timestamp;
	_mavlink_signing.timestamp = math::max(own_timestamp, _first_timestamp + limit);
	return own_timestamp;
}

void MavlinkSignControl::end_signature_check(uint64_t own_timestamp, const mavlink_message_t *buffer)
{
	uint64_t timestamp = 0;

	if (_mavlink_signing.last_status == MAVLINK_SIGNING_STATUS_OK) {
		memcpy(&timestamp, &buffer->signature[1], 6);
	}

	_mavlink_signing.timestamp = math::max(own_timestamp, timestamp);
	pthread_mutex_unlock(&_streams_mutex);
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
