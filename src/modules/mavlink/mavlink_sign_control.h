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
 * @file mavlink_sign_control.h
 * Mavlink messages signing control helpers.
 *
 * @author Yulian oifa <yulian.oifa@mobius-software.com>
 */

#ifndef MAVLINK_SIGN_CONTROL_H_
#define MAVLINK_SIGN_CONTROL_H_

#define MAVLINK_SD_ROOT_PATH    CONFIG_BOARD_ROOT_PATH "/"
#define MAVLINK_FOLDER_PATH MAVLINK_SD_ROOT_PATH"/mavlink"
#define MAVLINK_SECRET_FILE MAVLINK_FOLDER_PATH"/mavlink-signing-key.bin"

#define MAVLINK_SECRET_KEY_TIMESTAMP_LENGTH 8 ///< size of timestamp in bytes
#define MAVLINK_SECRET_KEY_LENGTH 32 ///< size of key in bytes

#include <pthread.h>

#include "mavlink_receiver.h"

class Mavlink;

class MavlinkSignControl
{

public:
	MavlinkSignControl();
	~MavlinkSignControl();

	/**
	 * Initialize signing state and read key from file.
	 * Only enables signing if a valid key exists on the SD card.
	 */
	void start(int instance_id, mavlink_status_t *mavlink_status,
		   mavlink_accept_unsigned_t accept_unsigned_callback);

	enum SetupSigningResult {
		NOT_SETUP_SIGNING = 0,  ///< Message was not SETUP_SIGNING
		KEY_ACCEPTED,           ///< New key provisioned successfully
		SIGNING_DISABLED,       ///< Signing disabled via signed blank key
		BLANK_KEY_REJECTED      ///< Blank key rejected (unsigned or signing not active)
	};

	/**
	 * Checks whether the message is SETUP_SIGNING, and if yes, updates local key.
	 * Enables or disables signing based on whether the new key is valid.
	 */
	SetupSigningResult check_for_signing(const mavlink_message_t *msg);

	/**
	 * Reload key from SD card file. Called on the instance's own receiver thread
	 * when the signing key dirty flag is set by another instance.
	 */
	void reload_key();

	/**
	 * Stores the key and timestamp from memory to file
	 */
	void write_key_and_timestamp();

	/**
	 * Get the current key and the time of the latest message signed with it, for save_timestamp().
	 * Call it with lock_send() held.
	 * @return 0 without a key or a message
	 */
	uint64_t get_latest_timestamp(uint8_t key[]) const;

	/**
	 * A message can be this far (in 10 us) past the stored time before it is saved. A start begins this far
	 * ahead too, so that a power cut before a save does not make a message valid again.
	 */
	static constexpr uint64_t SAVE_MARGIN = 30 * 100000ULL;

	enum class SaveResult {
		Done,   ///< saved, or within SAVE_MARGIN of the stored time
		Busy,   ///< another instance is using the file: try again later
		Failed  ///< the file could not be read or written
	};

	/**
	 * Stores the time of the latest message if it is more than SAVE_MARGIN past the stored one, so that a
	 * restart does not make older ones valid again. Call it often: it only accesses the file to save.
	 * It can block on the SD card: call it without lock_send(), and not from the receiver thread.
	 */
	static SaveResult save_timestamp(const uint8_t key[], uint64_t timestamp);

	/**
	 * Checks whether an unsigned message should be accepted
	 * @param traffic_link true if the link is configured for a traffic receiver, which may
	 *                     send traffic messages unsigned
	 */
	bool accept_unsigned(uint32_t message_id, bool traffic_link);

	/**
	 * Only call from the instance's receiver thread, which is the only thread that changes it.
	 */
	bool is_signing_active() const { return _is_signing_initialized; }

	static bool is_array_all_zeros(uint8_t arr[], size_t size);

	/**
	 * Lock the signing stream table shared by all instances.
	 * mavlink_frame_char() reads and updates it when checking a signature,
	 * so a receiver with signing active must hold this lock while parsing.
	 * Take it inside lock_send(), never the other way round.
	 */
	static void lock_streams() { pthread_mutex_lock(&_streams_mutex); }
	static void unlock_streams() { pthread_mutex_unlock(&_streams_mutex); }

private:
	static pthread_mutex_t _streams_mutex;
	static pthread_mutex_t _file_mutex; ///< held while changing the key file, which all instances share
	static uint64_t _saved_timestamp; ///< the time in the key file, guarded by _file_mutex

	mavlink_signing_t _mavlink_signing {};
	mavlink_status_t *_mavlink_status{nullptr};

	bool _is_signing_initialized{false};

	/**
	 * Wire or unwire the signing struct into the mavlink status based on key state.
	 */
	void _update_signing_state();
};


#endif /* MAVLINK_SIGN_CONTROL_H_ */
