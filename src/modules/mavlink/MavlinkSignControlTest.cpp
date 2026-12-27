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
 * Tests that a recorded message is not accepted again after a restart.
 *
 * MavlinkSignControl stores the time of the latest signed message next to the key, and accepts only newer
 * messages after the next start. The tests use instances without their threads and links: a station signs
 * a message, and an instance parses the bytes like its receiver thread does.
 */

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

#include <fcntl.h>
#include <sys/resource.h>
#include <sys/stat.h>
#include <unistd.h>

#include "mavlink_sign_control.h"

using Key = std::array<uint8_t, MAVLINK_SECRET_KEY_LENGTH>;

static constexpr Key KEY{1, 2, 3};
static constexpr Key NEW_KEY{4, 5, 6};
static constexpr Key NO_KEY{};

static constexpr uint64_t SECOND = 100000; // signing timestamps are in 10 us since 2015
static constexpr uint64_t NOW = 378144000 * SECOND;

struct KeyFile {
	Key key;
	uint64_t timestamp;
};

// A command as the station sends it, unsigned without a key
static std::vector<uint8_t> command(const Key &key, uint64_t timestamp, uint8_t link_id = 0)
{
	mavlink_signing_t signing{};
	signing.flags = MAVLINK_SIGNING_FLAG_SIGN_OUTGOING;
	signing.link_id = link_id;
	signing.timestamp = timestamp;
	memcpy(signing.secret_key, key.data(), key.size());

	mavlink_status_t status{};
	status.signing = (key == NO_KEY) ? nullptr : &signing;

	mavlink_message_t msg;
	mavlink_msg_command_long_pack_status(255, MAV_COMP_ID_MISSIONPLANNER, &status, &msg, 1, MAV_COMP_ID_AUTOPILOT1,
					     MAV_CMD_COMPONENT_ARM_DISARM, 0, 1.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f);

	std::vector<uint8_t> bytes(MAVLINK_MAX_PACKET_LEN);
	bytes.resize(mavlink_msg_to_send_buffer(bytes.data(), &msg));
	return bytes;
}

// The time in the signature of a message
static uint64_t signingTimestamp(const std::vector<uint8_t> &bytes)
{
	uint64_t timestamp = 0;
	memcpy(&timestamp, &bytes[bytes.size() - MAVLINK_SIGNATURE_BLOCK_LEN + 1], 6);
	return timestamp;
}

// One MAVLink instance of the vehicle, which loads the key file when it is created
class Instance
{
public:
	Instance() { _sign_control.start(0, &_status, [](const mavlink_status_t *, uint32_t) { return false; }); }

	bool accepts(const std::vector<uint8_t> &bytes)
	{
		uint8_t framing = MAVLINK_FRAMING_INCOMPLETE;

		for (uint8_t byte : bytes) {
			framing = mavlink_frame_char_buffer(&_buffer, &_status, byte, nullptr, nullptr);
		}

		return framing == MAVLINK_FRAMING_OK;
	}

	void setUpSigning(const Key &key, uint64_t timestamp)
	{
		mavlink_status_t status{};
		mavlink_message_t msg;
		mavlink_msg_setup_signing_pack_status(255, MAV_COMP_ID_MISSIONPLANNER, &status, &msg, 1, MAV_COMP_ID_AUTOPILOT1,
						      key.data(), timestamp);
		msg.incompat_flags |= MAVLINK_IFLAG_SIGNED; // the receiver has checked the signature already
		_sign_control.check_for_signing(&msg);
	}

	MavlinkSignControl::SaveResult save()
	{
		uint8_t key[MAVLINK_SECRET_KEY_LENGTH];
		const uint64_t timestamp = _sign_control.get_latest_timestamp(key);
		return MavlinkSignControl::save_timestamp(key, timestamp);
	}

	// Telemetry as PX4 sends it, signed with its own time
	std::vector<uint8_t> telemetry()
	{
		mavlink_message_t msg;
		mavlink_msg_attitude_pack_status(mavlink_system.sysid, mavlink_system.compid, &_status, &msg, 0, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f);
		std::vector<uint8_t> bytes(MAVLINK_MAX_PACKET_LEN);
		bytes.resize(mavlink_msg_to_send_buffer(bytes.data(), &msg));
		return bytes;
	}

	mavlink_signing_streams_t *streams() { return _status.signing_streams; }

private:
	MavlinkSignControl _sign_control;
	mavlink_status_t _status{};
	mavlink_message_t _buffer{};
};

class MavlinkSignControlTest : public ::testing::Test
{
protected:
	// Start from a vehicle that got its key just now
	void SetUp() override
	{
		// The path of the key file is relative to the working directory in SITL
		_previous_directory = open(".", O_RDONLY);
		_directory = testing::TempDir() + "MavlinkSignControlTest_XXXXXX";
		ASSERT_NE(mkdtemp(_directory.data()), nullptr);
		ASSERT_EQ(chdir(_directory.c_str()), 0);
		ASSERT_EQ(mkdir(CONFIG_BOARD_ROOT_PATH, S_IRWXU), 0);

		_instance = std::make_unique<Instance>();
		_instance->setUpSigning(KEY, NOW);
		_streams = _instance->streams();
		ASSERT_NE(_streams, nullptr);
		*_streams = {};
	}

	void TearDown() override
	{
		remove(MAVLINK_SECRET_FILE);
		remove(MAVLINK_FOLDER_PATH);
		remove(CONFIG_BOARD_ROOT_PATH);
		EXPECT_EQ(fchdir(_previous_directory), 0);
		EXPECT_EQ(remove(_directory.c_str()), 0);
		close(_previous_directory);
	}

	// Only the key file is left after a restart. The table with the time of each sender is in RAM.
	void restart()
	{
		*_streams = {};
		_instance = std::make_unique<Instance>();
	}

	// Cut the power while `write` runs, before more than `size` bytes of the file have reached the card
	template<typename F>
	void cutPower(rlim_t size, F write)
	{
		rlimit limit;
		ASSERT_EQ(getrlimit(RLIMIT_FSIZE, &limit), 0);
		signal(SIGXFSZ, SIG_IGN);
		const rlimit cut{size, limit.rlim_max};
		ASSERT_EQ(setrlimit(RLIMIT_FSIZE, &cut), 0);
		write();
		ASSERT_EQ(setrlimit(RLIMIT_FSIZE, &limit), 0);
		restart();
	}

	static KeyFile readKeyFile()
	{
		KeyFile file{};
		const int fd = open(MAVLINK_SECRET_FILE, O_RDONLY);
		EXPECT_EQ(read(fd, &file, sizeof(file)), 40);
		close(fd);
		return file;
	}

	std::unique_ptr<Instance> _instance;
	mavlink_signing_streams_t *_streams{nullptr};
	std::string _directory;
	int _previous_directory{-1};
};

TEST_F(MavlinkSignControlTest, RecordedMessageIsRejectedAfterRestart)
{
	// GIVEN: a command that was recorded when the vehicle accepted it, an hour after it got the key
	const auto recorded = command(KEY, NOW + 3600 * SECOND);
	ASSERT_TRUE(_instance->accepts(recorded));
	_instance->save();

	// WHEN: the vehicle restarts
	restart();

	// THEN: it rejects the recorded command
	EXPECT_FALSE(_instance->accepts(recorded));
}

TEST_F(MavlinkSignControlTest, MessageAfterLastSaveIsRejectedAfterPowerCut)
{
	// GIVEN: a vehicle that has saved the time of a command, and then accepted the next one, a reboot say
	ASSERT_TRUE(_instance->accepts(command(KEY, NOW + 100 * SECOND)));
	_instance->save();
	const auto recorded = command(KEY, NOW + 100 * SECOND + 1);
	ASSERT_TRUE(_instance->accepts(recorded));

	// WHEN: the vehicle restarts before the next save, after a power cut say
	restart();

	// THEN: it rejects the recorded command
	EXPECT_FALSE(_instance->accepts(recorded));
}

TEST_F(MavlinkSignControlTest, FailedSaveIsReported)
{
	// GIVEN: a vehicle that heard a message, and a key file that can no longer be written
	ASSERT_TRUE(_instance->accepts(command(KEY, NOW + 100 * SECOND)));
	ASSERT_EQ(remove(MAVLINK_SECRET_FILE), 0);

	// WHEN: it saves
	const MavlinkSignControl::SaveResult result = _instance->save();

	// THEN: the save is not reported as done, so that it is tried again and reported
	EXPECT_EQ(result, MavlinkSignControl::SaveResult::Failed);
}

TEST_F(MavlinkSignControlTest, NextMessageIsAcceptedAfterQuickRestarts)
{
	// GIVEN: a station that signs each command with the next timestamp, after the later one of the vehicle,
	// as the MAVLink signing specification asks
	uint64_t timestamp = NOW;
	int accepted = 0;

	// WHEN: the vehicle restarts after each command
	for (int i = 0; i < 10; i++) {
		timestamp = std::max(timestamp, signingTimestamp(_instance->telemetry())) + 1;
		accepted += _instance->accepts(command(KEY, timestamp));
		_instance->save();
		restart();
	}

	// THEN: it accepts all of them
	EXPECT_EQ(accepted, 10);
}

TEST_F(MavlinkSignControlTest, PowerCutDuringSaveKeepsKey)
{
	for (rlim_t size = 0; size <= sizeof(KeyFile); size++) {
		// GIVEN: a vehicle that heard a message after the last save
		ASSERT_TRUE(_instance->accepts(command(KEY, NOW + (size + 1) * 100 * SECOND)));

		// WHEN: the power is cut while it saves
		cutPower(size, [this]() { _instance->save(); });

		// THEN: signing is still active with the key
		EXPECT_EQ(readKeyFile().key, KEY) << size;
		EXPECT_FALSE(_instance->accepts(command(NO_KEY, 0))) << size;
	}
}

TEST_F(MavlinkSignControlTest, PowerCutDuringKeyChangeKeepsSigningActive)
{
	// GIVEN: a vehicle with a key

	// WHEN: the power is cut while the key is changed, before the new one has reached the card
	cutPower(0, [this]() { _instance->setUpSigning(NEW_KEY, NOW); });

	// THEN: signing is still active with the old key
	EXPECT_FALSE(_instance->accepts(command(NO_KEY, 0)));
	EXPECT_TRUE(_instance->accepts(command(KEY, NOW + 100 * SECOND)));
}

TEST_F(MavlinkSignControlTest, StoredTimeDoesNotGoBack)
{
	// GIVEN: two instances, and the station of the second one has a clock that is 10 s behind
	Instance other;
	ASSERT_TRUE(other.accepts(command(KEY, NOW + 80 * SECOND, 1)));
	ASSERT_TRUE(_instance->accepts(command(KEY, NOW + 100 * SECOND)));
	ASSERT_TRUE(other.accepts(command(KEY, NOW + 90 * SECOND, 2)));

	// WHEN: the second one saves last
	_instance->save();
	other.save();

	// THEN: the later time is still stored
	EXPECT_EQ(readKeyFile().timestamp, NOW + 100 * SECOND);
}

TEST_F(MavlinkSignControlTest, ChangedKeyIsNotOverwritten)
{
	// GIVEN: two instances, and the second one has heard a message
	Instance other;
	ASSERT_TRUE(other.accepts(command(KEY, NOW + 100 * SECOND)));

	// WHEN: the key is changed on the first one, and the second one saves before it reloads the key
	_instance->setUpSigning(NEW_KEY, NOW + 50 * SECOND);
	other.save();

	// THEN: the new key and its time are still stored
	EXPECT_EQ(readKeyFile().key, NEW_KEY);
	EXPECT_EQ(readKeyFile().timestamp, NOW + 50 * SECOND);
}

TEST_F(MavlinkSignControlTest, DisabledSigningStaysDisabled)
{
	// GIVEN: two instances, and the second one has heard a message
	Instance other;
	ASSERT_TRUE(other.accepts(command(KEY, NOW + 100 * SECOND)));

	// WHEN: signing is disabled on the first one, and the second one saves before it reloads the key
	_instance->setUpSigning(NO_KEY, 0);
	other.save();
	restart();

	// THEN: signing is still disabled after a restart
	EXPECT_TRUE(_instance->accepts(command(NO_KEY, 0)));
	EXPECT_EQ(readKeyFile().timestamp, 0u);
}

TEST_F(MavlinkSignControlTest, NewKeyDoesNotGetTimeOfOldKey)
{
	// GIVEN: a vehicle that heard a station with a clock that is a day ahead
	ASSERT_TRUE(_instance->accepts(command(KEY, NOW + 86400 * SECOND)));
	_instance->save();

	// WHEN: it gets a new key with the right time
	_instance->setUpSigning(NEW_KEY, NOW);
	_instance->save();

	// THEN: the right time is stored
	EXPECT_EQ(readKeyFile().timestamp, NOW);
}

TEST_F(MavlinkSignControlTest, NothingIsWrittenWithoutKeyFile)
{
	// GIVEN: a vehicle without a key, and one with a key whose file was deleted to disable signing
	Instance with_key;
	ASSERT_TRUE(with_key.accepts(command(KEY, NOW + 100 * SECOND)));
	ASSERT_EQ(remove(MAVLINK_SECRET_FILE), 0);
	Instance without_key;
	ASSERT_TRUE(without_key.accepts(command(KEY, NOW + 100 * SECOND)));

	// WHEN: both save
	without_key.save();
	with_key.save();

	// THEN: there is still no file
	EXPECT_NE(access(MAVLINK_SECRET_FILE, F_OK), 0);
}

TEST_F(MavlinkSignControlTest, SameKeyAgainKeepsOldMessagesRejected)
{
	// GIVEN: a vehicle that has restarted after it accepted a command
	const auto recorded = command(KEY, NOW + 90 * SECOND);
	ASSERT_TRUE(_instance->accepts(recorded));
	ASSERT_TRUE(_instance->accepts(command(KEY, NOW + 100 * SECOND)));
	_instance->save();
	restart();

	// WHEN: the station sets the same key again
	_instance->setUpSigning(KEY, NOW + 110 * SECOND);

	// THEN: the recorded command is still rejected
	EXPECT_FALSE(_instance->accepts(recorded));
}

TEST_F(MavlinkSignControlTest, EchoOfOwnMessageIsNotStored)
{
	// GIVEN: a vehicle that has restarted, so that its own time is ahead
	restart();

	// WHEN: somebody sends its own message back
	ASSERT_TRUE(_instance->accepts(_instance->telemetry()));
	_instance->save();

	// THEN: its own time is not stored
	EXPECT_EQ(readKeyFile().timestamp, NOW);
}
