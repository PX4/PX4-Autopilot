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
#include <atomic>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <fcntl.h>
#include <sys/resource.h>
#include <sys/stat.h>
#include <unistd.h>

#include <drivers/drv_sensor.h>
#include <lib/drivers/device/Device.hpp>
#include <uORB/topics/sensor_gps.h>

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
static std::vector<uint8_t> command(const Key &key, uint64_t timestamp, uint8_t link_id = 0, uint8_t sysid = 255)
{
	mavlink_signing_t signing{};
	signing.flags = MAVLINK_SIGNING_FLAG_SIGN_OUTGOING;
	signing.link_id = link_id;
	signing.timestamp = timestamp;
	memcpy(signing.secret_key, key.data(), key.size());

	mavlink_status_t status{};
	status.signing = (key == NO_KEY) ? nullptr : &signing;

	mavlink_message_t msg;
	mavlink_msg_command_long_pack_status(sysid, MAV_COMP_ID_MISSIONPLANNER, &status, &msg, 1, MAV_COMP_ID_AUTOPILOT1,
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
	explicit Instance(MavlinkSigningClock *clock = nullptr) : _sign_control(clock ? * clock : _own_clock)
	{
		_sign_control.start(0, &_status, [](const mavlink_status_t *, uint32_t) { return false; });
	}

	void updateClock(hrt_abstime now, const sensor_gps_s *sample) { _sign_control.update_clock(now, now, sample); }

	bool accepts(const std::vector<uint8_t> &bytes)
	{
		uint8_t framing = MAVLINK_FRAMING_INCOMPLETE;

		for (uint8_t byte : bytes) {
			// As in MavlinkReceiver::run()
			const bool checks_signature = _sign_control.is_signing_active()
						      && _status.parse_state == MAVLINK_PARSE_STATE_SIGNATURE_WAIT && _status.signature_wait == 1;
			const uint64_t own_timestamp = checks_signature ? _sign_control.begin_signature_check() : 0;
			framing = mavlink_frame_char_buffer(&_buffer, &_status, byte, nullptr, nullptr);

			if (checks_signature) {
				_sign_control.end_signature_check(own_timestamp, &_buffer);
			}
		}

		return framing == MAVLINK_FRAMING_OK;
	}

	MavlinkSignControl::SetupSigningResult setUpSigning(const Key &key, uint64_t timestamp)
	{
		mavlink_status_t status{};
		mavlink_message_t msg;
		mavlink_msg_setup_signing_pack_status(255, MAV_COMP_ID_MISSIONPLANNER, &status, &msg, 1, MAV_COMP_ID_AUTOPILOT1,
						      key.data(), timestamp);
		msg.incompat_flags |= MAVLINK_IFLAG_SIGNED; // the receiver has checked the signature already
		return _sign_control.check_for_signing(&msg);
	}

	// Saves after the retry interval if no time is given. Returns false if a failure has to be reported.
	bool save(hrt_abstime now = _now += MavlinkSignControl::SAVE_RETRY_INTERVAL)
	{
		uint8_t key[MAVLINK_SECRET_KEY_LENGTH];
		const uint64_t timestamp = _sign_control.get_latest_timestamp(key);
		return MavlinkSignControl::save_timestamp(key, timestamp, now);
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

	void reloadKey() { _sign_control.reload_key(); }

	mavlink_signing_streams_t *streams() { return _status.signing_streams; }

private:
	static hrt_abstime _now;
	MavlinkSigningClock _own_clock;
	MavlinkSignControl _sign_control;
	mavlink_status_t _status{};
	mavlink_message_t _buffer{};
};

hrt_abstime Instance::_now = 0;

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

		_instance = std::make_unique<Instance>();
		_instance->setUpSigning(KEY, NOW);
		_streams = _instance->streams();
		ASSERT_NE(_streams, nullptr);
		*_streams = {};
	}

	void TearDown() override
	{
		// Also makes PX4 forget the stored key and time, as a restart does
		_instance->setUpSigning(NO_KEY, 0);

		remove(MAVLINK_SECRET_FILE);
		remove(MAVLINK_FOLDER_PATH);
		EXPECT_EQ(fchdir(_previous_directory), 0);
		EXPECT_EQ(remove(_directory.c_str()), 0);
		close(_previous_directory);
	}

	// Only the key file is left after a restart. The rest is in RAM, also the time of each sender.
	void restart()
	{
		const KeyFile file = readKeyFile();
		_instance->setUpSigning(NO_KEY, 0); // makes PX4 forget the stored key and time
		writeKeyFile(file);
		*_streams = {};
		_instance = std::make_unique<Instance>();
	}

	// Cut the power while `write` runs, before more than `size` bytes of the file have reached the card
	template<typename F>
	void cutPower(rlim_t size, F write, bool with_restart = true)
	{
		rlimit limit;
		ASSERT_EQ(getrlimit(RLIMIT_FSIZE, &limit), 0);
		signal(SIGXFSZ, SIG_IGN);
		const rlimit cut{size, limit.rlim_max};
		ASSERT_EQ(setrlimit(RLIMIT_FSIZE, &cut), 0);
		write();
		ASSERT_EQ(setrlimit(RLIMIT_FSIZE, &limit), 0);

		if (with_restart) {
			restart();
		}
	}

	// Save on a card that does not answer until `meanwhile` is done, or for 5 s. Reading a pipe waits for data.
	// Returns false if it took the 5 s.
	template<typename F>
	bool saveOnSlowCard(const KeyFile &answer, F meanwhile, hrt_abstime now = 1)
	{
		EXPECT_EQ(remove(MAVLINK_SECRET_FILE), 0);
		EXPECT_EQ(mkfifo(MAVLINK_SECRET_FILE, S_IRUSR | S_IWUSR), 0);
		std::thread save([this, now]() { _instance->save(now); });
		int fd = -1;

		for (int ms = 0; fd == -1 && ms < 5000; ms++) {
			usleep(1000);
			fd = open(MAVLINK_SECRET_FILE, O_WRONLY | O_NONBLOCK); // works once it is open for reading
		}

		std::atomic<bool> done{false};
		bool timeout = false;
		std::thread card([&]() {
			for (int ms = 0; !done && ms < 5000; ms++) { usleep(1000); }

			timeout = !done;
			EXPECT_EQ(write(fd, &answer, sizeof(answer)), 40);
		});
		meanwhile();
		done = true;
		card.join();
		save.join();
		close(fd);
		EXPECT_EQ(remove(MAVLINK_SECRET_FILE), 0);
		return !timeout;
	}

	static void writeKeyFile(const KeyFile &file)
	{
		const int fd = open(MAVLINK_SECRET_FILE, O_CREAT | O_WRONLY, S_IRUSR | S_IWUSR);
		EXPECT_EQ(write(fd, &file, sizeof(file)), 40);
		close(fd);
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

TEST_F(MavlinkSignControlTest, FailedSaveIsReportedOnceForAllInstances)
{
	// GIVEN: two instances that heard a message, and a key file that cannot be opened
	Instance other;
	ASSERT_TRUE(_instance->accepts(command(KEY, NOW + 100 * SECOND)));
	ASSERT_TRUE(other.accepts(command(KEY, NOW + 100 * SECOND, 1)));
	ASSERT_EQ(remove(MAVLINK_SECRET_FILE), 0);

	// WHEN: both save in each of three retry intervals
	std::vector<bool> reports;

	for (hrt_abstime now = 1; now < 3 * MavlinkSignControl::SAVE_RETRY_INTERVAL; now += MavlinkSignControl::SAVE_RETRY_INTERVAL) {
		reports.push_back(!_instance->save(now));
		reports.push_back(!other.save(now));
	}

	// THEN: only the second failure is reported, and by one of them
	EXPECT_EQ(reports, (std::vector<bool> {false, false, true, false, false, false}));
}

TEST_F(MavlinkSignControlTest, UnsavedKeyDoesNotKeepTheCardBusy)
{
	// GIVEN: a vehicle that got a new key, which could not be written to the file
	cutPower(0, [this]() { _instance->setUpSigning(NEW_KEY, NOW); }, false);
	ASSERT_TRUE(_instance->accepts(command(NEW_KEY, NOW + 100 * SECOND)));

	// WHEN: it saves twice within the retry interval, and the file gets the new key in between
	EXPECT_TRUE(_instance->save(1));
	writeKeyFile({NEW_KEY, NOW});
	EXPECT_TRUE(_instance->save(2));

	// THEN: the second save has not used the file
	EXPECT_EQ(readKeyFile().timestamp, NOW);
}

TEST_F(MavlinkSignControlTest, FailedSaveIsRepeatedAfterTheRetryInterval)
{
	// GIVEN: a vehicle that heard a message and could not save, because the file was away
	const char *away = "mavlink-signing-key.away";
	const hrt_abstime failure = 1000;
	ASSERT_TRUE(_instance->accepts(command(KEY, NOW + 100 * SECOND)));
	ASSERT_EQ(rename(MAVLINK_SECRET_FILE, away), 0);
	_instance->save(failure);
	ASSERT_EQ(rename(away, MAVLINK_SECRET_FILE), 0);

	// WHEN: it saves right before and right after the end of the retry interval
	_instance->save(failure + MavlinkSignControl::SAVE_RETRY_INTERVAL - 1);
	const uint64_t before = readKeyFile().timestamp;
	_instance->save(failure + MavlinkSignControl::SAVE_RETRY_INTERVAL);
	const uint64_t after = readKeyFile().timestamp;

	// THEN: only the second one uses the file
	EXPECT_EQ(before, NOW);
	EXPECT_EQ(after, NOW + 100 * SECOND);
}

TEST_F(MavlinkSignControlTest, SlowFailureIsRepeatedLater)
{
	// GIVEN: a vehicle that could not save, because the card gave a wrong answer after 0.6 s
	const hrt_abstime failure = 1000;
	ASSERT_TRUE(_instance->accepts(command(KEY, NOW + 100 * SECOND)));
	saveOnSlowCard({NEW_KEY, NOW}, []() { usleep(600000); }, failure);
	writeKeyFile({KEY, NOW});

	// WHEN: it saves after the retry interval, and much later
	_instance->save(failure + MavlinkSignControl::SAVE_RETRY_INTERVAL);
	const uint64_t after_interval = readKeyFile().timestamp;
	_instance->save(failure + 1000 * MavlinkSignControl::SAVE_RETRY_INTERVAL);
	const uint64_t much_later = readKeyFile().timestamp;

	// THEN: only the second one uses the file
	EXPECT_EQ(after_interval, NOW);
	EXPECT_EQ(much_later, NOW + 100 * SECOND);
}

TEST_F(MavlinkSignControlTest, SlowCardStopsOnlyOneInstance)
{
	// GIVEN: two instances that heard a message, and the first one waits for the card
	Instance other;
	ASSERT_TRUE(_instance->accepts(command(KEY, NOW + 100 * SECOND)));
	ASSERT_TRUE(other.accepts(command(KEY, NOW + 100 * SECOND, 1)));
	bool report = true;

	// WHEN: the other one saves in the meantime
	const bool did_not_wait = saveOnSlowCard({KEY, NOW}, [&]() { report = !other.save(); });
	writeKeyFile({KEY, NOW});

	// THEN: it does not wait for the card, and reports no failure
	EXPECT_TRUE(did_not_wait);
	EXPECT_FALSE(report);
}

TEST_F(MavlinkSignControlTest, OnboardComputerWithTheSystemIdOfTheVehicleIsStored)
{
	// GIVEN: a message of an onboard computer, which uses the system ID of the vehicle
	ASSERT_TRUE(_instance->accepts(command(KEY, NOW + 100 * SECOND, 0, mavlink_system.sysid)));

	// WHEN: the vehicle saves
	_instance->save();

	// THEN: the time of the message is stored
	EXPECT_EQ(readKeyFile().timestamp, NOW + 100 * SECOND);
}

TEST_F(MavlinkSignControlTest, TimeIsOnlyStoredPastTheMargin)
{
	// GIVEN: a vehicle with a key
	const uint64_t margin = MavlinkSignControl::SAVE_MARGIN;

	// WHEN: it hears a message at the margin, and then the first one past it
	ASSERT_TRUE(_instance->accepts(command(KEY, NOW + margin)));
	_instance->save();
	const uint64_t at_margin = readKeyFile().timestamp;
	ASSERT_TRUE(_instance->accepts(command(KEY, NOW + margin + 1)));
	_instance->save();
	const uint64_t past_margin = readKeyFile().timestamp;

	// THEN: only the time of the second one is stored
	EXPECT_EQ(at_margin, NOW);
	EXPECT_EQ(past_margin, NOW + margin + 1);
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

TEST_F(MavlinkSignControlTest, StationWithItsOwnClockWaitsNoLongerThanTheMargin)
{
	// GIVEN: a vehicle that has restarted after it stored the time of a command
	const uint64_t stored = NOW + 100 * SECOND;
	ASSERT_TRUE(_instance->accepts(command(KEY, stored)));
	_instance->save();
	restart();

	// WHEN: a station goes on with its own clock and does not adopt the time of the vehicle
	// THEN: the first command after the margin is accepted, and none before
	EXPECT_FALSE(_instance->accepts(command(KEY, stored + MavlinkSignControl::SAVE_MARGIN)));
	EXPECT_TRUE(_instance->accepts(command(KEY, stored + MavlinkSignControl::SAVE_MARGIN + 1)));
}

TEST_F(MavlinkSignControlTest, TelemetryIsNotSignedAheadAfterRestart)
{
	// GIVEN: a vehicle that has restarted after it stored the time of a command
	const uint64_t stored = NOW + 100 * SECOND;
	ASSERT_TRUE(_instance->accepts(command(KEY, stored)));
	_instance->save();
	restart();

	// WHEN: it sends telemetry, before and after a message that is not from before the restart
	const uint64_t before = signingTimestamp(_instance->telemetry());
	ASSERT_TRUE(_instance->accepts(command(KEY, stored + 20 * SECOND)));
	const uint64_t after = signingTimestamp(_instance->telemetry());

	// THEN: stations that adopt its time do not get ahead of the others
	EXPECT_EQ(before, stored + MavlinkSignControl::SAVE_MARGIN + 1);
	EXPECT_EQ(after, stored + 20 * SECOND);
}

TEST_F(MavlinkSignControlTest, OnlyAcceptedMessagesChangeTheTime)
{
	// GIVEN: a vehicle that has restarted, and has heard a station
	restart();
	const auto accepted = command(KEY, NOW + 100 * SECOND);
	ASSERT_TRUE(_instance->accepts(accepted));
	auto forged = command(KEY, NOW + 86400 * SECOND);
	forged.back() ^= 1;

	// WHEN: it gets a message with a wrong signature and one with another key, both from a day ahead, a repeated one, and
	// one of another sender with an older time
	EXPECT_FALSE(_instance->accepts(forged));
	EXPECT_FALSE(_instance->accepts(command(NEW_KEY, NOW + 86400 * SECOND)));
	EXPECT_FALSE(_instance->accepts(accepted));
	EXPECT_TRUE(_instance->accepts(command(KEY, NOW + 90 * SECOND, 1)));

	// THEN: its time is still the one of the station
	EXPECT_EQ(signingTimestamp(_instance->telemetry()), NOW + 100 * SECOND);
}

TEST_F(MavlinkSignControlTest, SecondStationCanBeBehindAfterRestart)
{
	// GIVEN: a vehicle that has restarted, and has heard a station
	restart();
	ASSERT_TRUE(_instance->accepts(command(KEY, NOW + 100 * SECOND)));

	// WHEN: another station sends, with a clock that is half a minute behind
	const bool accepted = _instance->accepts(command(KEY, NOW + 70 * SECOND, 0, 254));

	// THEN: its first message is accepted, as the MAVLink signing specification asks
	EXPECT_TRUE(accepted);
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

TEST_F(MavlinkSignControlTest, SameKeyAgainKeepsLaterTimeOfOtherInstance)
{
	// GIVEN: two instances, and the second one has stored the time of a message
	Instance other;
	ASSERT_TRUE(other.accepts(command(KEY, NOW + 100 * SECOND)));
	other.save();

	// WHEN: a station with a clock that is 30 s behind sets the same key again on the first one
	_instance->setUpSigning(KEY, NOW + 70 * SECOND);

	// THEN: the later time is still stored
	EXPECT_EQ(readKeyFile().timestamp, NOW + 100 * SECOND);
}

TEST_F(MavlinkSignControlTest, InstanceWithOldKeyDoesNotStopOthers)
{
	// GIVEN: a vehicle that got a new key on one instance, while the other one still has the old key
	Instance other;
	ASSERT_TRUE(other.accepts(command(KEY, NOW + 100 * SECOND)));
	_instance->setUpSigning(NEW_KEY, NOW);
	ASSERT_TRUE(_instance->accepts(command(NEW_KEY, NOW + 200 * SECOND)));

	// WHEN: both save at the same time, the one with the old key first
	other.save(1);
	_instance->save(1);

	// THEN: the time of the new key is stored
	EXPECT_EQ(readKeyFile().key, NEW_KEY);
	EXPECT_EQ(readKeyFile().timestamp, NOW + 200 * SECOND);
}

TEST_F(MavlinkSignControlTest, UnsavedKeyIsReported)
{
	// GIVEN: two instances with a key
	Instance other;
	MavlinkSignControl::SetupSigningResult result = MavlinkSignControl::KEY_ACCEPTED;

	// WHEN: a new key on the first one cannot be written to the file, and the second one hears a message with the old key
	cutPower(0, [&]() { result = _instance->setUpSigning(NEW_KEY, NOW + 50 * SECOND); }, false);
	ASSERT_TRUE(other.accepts(command(KEY, NOW + 100 * SECOND, 1)));
	other.save();

	// THEN: the station does not get the answer that it worked, and the time of the key in the file is still stored
	EXPECT_EQ(result, MavlinkSignControl::KEY_NOT_SAVED);
	EXPECT_EQ(readKeyFile().key, KEY);
	EXPECT_EQ(readKeyFile().timestamp, NOW + 100 * SECOND);
}

TEST_F(MavlinkSignControlTest, SameKeyAgainKeepsOldMessagesRejectedOnOtherInstances)
{
	// GIVEN: a recorded command, and two instances after a restart
	const auto recorded = command(KEY, NOW + 100 * SECOND);
	ASSERT_TRUE(_instance->accepts(recorded));
	_instance->save();
	restart();
	Instance other;

	// WHEN: the same key is set again on the first one, and the second one loads it
	_instance->setUpSigning(KEY, NOW + 111 * SECOND);
	other.reloadKey();

	// THEN: the second one still rejects the recorded command
	EXPECT_FALSE(other.accepts(recorded));
}

TEST_F(MavlinkSignControlTest, LaterInstanceKnowsWhatOthersHaveAccepted)
{
	// GIVEN: a vehicle that has restarted and accepted a command, and then starts an instance, on USB for example
	restart();
	const auto recorded = command(KEY, NOW + 100 * SECOND);
	ASSERT_TRUE(_instance->accepts(recorded));
	_instance->save();
	Instance later;

	// WHEN: that one gets the recorded command, and a new one of a station that only uses its own clock
	const bool accepts_recorded = later.accepts(recorded);
	const bool accepts_new = later.accepts(command(KEY, NOW + 101 * SECOND, 1, 254));

	// THEN: it only accepts the new one, although that is not SAVE_MARGIN newer than the stored time
	EXPECT_FALSE(accepts_recorded);
	EXPECT_TRUE(accepts_new);
}

TEST_F(MavlinkSignControlTest, NewKeyWorksOnAllInstancesAfterAWrongClock)
{
	// GIVEN: a vehicle that heard a station with a clock that is a day ahead, and has restarted
	ASSERT_TRUE(_instance->accepts(command(KEY, NOW + 86400 * SECOND)));
	_instance->save();
	restart();
	Instance other;

	// WHEN: a new key with the right time is set on the first instance, and the second one loads it
	EXPECT_EQ(_instance->setUpSigning(NEW_KEY, NOW), MavlinkSignControl::KEY_ACCEPTED);
	other.reloadKey();

	// THEN: both accept messages with the right time
	EXPECT_TRUE(_instance->accepts(command(NEW_KEY, NOW + SECOND)));
	EXPECT_TRUE(other.accepts(command(NEW_KEY, NOW + 2 * SECOND, 1)));
}

TEST_F(MavlinkSignControlTest, LaterTimeInTheFileIsKept)
{
	// GIVEN: a file with a later time than the vehicle knows, as if another instance has just stored it
	ASSERT_TRUE(_instance->accepts(command(KEY, NOW + 100 * SECOND)));
	writeKeyFile({KEY, NOW + 200 * SECOND});

	// WHEN: it saves
	_instance->save();

	// THEN: the later time is still stored
	EXPECT_EQ(readKeyFile().timestamp, NOW + 200 * SECOND);
}

TEST_F(MavlinkSignControlTest, ReplacedKeyFileIsNotChanged)
{
	// GIVEN: a vehicle that heard a message, and whose key file was replaced by one with another key
	ASSERT_TRUE(_instance->accepts(command(KEY, NOW + 100 * SECOND)));
	writeKeyFile({NEW_KEY, NOW});

	// WHEN: it saves
	_instance->save();

	// THEN: the other key does not get the time of the message
	EXPECT_EQ(readKeyFile().timestamp, NOW);
}

TEST_F(MavlinkSignControlTest, StoredTimeIsNotWrittenAgain)
{
	// GIVEN: a vehicle that has stored the time of a message
	ASSERT_TRUE(_instance->accepts(command(KEY, NOW + 100 * SECOND)));
	_instance->save();
	writeKeyFile({KEY, NOW}); // shows whether the file is used again

	// WHEN: it saves again without a newer message
	_instance->save();

	// THEN: it has not used the file
	EXPECT_EQ(readKeyFile().timestamp, NOW);
}

TEST_F(MavlinkSignControlTest, ChangedKeyIsNotOverwritten)
{
	// GIVEN: two instances, and the second one has heard a message
	Instance other;
	ASSERT_TRUE(other.accepts(command(KEY, NOW + 100 * SECOND)));

	// WHEN: the key is changed on the first one, and the second one saves before it reloads the key
	_instance->setUpSigning(NEW_KEY, NOW + 50 * SECOND);
	EXPECT_TRUE(other.save());

	// THEN: the new key and its time are still stored, and no failure is reported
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

TEST_F(MavlinkSignControlTest, DisabledSigningWithBlankKeyStaysDisabled)
{
	// GIVEN: a vehicle with a blank key and a time, which enables signing in this version
	_instance->setUpSigning(NO_KEY, NOW);
	ASSERT_FALSE(_instance->accepts(command(NO_KEY, 0)));

	// WHEN: signing is disabled
	_instance->setUpSigning(NO_KEY, 0);
	restart();

	// THEN: it is still disabled after a restart
	EXPECT_TRUE(_instance->accepts(command(NO_KEY, 0)));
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

static constexpr uint64_t UNIX_EPOCH_S = 1420070400;
static constexpr hrt_abstime SAMPLE_TIME = 3000000;
static constexpr uint64_t FIX_UTC_US = (UNIX_EPOCH_S + 378144000) * 1000000ULL;

TEST(MavlinkSigningClockTest, WithoutUtcThereIsNoClock)
{
	// GIVEN: no real-time clock or a date before the MAVLink epoch
	MavlinkSigningClock clock;
	EXPECT_EQ(clock.timestamp(SAMPLE_TIME), 0u);

	// WHEN: reading the monotonic clock fails
	clock.init({1700000000, 0}, 0);
	EXPECT_EQ(clock.timestamp(SAMPLE_TIME), 0u);

	// WHEN: the RTC has its reset value or the reading is out of range
	for (const timespec &utc : {
		     timespec{}, timespec{946684800, 0}, timespec{UNIX_EPOCH_S, 0},
		     timespec{1700000000, -1}, timespec{1700000000, 1000000000L}
	     }) {
		clock.init(utc, SAMPLE_TIME);

		// THEN: elapsed boot time is never interpreted as UTC
		EXPECT_EQ(clock.timestamp(2 * SAMPLE_TIME), 0u);
	}
}

TEST(MavlinkSigningClockTest, TenMicrosecondTicks)
{
	// GIVEN: a reading nine microseconds into a tick
	MavlinkSigningClock clock;
	clock.init({UNIX_EPOCH_S + 100, 9999}, SAMPLE_TIME);

	// WHEN: a second link opens later
	// THEN: it uses the same epoch and only complete ticks
	EXPECT_EQ(clock.timestamp(SAMPLE_TIME), 100 * SECOND);
	EXPECT_EQ(clock.timestamp(SAMPLE_TIME + 1), 100 * SECOND + 1);
	EXPECT_EQ(clock.timestamp(SAMPLE_TIME + 1000000), 101 * SECOND);
}

static sensor_gps_s positionWithTime()
{
	sensor_gps_s sample{};
	auto &gps = sample;
	device::Device::DeviceId id{};
	id.devid_s.bus_type = device::Device::DeviceBusType_SERIAL;
	gps.device_id = id.devid;
	gps.timestamp = SAMPLE_TIME;
	gps.time_utc_usec = FIX_UTC_US;
	gps.fix_type = sensor_gps_s::FIX_TYPE_3D;
	return sample;
}

TEST(MavlinkSigningClockTest, IgnoreInvalidOrSimulatedTime)
{
	// GIVEN: a receiver reporting UTC after boot
	MavlinkSigningClock clock;
	const auto ignored = [&clock](sensor_gps_s sample) {
		clock.update(sample, SAMPLE_TIME, SAMPLE_TIME);
		EXPECT_EQ(clock.timestamp(SAMPLE_TIME), 0u);
	};

	// WHEN: the sample is unusable, stale, extrapolated, synthetic or outside the 48-bit range
	// THEN: none supplies a time
	auto sample = positionWithTime();
	auto &gps = sample;
	gps.time_utc_usec = 0;
	ignored(sample);
	gps.time_utc_usec = UINT64_MAX;
	ignored(sample);
	gps.time_utc_usec = UNIX_EPOCH_S * 1000000ULL + (1ULL << 48) * 10;
	ignored(sample);
	sample = positionWithTime();
	gps.device_id = 0;
	ignored(sample);
	sample = positionWithTime();
	gps.timestamp = 1;
	ignored(sample);
	gps.timestamp = SAMPLE_TIME + 1;
	ignored(sample);
	sample = positionWithTime();
	gps.timestamp_time_relative = 1;
	ignored(sample);
	gps.timestamp_time_relative = -2000001;
	ignored(sample);
	sample = positionWithTime();
	gps.fix_type = sensor_gps_s::FIX_TYPE_EXTRAPOLATED;
	ignored(sample);
	gps.fix_type = sensor_gps_s::FIX_TYPE_2D;
	ignored(sample);
	sample = positionWithTime();
	gps.spoofing_state = sensor_gps_s::SPOOFING_STATE_DETECTED;
	ignored(sample);
	sample = positionWithTime();
	gps.authentication_state = sensor_gps_s::AUTHENTICATION_STATE_ERROR;
	ignored(sample);
	sample = positionWithTime();
	gps.jamming_state = sensor_gps_s::JAMMING_STATE_DETECTED;
	ignored(sample);
	sample = positionWithTime();
	device::Device::DeviceId id{};
	id.devid_s.devtype = DRV_GPS_DEVTYPE_SIM;
	gps.device_id = id.devid;
	ignored(sample);
	id.devid_s.devtype = 0;
	id.devid_s.bus_type = device::Device::DeviceBusType_MAVLINK;
	gps.device_id = id.devid;
	ignored(sample);

}

TEST(MavlinkSigningClockTest, GpsTimeAdvancesAndNeverStepsBack)
{
	// GIVEN: UTC becomes available after a fix. Its measurement precedes publication by 20 ms.
	MavlinkSigningClock clock;
	auto sample = positionWithTime();
	auto &gps = sample;
	gps.timestamp_time_relative = -20000;
	clock.update(sample, SAMPLE_TIME, SAMPLE_TIME);
	EXPECT_EQ(clock.timestamp(SAMPLE_TIME), NOW + 2000);

	// WHEN: a subsequent fix gives an earlier UTC, then the receiver stops
	gps.time_utc_usec -= 1000000;
	clock.update(sample, SAMPLE_TIME, SAMPLE_TIME);

	// THEN: signing time continues on the monotonic clock
	EXPECT_EQ(clock.timestamp(SAMPLE_TIME + 1000000), NOW + SECOND + 2000);
}

TEST(MavlinkSigningClockTest, SensorAgeAndHostUptimeUseSeparateClocks)
{
	// GIVEN: a 100 ms old fix in a simulation with 3 s elapsed on a host up for 10 days
	MavlinkSigningClock clock;
	constexpr hrt_abstime host = 10ULL * 86400 * 1000000;
	auto sample = positionWithTime();

	// WHEN: the sensor timestamp and the time since boot have different origins
	clock.update(sample, host, SAMPLE_TIME + 100000);

	// THEN: advance only by the age of the fix and elapsed host time
	EXPECT_EQ(clock.timestamp(host), NOW + SECOND / 10);
	EXPECT_EQ(clock.timestamp(host + 1000000), NOW + SECOND + SECOND / 10);
}

TEST_F(MavlinkSignControlTest, StartWithLaterOfRtcAndStoredTime)
{
	// GIVEN: the key file is older than the real-time clock
	MavlinkSigningClock clock;
	clock.init({UNIX_EPOCH_S + 378144100, 0}, MavlinkSigningClock::monotonic_time());

	// WHEN: the link starts, then a second link starts with an earlier clock
	Instance first{&clock};
	MavlinkSigningClock earlier;
	earlier.init({UNIX_EPOCH_S + 378144000, 0}, MavlinkSigningClock::monotonic_time());
	Instance second{&earlier};

	// THEN: the reboot margin belongs only to the stored time. Neither sample rewrites the file.
	const uint64_t first_time = signingTimestamp(first.telemetry());
	EXPECT_GE(first_time, NOW + 100 * SECOND);
	EXPECT_LT(first_time, NOW + 100 * SECOND + MavlinkSignControl::SAVE_MARGIN);
	EXPECT_EQ(signingTimestamp(second.telemetry()), NOW + MavlinkSignControl::SAVE_MARGIN + 1);
	EXPECT_EQ(readKeyFile().timestamp, NOW);
}

TEST_F(MavlinkSignControlTest, GpsTimeDoesNotWriteTheKeyFile)
{
	// GIVEN: an active link without an RTC
	auto sample = positionWithTime();
	sample.time_utc_usec += 3600ULL * 1000000;

	// WHEN: the first usable GNSS sample arrives
	_instance->updateClock(SAMPLE_TIME, &sample);
	EXPECT_TRUE(_instance->save());

	// THEN: outgoing telemetry has UTC, but no new message arrived from a station
	EXPECT_EQ(signingTimestamp(_instance->telemetry()), NOW + 3600 * SECOND);
	EXPECT_EQ(readKeyFile().timestamp, NOW);
}

TEST_F(MavlinkSignControlTest, LinkOpenedAfterLossOfFixSharesTheClock)
{
	// GIVEN: a receiver supplies UTC to one link
	MavlinkSigningClock clock;
	Instance first{&clock};
	auto sample = positionWithTime();
	sample.time_utc_usec += 3600ULL * 1000000;
	const hrt_abstime now = MavlinkSigningClock::monotonic_time();
	sample.timestamp = now;
	first.updateClock(now, &sample);

	// WHEN: another link starts without an RTC or another fix
	Instance second{&clock};

	// THEN: its first telemetry uses the same source of time
	EXPECT_GE(signingTimestamp(second.telemetry()), NOW + 3600 * SECOND);
	EXPECT_EQ(readKeyFile().timestamp, NOW);
}
