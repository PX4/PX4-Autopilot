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
 * Encrypted log writing with the software crypto backend.
 *
 * Run with: make tests_crypto
 */

#include <gtest/gtest.h>

#include "log_writer_file.h"
#include "messages.h"

#include <monocypher.h>

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <future>
#include <iterator>
#include <memory>
#include <string>
#include <thread>
#include <vector>

using namespace px4::logger;

namespace
{

constexpr uint8_t kKeyIdx = 2;           // SDLOG_KEY default
constexpr uint8_t kExchangeKeyIdx = 1;   // SDLOG_EXCH_KEY default, PUBLIC_KEY1 = rsa2048.pub
constexpr size_t kWriterBufferSize = 16384;
constexpr size_t kFirstChunk = 4096;     // LogWriterFile::_min_write_chunk, a multiple of the cipher block
constexpr size_t kSymmetricKeySize = 32;
constexpr size_t kWrappedKeySize = 256;  // RSA2048
constexpr size_t kNonceSize = 24;        // XChaCha20
constexpr auto kTimeout = std::chrono::seconds(5);
constexpr auto kPollPeriod = std::chrono::milliseconds(1);

std::vector<uint8_t> pattern(size_t size)
{
	std::vector<uint8_t> data(size);

	for (size_t i = 0; i < size; i++) {
		data[i] = static_cast<uint8_t>(i * 31 + 7);
	}

	return data;
}

// Calls notify() until done() is true: the writer thread can miss a single notify.
template<typename Predicate>
bool pump_until(LogWriterFile &writer, Predicate done)
{
	const auto deadline = std::chrono::steady_clock::now() + kTimeout;

	while (!done()) {
		if (std::chrono::steady_clock::now() > deadline) {
			return false;
		}

		writer.notify();
		std::this_thread::sleep_for(kPollPeriod);
	}

	return true;
}

} // namespace

class LogWriterFileCryptoTest : public ::testing::Test
{
protected:
	explicit LogWriterFileCryptoTest(size_t buffer_size = kWriterBufferSize) :
		_writer{std::make_unique<LogWriterFile>(buffer_size)} {}

	static void SetUpTestSuite() { PX4Crypto::px4_crypto_init(); }

	void TearDown() override
	{
		if (_thread_running) {
			stop();
		}

		for (const std::string &path : _paths) {
			if (!path.empty()) {
				std::remove(path.c_str());
			}
		}
	}

	void start(const std::string &name, LogType type = LogType::Full)
	{
		if (!_thread_running) {
			ASSERT_TRUE(_writer->init());
			ASSERT_EQ(_writer->thread_start(), 0);
			_thread_running = true;
			_writer->set_encryption_parameters(CRYPTO_XCHACHA20, kKeyIdx, kExchangeKeyIdx);
		}

		std::string &path = _paths[(int)type];
		path = ::testing::TempDir() + name + ".ulge";
		ASSERT_TRUE(_writer->start_log(type, path.c_str()));

		// The header of this file holds the key that start_log() just generated.
		ASSERT_NO_FATAL_FAILURE(current_key(_keys[(int)type]));
	}

	// Puts payload[begin, end) into the ring buffer without a notify.
	void write(const std::vector<uint8_t> &payload, size_t begin, size_t end, LogType type = LogType::Full)
	{
		std::vector<uint8_t> chunk(payload.begin() + begin, payload.begin() + end);
		_writer->lock();
		const int ret = _writer->write_message(type, chunk.data(), chunk.size());
		_writer->unlock();
		ASSERT_EQ(ret, 0);
	}

	// end must be a multiple of the cipher block: the running writer keeps a partial block.
	void write_and_drain(const std::vector<uint8_t> &payload, size_t begin, size_t end, LogType type = LogType::Full)
	{
		ASSERT_NO_FATAL_FAILURE(write(payload, begin, end, type));
		ASSERT_TRUE(pump_until(*_writer, [&] { return _writer->get_total_written(type) == end; }));
	}

	// Stops both logs and the writer thread.
	void stop()
	{
		_thread_running = false;
		_writer->stop_log(LogType::Full);
		_writer->stop_log(LogType::Mission);

		LogWriterFile *writer = _writer.get();
		auto stopped = std::make_shared<std::promise<void>>();
		std::future<void> stopped_future = stopped->get_future();
		std::thread stopper([writer, stopped] { writer->thread_stop(); stopped->set_value(); });

		if (!pump_until(*writer, [&] { return stopped_future.wait_for(std::chrono::seconds(0)) == std::future_status::ready; })) {
			// The writer thread still uses the writer object: leak it so the other tests can run.
			ADD_FAILURE() << "log writer thread did not stop";
			stopper.detach();
			(void)_writer.release();
			_writer_leaked = true;
			return;
		}

		stopper.join();
	}

	// A CRYPTO_NONE session gives the current symmetric key without the RSA wrap.
	void current_key(std::vector<uint8_t> &key)
	{
		PX4Crypto plain;
		ASSERT_TRUE(plain.open(CRYPTO_NONE));
		key.resize(kSymmetricKeySize);
		size_t key_size = key.size();
		ASSERT_TRUE(plain.get_encrypted_key(kKeyIdx, key.data(), &key_size, kKeyIdx));
		ASSERT_EQ(key_size, kSymmetricKeySize);
	}

	void check_log(const std::vector<uint8_t> &payload, LogType type = LogType::Full)
	{
		ASSERT_FALSE(_writer_leaked) << "the log file is incomplete";

		std::ifstream file(_paths[(int)type], std::ios::binary);
		ASSERT_TRUE(file.good());
		const std::vector<uint8_t> contents{std::istreambuf_iterator<char>(file), std::istreambuf_iterator<char>()};

		ulog_key_header_s header{};
		const size_t data_offset = sizeof(header) + kWrappedKeySize + kNonceSize;
		ASSERT_EQ(contents.size(), data_offset + payload.size());

		memcpy(&header, contents.data(), sizeof(header));
		EXPECT_EQ(memcmp(header.magic, "ULogEnc", sizeof(header.magic)), 0);
		EXPECT_EQ(header.hdr_ver, 1);
		EXPECT_EQ(header.exchange_algorithm, CRYPTO_RSA_OAEP);
		EXPECT_EQ(header.exchange_key, kExchangeKeyIdx);
		ASSERT_EQ(header.key_size, kWrappedKeySize);
		ASSERT_EQ(header.initdata_size, kNonceSize);

		const std::vector<uint8_t> &key = _keys[(int)type];
		ASSERT_EQ(key.size(), kSymmetricKeySize);

		const uint8_t *nonce = contents.data() + sizeof(header) + kWrappedKeySize;
		std::vector<uint8_t> decrypted(payload.size());
		crypto_xchacha20_ctr(decrypted.data(), contents.data() + data_offset, decrypted.size(), key.data(), nonce, 0);
		EXPECT_EQ(decrypted, payload);
	}

	std::unique_ptr<LogWriterFile> _writer;
	bool _thread_running{false};
	bool _writer_leaked{false};
	std::string _paths[(int)LogType::Count];
	std::vector<uint8_t> _keys[(int)LogType::Count];
};

class LogWriterFileCryptoTailTest : public LogWriterFileCryptoTest, public ::testing::WithParamInterface<size_t>
{
};

// The first chunk is written while the log runs. The tail is written when the log stops.
TEST_P(LogWriterFileCryptoTailTest, StopWritesAllPayloadBytes)
{
	const size_t tail_size = GetParam();
	const std::vector<uint8_t> payload = pattern(kFirstChunk + tail_size);

	ASSERT_NO_FATAL_FAILURE(start("log_writer_file_crypto_" + std::to_string(tail_size)));
	ASSERT_NO_FATAL_FAILURE(write_and_drain(payload, 0, kFirstChunk));
	ASSERT_NO_FATAL_FAILURE(write(payload, kFirstChunk, payload.size()));
	stop();

	check_log(payload);
}

// Tail sizes: smaller than one cipher block, not a multiple of the block, and a whole number of blocks.
INSTANTIATE_TEST_SUITE_P(TailSizes, LogWriterFileCryptoTailTest, ::testing::Values(21, 213, 128));

// The tail goes over the end of the ring buffer: the writer reads it in two parts, the first with is_part set.
TEST_F(LogWriterFileCryptoTest, StopWritesTailThatWraps)
{
	constexpr size_t kHead = kWriterBufferSize - 2048;  // 4096 + 4096 + 6144, drained
	constexpr size_t kTailAfterWrap = 213;              // not a multiple of the cipher block
	const std::vector<uint8_t> payload = pattern(kWriterBufferSize + kTailAfterWrap);

	ASSERT_NO_FATAL_FAILURE(start("log_writer_file_crypto_wrap"));
	ASSERT_EQ(_writer->get_buffer_size(LogType::Full), kWriterBufferSize);
	ASSERT_NO_FATAL_FAILURE(write_and_drain(payload, 0, kFirstChunk));
	ASSERT_NO_FATAL_FAILURE(write_and_drain(payload, kFirstChunk, 2 * kFirstChunk));
	ASSERT_NO_FATAL_FAILURE(write_and_drain(payload, 2 * kFirstChunk, kHead));

	_writer->lock();
	const size_t fill_count = _writer->get_buffer_fill_count(LogType::Full);
	_writer->unlock();
	ASSERT_EQ(fill_count, 0u);

	ASSERT_NO_FATAL_FAILURE(write(payload, kHead, payload.size()));
	stop();

	check_log(payload);
}

constexpr size_t kCipherBlock = 64;  // XChaCha20

// A buffer smaller than the minimum is raised to it: 4096 + 300 bytes, which is not a multiple of the cipher block.
// This is what `logger start -b 4` or a low-memory NuttX board ends up with.
class LogWriterFileCryptoMinBufferTest : public LogWriterFileCryptoTest
{
protected:
	static constexpr size_t kRequestedBufferSize = 4096;
	static constexpr size_t kMinBufferSize = kFirstChunk + 300;  // LogWriterFile::_min_write_chunk + 300
	static constexpr size_t kAlignedBufferSize = 4416;           // rounded up to the cipher block

	LogWriterFileCryptoMinBufferTest() : LogWriterFileCryptoTest(kRequestedBufferSize) {}
};

// The minimum buffer size is rounded up to whole cipher blocks, so a write that wraps is read in two parts
// of whole blocks.
TEST_F(LogWriterFileCryptoMinBufferTest, WrapsInWholeBlocks)
{
	constexpr size_t kWrappingWrite = 500;  // 320 to the end of the buffer, 180 from its start
	const std::vector<uint8_t> payload = pattern(kFirstChunk + kWrappingWrite);

	static_assert(kMinBufferSize % kCipherBlock != 0, "the minimum must not be a whole number of blocks");
	ASSERT_NO_FATAL_FAILURE(start("log_writer_file_crypto_min_buffer"));
	ASSERT_EQ(_writer->get_buffer_size(LogType::Full), kAlignedBufferSize);
	ASSERT_NO_FATAL_FAILURE(write_and_drain(payload, 0, kFirstChunk));
	ASSERT_NO_FATAL_FAILURE(write(payload, kFirstChunk, payload.size()));
	stop();

	check_log(payload);
}

// The mission log buffer is 300 bytes, which is not a multiple of the cipher block. It is rounded up to whole
// blocks, so a write that wraps is read in two parts of whole blocks.
TEST_F(LogWriterFileCryptoTest, MissionLogWrapsInWholeBlocks)
{
	constexpr size_t kAlignedMissionBufferSize = 320;  // 300 rounded up to the cipher block
	constexpr size_t kFirst = 256;
	constexpr size_t kWrappingWrite = 100;  // 64 to the end of the buffer, 36 from its start
	const std::vector<uint8_t> payload = pattern(kFirst + kWrappingWrite);

	ASSERT_NO_FATAL_FAILURE(start("log_writer_file_crypto_mission", LogType::Mission));
	ASSERT_EQ(_writer->get_buffer_size(LogType::Mission), kAlignedMissionBufferSize);
	ASSERT_NO_FATAL_FAILURE(write_and_drain(payload, 0, kFirst, LogType::Mission));
	ASSERT_NO_FATAL_FAILURE(write(payload, kFirst, payload.size(), LogType::Mission));
	stop();

	check_log(payload, LogType::Mission);
}

// Both logs encrypted at the same time. Each file must decrypt on its own, with the key and nonce in its header.
// All writes are whole cipher blocks, so the partial block handling plays no part here.
TEST_F(LogWriterFileCryptoTest, FullAndMissionLogsEachDecrypt)
{
	constexpr size_t kMissionChunk = 64;
	const std::vector<uint8_t> full = pattern(2 * kFirstChunk);
	const std::vector<uint8_t> mission = pattern(kMissionChunk);

	ASSERT_NO_FATAL_FAILURE(start("log_writer_file_crypto_both_full", LogType::Full));
	ASSERT_NO_FATAL_FAILURE(write_and_drain(full, 0, kFirstChunk, LogType::Full));
	ASSERT_NO_FATAL_FAILURE(start("log_writer_file_crypto_both_mission", LogType::Mission));
	ASSERT_NO_FATAL_FAILURE(write_and_drain(full, kFirstChunk, 2 * kFirstChunk, LogType::Full));
	ASSERT_NO_FATAL_FAILURE(write_and_drain(mission, 0, kMissionChunk, LogType::Mission));
	stop();

	check_log(full, LogType::Full);
	check_log(mission, LogType::Mission);
}
