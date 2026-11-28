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
 * Run with: make tests TESTFILTER=LogWriterFileCrypto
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
	static void SetUpTestSuite() { PX4Crypto::px4_crypto_init(); }

	void TearDown() override
	{
		if (_running) {
			stop();
		}

		std::remove(_path.c_str());
	}

	void start(const std::string &name)
	{
		_path = ::testing::TempDir() + name + ".ulge";
		ASSERT_TRUE(_writer.init());
		ASSERT_EQ(_writer.thread_start(), 0);
		_running = true;
		_writer.set_encryption_parameters(CRYPTO_XCHACHA20, kKeyIdx, kExchangeKeyIdx);
		ASSERT_TRUE(_writer.start_log(LogType::Full, _path.c_str()));
	}

	// Puts payload[begin, end) into the ring buffer without a notify.
	void write(const std::vector<uint8_t> &payload, size_t begin, size_t end)
	{
		std::vector<uint8_t> chunk(payload.begin() + begin, payload.begin() + end);
		_writer.lock();
		const int ret = _writer.write_message(LogType::Full, chunk.data(), chunk.size());
		_writer.unlock();
		ASSERT_EQ(ret, 0);
	}

	// end must be a multiple of the cipher block: the running writer keeps a partial block.
	void write_and_drain(const std::vector<uint8_t> &payload, size_t begin, size_t end)
	{
		ASSERT_NO_FATAL_FAILURE(write(payload, begin, end));
		ASSERT_TRUE(pump_until(_writer, [&] { return _writer.get_total_written(LogType::Full) == end; }));
	}

	void stop()
	{
		_running = false;
		_writer.stop_log(LogType::Full);

		std::promise<void> stopped;
		std::future<void> stopped_future = stopped.get_future();
		std::thread stopper([&] { _writer.thread_stop(); stopped.set_value(); });

		if (!pump_until(_writer, [&] { return stopped_future.wait_for(std::chrono::seconds(0)) == std::future_status::ready; })) {
			// The writer thread uses the writer object: do not destroy it.
			ADD_FAILURE() << "log writer thread did not stop";
			fflush(stdout);
			std::_Exit(EXIT_FAILURE);
		}

		stopper.join();
	}

	void check_log(const std::vector<uint8_t> &payload)
	{
		std::ifstream file(_path, std::ios::binary);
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

		// A CRYPTO_NONE session gives the generated symmetric key without the RSA wrap.
		PX4Crypto plain;
		ASSERT_TRUE(plain.open(CRYPTO_NONE));
		uint8_t key[kSymmetricKeySize];
		size_t key_size = sizeof(key);
		ASSERT_TRUE(plain.get_encrypted_key(kKeyIdx, key, &key_size, kKeyIdx));
		ASSERT_EQ(key_size, kSymmetricKeySize);

		const uint8_t *nonce = contents.data() + sizeof(header) + kWrappedKeySize;
		std::vector<uint8_t> decrypted(payload.size());
		crypto_xchacha20_ctr(decrypted.data(), contents.data() + data_offset, decrypted.size(), key, nonce, 0);
		EXPECT_EQ(decrypted, payload);
	}

	LogWriterFile _writer{kWriterBufferSize};
	bool _running{false};
	std::string _path;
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
	ASSERT_EQ(_writer.get_buffer_size(LogType::Full), kWriterBufferSize);
	ASSERT_NO_FATAL_FAILURE(write_and_drain(payload, 0, kFirstChunk));
	ASSERT_NO_FATAL_FAILURE(write_and_drain(payload, kFirstChunk, 2 * kFirstChunk));
	ASSERT_NO_FATAL_FAILURE(write_and_drain(payload, 2 * kFirstChunk, kHead));

	_writer.lock();
	const size_t fill_count = _writer.get_buffer_fill_count(LogType::Full);
	_writer.unlock();
	ASSERT_EQ(fill_count, 0u);

	ASSERT_NO_FATAL_FAILURE(write(payload, kHead, payload.size()));
	stop();

	check_log(payload);
}
