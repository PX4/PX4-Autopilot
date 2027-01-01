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

#include <px4_platform_common/Serial.hpp>

#include <gtest/gtest.h>
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <stdlib.h>
#include <termios.h>
#include <thread>
#include <unistd.h>

namespace
{

class SerialAttachTest : public ::testing::Test
{
protected:
	void SetUp() override
	{
		_master = posix_openpt(O_RDWR | O_NOCTTY | O_NONBLOCK);
		ASSERT_GE(_master, 0);
		ASSERT_EQ(grantpt(_master), 0);
		ASSERT_EQ(unlockpt(_master), 0);
		const char *port = ptsname(_master);
		ASSERT_NE(port, nullptr);
		ASSERT_TRUE(_serial.setPort(port));
		ASSERT_TRUE(_serial.setBaudrate(115200));
		ASSERT_TRUE(_serial.setStopbits(StopBits::Two));
		ASSERT_TRUE(_serial.open());

		_monitor = ::open(port, O_RDWR | O_NOCTTY | O_NONBLOCK);
		ASSERT_GE(_monitor, 0);

		// Use settings that Serial::configure() would overwrite to detect accidental reconfiguration.
		struct termios config {};
		ASSERT_EQ(tcgetattr(_monitor, &config), 0);
		config.c_iflag |= INPCK;
		config.c_cc[VMIN] = 1;
		config.c_cc[VTIME] = 7;
		ASSERT_EQ(tcsetattr(_monitor, TCSANOW, &config), 0);
		ASSERT_EQ(tcgetattr(_monitor, &_original_config), 0);
	}

	void TearDown() override
	{
		_serial.detach();
		_serial.close();

		if (_monitor >= 0) {
			::close(_monitor);
		}

		if (_master >= 0) {
			::close(_master);
		}
	}

	void expectUnchangedConfiguration()
	{
		struct termios config {};
		ASSERT_EQ(tcgetattr(_monitor, &config), 0);
		EXPECT_EQ(config.c_iflag, _original_config.c_iflag);
		EXPECT_EQ(config.c_oflag, _original_config.c_oflag);
		EXPECT_EQ(config.c_cflag, _original_config.c_cflag);
		EXPECT_EQ(config.c_lflag, _original_config.c_lflag);
		EXPECT_EQ(cfgetispeed(&config), cfgetispeed(&_original_config));
		EXPECT_EQ(cfgetospeed(&config), cfgetospeed(&_original_config));

		for (unsigned i = 0; i < NCCS; ++i) {
			EXPECT_EQ(config.c_cc[i], _original_config.c_cc[i]);
		}
	}

	static void expectByte(int fd, uint8_t expected)
	{
		struct pollfd pfd {};
		pfd.fd = fd;
		pfd.events = POLLIN;
		ASSERT_EQ(::poll(&pfd, 1, 1000), 1);
		uint8_t byte = 0;
		ASSERT_EQ(::read(fd, &byte, sizeof(byte)), 1);
		EXPECT_EQ(byte, expected);
	}

	device::Serial _serial;
	int _master{-1};
	int _monitor{-1};
	struct termios _original_config {};
};

TEST_F(SerialAttachTest, PreservesConfigurationAndPendingInput)
{
	constexpr uint8_t incoming = 0x42;
	ASSERT_EQ(::write(_master, &incoming, sizeof(incoming)), 1);
	struct pollfd pfd {};
	pfd.fd = _monitor;
	pfd.events = POLLIN;
	ASSERT_EQ(::poll(&pfd, 1, 1000), 1);

	ASSERT_TRUE(_serial.attach());
	EXPECT_FALSE(_serial.isDetached());
	EXPECT_TRUE(_serial.isOpen());
	expectUnchangedConfiguration();

	uint8_t received = 0;
	ASSERT_EQ(_serial.read(&received, sizeof(received)), 1);
	EXPECT_EQ(received, incoming);

	constexpr uint8_t outgoing = 0x73;
	ASSERT_EQ(_serial.writeAttached(&outgoing, sizeof(outgoing)), 1);
	expectByte(_master, outgoing);
	ASSERT_TRUE(_serial.detach());
	EXPECT_TRUE(_serial.isDetached());
	EXPECT_TRUE(_serial.isOpen());
	expectUnchangedConfiguration();

	ASSERT_EQ(_serial.write(&outgoing, sizeof(outgoing)), 1);
	expectByte(_master, outgoing);
}

TEST_F(SerialAttachTest, RejectsSecondAttachmentAndCanReattach)
{
	ASSERT_TRUE(_serial.attach());
	EXPECT_FALSE(_serial.attach());
	EXPECT_EQ(errno, EBUSY);
	EXPECT_FALSE(_serial.isDetached());

	constexpr uint8_t outgoing = 0x29;
	ASSERT_EQ(_serial.writeAttached(&outgoing, sizeof(outgoing)), 1);
	expectByte(_master, outgoing);
	EXPECT_EQ(_serial.txSpaceAvailableAttached(), -1);
	EXPECT_EQ(errno, ENOSYS);

	ASSERT_TRUE(_serial.detach());
	ASSERT_TRUE(_serial.detach());
	EXPECT_TRUE(_serial.isDetached());
	EXPECT_EQ(_serial.writeAttached(&outgoing, sizeof(outgoing)), -1);
	EXPECT_EQ(errno, EBADF);
	EXPECT_EQ(_serial.txSpaceAvailableAttached(), -1);
	EXPECT_EQ(errno, EBADF);

	ASSERT_TRUE(_serial.attach());
	ASSERT_EQ(_serial.writeAttached(&outgoing, sizeof(outgoing)), 1);
	expectByte(_master, outgoing);
	ASSERT_TRUE(_serial.detach());
	expectUnchangedConfiguration();
}

TEST_F(SerialAttachTest, AttachmentSurvivesPrimaryClose)
{
	ASSERT_TRUE(_serial.attach());
	ASSERT_TRUE(_serial.close());
	EXPECT_FALSE(_serial.isOpen());
	EXPECT_FALSE(_serial.isDetached());

	constexpr uint8_t outgoing = 0x35;
	ASSERT_EQ(_serial.writeAttached(&outgoing, sizeof(outgoing)), 1);
	expectByte(_master, outgoing);
	ASSERT_TRUE(_serial.detach());
	EXPECT_TRUE(_serial.isDetached());
	expectUnchangedConfiguration();

	EXPECT_FALSE(_serial.attach());
	EXPECT_EQ(errno, EBADF);
	EXPECT_TRUE(_serial.isDetached());
	ASSERT_TRUE(_serial.open());
	ASSERT_TRUE(_serial.attach());
	ASSERT_TRUE(_serial.detach());
}

TEST_F(SerialAttachTest, AttachmentOperationsOnWorkerThread)
{
	constexpr uint8_t outgoing = 0x51;
	bool attached = false;
	bool detached = false;
	ssize_t written = -1;
	std::thread worker([&]() {
		attached = _serial.attach();

		if (attached) {
			written = _serial.writeAttached(&outgoing, sizeof(outgoing));
			detached = _serial.detach();
		}
	});
	worker.join();
	ASSERT_TRUE(attached);
	EXPECT_EQ(written, 1);
	EXPECT_TRUE(detached);
	EXPECT_TRUE(_serial.isDetached());
	EXPECT_TRUE(_serial.isOpen());
	expectByte(_master, outgoing);
	expectUnchangedConfiguration();
}

} // namespace
