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

#include <gtest/gtest.h>

#include <atomic>
#include <functional>
#include <signal.h>
#include <string>

#include <fcntl.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

#include <platforms/posix/apps.h>
#include <px4_daemon/server_io.h>
#include <px4_platform_common/log.h>
#include <px4_platform_common/tasks.h>
#include <px4_platform_common/time.h>

#include "server.h"

// The commands of the server come from here, see test_stubs
extern std::function<void(apps_map_type &apps)> stub_init_app_map_callback;

namespace
{

struct Command {
	std::atomic<bool> started{false};
	std::atomic<bool> resume{false}; // set by the test
	std::atomic<bool> completed{false};
	std::atomic<bool> thread_ended{false};
	int fd{-1};
	int client_fd{-1};
};

Command busy, talker, endless;

struct ThreadEnd {
	Command *command{nullptr};
	~ThreadEnd() { command->thread_ended = true; }
};

void start(Command &command)
{
	thread_local ThreadEnd thread_end; // destroyed after the server has cleaned up
	thread_end.command = &command;
	command.fd = fileno(get_stdout(nullptr));
	command.client_fd = px4_client_fd();
	command.started = true;
}

int busy_main(int argc, char *argv[])
{
	start(busy);

	while (!busy.resume) {}

	PX4_INFO_RAW("busy\n");
	busy.completed = true;
	return 0;
}

int talker_main(int argc, char *argv[])
{
	PX4_INFO_RAW("begin\n");
	start(talker);

	while (!talker.resume) { px4_usleep(1000); }

	PX4_INFO_RAW("end\n");
	return 0;
}

int endless_main(int argc, char *argv[])
{
	start(endless);

	while (!px4_client_disconnected()) { px4_usleep(1000); }

	return 0;
}

bool wait_for(const std::atomic<bool> &flag)
{
	for (int ms = 0; ms < 5000 && !flag; ++ms) {
		px4_usleep(1000);
	}

	return flag;
}

} // namespace

class ServerTest : public ::testing::Test
{
public:
	static void SetUpTestSuite()
	{
		signal(SIGPIPE, SIG_IGN); // like px4

		stub_init_app_map_callback = [](apps_map_type & apps) {
			apps["busy"] = busy_main;
			apps["talker"] = talker_main;
			apps["endless"] = endless_main;
		};

		static px4_daemon::Server &server = *new px4_daemon::Server(getpid()); // its thread never ends
		ASSERT_EQ(server.start(), 0);
	}

	static void TearDownTestSuite()
	{
		unlink(px4_daemon::get_socket_path(getpid()).c_str());
	}

	// Connect like a px4-* client and send a command
	static int run(const std::string &command)
	{
		sockaddr_un addr{};
		addr.sun_family = AF_UNIX;
		strncpy(addr.sun_path, px4_daemon::get_socket_path(getpid()).c_str(), sizeof(addr.sun_path) - 1);

		int fd = socket(AF_UNIX, SOCK_STREAM, 0);
		EXPECT_EQ(connect(fd, (sockaddr *)&addr, sizeof(addr)), 0);
		EXPECT_EQ(write(fd, command.c_str(), command.size() + 1), (ssize_t)command.size() + 1);
		return fd;
	}

	static std::string read_all(int fd)
	{
		std::string answer;
		char c;

		while (read(fd, &c, 1) == 1) {
			answer += c;
		}

		return answer;
	}
};

TEST_F(ServerTest, CommandOutlivesItsClient)
{
	// GIVEN: a command that is still busy when its client has disconnected
	int client = run("busy");
	ASSERT_TRUE(wait_for(busy.started));
	EXPECT_EQ(busy.client_fd, busy.fd);
	EXPECT_EQ(px4_client_fd(), -1); // the caller has no client socket
	close(client);
	px4_usleep(100000); // let the server notice

	// WHEN: it prints and ends while the next client is connected
	client = run("talker");
	ASSERT_TRUE(wait_for(talker.started));
	EXPECT_EQ(talker.client_fd, talker.fd);
	EXPECT_NE(talker.client_fd, busy.client_fd);
	busy.resume = true;
	ASSERT_TRUE(wait_for(busy.thread_ended));
	talker.resume = true;

	// THEN: it was not interrupted, and its connection is closed
	EXPECT_TRUE(busy.completed);
	EXPECT_EQ(fcntl(busy.fd, F_GETFD), -1);

	// THEN: the next client gets its own output and return value, and nothing else
	EXPECT_EQ(read_all(client), std::string("begin\nend\n\0\0", 12));
	close(client);
}

TEST_F(ServerTest, EndlessCommandEndsWithItsClient)
{
	// GIVEN: a command that runs until the user stops it
	int client = run("endless");
	ASSERT_TRUE(wait_for(endless.started));

	// WHEN: its client disconnects
	close(client);
	close(run("")); // poll() on macOS can miss that until the next client connects

	// THEN: the command ends
	EXPECT_TRUE(wait_for(endless.thread_ended));
}
