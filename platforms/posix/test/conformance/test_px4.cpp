/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file test_px4.cpp
 *
 * Sequences of calls as PX4 makes them, and what its lockstep scheduler relies on. The other files check each function
 * alone. Here several of them have to fit together.
 */

#include "clocks.h"
#include "files.h"
#include "known_limits.h"
#include "processes.h"
#include "reference_gaps.h"
#include "signals.h"
#include "sockets.h"
#include "threads.h"

#include <inttypes.h>
#include <poll.h>
#include <stdlib.h>
#include <sys/statvfs.h>
#include <sys/time.h>
#include <sys/un.h>

#include <atomic>
#include <map>
#include <mutex>

using conformance::Fd;
using conformance::names_in;
using conformance::size_of;
using conformance::Stopwatch;
using conformance::Thread;
using conformance::write_file;

using Storage = conformance::TempDirectory;
using LogDirectory = conformance::TempDirectory;
using Daemon = conformance::TempDirectory;

TEST_F(Storage, ParametersAreSavedAndVerified)
{
	// GIVEN: the sequence of param_save_default(): write everything, open again, read twice
	const std::string name = path("parameters.bson");

	for (int size : {5000, 300, 0, 7001}) {
		const std::string block(size, static_cast<char>('a' + size % 26));
		{
			const Fd fd{open(name.c_str(), O_WRONLY | O_CREAT | O_TRUNC, 0666)};
			ASSERT_GE(fd, 0);

			for (size_t at = 0; at < block.size(); at += 256) {
				const size_t length = std::min<size_t>(256, block.size() - at);
				ASSERT_EQ(write(fd, block.data() + at, length), static_cast<ssize_t>(length));
			}

			EXPECT_EQ(fsync(fd), 0);
		}
		const Fd fd{open(name.c_str(), O_RDONLY, 0666)};
		struct stat status {};
		EXPECT_EQ(fstat(fd, &status), 0);
		EXPECT_TRUE(S_ISREG(status.st_mode));

		// THEN: a shorter file has nothing left of the longer one before it
		EXPECT_EQ(status.st_size, size);

		for (int pass = 0; pass < 2; pass++) {
			std::string seen(8000, '\0');
			EXPECT_EQ(read(fd, seen.data(), seen.size()), size);
			EXPECT_EQ(seen.substr(0, size), block);
			EXPECT_EQ(lseek(fd, 0, SEEK_SET), 0);
		}
	}
}

TEST_F(Storage, DatamanKeepsItsItemsAtTheirPlaces)
{
	// GIVEN: the file of dataman, which gets its size by a position far behind the end
	const std::string name = path("dataman");
	constexpr int kItems = 200, kSize = 60;
	const off_t length = kItems * kSize;
	EXPECT_EQ(access(name.c_str(), F_OK), -1);
	Fd fd{open(name.c_str(), O_RDWR | O_CREAT, 0666)};
	ASSERT_GE(fd, 0);
	EXPECT_EQ(lseek(fd, length, SEEK_SET), length);

	// WHEN: items are written in any order and one after the other is read back
	for (int i = 0; i < kItems; i++) {
		const int index = i * 77 % kItems;
		char item[kSize];
		memset(item, index, sizeof(item));
		EXPECT_EQ(lseek(fd, off_t(index) * kSize, SEEK_SET), off_t(index) * kSize);
		EXPECT_EQ(write(fd, item, sizeof(item)), kSize);
		EXPECT_EQ(fsync(fd), 0);
		char seen[kSize] {};
		EXPECT_EQ(lseek(fd, off_t(index) * kSize, SEEK_SET), off_t(index) * kSize);
		EXPECT_EQ(read(fd, seen, sizeof(seen)), kSize);
		EXPECT_EQ(memcmp(item, seen, kSize), 0);
	}

	EXPECT_EQ(size_of(name), length);

	// WHEN: the vehicle starts again
	fd.reset(open(name.c_str(), O_RDWR | O_CREAT, 0666));

	// THEN: every item is still there. Clearing them writes one byte each
	int wrong = 0;

	for (int i = 0; i < kItems; i++) {
		char first = -1;
		EXPECT_EQ(lseek(fd, off_t(i) * kSize, SEEK_SET), off_t(i) * kSize);
		EXPECT_EQ(read(fd, &first, 1), 1);
		wrong += first != static_cast<char>(i);
		const char none = 0;
		EXPECT_EQ(lseek(fd, off_t(i) * kSize, SEEK_SET), off_t(i) * kSize);
		EXPECT_EQ(write(fd, &none, 1), 1);
	}

	EXPECT_EQ(wrong, 0);
	EXPECT_EQ(size_of(name), length);
}

namespace
{

/** Removes a directory with everything in it, as remove_directory_recursive() of the logger does. */
int remove_directory(const std::string &directory)
{
	DIR *const stream = opendir(directory.c_str());

	if (!stream) {
		return -1;
	}

	int result = 0;

	while (const dirent *entry = result ? nullptr : readdir(stream)) {
		if (strcmp(entry->d_name, ".") == 0 || strcmp(entry->d_name, "..") == 0) {
			continue;
		}

		const std::string name = directory + "/" + entry->d_name;
		struct stat status {};
		result = lstat(name.c_str(), &status);

		if (result == 0) {
			result = S_ISDIR(status.st_mode) ? remove_directory(name) : unlink(name.c_str());
		}
	}

	closedir(stream);
	return result ? result : rmdir(directory.c_str());
}

} // namespace

TEST_F(LogDirectory, TheOldestLogsMakeRoomWhileANewOneIsWritten)
{
	// GIVEN: logs of several days, of which the last one is being written
	const char *const days[] {"2026-12-21", "2026-12-22", "2026-12-23"};

	for (const char *day : days) {
		ASSERT_EQ(mkdir(path(day).c_str(), 0777), 0);

		for (const char *file : {"10_00_00.ulg", "11_30_00.ulg"}) {
			write_file(path(std::string(day) + "/" + file), std::string(1000, 'x'));
		}
	}

	const std::string current = path("2026-12-23/12_00_00.ulg");
	const Fd log{open(current.c_str(), O_CREAT | O_WRONLY, 0666)};
	std::atomic<bool> stop{false};
	std::atomic<long> written{0};
	Thread writer([&] {
		const std::string block(4096, 'u');

		while (!stop)
		{
			written += write(log, block.data(), block.size());
			fsync(log);
		}
	});

	// WHEN: the logger looks for the oldest file until one day is left
	std::vector<std::string> directories;

	while ((directories = names_in(directory())).size() > 1) {
		const std::string oldest = path(directories.front());
		const std::vector<std::string> files = names_in(oldest);

		if (files.empty()) {
			ASSERT_EQ(rmdir(oldest.c_str()), 0) << strerror(errno);

		} else {
			ASSERT_EQ(unlink((oldest + "/" + files.front()).c_str()), 0) << strerror(errno);
		}
	}

	EXPECT_EQ(directories, std::vector<std::string> {"2026-12-23"});
	struct statvfs system {};
	EXPECT_EQ(statvfs(directory().c_str(), &system), 0);
	EXPECT_GT(system.f_bavail, 0u);

	// THEN: MAVLink sees the present size of the growing log
	const Stopwatch time;

	while (written < 100 * 4096 && time.seconds() < 20) {
		std::this_thread::yield();
	}

	const long before = written;
	const off_t size = size_of(current);
	EXPECT_GE(size, before);
	stop = true;
	writer.join();
	EXPECT_EQ(size_of(current), written);

	// WHEN: all logs are erased while the last one is still open
	EXPECT_EQ(remove_directory(path("2026-12-23")), 0) << strerror(errno);

	// THEN: nothing is left, and the logger can finish its file
	EXPECT_TRUE(names_in(directory()).empty());
	EXPECT_EQ(write(log, "end", 3), 3);
}

TEST_F(LogDirectory, TheListOfLogsIsWrittenAndReadAgain)
{
	// GIVEN: two directories with logs
	std::map<std::string, off_t> logs;

	for (int i = 0; i < 20; i++) {
		const std::string day = path("sess00" + std::to_string(i % 2));
		mkdir(day.c_str(), 0777);
		const std::string name = day + "/log" + std::to_string(100 + i) + ".ulg";
		write_file(name, std::string(10 * i, 'x'));
		logs[name] = 10 * i;
	}

	// WHEN: the list is built twice as the log handler does it: into a temporary file that takes the final name
	const std::string list = path("logdata.txt"), temporary = path("$log$.txt");

	for (int pass = 0; pass < 2; pass++) {
		unlink(temporary.c_str());
		DIR *const root = opendir(directory().c_str());
		ASSERT_NE(root, nullptr);
		FILE *const output = fopen(temporary.c_str(), "w");
		ASSERT_NE(output, nullptr);

		while (const dirent *entry = readdir(root)) {
			if (entry->d_type == DT_DIR && entry->d_name[0] != '.') {
				const std::string day = path(entry->d_name);

				for (const std::string &file : names_in(day)) {
					struct stat status {};
					ASSERT_EQ(stat((day + "/" + file).c_str(), &status), 0);
					fprintf(output, "%u %u %s\n", unsigned(status.st_mtime), unsigned(status.st_size), (day + "/" + file).c_str());
				}
			}
		}

		EXPECT_EQ(fclose(output), 0);
		EXPECT_EQ(closedir(root), 0);
		ASSERT_EQ(rename(temporary.c_str(), list.c_str()), 0) << strerror(errno);
	}

	// THEN: every line can be read from its own position
	FILE *const input = fopen(list.c_str(), "r");
	ASSERT_NE(input, nullptr);
	char line[1000], name[900];
	long position = 0;
	size_t count = 0;

	while (fseek(input, position, SEEK_SET) == 0 && fgets(line, sizeof(line), input)) {
		uint32_t modified = 0, size = 0;
		ASSERT_EQ(sscanf(line, "%" SCNu32 " %" SCNu32 " %899s", &modified, &size, name), 3) << line;
		ASSERT_EQ(logs.count(name), 1u) << name;
		EXPECT_EQ(static_cast<off_t>(size), logs[name]);
		EXPECT_GT(modified, 0u);
		position += static_cast<long>(strlen(line));
		count++;
	}

	EXPECT_EQ(fclose(input), 0);
	EXPECT_EQ(count, logs.size());
}

TEST_F(Storage, FilesTravelInSmallPieces)
{
	// GIVEN: a session of MAVLink FTP that creates a file and fills it out of order
	const std::string name = path("upload");
	std::string content(2390, '\0');

	for (size_t i = 0; i < content.size(); i++) {
		content[i] = static_cast<char>(i * 7);
	}

	{
		const Fd fd{open(name.c_str(), O_CREAT | O_EXCL | O_WRONLY, 0666)};
		ASSERT_GE(fd, 0);

		for (size_t piece : {3, 0, 9, 1, 2, 4, 5, 6, 7, 8}) {
			const size_t at = piece * 239;
			EXPECT_EQ(lseek(fd, static_cast<off_t>(at), SEEK_SET), static_cast<off_t>(at));
			EXPECT_EQ(write(fd, content.data() + at, 239), 239);
		}
	}

	EXPECT_ERRNO(open(name.c_str(), O_CREAT | O_EXCL | O_WRONLY, 0666), EEXIST);

	// THEN: it can be read in other pieces while a second session renames it
	const Fd fd{open(name.c_str(), O_RDONLY)};
	EXPECT_EQ(rename(name.c_str(), path("final").c_str()), 0);
	std::string seen;
	char piece[100];
	ssize_t length;

	while (lseek(fd, static_cast<off_t>(seen.size()), SEEK_SET) >= 0 && (length = read(fd, piece, sizeof(piece))) > 0) {
		seen.append(piece, length);
	}

	EXPECT_TRUE(seen == content);
	EXPECT_EQ(truncate(path("final").c_str(), 100), 0);
	EXPECT_EQ(size_of(path("final")), 100);
	EXPECT_ERRNO(rmdir(path("final").c_str()), ENOTDIR);
	EXPECT_ERRNO(unlink(path("upload").c_str()), ENOENT);
}

namespace
{

/** The address of the server. It is relative, because names of sockets are short. */
sockaddr_un server_address(const std::string &directory)
{
	sockaddr_un address{};
	address.sun_family = AF_UNIX;
	const std::string name = directory.substr(directory.rfind('/') + 1) + "/px4-sock-0";
	strncpy(address.sun_path, name.c_str(), sizeof(address.sun_path) - 1);
	return address;
}

#ifdef LACKS_HANGUP_WAKEUP
constexpr int kForEver = 100;
#else
constexpr int kForEver = -1;
#endif

/** The server of the px4 shell: one thread waits for clients and for their end, each client has a thread. */
class Server
{
public:
	explicit Server(const std::string &directory) : _address(server_address(directory))
	{
		unlink(_address.sun_path);
		_fd.reset(socket(AF_UNIX, SOCK_STREAM, 0));
		EXPECT_EQ(bind(_fd, reinterpret_cast<sockaddr *>(&_address), sizeof(_address)), 0) << strerror(errno);
		EXPECT_EQ(listen(_fd, 10), 0);
		_instance = this;
		EXPECT_EQ(pthread_create(&_thread, nullptr, [](void *self) { static_cast<Server *>(self)->run(); return self; }, this), 0);
	}

	~Server()
	{
		// The thread looks at this after the next event: a last client that comes and goes
		_stop = true;
		Fd last{socket(AF_UNIX, SOCK_STREAM, 0)};
		EXPECT_EQ(connect(last, reinterpret_cast<sockaddr *>(&_address), sizeof(_address)), 0);
		last.reset();
		EXPECT_EQ(pthread_join(_thread, nullptr), 0);

		// A thread may be on its way out after its client is gone
		const Stopwatch time;

		while (_busy > 0 && time.seconds() < 20) {
			std::this_thread::sleep_for(std::chrono::milliseconds(1));
		}

		EXPECT_EQ(_busy, 0);
	}

	std::atomic<int> accepted{0};
	std::atomic<int> cancelled{0};
	std::atomic<int> open_clients{0};

private:
	void run()
	{
		std::vector<pollfd> entries{{_fd, POLLIN, 0}};
		std::vector<FILE *> streams;

		while (!_stop || !streams.empty()) {
			int ready = poll(entries.data(), static_cast<nfds_t>(entries.size()), kForEver);
			const std::lock_guard<std::mutex> lock(_mutex);

			if (entries[0].revents & POLLIN) {
				ready--;
				const int client = accept(_fd, nullptr, nullptr);
				FILE *const stream = fdopen(client, "w");
				setvbuf(stream, nullptr, _IOLBF, BUFSIZ);
				pthread_t &thread = _threads[client];
				_busy++;
				EXPECT_EQ(pthread_create(&thread, nullptr, serve, new Client{client, stream}), 0);
				EXPECT_EQ(pthread_detach(thread), 0);

				entries.push_back({client, POLLHUP, 0});
				streams.push_back(stream);
				open_clients++;
				accepted++;
			}

			for (size_t i = 1; ready > 0 && i < entries.size();) {
				if (!entries[i].revents) {
					i++;
					continue;
				}

				ready--;
				const auto thread = _threads.find(entries[i].fd);

				if (thread != _threads.end()) {
					pthread_cancel(thread->second);
					_threads.erase(thread);
					cancelled++;
				}

				fclose(streams[i - 1]);
				streams.erase(streams.begin() + i - 1);
				entries.erase(entries.begin() + i);
				open_clients--;
			}
		}
	}

	/** The stream is closed as soon as the client has gone, so only a thread that knows its client is there may use it. */
	struct Client {
		int fd;
		FILE *stream;
	};

	static void *serve(void *argument)
	{
		const Client client = *static_cast<Client *>(argument);
		delete static_cast<Client *>(argument);

		// The last thing that the thread does, also when it is cancelled
		pthread_cleanup_push([](void *) { _instance->_busy--; }, nullptr);
		answer(client.fd, client.stream);
		pthread_cleanup_pop(1);
		return nullptr;
	}

	/** Reads a command that ends with a byte below 2, answers with lines and ends with a zero and the result. */
	static void answer(int fd, FILE *stream)
	{
		char command[256];
		size_t length = 0;

		do {
			const ssize_t more = read(fd, command + length, sizeof(command) - length);

			if (more <= 0) {
				return finish(fd);
			}

			length += more;
		} while (command[length - 1] >= 2);

		command[length - 1] = '\0';
		int lines = 0;

		if (sscanf(command, "count %d", &lines) == 1) {
			for (int i = 0; i < lines; i++) {
				fprintf(stream, "line %d of %s\n", i, command);
			}

		} else if (strcmp(command, "forever") == 0) {
			while (true) {
				usleep(10000);
			}
		}

		const char end[2] {0, static_cast<char>(lines % 100)};
		fwrite(end, sizeof(end), 1, stream);
		fflush(stream);
		finish(fd);
	}

	static void finish(int fd)
	{
		const std::lock_guard<std::mutex> lock(_instance->_mutex);
		const auto entry = _instance->_threads.find(fd);

		// If the first thread has noticed the end before, the number may belong to a new client already
		if (entry != _instance->_threads.end() && pthread_equal(entry->second, pthread_self())) {
			_instance->_threads.erase(entry);

			// The first thread closes the descriptor, because it may be waiting for it
			shutdown(fd, SHUT_RDWR);
		}
	}

	static inline Server *_instance;
	sockaddr_un _address;
	Fd _fd;
	pthread_t _thread{};
	std::mutex _mutex;
	std::map<int, pthread_t> _threads;
	std::atomic<int> _busy{0};
	std::atomic<bool> _stop{false};
};

Fd connected_client(const std::string &directory)
{
	Fd fd{socket(AF_UNIX, SOCK_STREAM, 0)};
	const sockaddr_un address = server_address(directory);
	EXPECT_EQ(connect(fd, reinterpret_cast<const sockaddr *>(&address), sizeof(address)), 0) << strerror(errno);
	return fd;
}

/** Sends a command and returns the answer up to the zero, with the result behind it. */
std::pair<std::string, int> ask(const std::string &directory, const std::string &command)
{
	const Fd fd = connected_client(directory);
	const std::string message = command + '\1';
	EXPECT_EQ(write(fd, message.data(), message.size()), static_cast<ssize_t>(message.size()));
	std::string answer;
	char block[1024];
	ssize_t length;

	while ((length = read(fd, block, sizeof(block))) > 0) {
		answer.append(block, length);
	}

	EXPECT_EQ(length, 0) << strerror(errno);

	if (answer.size() < 2 || answer[answer.size() - 2] != '\0') {
		return {answer, -1};
	}

	return {answer.substr(0, answer.size() - 2), answer.back()};
}

std::string expected_answer(const std::string &command, int lines)
{
	std::string answer;

	for (int i = 0; i < lines; i++) {
		answer += "line " + std::to_string(i) + " of " + command + "\n";
	}

	return answer;
}

} // namespace

/** A px4-MODULE program: sends its command to the server, prints the answer and exits with the result. */
CHILD(px4_client)
{
	const auto answer = ask(args.at(0), args.at(1));
	printf("%s", answer.first.c_str());
	return answer.second;
}

TEST_F(Daemon, AnswersManyClients)
{
	const Server server(directory());

	// WHEN: clients in threads and in processes of their own ask at the same time
	std::vector<std::unique_ptr<conformance::PipedChild>> children;
	children.reserve(3);

	for (int i = 0; i < 3; i++) {
		children.emplace_back(new conformance::PipedChild("px4_client", {directory(), "count 2" + std::to_string(i)}));
	}

	// Ten at once with these, as many as the queue of the server holds. macOS refuses one more, Linux lets it wait
	std::vector<Thread> threads;
	threads.reserve(7);

	for (int t = 0; t < 7; t++) {
		threads.emplace_back([this, t] {
			for (int i = 0; i < 10; i++)
			{
				const int lines = t * 10 + i;
				const std::string command = "count " + std::to_string(lines);
				const auto answer = ask(directory(), command);
				EXPECT_EQ(answer.first, expected_answer(command, lines));
				EXPECT_EQ(answer.second, lines % 100);
			}
		});
	}

	threads.clear();

	// THEN: each gets its own answer and its own result
	for (int i = 0; i < 3; i++) {
		std::string answer;
		char c;

		while ((c = children[i]->hear())) {
			answer += c;
		}

		EXPECT_EQ(answer, expected_answer("count 2" + std::to_string(i), 20 + i));
		EXPECT_EQ(conformance::exit_code(children[i]->finish()), 20 + i);
	}

	// THEN: a long answer arrives completely
	EXPECT_EQ(ask(directory(), "count 20000").first.size(), expected_answer("count 20000", 20000).size());
	const Stopwatch time;

	while (server.open_clients > 0 && time.seconds() < 20) {
		std::this_thread::sleep_for(std::chrono::milliseconds(1));
	}

	EXPECT_EQ(server.open_clients, 0);
	EXPECT_EQ(server.cancelled, 0);
}

TEST_F(Daemon, EndsTheCommandOfAClientThatIsGone)
{
	const Server server(directory());
	const Stopwatch time;

	// WHEN: clients start a command that never ends and go away, or go away before they ask
	for (int i = 1; i <= 5; i++) {
		Fd endless = connected_client(directory());
		EXPECT_EQ(write(endless, "forever\1", 8), 8);
		const Fd silent = connected_client(directory());

		while (server.accepted < 2 * i && time.seconds() < 20) {
			std::this_thread::sleep_for(std::chrono::milliseconds(1));
		}

		EXPECT_EQ(server.accepted, 2 * i);
	}

	// THEN: the server cancels the threads of the commands and is there for the next client
	while (server.open_clients > 0 && time.seconds() < 40) {
		std::this_thread::sleep_for(std::chrono::milliseconds(1));
	}

	EXPECT_EQ(server.open_clients, 0);
	EXPECT_GE(server.cancelled, 5);
	EXPECT_EQ(ask(directory(), "count 1").first, "line 0 of count 1\n");
}

static volatile sig_atomic_t shell_should_exit;

/**
 * The shell that px4 runs in its main thread (pxh.cpp), with the handler for Ctrl+C of main.cpp. The command
 * "interrupt" stands for the terminal. Its signal is for the process, and the main thread is the one that handles it.
 */
CHILD(px4_shell)
{
	struct sigaction action {};
	action.sa_handler = [](int) {
		if (!shell_should_exit) {
			fputs("\nPX4 Exiting...\n", stdout);
			fflush(stdout);
			shell_should_exit = 1;
		}
	};
	action.sa_flags = 0; // not SA_RESTART!
	sigaction(SIGINT, &action, nullptr);
	static pthread_t main_thread;
	main_thread = pthread_self();
	fputs("pxh> ", stdout);
	std::string line;

	while (!shell_should_exit) {
		fflush(stdout);
		const int c = getchar();

		if (c == '\n') {
			printf("<%s>\npxh> ", line.c_str());

			if (line == "interrupt") {
				std::thread([] {
					while (true)
					{
						std::this_thread::sleep_for(std::chrono::milliseconds(100));
						pthread_kill(main_thread, SIGINT);
					}
				}).detach();
			}

			line.clear();

		} else if (c != EOF) {
			line += static_cast<char>(c);
		}
	}

	fputs(feof(stdin) ? "at the end of the input" : "while waiting", stdout);
	return 0;
}

/** What a program prints until its end. If that does not come within 10 s, its input ends instead. */
static std::string output_of(conformance::PipedChild &child)
{
	std::atomic<bool> ended{false};
	const Stopwatch time;
	Thread guard([&] {
		while (!ended && time.seconds() < 10)
		{
			std::this_thread::sleep_for(std::chrono::milliseconds(5));
		}

		child.to_child.reset();
	});
	std::string output;

	while (const char c = child.hear()) {
		output += c;
	}

	ended = true;
	return output;
}

TEST(Shell, CtrlCEndsTheWaitForAKey)
{
	// GIVEN: a shell that waits for the next key after a command
	conformance::PipedChild shell("px4_shell");

	for (char c : std::string("status\ninterrupt\n")) {
		shell.say(c);
	}

	// WHEN: Ctrl+C is pressed
	// THEN: the main thread leaves getchar() and ends the program
	EXPECT_EQ(output_of(shell), "pxh> <status>\npxh> <interrupt>\npxh> \nPX4 Exiting...\nwhile waiting");
	EXPECT_EQ(conformance::exit_code(shell.finish()), 0);
}

/**
 * The end of px4: "shutdown" calls exit() in a thread of a work queue (shutdown.cpp) after some milliseconds. The main
 * thread waits for a key, and the modules go on with what they do.
 */
CHILD(px4_shutdown)
{
	static pthread_mutex_t mutex = PTHREAD_MUTEX_INITIALIZER;
	static pthread_cond_t condition = PTHREAD_COND_INITIALIZER;
	static const conformance::UdpPair *const link = new conformance::UdpPair;
	static int delay;
	delay = std::stoi(args.at(0));
	void (*const modules[])() {
		[] {
			pthread_mutex_lock(&mutex);

			while (true)
			{
				pthread_cond_wait(&condition, &mutex);
			}
		},
		[] {
			char message[280];

			while (true)
			{
				(void)!recv(link->first, message, sizeof(message), 0);
			}
		},
		[] { while (true) { poll(nullptr, 0, 1); } },
		[] { while (true) { usleep(100); } },
		[] {
			while (true)
			{
				volatile char *const memory = static_cast<char *>(malloc(1000));
				*memory = 1; // without this the compiler may leave out the loop
				free(const_cast<char *>(memory));
			}
		},
		[] {
			std::this_thread::sleep_for(std::chrono::milliseconds(delay));
			printf("Shutting down");
			exit(0);
		},
	};

	for (const auto module : modules) {
		std::thread(module).detach();
	}

#ifdef LACKS_EXIT_DURING_INPUT
	char key;

	while (read(STDIN_FILENO, &key, 1) > 0) {}

#else

	while (getchar() != EOF) {}

#endif
	_exit(1);
}

TEST(Shutdown, CanComeFromAnyThread)
{
	for (int i = 0; i < 20 && !testing::Test::HasFailure(); i++) {
		// GIVEN: a px4 with all its threads
		conformance::PipedChild px4("px4_shutdown", {std::to_string(i % 10)});

		// THEN: none of them holds up its end
		EXPECT_EQ(output_of(px4), "Shutting down");
		const int status = px4.finish();
		EXPECT_TRUE(WIFEXITED(status)) << "signal " << WTERMSIG(status);
		EXPECT_EQ(WEXITSTATUS(status), 0);
	}
}

TEST(MavlinkLink, CanBeStoppedAndStartedAgain)
{
	// GIVEN: a port for the vehicle, and a ground station that is not there yet
	const uint16_t port = ntohs(conformance::closed_port(SOCK_DGRAM).sin_port);
	const Fd station = conformance::bound_socket(SOCK_DGRAM);
	const sockaddr_in nobody = conformance::closed_port(SOCK_DGRAM);

	for (int start = 0; start < 10; start++) {
		// WHEN: the link starts on the same port as before
		const Fd fd{socket(AF_INET, SOCK_DGRAM, 0)};
		timeval timeout{};
		timeout.tv_usec = 10000;
		EXPECT_EQ(setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &timeout, sizeof(timeout)), 0);
		sockaddr_in own = conformance::loopback(port);
		own.sin_addr.s_addr = htonl(INADDR_ANY);
		ASSERT_EQ(conformance::bind_to(fd, own), 0) << start << ": " << strerror(errno);
		std::atomic<bool> stop{false};
		std::atomic<int> received{0};
		std::atomic<int> errors{0};
		Thread receiver([&] {
			while (!stop)
			{
				pollfd entry{fd, POLLIN, 0};

				if (poll(&entry, 1, 10) > 0) {
					char data[300];
					sockaddr_in from{};
					socklen_t length = sizeof(from);
					const ssize_t size = recvfrom(fd, data, sizeof(data), 0, conformance::generic(from), &length);
					size > 0 ? received++ : errors++;
				}
			}
		});

		// THEN: heartbeats to a station that is not there do no harm, and commands arrive
		for (int i = 0; i < 5; i++) {
			EXPECT_EQ(conformance::send_to(fd, "heartbeat", nobody), 9);
			EXPECT_EQ(conformance::send_to(station, "command", conformance::loopback(port)), 7);
		}

		const Stopwatch time;

		while (received < 5 && time.seconds() < 20) {
			std::this_thread::sleep_for(std::chrono::milliseconds(1));
		}

		EXPECT_EQ(received, 5);
		EXPECT_EQ(errors, 0);
		stop = true;
	}
}

namespace
{

/** px4_sem as in px4_sem.cpp: one wait without a loop, a signal for each post that finds somebody waiting. */
class Px4Semaphore
{
public:
	explicit Px4Semaphore(int value) : _value(value)
	{
		// The original initialises the condition variable twice as well
		pthread_cond_init(&_wait, nullptr);
		pthread_mutex_init(&_lock, nullptr);
#ifndef LACKS_CONDATTR_CLOCK
		pthread_condattr_t attributes;
		pthread_condattr_init(&attributes);
		pthread_condattr_setclock(&attributes, CLOCK_MONOTONIC);
		pthread_cond_init(&_wait, &attributes);
#endif
	}

	void wait()
	{
		pthread_mutex_lock(&_lock);

		if (--_value < 0) {
			pthread_cond_wait(&_wait, &_lock);
		}

		pthread_mutex_unlock(&_lock);
	}

	void post()
	{
		pthread_mutex_lock(&_lock);

		if (++_value <= 0) {
			pthread_cond_signal(&_wait);
		}

		pthread_mutex_unlock(&_lock);
	}

	int value() const { return _value; }

private:
	pthread_mutex_t _lock;
	pthread_cond_t _wait;
	int _value;
};

} // namespace

TEST(Lockstep, ASemaphoreWithoutALoopIsALock)
{
	// GIVEN: MAVLink's lock for sending, which many threads want
	Px4Semaphore semaphore(1);
	std::atomic<int> inside{0}, together{0};
	int counter = 0;
	std::vector<Thread> threads;
	threads.reserve(8);

	for (int t = 0; t < 8; t++) {
		threads.emplace_back([&] {
			for (int i = 0; i < 3000; i++)
			{
				semaphore.wait();
				together += inside++ != 0;
				counter++;
				inside--;
				semaphore.post();
			}
		});
	}

	threads.clear();

	// THEN: a wait returns only for a post, so nobody is inside together with somebody else, and no post is lost
#ifndef LACKS_STEADY_COND_WAIT
	EXPECT_EQ(together, 0);
	EXPECT_EQ(counter, 8 * 3000);
#endif
	EXPECT_EQ(semaphore.value(), 1);
}

TEST(Lockstep, AWaitReturnsForASignalOnly)
{
	// GIVEN: a thread that waits without a condition, next to others that keep the machine busy
	pthread_mutex_t mutex = PTHREAD_MUTEX_INITIALIZER;
	pthread_cond_t condition = PTHREAD_COND_INITIALIZER, unrelated = PTHREAD_COND_INITIALIZER;
	std::atomic<int> returns{0};
	std::atomic<bool> ready{false}, stop{false};
	Thread waiting([&] {
		pthread_mutex_lock(&mutex);
		ready = true;
		pthread_cond_wait(&condition, &mutex);
		returns++;
		pthread_mutex_unlock(&mutex);
	});
	std::vector<Thread> busy;
	busy.reserve(4);

	for (int t = 0; t < 4; t++) {
		busy.emplace_back([&] {
			while (!stop)
			{
				pthread_mutex_lock(&mutex);
				pthread_cond_broadcast(&unrelated);
				pthread_mutex_unlock(&mutex);
				std::this_thread::yield();
			}
		});
	}

	while (!ready) {
		std::this_thread::yield();
	}

	// WHEN: nobody signals its condition variable for a while
	std::this_thread::sleep_for(std::chrono::milliseconds(300));

	// THEN: it still waits
	EXPECT_EQ(returns, 0);
	pthread_mutex_lock(&mutex);
	pthread_cond_signal(&condition);
	pthread_mutex_unlock(&mutex);
	waiting.join();
	EXPECT_EQ(returns, 1);
	stop = true;
}

namespace
{

/** An entry like TimedWait of the scheduler: the thread that ends takes it out of a list that others walk through. */
struct ListNode {
	static constexpr uint64_t kAlive = 0x616c697665;

	~ListNode()
	{
		// Memory that has been given back would show another content here
		broken += alive != kAlive || std::string(text) != "a text that needs memory of its own";
		alive = 0;
		ended++;
	}

	volatile uint64_t alive{kAlive};
	std::string text{"a text that needs memory of its own"};

	static inline std::atomic<int> broken{0}, ended{0};
};

} // namespace

TEST(Lockstep, ThreadLocalObjectsLiveUntilTheirDestructorEnds)
{
	ListNode::broken = ListNode::ended = 0;

	// WHEN: threads with such an object end while others use the heap
	std::atomic<bool> stop{false};
	Thread heap([&] {
		while (!stop)
		{
			std::vector<std::unique_ptr<std::string>> strings;
			strings.reserve(100);

			for (int i = 0; i < 100; i++) {
				strings.emplace_back(new std::string(20 + i, 'x'));
			}
		}
	});

	for (int i = 0; i < 300; i++) {
		const auto use = [] {
			static thread_local ListNode node;
			EXPECT_EQ(node.alive, ListNode::kAlive);
		};
		Thread(use).join();

		// A GCC with the thread model win32 reads freed memory if a std::thread ends before its constructor has returned
		std::atomic<bool> constructed{false};
		std::thread other([&] {
			while (!constructed) { std::this_thread::yield(); }

			use();
		});
		constructed = true;
		other.join();
	}

	stop = true;

	// THEN: every destructor finds its object as the thread left it
	EXPECT_EQ(ListNode::ended, 600);
	EXPECT_EQ(ListNode::broken, 0);
}

TEST(Lockstep, OthersCanStartAndEndDuringAThreadLocalDestructor)
{
	static std::atomic<int> state;
	state = 0;
	struct Slow {
		~Slow()
		{
			state = 1;
			const Stopwatch time;

			// The scheduler waits here until the next step of the simulation has let go of the entry
			while (state != 2 && time.seconds() < 3) {
				usleep(1000);
			}
		}

		int value{1};
	};
	Thread leaving([] {
		static thread_local Slow slow;
		EXPECT_EQ(slow.value, 1);
	});
	const Stopwatch waiting;

	while (state != 1 && waiting.seconds() < 20) {
		std::this_thread::yield();
	}

	// WHEN: another thread is started and joined meanwhile
	const Stopwatch time;
	Thread([] {}).join();
	const double seconds = time.seconds();
	state = 2;
	leaving.join();

	// THEN: it does not have to wait for the one that is leaving
	if (applies(conformance::limits::thread_ends)) {
		EXPECT_GE(seconds, 1.5);

	} else {
		EXPECT_LT(seconds, 1.5);
	}
}

TEST(Lockstep, LocksOnTheStackCostNothing)
{
	// GIVEN: the sleep of the scheduler, which makes a mutex and a condition variable and destroys neither
	const auto sleep_until_the_past = [] {
		pthread_mutex_t lock = PTHREAD_MUTEX_INITIALIZER;
		pthread_cond_t condition = PTHREAD_COND_INITIALIZER;
		const timespec past{};
		pthread_mutex_lock(&lock);
		pthread_cond_timedwait(&condition, &lock, &past);
		pthread_mutex_unlock(&lock);
	};

	for (int i = 0; i < 1000; i++) {
		sleep_until_the_past();
		Px4Semaphore(1).wait();
	}

	const long before = conformance::memory_kb();

	// WHEN: a flight of half an hour goes by
	for (int i = 0; i < 200000; i++) {
		sleep_until_the_past();
	}

	for (int i = 0; i < 100000; i++) {
		Px4Semaphore(1).wait();
	}

	// THEN: the process is not larger. A hundred bytes each would be 30 MB
	EXPECT_LT(conformance::memory_kb() - before, 5000);
}

TEST(Lockstep, WakingAThreadWithSigcontLeavesItAlive)
{
	// GIVEN: threads that sleep and that wait, as the timer thread and the work queues do
	pthread_mutex_t mutex = PTHREAD_MUTEX_INITIALIZER;
	pthread_cond_t condition = PTHREAD_COND_INITIALIZER;
	bool stop = false;
	std::atomic<bool> sent{false};
	std::atomic<int> laps{0};
	Thread sleeper([&] {
		for (int i = 0; i < 50; i++)
		{
			usleep(2000);
			laps++;
		}

		while (!sent) // a thread that has ended may refuse a signal
		{
			usleep(1000);
		}
	});
	Thread waiter([&] {
		pthread_mutex_lock(&mutex);

		while (!stop)
		{
			pthread_cond_wait(&condition, &mutex);
		}

		pthread_mutex_unlock(&mutex);
	});

	// WHEN: they get the signal that PX4 uses for it
	for (int i = 0; i < 100; i++) {
		EXPECT_EQ(pthread_kill(sleeper.id(), SIGCONT), 0);
		EXPECT_EQ(pthread_kill(waiter.id(), SIGCONT), 0);
		usleep(200);
	}

	sent = true;

	// THEN: they go on with their work, and nobody keeps a lock
	sleeper.join();
	EXPECT_EQ(laps, 50);
	EXPECT_EQ(pthread_mutex_lock(&mutex), 0);
	stop = true;
	EXPECT_EQ(pthread_cond_signal(&condition), 0);
	EXPECT_EQ(pthread_mutex_unlock(&mutex), 0);
}
