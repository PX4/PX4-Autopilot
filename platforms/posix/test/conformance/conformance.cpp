/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "conformance.h"
#include "known_limits.h"

#include <dirent.h>
#include <dlfcn.h>
#include <fcntl.h>
#include <poll.h>
#include <pthread.h>
#include <signal.h>
#include <string.h>
#include <sys/stat.h>

#include <atomic>
#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <map>
#include <mutex>
#include <set>
#include <thread>

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#include <psapi.h>
#else
#include <sys/resource.h>
#endif

namespace conformance
{

namespace
{

std::map<std::string, ChildFunction> &children()
{
	static std::map<std::string, ChildFunction> functions;
	return functions;
}

std::string program_path;

// A test that takes longer is stuck: none needs more than a few seconds
constexpr int kStuckAfterSeconds = 60;

std::atomic<const testing::TestInfo *> running_test{nullptr};
std::atomic<int> running_for{0};

/** Ends the program when a test is stuck, so that the output names the test. */
void *watch(void *)
{
	while (true) {
		std::this_thread::sleep_for(std::chrono::seconds(1));
		const testing::TestInfo *test = running_test;

		if (test && ++running_for > kStuckAfterSeconds) {
			fprintf(stderr, "[  STUCK   ] %s.%s after %d s\n", test->test_suite_name(), test->name(), kStuckAfterSeconds);
			fflush(stderr);
			std::_Exit(EXIT_FAILURE);
		}
	}
}

class Listener : public testing::EmptyTestEventListener
{
	void OnTestStart(const testing::TestInfo &test) override
	{
		running_for = 0;
		running_test = &test;
	}

	void OnTestEnd(const testing::TestInfo &) override { running_test = nullptr; }
};

} // namespace

testing::AssertionResult Outcome::failed_with(std::initializer_list<int> expected) const
{
	std::string names;

	for (int value : expected) {
		if (result == -1 && error == value) {
			return testing::AssertionSuccess();
		}

		names += (names.empty() ? "" : " or ") + std::to_string(value) + " (" + strerror(value) + ")";
	}

	return testing::AssertionFailure() << "returned " << result << " with errno " << error << " (" << strerror(error)
	       << ") instead of failing with " << names << ": ";
}

#ifdef _WIN32

namespace
{

bool is_here(Where where)
{
#ifdef _MSC_VER
	constexpr bool microsoft_runtime = true;
#else
	constexpr bool microsoft_runtime = false;
#endif
	static const int wine = wine_version();

	switch (where) {
	case Where::MicrosoftRuntime: return microsoft_runtime;

	case Where::Wine: return wine != 0;

	case Where::Wine9: return wine == 9;

	case Where::Windows: break;
	}

	return true;
}

} // namespace

long memory_kb()
{
	PROCESS_MEMORY_COUNTERS memory{};
	EXPECT_TRUE(K32GetProcessMemoryInfo(GetCurrentProcess(), &memory, sizeof(memory)));
	return static_cast<long>(memory.PeakWorkingSetSize / 1024);
}

long long steady_nanoseconds()
{
	LARGE_INTEGER frequency;
	LARGE_INTEGER count;
	QueryPerformanceFrequency(&frequency);
	QueryPerformanceCounter(&count);
	return count.QuadPart / frequency.QuadPart * 1000000000 + count.QuadPart % frequency.QuadPart * 1000000000 / frequency.QuadPart;
}

int wine_version()
{
	// Wine tells its version with a function that Windows does not have
	void *const library = dlopen("ntdll.dll", RTLD_LAZY);
	void *const symbol = library ? dlsym(library, "wine_get_version") : nullptr;
	return symbol ? atoi(reinterpret_cast<const char *(*)()>(symbol)()) : 0;
}

bool applies(const Limit &limit)
{
	static std::mutex mutex;
	static std::set<const char *> told;
	const std::lock_guard<std::mutex> lock(mutex);

	if (!is_here(limit.where)) {
		return false;
	}

	if (told.insert(limit.interfaces).second) {
		printf("[  LIMIT   ] %s: %s. %s.\n", limit.interfaces, limit.behaviour, limit.reason);
	}

	return true;
}

#else

long memory_kb()
{
	rusage usage{};
	EXPECT_EQ(getrusage(RUSAGE_SELF, &usage), 0);
#ifdef __APPLE__
	return usage.ru_maxrss / 1024; // bytes there
#else
	return usage.ru_maxrss;
#endif
}

long long steady_nanoseconds()
{
	return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

int wine_version()
{
	return 0;
}

bool applies(const Limit &)
{
	return false;
}

#endif

TempDirectory::TempDirectory()
{
	static int count;
	_directory = (std::filesystem::current_path() / ("conformance-" + std::to_string(getpid()) + "-"
			+ std::to_string(count++))).generic_u8string();
	std::filesystem::create_directory(std::filesystem::u8path(_directory));
}

/** std::filesystem::remove_all() of GCC 16 does not end on Windows if a link in the directory leads nowhere. */
static void remove_tree(const std::string &name)
{
	struct stat status {};

	if (lstat(name.c_str(), &status) == 0 && !S_ISDIR(status.st_mode)) {
		unlink(name.c_str());
		return;
	}

	if (DIR *const directory = opendir(name.c_str())) {
		while (const dirent *const entry = readdir(directory)) {
			if (strcmp(entry->d_name, ".") != 0 && strcmp(entry->d_name, "..") != 0) {
				remove_tree(name + "/" + entry->d_name);
			}
		}

		closedir(directory);
	}

	rmdir(name.c_str());
}

TempDirectory::~TempDirectory() { remove_tree(_directory); }

Child::Child(const char *name, ChildFunction function)
{
	children()[name] = function;
}

const std::string &program()
{
	return program_path;
}

size_t fill(int fd)
{
	EXPECT_EQ(fcntl(fd, F_SETFL, fcntl(fd, F_GETFL) | O_NONBLOCK), 0);
	size_t total = 0, before;
	pollfd entry{fd, POLLOUT, 0};

	do {
		before = total;

		for (size_t size : {size_t(4096), size_t(1)}) {
			const std::string block(size, 'x');
			ssize_t length;

			while ((length = write(fd, block.data(), block.size())) > 0) {
				total += length;
			}

			EXPECT_TRUE(errno == EAGAIN || errno == EWOULDBLOCK) << strerror(errno);
		}

		// A connection has room again after a moment, when the other side has taken data over
	} while (total > before && poll(&entry, 1, 10) == 1);

	return total;
}

} // namespace conformance

int main(int argc, char **argv)
{
	conformance::program_path = std::filesystem::absolute(std::filesystem::u8path(argv[0])).generic_u8string();

	if (argc > 2 && strcmp(argv[1], "--child") == 0) {
		return conformance::children().at(argv[2])(std::vector<std::string>(argv + 3, argv + argc));
	}

	testing::InitGoogleTest(&argc, argv);
	testing::UnitTest::GetInstance()->listeners().Append(new conformance::Listener);

	// Signals for the process belong to the tests. A new thread starts with the mask of its creator, but a std::thread
	// is not one of pthread_create() with every compiler
	sigset_t all, saved;
	sigfillset(&all);
	pthread_sigmask(SIG_SETMASK, &all, &saved);
	pthread_t watcher;
	pthread_create(&watcher, nullptr, conformance::watch, nullptr);
	pthread_detach(watcher);
	pthread_sigmask(SIG_SETMASK, &saved, nullptr);

	return RUN_ALL_TESTS();
}
