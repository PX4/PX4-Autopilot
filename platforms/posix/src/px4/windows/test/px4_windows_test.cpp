/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file px4_windows_test.cpp
 *
 * POSIX conformance test of the Windows POSIX layer (platforms/posix/src/px4/windows):
 * threads, mutexes, read/write locks, condition variables, semaphores, clocks and
 * sleeps, pthread_kill() wakeups, pipes, sockets and poll(), files, directories,
 * junctions, file locks, the environment, sysconf() and signals. The timing
 * sensitive groups run a second time with every CPU busy.
 *
 * It only uses the POSIX API of the layer (plus Win32 where a test needs it, to
 * suspend a thread or to start a second process), and is built together with the
 * layer's sources by test/build_and_run.ps1.
 *
 * Usage: px4_windows_test [--no-load]
 * Exit code: 0 when every check passes, 1 otherwise, 3 on a hang.
 */

#include <arpa/inet.h>
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <libgen.h>
#include <netinet/in.h>
#include <poll.h>
#include <pthread.h>
#include <sched.h>
#include <semaphore.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/file.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/time.h>
#include <time.h>
#include <unistd.h>

#include <px4_windows/px4_windows.h>
#include <px4_windows/winsdk.h>

#include <io.h>

#include <algorithm>
#include <atomic>
#include <climits>
#include <functional>
#include <memory>
#include <set>
#include <string>
#include <thread>
#include <vector>

namespace
{

// ---------------------------------------------------------------- reporting

struct Group {
	std::string name;
	int pass{0};
	int fail{0};
	int known{0};
	int skip{0};
};

std::vector<Group> groups;
bool loaded = false; // the CPU load runs
std::string work_dir;
char exe_path[MAX_PATH] {};

HANDLE watchdog_event = nullptr;
char last_check[200] = "start";

DWORD WINAPI watchdog_main(LPVOID)
{
	while (WaitForSingleObject(watchdog_event, 120000) == WAIT_OBJECT_0) {}

	printf("\nFAIL  watchdog: no progress for 120 s after '%s' (hang)\n", last_check);
	fflush(stdout);
	TerminateProcess(GetCurrentProcess(), 3);
	return 0;
}

void progress(const char *what)
{
	snprintf(last_check, sizeof(last_check), "%s", what);

	if (watchdog_event) {
		SetEvent(watchdog_event);
	}
}

void group(const char *name)
{
	Group g;
	g.name = name;

	if (loaded) {
		g.name += " (CPU load)";
	}

	groups.push_back(g);
	printf("\n== %s\n", groups.back().name.c_str());
	progress(name);
}

enum class Outcome { pass, fail, known, skip };

void report(Outcome outcome, const char *name, int line, const char *detail)
{
	Group &g = groups.back();
	progress(name);

	switch (outcome) {
	case Outcome::pass:
		g.pass++;
		printf("  PASS  %s\n", name);
		break;

	case Outcome::fail:
		g.fail++;
		printf("  FAIL  %s [line %d]: %s\n", name, line, detail);
		break;

	case Outcome::known:
		g.known++;
		printf("  KNOWN %s: %s\n", name, detail);
		break;

	case Outcome::skip:
		g.skip++;
		printf("  SKIP  %s: %s\n", name, detail);
		break;
	}

	fflush(stdout);
}

#define CHECK(name, cond, ...) \
	do { \
		const bool check_ok_ = (cond); \
		char check_detail_[512] = ""; \
		if (!check_ok_) { snprintf(check_detail_, sizeof(check_detail_), __VA_ARGS__); } \
		report(check_ok_ ? Outcome::pass : Outcome::fail, name, __LINE__, check_detail_); \
	} while (0)

// A difference from POSIX that the layer documents and does not remove: reported, not failed.
#define KNOWN(name, cond, ...) \
	do { \
		const bool check_ok_ = (cond); \
		char check_detail_[512] = ""; \
		if (!check_ok_) { snprintf(check_detail_, sizeof(check_detail_), __VA_ARGS__); } \
		report(check_ok_ ? Outcome::pass : Outcome::known, name, __LINE__, check_detail_); \
	} while (0)

#define SKIP(name, ...) \
	do { \
		char check_detail_[512]; \
		snprintf(check_detail_, sizeof(check_detail_), __VA_ARGS__); \
		report(Outcome::skip, name, __LINE__, check_detail_); \
	} while (0)

#define INFO(...) \
	do { \
		printf("        "); \
		printf(__VA_ARGS__); \
		printf("\n"); \
		fflush(stdout); \
	} while (0)

// ---------------------------------------------------------------- helpers

/** Microseconds of the performance counter: the reference the layer's clocks are measured against. */
long long qpc_us()
{
	static const long long frequency = [] {
		LARGE_INTEGER value;
		QueryPerformanceFrequency(&value);
		return value.QuadPart;
	}();
	LARGE_INTEGER counter;
	QueryPerformanceCounter(&counter);
	return counter.QuadPart / frequency * 1000000 + counter.QuadPart % frequency * 1000000 / frequency;
}

long long ns_of(const struct timespec &ts)
{
	return static_cast<long long>(ts.tv_sec) * 1000000000LL + ts.tv_nsec;
}

struct timespec timespec_of(long long ns)
{
	struct timespec ts {};
	ts.tv_sec = static_cast<time_t>(ns / 1000000000LL);
	ts.tv_nsec = static_cast<long>(ns % 1000000000LL);
	return ts;
}

struct timespec deadline_us(clockid_t clock, long long us)
{
	struct timespec now {};
	clock_gettime(clock, &now);
	return timespec_of(ns_of(now) + us * 1000);
}

/** How late a wakeup may be. */
long long late_us()
{
	return loaded ? 150000 : 15000;
}

/** How late a wait may end when another thread ends it after a sleep of its own: under load, both run late. */
long long handoff_late_us()
{
	return loaded ? 2 * late_us() : late_us();
}

void *run_function(void *arg)
{
	std::unique_ptr<std::function<void()>> function(static_cast<std::function<void()> *>(arg));
	(*function)();
	return nullptr;
}

pthread_t spawn(std::function<void()> function, const pthread_attr_t *attr = nullptr)
{
	auto *heap = new std::function<void()>(std::move(function));
	pthread_t thread = 0;

	if (pthread_create(&thread, attr, run_function, heap) != 0) {
		delete heap;
		return 0;
	}

	return thread;
}

void join(pthread_t thread)
{
	if (thread) {
		pthread_join(thread, nullptr);
	}
}

bool wait_until(const std::function<bool()> &condition, int timeout_ms)
{
	const long long end = qpc_us() + timeout_ms * 1000LL;

	while (!condition()) {
		if (qpc_us() > end) {
			return false;
		}

		Sleep(1);
	}

	return true;
}

int locked_read(pthread_mutex_t *mutex, const int &value)
{
	pthread_mutex_lock(mutex);
	const int result = value;
	pthread_mutex_unlock(mutex);
	return result;
}

std::string path_in_work(const char *name)
{
	return work_dir + "/" + name;
}

bool write_file(const std::string &path, const std::string &content)
{
	const int fd = open(path.c_str(), O_WRONLY | O_CREAT | O_TRUNC, 0644);

	if (fd < 0) {
		return false;
	}

	const bool ok = write(fd, content.data(), static_cast<unsigned>(content.size())) == static_cast<int>(content.size());
	close(fd);
	return ok;
}

std::string read_file(const std::string &path)
{
	const int fd = open(path.c_str(), O_RDONLY);

	if (fd < 0) {
		return "<missing>";
	}

	std::string content;
	char buffer[4096];
	int count;

	while ((count = read(fd, buffer, sizeof(buffer))) > 0) {
		content.append(buffer, static_cast<size_t>(count));
	}

	close(fd);
	return content;
}

/** Deletes a directory tree. Junctions are removed, never followed. */
void remove_tree(const std::wstring &path)
{
	WIN32_FIND_DATAW data;
	HANDLE find = FindFirstFileW((path + L"\\*").c_str(), &data);

	if (find != INVALID_HANDLE_VALUE) {
		do {
			const std::wstring name = data.cFileName;

			if (name == L"." || name == L"..") {
				continue;
			}

			const std::wstring child = path + L"\\" + name;

			if (data.dwFileAttributes & FILE_ATTRIBUTE_DIRECTORY) {
				if (!(data.dwFileAttributes & FILE_ATTRIBUTE_REPARSE_POINT)) {
					remove_tree(child);
				}

				RemoveDirectoryW(child.c_str());

			} else {
				SetFileAttributesW(child.c_str(), FILE_ATTRIBUTE_NORMAL);
				DeleteFileW(child.c_str());
			}
		} while (FindNextFileW(find, &data));

		FindClose(find);
	}

	RemoveDirectoryW(path.c_str());
}

std::wstring widen(const std::string &utf8)
{
	std::wstring wide(utf8.size() + 1, L'\0');
	const int length = MultiByteToWideChar(CP_UTF8, 0, utf8.c_str(), -1, &wide[0], static_cast<int>(wide.size()));
	wide.resize(length > 0 ? static_cast<size_t>(length - 1) : 0);
	return wide;
}

/** Runs this program as a child: "--child <mode> <arguments>". Returns its exit code, or -1. */
int run_child(const std::string &arguments, DWORD flags = CREATE_NO_WINDOW, PROCESS_INFORMATION *started = nullptr)
{
	std::string command = std::string("\"") + exe_path + "\" --child " + arguments;
	STARTUPINFOA startup{};
	startup.cb = sizeof(startup);
	PROCESS_INFORMATION process{};

	if (!CreateProcessA(exe_path, &command[0], nullptr, nullptr, FALSE, flags, nullptr, nullptr, &startup, &process)) {
		return -1;
	}

	if (started) {
		*started = process; // the caller waits and closes the handles
		return 0;
	}

	WaitForSingleObject(process.hProcess, 20000);
	DWORD code = static_cast<DWORD>(-1);
	GetExitCodeProcess(process.hProcess, &code);
	CloseHandle(process.hThread);
	CloseHandle(process.hProcess);
	return static_cast<int>(code);
}

/** Busy threads, two per logical processor. */
class CpuLoad
{
public:
	void start(unsigned count)
	{
		_stop = false;

		for (unsigned i = 0; i < count; i++) {
			_threads.emplace_back([this] {
				unsigned long long x = 1;

				while (!_stop.load(std::memory_order_relaxed))
				{
					for (int k = 0; k < 10000; k++) {
						x = x * 6364136223846793005ULL + 1442695040888963407ULL;
					}

					_sink.store(x, std::memory_order_relaxed);
				}
			});
		}
	}

	void stop()
	{
		_stop = true;

		for (std::thread &thread : _threads) {
			thread.join();
		}

		_threads.clear();
	}

private:
	std::atomic<bool> _stop{false};
	std::atomic<unsigned long long> _sink{0};
	std::vector<std::thread> _threads;
};

// ---------------------------------------------------------------- clocks

void test_clocks()
{
	group("clocks");

	struct timespec ts {};
	const time_t now = time(nullptr);
	const int realtime_result = clock_gettime(CLOCK_REALTIME, &ts);
	CHECK("clock_gettime(CLOCK_REALTIME) agrees with time()",
	      realtime_result == 0 && llabs(static_cast<long long>(ts.tv_sec) - static_cast<long long>(now)) <= 1,
	      "result %d, tv_sec %lld, time() %lld", realtime_result, static_cast<long long>(ts.tv_sec),
	      static_cast<long long>(now));
	CHECK("CLOCK_REALTIME tv_nsec is in [0, 1e9)", ts.tv_nsec >= 0 && ts.tv_nsec < 1000000000L, "tv_nsec %ld", ts.tv_nsec);

	long long previous = 0;
	long long backwards = 0;

	for (int i = 0; i < 200000; i++) {
		clock_gettime(CLOCK_MONOTONIC, &ts);
		const long long value = ns_of(ts);

		if (value < previous) {
			backwards = std::max(backwards, previous - value);
		}

		previous = value;
	}

	CHECK("CLOCK_MONOTONIC never goes back (200000 reads)", backwards == 0, "went back by %lld ns", backwards);

	struct timespec mono0, mono1, real0, real1;
	clock_gettime(CLOCK_MONOTONIC, &mono0);
	clock_gettime(CLOCK_REALTIME, &real0);
	const long long qpc0 = qpc_us();
	Sleep(200);
	clock_gettime(CLOCK_MONOTONIC, &mono1);
	clock_gettime(CLOCK_REALTIME, &real1);
	const long long qpc_elapsed = qpc_us() - qpc0;
	const long long mono_elapsed = (ns_of(mono1) - ns_of(mono0)) / 1000;
	const long long real_elapsed = (ns_of(real1) - ns_of(real0)) / 1000;
	CHECK("CLOCK_MONOTONIC runs at the rate of the performance counter", llabs(mono_elapsed - qpc_elapsed) < 1000,
	      "%lld us against %lld us", mono_elapsed, qpc_elapsed);
	CHECK("CLOCK_REALTIME runs at the rate of the performance counter", llabs(real_elapsed - qpc_elapsed) < 5000,
	      "%lld us against %lld us", real_elapsed, qpc_elapsed);

	struct timeval tv {};
	clock_gettime(CLOCK_REALTIME, &ts);
	const int tod_result = gettimeofday(&tv, nullptr);
	const long long tod_us = static_cast<long long>(tv.tv_sec) * 1000000 + tv.tv_usec;
	CHECK("gettimeofday() agrees with CLOCK_REALTIME", tod_result == 0 && llabs(tod_us - ns_of(ts) / 1000) < 20000,
	      "result %d, %lld us apart", tod_result, tod_us - ns_of(ts) / 1000);

	struct timespec resolution {};
	const int res_result = clock_getres(CLOCK_MONOTONIC, &resolution);
	CHECK("clock_getres(CLOCK_MONOTONIC) is at most 1 us",
	      res_result == 0 && resolution.tv_sec == 0 && resolution.tv_nsec > 0 && resolution.tv_nsec <= 1000,
	      "result %d, %lld s %ld ns", res_result, static_cast<long long>(resolution.tv_sec), resolution.tv_nsec);

	struct timespec thread0, thread1, process0, process1;
	clock_gettime(CLOCK_THREAD_CPUTIME_ID, &thread0);
	clock_gettime(CLOCK_PROCESS_CPUTIME_ID, &process0);
	const long long busy_until = qpc_us() + 100000;

	while (qpc_us() < busy_until) {}

	clock_gettime(CLOCK_THREAD_CPUTIME_ID, &thread1);
	clock_gettime(CLOCK_PROCESS_CPUTIME_ID, &process1);
	CHECK("CLOCK_THREAD_CPUTIME_ID counts a busy thread", ns_of(thread1) - ns_of(thread0) >= 30000000LL,
	      "advanced %lld us in 100 ms of work", (ns_of(thread1) - ns_of(thread0)) / 1000);
	CHECK("CLOCK_PROCESS_CPUTIME_ID counts a busy thread", ns_of(process1) - ns_of(process0) >= 30000000LL,
	      "advanced %lld us in 100 ms of work", (ns_of(process1) - ns_of(process0)) / 1000);

	errno = 0;
	const int invalid_result = clock_gettime(static_cast<clockid_t>(99), &ts);
	CHECK("clock_gettime() of an unknown clock fails with EINVAL", invalid_result == -1 && errno == EINVAL,
	      "result %d, errno %d", invalid_result, errno);

	struct tm calendar {};
	const char *end = strptime("2026-12-04 01:02:03", "%Y-%m-%d %H:%M:%S", &calendar);
	CHECK("strptime() parses a date and a time",
	      end && *end == '\0' && calendar.tm_year == 126 && calendar.tm_mon == 11 && calendar.tm_mday == 4
	      && calendar.tm_hour == 1 && calendar.tm_min == 2 && calendar.tm_sec == 3,
	      "end %p, %d-%d-%d %d:%d:%d", static_cast<const void *>(end), calendar.tm_year, calendar.tm_mon, calendar.tm_mday,
	      calendar.tm_hour, calendar.tm_min, calendar.tm_sec);
	const time_t seconds = timegm(&calendar);
	CHECK("timegm()", seconds == 1796346123, "%lld", static_cast<long long>(seconds));
	struct tm back {};
	CHECK("gmtime_r() inverts timegm()",
	      gmtime_r(&seconds, &back) == &back && back.tm_year == 126 && back.tm_mon == 11 && back.tm_mday == 4
	      && back.tm_hour == 1 && back.tm_min == 2 && back.tm_sec == 3,
	      "%d-%d-%d %d:%d:%d", back.tm_year, back.tm_mon, back.tm_mday, back.tm_hour, back.tm_min, back.tm_sec);
}

// ---------------------------------------------------------------- sleeps

struct SleepStats {
	long long count{0};
	long long sum{0};
	long long max{LLONG_MIN};
	long long min{LLONG_MAX};
	int early{0};

	void add(long long overshoot)
	{
		count++;
		sum += overshoot;
		max = std::max(max, overshoot);
		min = std::min(min, overshoot);

		if (overshoot < -200) {
			early++;
		}
	}

	long long mean() const { return count ? sum / count : 0; }
};

enum class SleepCall { usleep_call, nanosleep_call, clock_relative, clock_absolute };

SleepStats measure_sleep(SleepCall call, long long request_us, int iterations)
{
	SleepStats stats;

	for (int i = 0; i < iterations; i++) {
		long long start = qpc_us();
		const struct timespec request = timespec_of(request_us * 1000);

		switch (call) {
		case SleepCall::usleep_call:
			usleep(static_cast<useconds_t>(request_us));
			break;

		case SleepCall::nanosleep_call:
			nanosleep(&request, nullptr);
			break;

		case SleepCall::clock_relative:
			clock_nanosleep(CLOCK_MONOTONIC, 0, &request, nullptr);
			break;

		case SleepCall::clock_absolute: {
				struct timespec now {};
				clock_gettime(CLOCK_MONOTONIC, &now);
				start = qpc_us();
				const struct timespec until = timespec_of(ns_of(now) + request_us * 1000);
				clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &until, nullptr);
				break;
			}
		}

		stats.add(qpc_us() - start - request_us);
	}

	return stats;
}

void test_sleep()
{
	group("sleep accuracy");

	static const struct {
		SleepCall call;
		const char *name;
	} calls[] = {
		{SleepCall::usleep_call, "usleep"},
		{SleepCall::nanosleep_call, "nanosleep"},
		{SleepCall::clock_relative, "clock_nanosleep"},
		{SleepCall::clock_absolute, "clock_nanosleep(TIMER_ABSTIME)"},
	};

	const long long requests[] = {100, 1000, 5000, 20000};

	for (const auto &call : calls) {
		for (const long long request : requests) {
			const int iterations = request <= 1000 ? (loaded ? 60 : 200) : (request <= 5000 ? 30 : 10);
			const SleepStats stats = measure_sleep(call.call, request, iterations);
			char name[160];
			const long long mean_limit = loaded ? 10000 : 2000;
			const bool on_time = stats.mean() < mean_limit && stats.max < late_us();

			if (loaded) {
				// Never early is the POSIX guarantee. On time is not, with every CPU taken by
				// threads of the same priority: Windows queues a thread whose timer expired
				// behind them (no wakeup boost as Linux gives a sleeper), so a sleep longer
				// than a scheduler tick can end a quantum late.
				snprintf(name, sizeof(name), "%s(%lld us) is never early", call.name, request);
				CHECK(name, stats.early == 0, "%d early (min %+lld us)", stats.early, stats.min);
				snprintf(name, sizeof(name), "%s(%lld us) is on time under load", call.name, request);
				KNOWN(name, on_time, "mean +%lld us, max +%lld us: the waiting thread runs at the end of a busy thread's quantum",
				      stats.mean(), stats.max);

			} else {
				snprintf(name, sizeof(name), "%s(%lld us) is never early and on time", call.name, request);
				CHECK(name, stats.early == 0 && on_time, "%d early (min %+lld us), mean +%lld us, max +%lld us", stats.early,
				      stats.min, stats.mean(), stats.max);
			}

			INFO("%s(%lld us): mean +%lld us, min %+lld us, max +%lld us over %d sleeps", call.name, request, stats.mean(),
			     stats.min, stats.max, iterations);
		}
	}

	if (loaded) {
		// PX4's control threads (SCHED_FIFO, high priority) run above normal
		// priority, so they wake on time although every CPU is busy.
		pthread_attr_t attr;
		pthread_attr_init(&attr);
		pthread_attr_setschedpolicy(&attr, SCHED_FIFO);
		struct sched_param param {};
		param.sched_priority = 90;
		pthread_attr_setschedparam(&attr, &param);

		for (const long long request : {1000LL, 20000LL}) {
			SleepStats stats;
			join(spawn([&stats, request] { stats = measure_sleep(SleepCall::usleep_call, request, request <= 1000 ? 60 : 10); },
				   &attr));
			char name[160];
			snprintf(name, sizeof(name), "usleep(%lld us) of a SCHED_FIFO priority 90 thread is on time under load", request);
			CHECK(name, stats.early == 0 && stats.mean() < 2000 && stats.max < late_us(),
			      "%d early, mean +%lld us, max +%lld us", stats.early, stats.mean(), stats.max);
		}

		pthread_attr_destroy(&attr);
	}

	long long start = qpc_us();
	const int zero_result = usleep(0);
	CHECK("usleep(0) returns at once", zero_result == 0 && qpc_us() - start < 5000 + late_us(), "result %d", zero_result);

	const struct timespec zero {0, 0};
	CHECK("nanosleep(0) returns 0", nanosleep(&zero, nullptr) == 0, "failed");

	const struct timespec bad_nsec {0, 1000000000L};
	const struct timespec negative_nsec {0, -1};
	const struct timespec negative_sec {-1, 0};
	errno = 0;
	int result = nanosleep(&bad_nsec, nullptr);
	CHECK("nanosleep(tv_nsec = 1e9) fails with EINVAL", result == -1 && errno == EINVAL, "result %d, errno %d", result, errno);
	errno = 0;
	result = nanosleep(&negative_nsec, nullptr);
	CHECK("nanosleep(tv_nsec < 0) fails with EINVAL", result == -1 && errno == EINVAL, "result %d, errno %d", result, errno);
	errno = 0;
	result = nanosleep(&negative_sec, nullptr);
	CHECK("nanosleep(tv_sec < 0) fails with EINVAL", result == -1 && errno == EINVAL, "result %d, errno %d", result, errno);
	result = clock_nanosleep(CLOCK_MONOTONIC, 0, &bad_nsec, nullptr);
	CHECK("clock_nanosleep(tv_nsec = 1e9) returns EINVAL", result == EINVAL, "result %d", result);
	const struct timespec one_ms {0, 1000000};
	result = clock_nanosleep(CLOCK_THREAD_CPUTIME_ID, 0, &one_ms, nullptr);
	CHECK("clock_nanosleep(CLOCK_THREAD_CPUTIME_ID) returns EINVAL", result == EINVAL, "result %d", result);

	const struct timespec past = deadline_us(CLOCK_MONOTONIC, -1000000);
	start = qpc_us();
	result = clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &past, nullptr);
	CHECK("clock_nanosleep(TIMER_ABSTIME) in the past returns at once", result == 0 && qpc_us() - start < 5000 + late_us(),
	      "result %d after %lld us", result, qpc_us() - start);

	const struct timespec realtime_until = deadline_us(CLOCK_REALTIME, 20000);
	start = qpc_us();
	result = clock_nanosleep(CLOCK_REALTIME, TIMER_ABSTIME, &realtime_until, nullptr);
	const long long realtime_elapsed = qpc_us() - start;
	CHECK("clock_nanosleep(CLOCK_REALTIME, TIMER_ABSTIME) wakes at the time",
	      result == 0 && realtime_elapsed >= 19000 && realtime_elapsed < 20000 + late_us(), "result %d after %lld us", result,
	      realtime_elapsed);

	if (!loaded) {
		start = qpc_us();
		const unsigned remaining = sleep(1);
		const long long elapsed = qpc_us() - start;
		CHECK("sleep(1)", remaining == 0 && elapsed >= 999000 && elapsed < 1000000 + late_us(), "returned %u after %lld us",
		      remaining, elapsed);

		// The layer asks for a 1 ms timer resolution (timeBeginPeriod()), and for Windows 11 to
		// keep honouring it when no window of the process is visible: otherwise Windows stops
		// a few seconds after the start, and Win32 waits end on the 15.6 ms system tick.
		PROCESS_POWER_THROTTLING_STATE throttling{};
		throttling.Version = PROCESS_POWER_THROTTLING_CURRENT_VERSION;

		if (GetProcessInformation(GetCurrentProcess(), ProcessPowerThrottling, &throttling, sizeof(throttling))) {
			CHECK("Windows keeps honouring the 1 ms timer resolution",
			      (throttling.ControlMask & PROCESS_POWER_THROTTLING_IGNORE_TIMER_RESOLUTION)
			      && !(throttling.StateMask & PROCESS_POWER_THROTTLING_IGNORE_TIMER_RESOLUTION),
			      "power throttling control mask 0x%lx, state mask 0x%lx", throttling.ControlMask, throttling.StateMask);

		} else {
			SKIP("Windows keeps honouring the 1 ms timer resolution", "no power throttling on this Windows (error %lu)",
			     GetLastError());
		}
	}
}

// ---------------------------------------------------------------- pthread_kill() wakeups

struct Sleeper {
	std::atomic<bool> started{false};
	int result{0};
	int error{0};
	long long start_us{0};
	long long end_us{0};
	struct timespec remain {-1, -1};
};

enum class Interrupted { usleep_call, nanosleep_call, clock_relative, clock_absolute, sleep_call };

void run_sleep(Sleeper &sleeper, Interrupted call)
{
	const struct timespec five_seconds {5, 0};
	sleeper.start_us = qpc_us();
	sleeper.started = true;
	errno = 0;

	switch (call) {
	case Interrupted::usleep_call:
		sleeper.result = usleep(5000000);
		sleeper.error = errno;
		break;

	case Interrupted::nanosleep_call:
		sleeper.result = nanosleep(&five_seconds, &sleeper.remain);
		sleeper.error = errno;
		break;

	case Interrupted::clock_relative:
		sleeper.result = clock_nanosleep(CLOCK_MONOTONIC, 0, &five_seconds, &sleeper.remain);
		break;

	case Interrupted::clock_absolute: {
			const struct timespec until = deadline_us(CLOCK_MONOTONIC, 5000000);
			sleeper.result = clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &until, nullptr);
			break;
		}

	case Interrupted::sleep_call:
		sleeper.result = static_cast<int>(sleep(5));
		break;
	}

	sleeper.end_us = qpc_us();
}

void test_kill()
{
	group("pthread_kill wakeups");

	static const struct {
		Interrupted call;
		const char *name;
	} calls[] = {
		{Interrupted::usleep_call, "pthread_kill(SIGCONT) interrupts usleep() with EINTR"},
		{Interrupted::nanosleep_call, "pthread_kill(SIGCONT) interrupts nanosleep() with EINTR"},
		{Interrupted::clock_relative, "pthread_kill(SIGCONT) interrupts clock_nanosleep() with EINTR"},
		{Interrupted::clock_absolute, "pthread_kill(SIGCONT) interrupts clock_nanosleep(TIMER_ABSTIME) with EINTR"},
		{Interrupted::sleep_call, "pthread_kill(SIGCONT) interrupts sleep(), which returns the time left"},
	};

	for (const auto &call : calls) {
		Sleeper sleeper;
		const Interrupted which = call.call;
		pthread_t thread = spawn([&sleeper, which] { run_sleep(sleeper, which); });
		wait_until([&sleeper] { return sleeper.started.load(); }, 5000);
		Sleep(50);
		const long long kill_us = qpc_us();
		const int kill_result = pthread_kill(thread, SIGCONT);
		join(thread);
		const long long latency = sleeper.end_us - kill_us;
		const long long slept = sleeper.end_us - sleeper.start_us;
		bool interrupted = false;

		switch (which) {
		case Interrupted::usleep_call:
		case Interrupted::nanosleep_call:
			interrupted = sleeper.result == -1 && sleeper.error == EINTR;
			break;

		case Interrupted::clock_relative:
		case Interrupted::clock_absolute:
			interrupted = sleeper.result == EINTR;
			break;

		case Interrupted::sleep_call:
			interrupted = sleeper.result >= 4 && sleeper.result <= 5;
			break;
		}

		CHECK(call.name, kill_result == 0 && interrupted && latency < late_us(),
		      "pthread_kill %d, result %d, errno %d, woke %lld us after pthread_kill, slept %lld us", kill_result, sleeper.result,
		      sleeper.error, latency, slept);

		if (which == Interrupted::nanosleep_call || which == Interrupted::clock_relative) {
			const long long expected_ns = 5000000000LL - slept * 1000;
			const long long remain_ns = ns_of(sleeper.remain);
			char name[160];
			snprintf(name, sizeof(name), "%s reports the time not slept in remain",
				 which == Interrupted::nanosleep_call ? "nanosleep()" : "clock_nanosleep()");
			CHECK(name, llabs(remain_ns - expected_ns) < 100000000LL + late_us() * 1000,
			      "remain %lld ms, expected about %lld ms", remain_ns / 1000000, expected_ns / 1000000);
		}
	}

	{
		Sleeper sleeper;
		pthread_t thread = spawn([&sleeper] {
			sleeper.start_us = qpc_us();
			sleeper.started = true;
			errno = 0;
			sleeper.result = usleep(200000);
			sleeper.error = errno;
			sleeper.end_us = qpc_us();
		});
		wait_until([&sleeper] { return sleeper.started.load(); }, 5000);
		Sleep(20);
		const int kill_result = pthread_kill(thread, 0);
		join(thread);
		const long long slept = sleeper.end_us - sleeper.start_us;
		CHECK("pthread_kill(sig 0) checks the thread and does not wake it",
		      kill_result == 0 && sleeper.result == 0 && slept >= 199000, "pthread_kill %d, usleep %d after %lld us", kill_result,
		      sleeper.result, slept);
	}

	{
		std::atomic<bool> spinning{false};
		std::atomic<bool> go{false};
		int first_result = 0;
		int second_result = 0;
		long long first_elapsed = 0;
		long long second_elapsed = 0;
		pthread_t thread = spawn([&] {
			spinning = true;

			while (!go.load())
			{
				YieldProcessor();
			}

			long long start = qpc_us();
			first_result = usleep(100000);
			first_elapsed = qpc_us() - start;
			start = qpc_us();
			second_result = usleep(100000);
			second_elapsed = qpc_us() - start;
		});
		wait_until([&spinning] { return spinning.load(); }, 5000);
		pthread_kill(thread, SIGCONT);
		go = true;
		join(thread);
		INFO("a pthread_kill() sent while the thread ran: its next usleep(100 ms) returned %d after %lld us",
		     first_result, first_elapsed);
		CHECK("a pthread_kill() sent while the thread runs interrupts at most one later sleep",
		      second_result == 0 && second_elapsed >= 99000, "second usleep %d after %lld us", second_result, second_elapsed);
	}

	{
		Sleeper sleeper;
		std::atomic<pthread_t> foreign_self{0};
		std::thread foreign([&] {
			foreign_self = pthread_self();
			sleeper.start_us = qpc_us();
			sleeper.started = true;
			errno = 0;
			sleeper.result = usleep(5000000);
			sleeper.error = errno;
			sleeper.end_us = qpc_us();
		});
		wait_until([&sleeper] { return sleeper.started.load(); }, 5000);
		Sleep(50);
		const long long kill_us = qpc_us();
		const int kill_result = pthread_kill(foreign_self.load(), SIGCONT);
		foreign.join();
		CHECK("pthread_kill() wakes a thread that pthread_create() did not start",
		      kill_result == 0 && sleeper.result == -1 && sleeper.error == EINTR && sleeper.end_us - kill_us < late_us(),
		      "pthread_kill %d, usleep %d errno %d, woke after %lld us", kill_result, sleeper.result, sleeper.error,
		      sleeper.end_us - kill_us);
	}

	{
		pthread_mutex_t mutex = PTHREAD_MUTEX_INITIALIZER;
		pthread_cond_t cond = PTHREAD_COND_INITIALIZER;
		int registered = 0;
		std::atomic<bool> returned{false};
		int wait_result = -1;
		pthread_t thread = spawn([&] {
			pthread_mutex_lock(&mutex);
			registered = 1;
			wait_result = pthread_cond_wait(&cond, &mutex);
			returned = true;
			pthread_mutex_unlock(&mutex);
		});
		wait_until([&] { return locked_read(&mutex, registered) == 1; }, 5000);
		Sleep(20);
		pthread_kill(thread, SIGCONT);
		Sleep(150);
		const bool stayed = !returned.load();
		pthread_mutex_lock(&mutex);
		pthread_cond_signal(&cond);
		pthread_mutex_unlock(&mutex);
		join(thread);
		CHECK("pthread_kill() does not end a pthread_cond_wait()", stayed && wait_result == 0, "returned early: %d",
		      stayed ? 0 : 1);
	}
}

// ---------------------------------------------------------------- mutexes

void test_mutex()
{
	group("mutexes");

	{
		pthread_mutex_t mutex = PTHREAD_MUTEX_INITIALIZER;
		long long counter = 0;
		const int thread_count = 8;
		const int iterations = loaded ? 20000 : 100000;
		std::vector<pthread_t> threads;

		for (int i = 0; i < thread_count; i++) {
			threads.push_back(spawn([&] {
				for (int k = 0; k < iterations; k++)
				{
					pthread_mutex_lock(&mutex);
					counter++;
					pthread_mutex_unlock(&mutex);
				}
			}));
		}

		for (pthread_t thread : threads) {
			join(thread);
		}

		CHECK("8 threads increment a counter under a mutex without losing a count",
		      counter == static_cast<long long>(thread_count) * iterations, "%lld instead of %lld", counter,
		      static_cast<long long>(thread_count) * iterations);
	}

	{
		pthread_mutex_t mutex = PTHREAD_MUTEX_INITIALIZER;
		pthread_mutex_lock(&mutex);
		int busy = -1;
		join(spawn([&] { busy = pthread_mutex_trylock(&mutex); }));
		pthread_mutex_unlock(&mutex);
		int free_result = -1;
		join(spawn([&] {
			free_result = pthread_mutex_trylock(&mutex);

			if (free_result == 0)
			{
				pthread_mutex_unlock(&mutex);
			}
		}));
		CHECK("pthread_mutex_trylock() of a locked mutex returns EBUSY", busy == EBUSY, "returned %d", busy);
		CHECK("pthread_mutex_trylock() of a free mutex locks it", free_result == 0, "returned %d", free_result);
	}

	{
		pthread_mutexattr_t attr;
		pthread_mutexattr_init(&attr);
		pthread_mutexattr_settype(&attr, PTHREAD_MUTEX_RECURSIVE);
		pthread_mutex_t mutex;
		pthread_mutex_init(&mutex, &attr);
		pthread_mutexattr_destroy(&attr);
		const int lock1 = pthread_mutex_lock(&mutex);
		const int lock2 = pthread_mutex_lock(&mutex);
		const int lock3 = pthread_mutex_trylock(&mutex);
		int other = -1;
		int foreign_unlock = -1;
		join(spawn([&] {
			other = pthread_mutex_trylock(&mutex);
			foreign_unlock = pthread_mutex_unlock(&mutex);
		}));
		pthread_mutex_unlock(&mutex);
		pthread_mutex_unlock(&mutex);
		int still_held = -1;
		join(spawn([&] { still_held = pthread_mutex_trylock(&mutex); }));
		pthread_mutex_unlock(&mutex);
		int released = -1;
		join(spawn([&] {
			released = pthread_mutex_trylock(&mutex);

			if (released == 0)
			{
				pthread_mutex_unlock(&mutex);
			}
		}));
		CHECK("a recursive mutex locks again in its owner", lock1 == 0 && lock2 == 0 && lock3 == 0, "%d %d %d", lock1, lock2,
		      lock3);
		CHECK("a recursive mutex stays locked until the last unlock",
		      other == EBUSY && still_held == EBUSY && released == 0, "other %d, after 2 of 3 unlocks %d, after 3 %d", other,
		      still_held, released);
		CHECK("unlocking a recursive mutex of another thread fails with EPERM", foreign_unlock == EPERM, "returned %d",
		      foreign_unlock);
		pthread_mutex_destroy(&mutex);

		pthread_mutex_t static_recursive = PTHREAD_RECURSIVE_MUTEX_INITIALIZER_NP;
		const int a = pthread_mutex_lock(&static_recursive);
		const int b = pthread_mutex_lock(&static_recursive);
		pthread_mutex_unlock(&static_recursive);
		pthread_mutex_unlock(&static_recursive);
		CHECK("PTHREAD_RECURSIVE_MUTEX_INITIALIZER_NP", a == 0 && b == 0, "%d %d", a, b);
	}

	{
		pthread_mutexattr_t attr;
		pthread_mutexattr_init(&attr);
		pthread_mutexattr_settype(&attr, PTHREAD_MUTEX_ERRORCHECK);
		pthread_mutex_t mutex;
		pthread_mutex_init(&mutex, &attr);
		pthread_mutexattr_destroy(&attr);
		const int lock = pthread_mutex_lock(&mutex);
		const int relock = pthread_mutex_lock(&mutex);
		const int retry = pthread_mutex_trylock(&mutex);
		const struct timespec soon = deadline_us(CLOCK_REALTIME, 20000);
		const int timed_relock = pthread_mutex_timedlock(&mutex, &soon);
		int foreign_unlock = -1;
		join(spawn([&] { foreign_unlock = pthread_mutex_unlock(&mutex); }));
		const int unlock = pthread_mutex_unlock(&mutex);
		const int unlock_again = pthread_mutex_unlock(&mutex);
		CHECK("an error-checking mutex refuses a relock with EDEADLK", lock == 0 && relock == EDEADLK, "%d %d", lock, relock);
		CHECK("pthread_mutex_trylock() of an owned error-checking mutex returns EBUSY", retry == EBUSY, "returned %d", retry);
		CHECK("pthread_mutex_timedlock() of an owned error-checking mutex returns EDEADLK", timed_relock == EDEADLK,
		      "returned %d", timed_relock);
		CHECK("an error-checking mutex refuses an unlock by another thread with EPERM", foreign_unlock == EPERM,
		      "returned %d", foreign_unlock);
		CHECK("an error-checking mutex refuses an unlock when unlocked with EPERM", unlock == 0 && unlock_again == EPERM,
		      "%d %d", unlock, unlock_again);
		pthread_mutex_destroy(&mutex);
	}

	{
		pthread_mutex_t mutex = PTHREAD_MUTEX_INITIALIZER;
		pthread_mutex_lock(&mutex);
		int result = -1;
		long long elapsed = 0;
		join(spawn([&] {
			const struct timespec until = deadline_us(CLOCK_REALTIME, 50000);
			const long long start = qpc_us();
			result = pthread_mutex_timedlock(&mutex, &until);
			elapsed = qpc_us() - start;

			if (result == 0)
			{
				pthread_mutex_unlock(&mutex);
			}
		}));
		CHECK("pthread_mutex_timedlock() times out with ETIMEDOUT",
		      result == ETIMEDOUT && elapsed >= 49000 && elapsed < 50000 + late_us(), "returned %d after %lld us", result, elapsed);

		result = -1;
		pthread_t thread = spawn([&] {
			const struct timespec until = deadline_us(CLOCK_REALTIME, 2000000);
			const long long start = qpc_us();
			result = pthread_mutex_timedlock(&mutex, &until);
			elapsed = qpc_us() - start;

			if (result == 0)
			{
				pthread_mutex_unlock(&mutex);
			}
		});
		Sleep(30);
		pthread_mutex_unlock(&mutex);
		join(thread);
		CHECK("pthread_mutex_timedlock() gets a mutex released in time", result == 0 && elapsed < 30000 + handoff_late_us(),
		      "returned %d after %lld us", result, elapsed);

		pthread_mutex_lock(&mutex);
		result = -1;
		join(spawn([&] {
			struct timespec bad = deadline_us(CLOCK_REALTIME, 50000);
			bad.tv_nsec = 1000000000L;
			result = pthread_mutex_timedlock(&mutex, &bad);

			if (result == 0)
			{
				pthread_mutex_unlock(&mutex);
			}
		}));
		pthread_mutex_unlock(&mutex);
		CHECK("pthread_mutex_timedlock() with tv_nsec = 1e9 fails with EINVAL", result == EINVAL, "returned %d", result);
	}
}

// ---------------------------------------------------------------- read/write locks

void test_rwlock()
{
	group("read/write locks");

	pthread_rwlock_t lock = PTHREAD_RWLOCK_INITIALIZER;
	const int read1 = pthread_rwlock_rdlock(&lock);
	int read2 = -1;
	int write_try = -1;
	join(spawn([&] {
		read2 = pthread_rwlock_tryrdlock(&lock);
		write_try = pthread_rwlock_trywrlock(&lock);

		if (read2 == 0)
		{
			pthread_rwlock_unlock(&lock);
		}
	}));
	pthread_rwlock_unlock(&lock);
	CHECK("two threads hold a read lock together", read1 == 0 && read2 == 0, "%d %d", read1, read2);
	CHECK("pthread_rwlock_trywrlock() while read-locked returns EBUSY", write_try == EBUSY, "returned %d", write_try);

	const int write = pthread_rwlock_wrlock(&lock);
	int read_try = -1;
	int write_try2 = -1;
	join(spawn([&] {
		read_try = pthread_rwlock_tryrdlock(&lock);
		write_try2 = pthread_rwlock_trywrlock(&lock);
	}));
	pthread_rwlock_unlock(&lock);
	CHECK("pthread_rwlock_tryrdlock() and trywrlock() while write-locked return EBUSY",
	      write == 0 && read_try == EBUSY && write_try2 == EBUSY, "%d %d %d", write, read_try, write_try2);

	int free_write = -1;
	join(spawn([&] {
		free_write = pthread_rwlock_trywrlock(&lock);

		if (free_write == 0)
		{
			pthread_rwlock_unlock(&lock);
		}
	}));
	CHECK("a released read/write lock can be write-locked", free_write == 0, "returned %d", free_write);

	// readers overlap
	std::atomic<int> inside{0};
	std::atomic<int> most_inside{0};
	std::vector<pthread_t> readers;

	for (int i = 0; i < 4; i++) {
		readers.push_back(spawn([&] {
			pthread_rwlock_rdlock(&lock);
			const int now = ++inside;
			int seen = most_inside.load();

			while (now > seen && !most_inside.compare_exchange_weak(seen, now)) {}

			Sleep(loaded ? 300 : 30); // under load, the next reader may start a few quanta later
			inside--;
			pthread_rwlock_unlock(&lock);
		}));
	}

	for (pthread_t thread : readers) {
		join(thread);
	}

	CHECK("readers hold the lock at the same time", most_inside.load() >= 2, "at most %d at once", most_inside.load());

	// writers exclude readers
	long long a = 0;
	long long b = 0;
	std::atomic<bool> stop{false};
	std::atomic<long long> torn{0};
	std::atomic<long long> reads{0};
	std::vector<pthread_t> threads;

	for (int i = 0; i < 4; i++) {
		threads.push_back(spawn([&] {
			while (!stop.load())
			{
				pthread_rwlock_rdlock(&lock);

				if (a != b) {
					torn++;
				}

				reads++;
				pthread_rwlock_unlock(&lock);
			}
		}));
	}

	for (int i = 0; i < 2; i++) {
		threads.push_back(spawn([&] {
			while (!stop.load())
			{
				pthread_rwlock_wrlock(&lock);
				a++;
				YieldProcessor();
				b++;
				pthread_rwlock_unlock(&lock);
			}
		}));
	}

	Sleep(loaded ? 500 : 300);
	stop = true;

	for (pthread_t thread : threads) {
		join(thread);
	}

	CHECK("readers never see a writer's update half done", torn.load() == 0 && a == b && a > 0 && reads.load() > 0,
	      "%lld torn reads, a %lld b %lld, %lld reads", torn.load(), a, b, reads.load());
	pthread_rwlock_destroy(&lock);
}

// ---------------------------------------------------------------- condition variables

/** PX4's semaphore with lockstep (platforms/posix/src/px4/common/px4_sem.cpp): it waits once, relying on exact wakeups. */
struct Px4Semaphore {
	pthread_mutex_t lock;
	pthread_cond_t wait;
	int value;
};

void px4_semaphore_init(Px4Semaphore &semaphore, int value)
{
	pthread_mutex_init(&semaphore.lock, nullptr);
	pthread_condattr_t attr;
	pthread_condattr_init(&attr);
	pthread_condattr_setclock(&attr, CLOCK_MONOTONIC);
	pthread_cond_init(&semaphore.wait, &attr);
	semaphore.value = value;
}

int px4_semaphore_wait(Px4Semaphore &semaphore)
{
	pthread_mutex_lock(&semaphore.lock);
	semaphore.value--;
	int result = 0;

	if (semaphore.value < 0) {
		result = pthread_cond_wait(&semaphore.wait, &semaphore.lock);
	}

	pthread_mutex_unlock(&semaphore.lock);
	return result;
}

void px4_semaphore_post(Px4Semaphore &semaphore)
{
	pthread_mutex_lock(&semaphore.lock);
	semaphore.value++;

	if (semaphore.value <= 0) {
		pthread_cond_signal(&semaphore.wait);
	}

	pthread_mutex_unlock(&semaphore.lock);
}

void test_cond()
{
	group("condition variables");
	const int settle_ms = loaded ? 300 : 100;

	{
		pthread_mutex_t mutex = PTHREAD_MUTEX_INITIALIZER;
		pthread_cond_t cond = PTHREAD_COND_INITIALIZER;
		int registered = 0;
		int woken = 0;
		int errors = 0;
		std::vector<pthread_t> threads;

		for (int i = 0; i < 4; i++) {
			threads.push_back(spawn([&] {
				pthread_mutex_lock(&mutex);
				registered++;

				if (pthread_cond_wait(&cond, &mutex) != 0)
				{
					errors++;
				}

				woken++;
				pthread_mutex_unlock(&mutex);
			}));
		}

		wait_until([&] { return locked_read(&mutex, registered) == 4; }, 5000);
		Sleep(20);
		pthread_mutex_lock(&mutex);
		pthread_cond_signal(&cond);
		pthread_mutex_unlock(&mutex);
		Sleep(settle_ms);
		const int after_one = locked_read(&mutex, woken);
		pthread_mutex_lock(&mutex);
		pthread_cond_signal(&cond);
		pthread_mutex_unlock(&mutex);
		Sleep(settle_ms);
		const int after_two = locked_read(&mutex, woken);
		pthread_mutex_lock(&mutex);
		pthread_cond_broadcast(&cond);
		pthread_mutex_unlock(&mutex);
		wait_until([&] { return locked_read(&mutex, woken) == 4; }, 5000);
		const int after_broadcast = locked_read(&mutex, woken);

		for (pthread_t thread : threads) {
			join(thread);
		}

		CHECK("pthread_cond_signal() wakes exactly one of 4 waiters", after_one == 1 && after_two == 2,
		      "%d woke after one signal, %d after two", after_one, after_two);
		CHECK("pthread_cond_broadcast() wakes every waiter", after_broadcast == 4 && errors == 0, "%d woke, %d errors",
		      after_broadcast, errors);
	}

	{
		// no spurious returns: each return of a single waiter must match one signal
		pthread_mutex_t mutex = PTHREAD_MUTEX_INITIALIZER;
		pthread_cond_t cond = PTHREAD_COND_INITIALIZER;
		const int rounds = loaded ? 300 : 1000;
		int waiting = 0;
		int tokens = 0;
		int spurious = 0;
		pthread_t thread = spawn([&] {
			pthread_mutex_lock(&mutex);

			for (int i = 0; i < rounds; i++)
			{
				waiting = 1;
				pthread_cond_wait(&cond, &mutex);
				waiting = 0;

				if (tokens == 0) {
					spurious++;

				} else {
					tokens--;
				}
			}

			pthread_mutex_unlock(&mutex);
		});

		for (int i = 0; i < rounds; i++) {
			if (!wait_until([&] { return locked_read(&mutex, waiting) == 1; }, 5000)) {
				break;
			}

			pthread_mutex_lock(&mutex);
			tokens++;
			pthread_cond_signal(&cond);
			waiting = 0;
			pthread_mutex_unlock(&mutex);
		}

		join(thread);
		CHECK("pthread_cond_wait() never returns without a signal", spurious == 0, "%d spurious returns in %d waits",
		      spurious, rounds);
	}

	{
		pthread_mutex_t mutex = PTHREAD_MUTEX_INITIALIZER;
		pthread_cond_t cond = PTHREAD_COND_INITIALIZER;
		int registered = 0;
		std::atomic<bool> returned{false};
		int result = -1;
		pthread_t thread = spawn([&] {
			pthread_mutex_lock(&mutex);
			registered = 1;
			result = pthread_cond_wait(&cond, &mutex);
			returned = true;
			pthread_mutex_unlock(&mutex);
		});
		wait_until([&] { return locked_read(&mutex, registered) == 1; }, 5000);
		Sleep(300);
		const bool blocked = !returned.load();
		pthread_mutex_lock(&mutex);
		pthread_cond_signal(&cond);
		pthread_mutex_unlock(&mutex);
		join(thread);
		CHECK("an unsignaled pthread_cond_wait() stays blocked", blocked && result == 0, "returned without a signal");

		pthread_mutex_lock(&mutex);
		pthread_cond_signal(&cond); // nobody waits: no effect
		pthread_mutex_unlock(&mutex);
		pthread_mutex_lock(&mutex);
		const struct timespec until = deadline_us(CLOCK_REALTIME, 50000);
		result = pthread_cond_timedwait(&cond, &mutex, &until);
		pthread_mutex_unlock(&mutex);
		CHECK("a signal without waiters is not kept for a later waiter", result == ETIMEDOUT, "returned %d", result);
	}

	{
		pthread_mutex_t mutex = PTHREAD_MUTEX_INITIALIZER;
		pthread_cond_t cond = PTHREAD_COND_INITIALIZER;
		int registered = 0;
		int woken = 0;
		std::vector<pthread_t> threads;

		for (int i = 0; i < 3; i++) {
			threads.push_back(spawn([&] {
				pthread_mutex_lock(&mutex);
				registered++;
				pthread_cond_wait(&cond, &mutex);
				woken++;
				pthread_mutex_unlock(&mutex);
			}));
		}

		wait_until([&] { return locked_read(&mutex, registered) == 3; }, 5000);
		pthread_mutex_lock(&mutex);
		pthread_cond_broadcast(&cond);
		pthread_mutex_unlock(&mutex);
		int late_result = -1;
		join(spawn([&] {
			pthread_mutex_lock(&mutex);
			const struct timespec until = deadline_us(CLOCK_REALTIME, 150000);
			late_result = pthread_cond_timedwait(&cond, &mutex, &until);
			pthread_mutex_unlock(&mutex);
		}));

		for (pthread_t thread : threads) {
			join(thread);
		}

		CHECK("pthread_cond_broadcast() does not wake a thread that waits after it", late_result == ETIMEDOUT && woken == 3,
		      "later waiter returned %d, %d woken", late_result, woken);
	}

	{
		// A waits; A cannot run (suspended) when a signal for it arrives; C and D wait after that
		// signal and get one more signal. POSIX: the first signal is A's, the second one goes to
		// C or D. A later waiter that takes A's wakeup leaves A blocked: a lost wakeup.
		pthread_mutex_t mutex = PTHREAD_MUTEX_INITIALIZER;
		pthread_cond_t cond = PTHREAD_COND_INITIALIZER;
		int a_registered = 0;
		int a_woken = 0;
		int later_registered = 0;
		int later_woken = 0;
		HANDLE a_handle = nullptr;
		pthread_t a = spawn([&] {
			HANDLE handle = OpenThread(THREAD_SUSPEND_RESUME, FALSE, GetCurrentThreadId());
			pthread_mutex_lock(&mutex);
			a_handle = handle;
			a_registered = 1;
			pthread_cond_wait(&cond, &mutex);
			a_woken = 1;
			pthread_mutex_unlock(&mutex);
		});
		wait_until([&] { return locked_read(&mutex, a_registered) == 1; }, 5000);
		Sleep(50); // A sleeps in pthread_cond_wait() by now
		SuspendThread(a_handle);
		pthread_mutex_lock(&mutex);
		pthread_cond_signal(&cond); // A is the only waiter
		pthread_mutex_unlock(&mutex);
		pthread_t later[2];

		for (pthread_t &thread : later) {
			thread = spawn([&] {
				pthread_mutex_lock(&mutex);
				later_registered++;
				pthread_cond_wait(&cond, &mutex);
				later_woken++;
				pthread_mutex_unlock(&mutex);
			});
		}

		wait_until([&] { return locked_read(&mutex, later_registered) == 2; }, 5000);
		Sleep(50);
		pthread_mutex_lock(&mutex);
		pthread_cond_signal(&cond); // for C or D
		pthread_mutex_unlock(&mutex);
		Sleep(settle_ms);
		const int later_after = locked_read(&mutex, later_woken);
		ResumeThread(a_handle);
		wait_until([&] { return locked_read(&mutex, a_woken) == 1; }, 1000);
		const int a_after = locked_read(&mutex, a_woken);
		pthread_mutex_lock(&mutex);
		pthread_cond_broadcast(&cond);
		pthread_mutex_unlock(&mutex);
		join(a);
		join(later[0]);
		join(later[1]);
		CloseHandle(a_handle);
		CHECK("a waiter cannot take a signal sent before it waited", later_after == 1,
		      "%d of the 2 later waiters woke for the 1 signal sent after they waited", later_after);
		CHECK("a signal sent while one thread waits wakes that thread (no lost wakeup)", a_after == 1,
		      "the first waiter stayed blocked");
	}

	{
		// A timed waiter and an untimed one; one signal lands near the timeout. Exactly one of
		// them must return because of it: never neither (lost) nor both (one signal, two wakeups).
		const int rounds = loaded ? 60 : 200;
		int lost = 0;
		int doubled = 0;

		for (int round = 0; round < rounds; round++) {
			pthread_mutex_t mutex = PTHREAD_MUTEX_INITIALIZER;
			pthread_cond_t cond = PTHREAD_COND_INITIALIZER;
			int registered = 0;
			int timed_result = -1;
			int timed_done = 0;
			int untimed_woken = 0;
			pthread_t untimed = spawn([&] {
				pthread_mutex_lock(&mutex);
				registered++;
				pthread_cond_wait(&cond, &mutex);
				untimed_woken = 1;
				pthread_mutex_unlock(&mutex);
			});
			wait_until([&] { return locked_read(&mutex, registered) == 1; }, 5000);
			pthread_t timed = spawn([&] {
				pthread_mutex_lock(&mutex);
				registered++;
				const struct timespec until = deadline_us(CLOCK_REALTIME, 2000);
				timed_result = pthread_cond_timedwait(&cond, &mutex, &until);
				timed_done = 1;
				pthread_mutex_unlock(&mutex);
			});
			wait_until([&] { return locked_read(&mutex, registered) == 2; }, 5000);
			const long long spin_until = qpc_us() + 1000 + (round % 5) * 400;

			while (qpc_us() < spin_until) {}

			pthread_mutex_lock(&mutex);
			pthread_cond_signal(&cond);
			pthread_mutex_unlock(&mutex);
			wait_until([&] { return locked_read(&mutex, timed_done) == 1; }, 5000);

			if (timed_result == 0) {
				Sleep(loaded ? 30 : 10);

				if (locked_read(&mutex, untimed_woken) == 1) {
					doubled++;
				}

			} else if (!wait_until([&] { return locked_read(&mutex, untimed_woken) == 1; }, 1000)) {
				lost++;
			}

			pthread_mutex_lock(&mutex);
			pthread_cond_broadcast(&cond);
			pthread_mutex_unlock(&mutex);
			join(timed);
			join(untimed);
		}

		CHECK("a signal racing a timeout wakes exactly one waiter", lost == 0 && doubled == 0,
		      "%d lost and %d doubled wakeups in %d rounds", lost, doubled, rounds);
	}

	for (int monotonic = 0; monotonic < 2; monotonic++) {
		const clockid_t clock = monotonic ? CLOCK_MONOTONIC : CLOCK_REALTIME;
		pthread_mutex_t mutex = PTHREAD_MUTEX_INITIALIZER;
		pthread_cond_t cond;
		pthread_condattr_t attr;
		pthread_condattr_init(&attr);

		if (monotonic) {
			pthread_condattr_setclock(&attr, CLOCK_MONOTONIC);
		}

		pthread_cond_init(&cond, &attr);
		pthread_condattr_destroy(&attr);

		pthread_mutex_lock(&mutex);
		const struct timespec until = deadline_us(clock, 50000);
		long long start = qpc_us();
		int result = pthread_cond_timedwait(&cond, &mutex, &until);
		long long elapsed = qpc_us() - start;
		pthread_mutex_unlock(&mutex);
		char name[160];
		snprintf(name, sizeof(name), "pthread_cond_timedwait() on %s times out at the deadline",
			 monotonic ? "CLOCK_MONOTONIC" : "CLOCK_REALTIME");
		CHECK(name, result == ETIMEDOUT && elapsed >= 49500 && elapsed < 50000 + late_us(), "returned %d after %lld us", result,
		      elapsed);

		int flag = 0;
		pthread_t thread = spawn([&] {
			Sleep(30);
			pthread_mutex_lock(&mutex);
			flag = 1;
			pthread_cond_signal(&cond);
			pthread_mutex_unlock(&mutex);
		});
		pthread_mutex_lock(&mutex);
		const struct timespec later = deadline_us(clock, 2000000);
		start = qpc_us();
		result = 0;

		while (flag == 0 && result == 0) {
			result = pthread_cond_timedwait(&cond, &mutex, &later);
		}

		elapsed = qpc_us() - start;
		pthread_mutex_unlock(&mutex);
		join(thread);
		snprintf(name, sizeof(name), "pthread_cond_timedwait() on %s returns on a signal",
			 monotonic ? "CLOCK_MONOTONIC" : "CLOCK_REALTIME");
		CHECK(name, result == 0 && flag == 1 && elapsed < 30000 + handoff_late_us(), "returned %d after %lld us", result, elapsed);
		pthread_cond_destroy(&cond);
	}

	{
		pthread_mutexattr_t attr;
		pthread_mutexattr_init(&attr);
		pthread_mutexattr_settype(&attr, PTHREAD_MUTEX_ERRORCHECK);
		pthread_mutex_t mutex;
		pthread_mutex_init(&mutex, &attr);
		pthread_cond_t cond = PTHREAD_COND_INITIALIZER;

		pthread_mutex_lock(&mutex);
		const struct timespec past = deadline_us(CLOCK_REALTIME, -1000000);
		const long long start = qpc_us();
		const int result = pthread_cond_timedwait(&cond, &mutex, &past);
		const long long elapsed = qpc_us() - start;
		const int unlock = pthread_mutex_unlock(&mutex);
		CHECK("pthread_cond_timedwait() past its deadline returns ETIMEDOUT at once, holding the mutex",
		      result == ETIMEDOUT && elapsed < 5000 + late_us() && unlock == 0, "returned %d after %lld us, unlock %d", result,
		      elapsed, unlock);

		pthread_mutex_lock(&mutex);
		struct timespec bad = deadline_us(CLOCK_REALTIME, 50000);
		bad.tv_nsec = 1000000000L;
		const int invalid = pthread_cond_timedwait(&cond, &mutex, &bad);
		const int unlock2 = pthread_mutex_unlock(&mutex);
		CHECK("pthread_cond_timedwait() with tv_nsec = 1e9 returns EINVAL, holding the mutex", invalid == EINVAL && unlock2 == 0,
		      "returned %d, unlock %d", invalid, unlock2);

		pthread_condattr_t cond_attr;
		pthread_condattr_init(&cond_attr);
		const int cpu_clock = pthread_condattr_setclock(&cond_attr, CLOCK_THREAD_CPUTIME_ID);
		CHECK("pthread_condattr_setclock(CLOCK_THREAD_CPUTIME_ID) returns EINVAL", cpu_clock == EINVAL, "returned %d",
		      cpu_clock);
		pthread_mutex_destroy(&mutex);
	}

	{
		// PX4's semaphore pattern under contention: every post must wake exactly one waiter
		Px4Semaphore semaphore;
		px4_semaphore_init(semaphore, 0);
		const int per_thread = loaded ? 4000 : 25000;
		std::atomic<int> errors{0};
		std::atomic<int> consumed{0};
		std::vector<pthread_t> threads;

		for (int i = 0; i < 4; i++) {
			threads.push_back(spawn([&] {
				for (int k = 0; k < per_thread; k++)
				{
					if (px4_semaphore_wait(semaphore) != 0) {
						errors++;
					}

					consumed++;
				}
			}));
		}

		for (int i = 0; i < 4; i++) {
			threads.push_back(spawn([ &, i] {
				for (int k = 0; k < per_thread; k++)
				{
					px4_semaphore_post(semaphore);

					if ((k + i) % 64 == 0) {
						sched_yield();
					}
				}
			}));
		}

		const long long start = qpc_us();

		for (pthread_t thread : threads) {
			join(thread);
		}

		const long long elapsed = qpc_us() - start;
		CHECK("PX4's semaphore pattern: 4 producers, 4 consumers, no lost or extra wakeup",
		      consumed.load() == 4 * per_thread && semaphore.value == 0 && errors.load() == 0,
		      "consumed %d of %d, value %d, %d errors", consumed.load(), 4 * per_thread, semaphore.value, errors.load());
		INFO("%d semaphore handoffs in %lld ms", 4 * per_thread, elapsed / 1000);
	}

	{
		pthread_mutex_t mutex = PTHREAD_MUTEX_INITIALIZER;
		pthread_cond_t cond = PTHREAD_COND_INITIALIZER;
		int turn = 0;
		const int rounds = loaded ? 2000 : 20000;
		pthread_t thread = spawn([&] {
			for (int i = 0; i < rounds; i++)
			{
				pthread_mutex_lock(&mutex);

				while (turn != 1) {
					pthread_cond_wait(&cond, &mutex);
				}

				turn = 0;
				pthread_cond_signal(&cond);
				pthread_mutex_unlock(&mutex);
			}
		});
		const long long start = qpc_us();

		for (int i = 0; i < rounds; i++) {
			pthread_mutex_lock(&mutex);
			turn = 1;
			pthread_cond_signal(&cond);

			while (turn != 0) {
				pthread_cond_wait(&cond, &mutex);
			}

			pthread_mutex_unlock(&mutex);
		}

		join(thread);
		const long long elapsed = qpc_us() - start;
		CHECK("ping-pong between two threads on one condition variable", true, "never");
		INFO("%d round trips, %lld us each", rounds, elapsed / rounds);
	}
}

// ---------------------------------------------------------------- semaphores

void test_semaphores()
{
	group("semaphores");

	sem_t sem;
	CHECK("sem_init()", sem_init(&sem, 0, 0) == 0, "errno %d", errno);
	errno = 0;
	int result = sem_trywait(&sem);
	CHECK("sem_trywait() at 0 fails with EAGAIN", result == -1 && errno == EAGAIN, "result %d, errno %d", result, errno);
	sem_post(&sem);
	int value = -1;
	sem_getvalue(&sem, &value);
	CHECK("sem_post() and sem_getvalue()", value == 1, "value %d", value);
	CHECK("sem_trywait() at 1", sem_trywait(&sem) == 0, "errno %d", errno);

	struct timespec until = deadline_us(CLOCK_REALTIME, 50000);
	long long start = qpc_us();
	errno = 0;
	result = sem_timedwait(&sem, &until);
	long long elapsed = qpc_us() - start;
	CHECK("sem_timedwait() times out with ETIMEDOUT",
	      result == -1 && errno == ETIMEDOUT && elapsed >= 49500 && elapsed < 50000 + late_us(),
	      "result %d, errno %d, after %lld us", result, errno, elapsed);

	pthread_t thread = spawn([&sem] {
		Sleep(30);
		sem_post(&sem);
	});
	until = deadline_us(CLOCK_REALTIME, 2000000);
	start = qpc_us();
	result = sem_timedwait(&sem, &until);
	elapsed = qpc_us() - start;
	join(thread);
	CHECK("sem_timedwait() returns on a post", result == 0 && elapsed < 30000 + handoff_late_us(), "result %d after %lld us", result,
	      elapsed);

	struct timespec bad = deadline_us(CLOCK_REALTIME, 50000);
	bad.tv_nsec = 1000000000L;
	errno = 0;
	result = sem_timedwait(&sem, &bad);
	CHECK("sem_timedwait() with tv_nsec = 1e9 fails with EINVAL", result == -1 && errno == EINVAL, "result %d, errno %d",
	      result, errno);

	const int per_thread = loaded ? 5000 : 20000;
	std::vector<pthread_t> threads;
	std::atomic<int> taken{0};

	for (int i = 0; i < 3; i++) {
		threads.push_back(spawn([&] {
			for (int k = 0; k < per_thread; k++)
			{
				if (sem_wait(&sem) == 0) {
					taken++;
				}
			}
		}));
	}

	for (int i = 0; i < 3; i++) {
		threads.push_back(spawn([&] {
			for (int k = 0; k < per_thread; k++)
			{
				sem_post(&sem);
			}
		}));
	}

	for (pthread_t t : threads) {
		join(t);
	}

	sem_getvalue(&sem, &value);
	CHECK("sem_wait()/sem_post() from 6 threads balance", taken.load() == 3 * per_thread && value == 0, "taken %d, value %d",
	      taken.load(), value);
	sem_destroy(&sem);

	errno = 0;
	result = sem_init(&sem, 1, 0);
	CHECK("a process-shared sem_init() fails", result == -1 && errno != 0, "result %d, errno %d", result, errno);
}

// ---------------------------------------------------------------- threads, keys, once

std::atomic<int> once_calls{0};
std::atomic<bool> once_done{false};
std::atomic<int> key_destructor_calls{0};
std::atomic<void *> key_destructor_value{nullptr};
std::atomic<int> rearm_calls{0};
pthread_key_t rearm_key;

void once_routine()
{
	Sleep(20);
	once_calls++;
	once_done = true;
}

void key_destructor(void *value)
{
	key_destructor_calls++;
	key_destructor_value = value;
}

void rearm_destructor(void *value)
{
	if (++rearm_calls == 1) {
		pthread_setspecific(rearm_key, value);
	}
}

void *return_seven(void *)
{
	return reinterpret_cast<void *>(static_cast<uintptr_t>(7));
}

void *exit_42(void *)
{
	pthread_exit(reinterpret_cast<void *>(static_cast<uintptr_t>(42)));
}

void test_threads()
{
	group("threads, keys, once");

	{
		once_calls = 0;
		once_done = false;
		pthread_once_t once = PTHREAD_ONCE_INIT;
		std::atomic<bool> go{false};
		std::atomic<int> saw_done{0};
		std::vector<pthread_t> threads;

		for (int i = 0; i < 16; i++) {
			threads.push_back(spawn([&] {
				while (!go.load())
				{
					YieldProcessor();
				}

				pthread_once(&once, once_routine);

				if (once_done.load())
				{
					saw_done++;
				}
			}));
		}

		go = true;

		for (pthread_t thread : threads) {
			join(thread);
		}

		CHECK("pthread_once() from 16 threads runs the routine once, and all wait for it",
		      once_calls.load() == 1 && saw_done.load() == 16, "%d calls, %d of 16 saw it done", once_calls.load(),
		      saw_done.load());
	}

	{
		pthread_t thread;
		void *value = nullptr;
		pthread_create(&thread, nullptr, return_seven, nullptr);
		pthread_join(thread, &value);
		CHECK("pthread_join() returns the start routine's result", value == reinterpret_cast<void *>(7), "%p", value);
		pthread_create(&thread, nullptr, exit_42, nullptr);
		pthread_join(thread, &value);
		CHECK("pthread_join() returns the value of pthread_exit()", value == reinterpret_cast<void *>(42), "%p", value);
		CHECK("pthread_join() of the calling thread fails with EDEADLK", pthread_join(pthread_self(), nullptr) == EDEADLK,
		      "did not");
	}

	{
		key_destructor_calls = 0;
		key_destructor_value = nullptr;
		pthread_key_t key;
		const int created = pthread_key_create(&key, key_destructor);
		int main_value = 1;
		int thread_value = 2;
		const bool starts_null = pthread_getspecific(key) == nullptr;
		pthread_setspecific(key, &main_value);
		void *seen = &main_value;
		join(spawn([&] {
			seen = pthread_getspecific(key);
			pthread_setspecific(key, &thread_value);
		}));
		CHECK("pthread_key_create(): a new key reads NULL", created == 0 && starts_null, "create %d", created);
		CHECK("thread-specific values are per thread", seen == nullptr && pthread_getspecific(key) == &main_value,
		      "the thread saw %p", seen);
		CHECK("the key destructor runs at thread exit with the thread's value",
		      key_destructor_calls.load() == 1 && key_destructor_value.load() == &thread_value, "%d calls, value %p",
		      key_destructor_calls.load(), key_destructor_value.load());
		join(spawn([&] {
			pthread_setspecific(key, &thread_value);
			pthread_setspecific(key, nullptr);
		}));
		CHECK("no key destructor for a NULL value", key_destructor_calls.load() == 1, "%d calls",
		      key_destructor_calls.load());

		std::atomic<bool> holding{false};
		std::atomic<bool> release{false};
		pthread_t holder = spawn([&] {
			pthread_setspecific(key, &thread_value);
			holding = true;

			while (!release.load())
			{
				Sleep(1);
			}
		});
		wait_until([&holding] { return holding.load(); }, 5000);
		const int deleted = pthread_key_delete(key);
		const int at_delete = key_destructor_calls.load() - 1;
		release = true;
		join(holder);
		const int after_exit = key_destructor_calls.load() - 1 - at_delete;
		CHECK("pthread_key_delete() calls no destructor, then or at thread exit", deleted == 0 && at_delete == 0
		      && after_exit == 0, "delete %d, %d calls at delete, %d at thread exit", deleted, at_delete, after_exit);

		rearm_calls = 0;
		pthread_key_create(&rearm_key, rearm_destructor);
		join(spawn([&] { pthread_setspecific(rearm_key, &thread_value); }));
		CHECK("a value set again by its destructor gets another destructor call", rearm_calls.load() == 2, "%d calls",
		      rearm_calls.load());
		pthread_key_delete(rearm_key);

		pthread_key_t first;
		pthread_key_t second = 0;
		pthread_key_create(&first, nullptr);
		std::atomic<int> step{0};
		void *second_seen = &main_value;
		pthread_t thread = spawn([&] {
			pthread_setspecific(first, &thread_value);
			step = 1;

			while (step.load() != 2)
			{
				Sleep(1);
			}

			second_seen = pthread_getspecific(second);
		});
		wait_until([&step] { return step.load() == 1; }, 5000);
		pthread_key_delete(first);
		pthread_key_create(&second, nullptr);
		step = 2;
		join(thread);
		CHECK("a key created after pthread_key_delete() reads NULL in every thread", second_seen == nullptr,
		      "read %p (key %lu after %lu)", second_seen, second, first);
		pthread_key_delete(second);
	}

	{
		DWORD before = 0;
		GetProcessHandleCount(GetCurrentProcess(), &before);
		pthread_attr_t attr;
		pthread_attr_init(&attr);
		pthread_attr_setdetachstate(&attr, PTHREAD_CREATE_DETACHED);
		std::atomic<int> ran{0};
		const int count = loaded ? 100 : 300;

		for (int i = 0; i < count; i++) {
			spawn([&ran] { ran++; }, &attr);
		}

		wait_until([&] { return ran.load() == count; }, 20000);
		Sleep(100);
		join(spawn([] {})); // pthread_create() frees the records of finished detached threads
		DWORD after = 0;
		GetProcessHandleCount(GetCurrentProcess(), &after);
		CHECK("finished detached threads leave no handles behind", ran.load() == count && after < before + 30,
		      "%d threads ran, handles %lu -> %lu", ran.load(), before, after);

		pthread_t detached = spawn([] { Sleep(100); }, &attr);
		const int join_detached = pthread_join(detached, nullptr);
		CHECK("pthread_join() of a detached thread fails with EINVAL", join_detached == EINVAL, "returned %d", join_detached);
		pthread_attr_destroy(&attr);

		GetProcessHandleCount(GetCurrentProcess(), &before);

		for (int i = 0; i < 100; i++) {
			std::thread([] { (void)pthread_self(); usleep(100); }).join();
		}

		join(spawn([] {}));
		GetProcessHandleCount(GetCurrentProcess(), &after);
		CHECK("threads pthread_create() did not start leave no handles behind", after < before + 30, "handles %lu -> %lu",
		      before, after);
	}

	{
		char name[64] = "";
		pthread_setname_np(pthread_self(), "px4_test_main");
		pthread_getname_np(pthread_self(), name, sizeof(name));
		CHECK("pthread_setname_np() and pthread_getname_np()", strcmp(name, "px4_test_main") == 0, "got '%s'", name);

		pthread_t self_in_thread = 0;
		pthread_t created = spawn([&self_in_thread] { self_in_thread = pthread_self(); });
		const pthread_t created_copy = created;
		join(created);
		CHECK("pthread_self() in a thread equals pthread_create()'s handle", pthread_equal(self_in_thread, created_copy) != 0,
		      "differ");
	}

	{
		pthread_attr_t attr;
		pthread_attr_init(&attr);
		size_t stack = 0;
		pthread_attr_getstacksize(&attr, &stack);
		const int too_small = pthread_attr_setstacksize(&attr, PTHREAD_STACK_MIN - 1);
		const int set = pthread_attr_setstacksize(&attr, 256 * 1024);
		size_t stack_after = 0;
		pthread_attr_getstacksize(&attr, &stack_after);
		CHECK("pthread_attr_setstacksize()", stack > 0 && too_small == EINVAL && set == 0 && stack_after == 256 * 1024,
		      "default %zu, too small %d, set %d, now %zu", stack, too_small, set, stack_after);
		bool deep_ok = false;
		join(spawn([&deep_ok] {
			volatile char block[200 * 1024];

			for (size_t i = 0; i < sizeof(block); i += 4096)
			{
				block[i] = 1;
			}

			deep_ok = block[0] == 1;
		}, &attr));
		CHECK("a thread uses 200 KiB of its 256 KiB stack", deep_ok, "failed");

		struct sched_param param {};
		param.sched_priority = 50;
		pthread_attr_setinheritsched(&attr, PTHREAD_EXPLICIT_SCHED);
		pthread_attr_setschedpolicy(&attr, SCHED_FIFO);
		pthread_attr_setschedparam(&attr, &param);
		int policy = -1;
		struct sched_param seen {};
		join(spawn([&] { pthread_getschedparam(pthread_self(), &policy, &seen); }, &attr));
		CHECK("a thread started with SCHED_FIFO priority 50 reports it", policy == SCHED_FIFO && seen.sched_priority == 50,
		      "policy %d priority %d", policy, seen.sched_priority);
		CHECK("sched_get_priority_min/max(SCHED_FIFO)", sched_get_priority_min(SCHED_FIFO) == 1
		      && sched_get_priority_max(SCHED_FIFO) == 99, "%d..%d", sched_get_priority_min(SCHED_FIFO),
		      sched_get_priority_max(SCHED_FIFO));

		// what the priorities map to
		static const struct {
			int policy;
			int priority;
			int windows;
		} mapping[] = {
			{SCHED_FIFO, 99, THREAD_PRIORITY_ABOVE_NORMAL},
			{SCHED_FIFO, 75, THREAD_PRIORITY_ABOVE_NORMAL},
			{SCHED_FIFO, 50, THREAD_PRIORITY_NORMAL},
			{SCHED_FIFO, 10, THREAD_PRIORITY_BELOW_NORMAL},
			{SCHED_OTHER, 0, THREAD_PRIORITY_NORMAL},
		};

		for (const auto &m : mapping) {
			param.sched_priority = m.priority;
			pthread_attr_setschedpolicy(&attr, m.policy);
			pthread_attr_setschedparam(&attr, &param);
			int windows_priority = -100;
			join(spawn([&windows_priority] { windows_priority = GetThreadPriority(GetCurrentThread()); }, &attr));
			char name[128];
			snprintf(name, sizeof(name), "a thread started with %s priority %d runs at Windows priority %d",
				 m.policy == SCHED_FIFO ? "SCHED_FIFO" : "SCHED_OTHER", m.priority, m.windows);
			CHECK(name, windows_priority == m.windows, "runs at %d", windows_priority);
		}

		int changed = -100;
		int reported = -1;
		join(spawn([&changed, &reported] {
			struct sched_param high {};
			high.sched_priority = 90;
			pthread_setschedparam(pthread_self(), SCHED_FIFO, &high);
			changed = GetThreadPriority(GetCurrentThread());
			int changed_policy = -1;
			struct sched_param now {};
			pthread_getschedparam(pthread_self(), &changed_policy, &now);
			reported = changed_policy == SCHED_FIFO ? now.sched_priority : -1;
		}, &attr));
		CHECK("pthread_setschedparam() changes the Windows priority", changed == THREAD_PRIORITY_ABOVE_NORMAL
		      && reported == 90, "runs at %d, reports %d", changed, reported);
		pthread_attr_destroy(&attr);
	}
}

// ---------------------------------------------------------------- pipes

void test_pipes()
{
	group("pipes and poll");

	int fds[2] = {-1, -1};
	CHECK("pipe()", pipe(fds) == 0, "errno %d", errno);
	const int written = write(fds[1], "hello", 5);
	int available = -1;
	const int fionread = ioctl(fds[0], FIONREAD, &available);
	CHECK("FIONREAD of a pipe", written == 5 && fionread == 0 && available == 5, "write %d, ioctl %d, available %d", written,
	      fionread, available);

	struct pollfd entry {};
	entry.fd = static_cast<SOCKET>(fds[0]);
	entry.events = POLLIN;
	int ready = poll(&entry, 1, 1000);
	CHECK("poll() sees data in a pipe", ready == 1 && (entry.revents & POLLIN), "poll %d, revents 0x%x", ready, entry.revents);
	char buffer[64] = {};
	const int count = read(fds[0], buffer, sizeof(buffer));
	CHECK("read() from a pipe", count == 5 && memcmp(buffer, "hello", 5) == 0, "read %d", count);

	long long start = qpc_us();
	ready = poll(&entry, 1, 50);
	long long elapsed = qpc_us() - start;
	CHECK("poll() of an empty pipe times out", ready == 0 && entry.revents == 0 && elapsed >= 49000
	      && elapsed < 50000 + late_us(), "poll %d, revents 0x%x, after %lld us", ready, entry.revents, elapsed);

	pthread_t writer = spawn([&fds] {
		Sleep(30);
		write(fds[1], "x", 1);
	});
	start = qpc_us();
	ready = poll(&entry, 1, 5000);
	elapsed = qpc_us() - start;
	join(writer);
	CHECK("a blocked poll() wakes when a pipe gets data", ready == 1 && elapsed < 30000 + handoff_late_us(), "poll %d after %lld us",
	      ready, elapsed);
	read(fds[0], buffer, sizeof(buffer));

	const int flags = fcntl(fds[0], F_GETFL);
	const int set_nonblock = fcntl(fds[0], F_SETFL, flags | O_NONBLOCK);
	const int flags_after = fcntl(fds[0], F_GETFL);
	CHECK("fcntl(F_SETFL, O_NONBLOCK) on a pipe, and F_GETFL reports it",
	      set_nonblock == 0 && (flags_after & O_NONBLOCK) != 0, "set %d, flags 0x%x", set_nonblock, flags_after);
	errno = 0;
	const int empty_read = read(fds[0], buffer, sizeof(buffer));
	const int empty_errno = errno;
	KNOWN("read() of an empty non-blocking pipe fails with EAGAIN", empty_read == -1 && empty_errno == EAGAIN,
	      "read %d, errno %d: the C runtime's read() reports ERROR_NO_DATA as EINVAL", empty_read, empty_errno);
	fcntl(fds[0], F_SETFL, flags & ~O_NONBLOCK);

	writer = spawn([&fds] {
		Sleep(30);
		write(fds[1], "later", 5);
	});
	start = qpc_us();
	const int blocking_read = read(fds[0], buffer, sizeof(buffer));
	elapsed = qpc_us() - start;
	join(writer);
	CHECK("after clearing O_NONBLOCK, read() blocks until data arrives", blocking_read == 5 && elapsed >= 20000,
	      "read %d after %lld us", blocking_read, elapsed);

	// 1 MiB through the pipe
	constexpr size_t total = 1 << 20;
	writer = spawn([&fds] {
		std::vector<unsigned char> data(65536);
		size_t sent = 0;

		while (sent < total)
		{
			for (size_t i = 0; i < data.size(); i++) {
				data[i] = static_cast<unsigned char>((sent + i) * 7);
			}

			const int n = write(fds[1], data.data(), static_cast<unsigned>(data.size()));

			if (n <= 0) {
				break;
			}

			sent += static_cast<size_t>(n);
		}
	});
	size_t received = 0;
	bool intact = true;

	while (received < total) {
		unsigned char chunk[8192];
		const int n = read(fds[0], chunk, sizeof(chunk));

		if (n <= 0) {
			break;
		}

		for (int i = 0; i < n; i++) {
			if (chunk[i] != static_cast<unsigned char>((received + static_cast<size_t>(i)) * 7)) {
				intact = false;
			}
		}

		received += static_cast<size_t>(n);
	}

	join(writer);
	CHECK("1 MiB passes through a pipe intact", received == total && intact, "received %zu, intact %d", received, intact);

	const int printed = dprintf(fds[1], "n=%d", 42);
	const int printed_read = read(fds[0], buffer, sizeof(buffer));
	CHECK("dprintf() to a pipe", printed == 4 && printed_read == 4 && memcmp(buffer, "n=42", 4) == 0, "dprintf %d, read %d",
	      printed, printed_read);

	close(fds[1]);
	entry.revents = 0;
	ready = poll(&entry, 1, 1000);
	CHECK("poll() reports POLLHUP when the write end is closed", ready == 1 && (entry.revents & POLLHUP),
	      "poll %d, revents 0x%x", ready, entry.revents);
	const int eof = read(fds[0], buffer, sizeof(buffer));
	CHECK("read() returns 0 at the end of a pipe", eof == 0, "read %d errno %d", eof, errno);
	close(fds[0]);

	int broken[2];
	pipe(broken);
	close(broken[0]);
	errno = 0;
	const int broken_write = write(broken[1], "x", 1);
	KNOWN("write() to a pipe without a reader fails with EPIPE", broken_write == -1 && errno == EPIPE,
	      "write %d, errno %d: write() is the C runtime's, which maps ERROR_NO_DATA to EINVAL", broken_write, errno);
	close(broken[1]);

	// a regular file always polls readable, also at its end
	const std::string file = path_in_work("poll_file");
	write_file(file, "");
	const int file_fd = open(file.c_str(), O_RDONLY);
	struct pollfd file_entry {};
	file_entry.fd = static_cast<SOCKET>(file_fd);
	file_entry.events = POLLIN;
	start = qpc_us();
	ready = poll(&file_entry, 1, 200);
	elapsed = qpc_us() - start;
	close(file_fd);
	CHECK("poll() reports a regular file at its end readable", ready == 1 && (file_entry.revents & POLLIN) && elapsed < 50000,
	      "poll %d, revents 0x%x, after %lld us", ready, file_entry.revents, elapsed);

	struct pollfd invalid {};
	invalid.fd = static_cast<SOCKET>(4000);
	invalid.events = POLLIN;
	ready = poll(&invalid, 1, 0);
	CHECK("poll() of a closed descriptor reports POLLNVAL", ready == 1 && (invalid.revents & POLLNVAL), "poll %d, revents 0x%x",
	      ready, invalid.revents);
}

// ---------------------------------------------------------------- sockets

int udp_socket(struct sockaddr_in *address)
{
	const int fd = static_cast<int>(socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP));
	struct sockaddr_in local {};
	local.sin_family = AF_INET;
	local.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
	local.sin_port = 0;
	bind(fd, reinterpret_cast<struct sockaddr *>(&local), sizeof(local));
	socklen_t length = sizeof(*address);
	getsockname(fd, reinterpret_cast<struct sockaddr *>(address), &length);
	return fd;
}

void test_sockets()
{
	group("sockets and poll");

	struct sockaddr_in a_address {};
	struct sockaddr_in b_address {};
	const int a = udp_socket(&a_address);
	const int b = udp_socket(&b_address);
	CHECK("two UDP sockets on 127.0.0.1", a >= 0 && b >= 0 && a_address.sin_port != 0 && b_address.sin_port != 0,
	      "a %d b %d", a, b);

	const int one = 1;
	CHECK("setsockopt(SO_REUSEADDR) with an int value", setsockopt(a, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one)) == 0,
	      "errno %d", errno);
	int type = 0;
	socklen_t type_length = sizeof(type);
	CHECK("getsockopt(SO_TYPE) into an int", getsockopt(a, SOL_SOCKET, SO_TYPE, &type, &type_length) == 0
	      && type == SOCK_DGRAM, "type %d", type);

	const uint8_t payload[] = {1, 2, 3, 4, 5, 6, 7, 8, 9, 10};
	const ssize_t sent = sendto(b, payload, sizeof(payload), 0, reinterpret_cast<const struct sockaddr *>(&a_address),
				    sizeof(a_address));
	uint8_t received[64] = {};
	struct sockaddr_in from {};
	socklen_t from_length = sizeof(from);
	const ssize_t got = recvfrom(a, received, sizeof(received), 0, reinterpret_cast<struct sockaddr *>(&from), &from_length);
	CHECK("sendto()/recvfrom() of a uint8_t buffer over loopback",
	      sent == 10 && got == 10 && memcmp(payload, received, 10) == 0 && from.sin_port == b_address.sin_port,
	      "sent %lld, got %lld", static_cast<long long>(sent), static_cast<long long>(got));

	const char text[] = "char data";
	const void *untyped = text;
	sendto(b, untyped, sizeof(text), 0, reinterpret_cast<const struct sockaddr *>(&a_address), sizeof(a_address));
	char text_in[64] = {};
	const ssize_t text_got = recvfrom(a, text_in, sizeof(text_in), 0, nullptr, nullptr);
	CHECK("sendto() of a void buffer, recvfrom() into a char buffer", text_got == static_cast<ssize_t>(sizeof(text))
	      && strcmp(text_in, text) == 0, "got %lld", static_cast<long long>(text_got));

	// receive timeouts
	struct timeval timeout {0, 50000};
	CHECK("setsockopt(SO_RCVTIMEO) with a struct timeval", setsockopt(a, SOL_SOCKET, SO_RCVTIMEO, &timeout,
			sizeof(timeout)) == 0, "errno %d", errno);
	long long start = qpc_us();
	ssize_t timed = recvfrom(a, received, sizeof(received), 0, nullptr, nullptr);
	long long elapsed = qpc_us() - start;
	const int wsa_error = WSAGetLastError();
	const int timeout_errno = px4_windows_socket_errno();
	CHECK("recvfrom() times out after SO_RCVTIMEO (50 ms)",
	      timed == -1 && wsa_error == WSAETIMEDOUT && elapsed >= 45000 && elapsed < 50000 + late_us(),
	      "returned %lld, WSA error %d, after %lld us", static_cast<long long>(timed), wsa_error, elapsed);
	INFO("SO_RCVTIMEO of 50 ms: recvfrom() returned after %lld us", elapsed);
	KNOWN("a receive timeout reports EAGAIN", timeout_errno == EAGAIN,
	      "px4_windows_socket_errno() gives %d (ETIMEDOUT %d): Winsock reports WSAETIMEDOUT", timeout_errno, ETIMEDOUT);

	const struct timeval short_timeout {0, 500};
	setsockopt(a, SOL_SOCKET, SO_RCVTIMEO, &short_timeout, sizeof(short_timeout));
	std::atomic<bool> returned{false};
	pthread_t receiver = spawn([&] {
		uint8_t sink[16];
		recvfrom(a, sink, sizeof(sink), 0, nullptr, nullptr);
		returned = true;
	});
	const bool short_ok = wait_until([&returned] { return returned.load(); }, 2000);

	if (!short_ok) {
		sendto(b, payload, 1, 0, reinterpret_cast<const struct sockaddr *>(&a_address), sizeof(a_address));
	}

	join(receiver);
	CHECK("SO_RCVTIMEO below 1 ms still times out (it is not 'no timeout')", short_ok, "recvfrom() blocked for 2 s");
	const struct timeval no_timeout {0, 0};
	setsockopt(a, SOL_SOCKET, SO_RCVTIMEO, &no_timeout, sizeof(no_timeout));
	const struct timeval send_timeout {0, 10000};
	CHECK("setsockopt(SO_SNDTIMEO) with a struct timeval", setsockopt(b, SOL_SOCKET, SO_SNDTIMEO, &send_timeout,
			sizeof(send_timeout)) == 0, "errno %d", errno);

	// FIONREAD and non-blocking sockets
	sendto(b, payload, 10, 0, reinterpret_cast<const struct sockaddr *>(&a_address), sizeof(a_address));
	sendto(b, payload, 4, 0, reinterpret_cast<const struct sockaddr *>(&a_address), sizeof(a_address));
	Sleep(20);
	int pending = -1;
	const int fionread = ioctl(a, FIONREAD, &pending);
	CHECK("FIONREAD of a socket with data", fionread == 0 && pending >= 10, "ioctl %d, pending %d", fionread, pending);
	KNOWN("FIONREAD of a UDP socket gives the size of the next datagram", pending == 10,
	      "%d: Winsock counts every queued byte", pending);
	recvfrom(a, received, sizeof(received), 0, nullptr, nullptr);
	recvfrom(a, received, sizeof(received), 0, nullptr, nullptr);

	int on = 1;
	CHECK("ioctl(FIONBIO) on a socket", ioctl(a, FIONBIO, &on) == 0, "errno %d", errno);
	const ssize_t would_block = recvfrom(a, received, sizeof(received), 0, nullptr, nullptr);
	const int block_wsa = WSAGetLastError();
	const int block_errno = px4_windows_socket_errno();
	CHECK("recvfrom() of an empty non-blocking socket fails with EAGAIN",
	      would_block == -1 && block_wsa == WSAEWOULDBLOCK && block_errno == EAGAIN, "returned %lld, WSA %d, errno %d",
	      static_cast<long long>(would_block), block_wsa, block_errno);
	on = 0;
	ioctl(a, FIONBIO, &on);

	CHECK("fcntl(F_SETFL, O_NONBLOCK) on a socket", fcntl(a, F_SETFL, fcntl(a, F_GETFL) | O_NONBLOCK) == 0, "errno %d",
	      errno);
	const ssize_t would_block2 = recv(a, received, sizeof(received), 0);
	const int block_wsa2 = WSAGetLastError();
	fcntl(a, F_SETFL, 0);
	CHECK("recv() of an empty O_NONBLOCK socket does not block", would_block2 == -1 && block_wsa2 == WSAEWOULDBLOCK,
	      "returned %lld, WSA %d", static_cast<long long>(would_block2), block_wsa2);

	// poll() of sockets only
	struct pollfd entries[2] {};
	entries[0].fd = static_cast<SOCKET>(a);
	entries[0].events = POLLIN | POLLPRI;
	entries[1].fd = static_cast<SOCKET>(-1);
	entries[1].events = POLLIN;
	start = qpc_us();
	int ready = poll(entries, 2, 50);
	elapsed = qpc_us() - start;
	CHECK("poll() of an idle socket times out", ready == 0 && elapsed >= 49000 && elapsed < 50000 + late_us(),
	      "poll %d after %lld us", ready, elapsed);
	CHECK("poll() leaves pollfd.events alone", entries[0].events == (POLLIN | POLLPRI) && entries[1].events == POLLIN,
	      "events now 0x%x and 0x%x", entries[0].events, entries[1].events);
	sendto(b, payload, 3, 0, reinterpret_cast<const struct sockaddr *>(&a_address), sizeof(a_address));
	ready = poll(entries, 2, 1000);
	CHECK("poll() sees a datagram and ignores a negative descriptor",
	      ready == 1 && (entries[0].revents & POLLIN) && entries[1].revents == 0, "poll %d, revents 0x%x 0x%x", ready,
	      entries[0].revents, entries[1].revents);
	recvfrom(a, received, sizeof(received), 0, nullptr, nullptr);

	struct pollfd writable {};
	writable.fd = static_cast<SOCKET>(b);
	writable.events = POLLOUT;
	ready = poll(&writable, 1, 0);
	CHECK("poll(POLLOUT) of a UDP socket", ready == 1 && (writable.revents & POLLOUT), "poll %d, revents 0x%x", ready,
	      writable.revents);

	pthread_t sender = spawn([&] {
		Sleep(30);
		sendto(b, payload, 2, 0, reinterpret_cast<const struct sockaddr *>(&a_address), sizeof(a_address));
	});
	entries[0].revents = 0;
	start = qpc_us();
	ready = poll(entries, 1, 5000);
	elapsed = qpc_us() - start;
	join(sender);
	CHECK("a blocked poll() wakes for a datagram", ready == 1 && elapsed < 30000 + handoff_late_us(), "poll %d after %lld us", ready,
	      elapsed);
	recvfrom(a, received, sizeof(received), 0, nullptr, nullptr);

	// poll() of a socket and a pipe together
	int fds[2];
	pipe(fds);
	struct pollfd mixed[2] {};
	mixed[0].fd = static_cast<SOCKET>(a);
	mixed[0].events = POLLIN;
	mixed[1].fd = static_cast<SOCKET>(fds[0]);
	mixed[1].events = POLLIN;
	start = qpc_us();
	ready = poll(mixed, 2, 50);
	elapsed = qpc_us() - start;
	CHECK("poll() of a socket and a pipe times out", ready == 0 && elapsed >= 49000 && elapsed < 50000 + late_us(),
	      "poll %d after %lld us", ready, elapsed);
	sendto(b, payload, 3, 0, reinterpret_cast<const struct sockaddr *>(&a_address), sizeof(a_address));
	Sleep(10);
	ready = poll(mixed, 2, 1000);
	CHECK("poll() of a socket and a pipe sees the datagram", ready == 1 && (mixed[0].revents & POLLIN) && mixed[1].revents == 0,
	      "poll %d, revents 0x%x 0x%x", ready, mixed[0].revents, mixed[1].revents);
	recvfrom(a, received, sizeof(received), 0, nullptr, nullptr);
	write(fds[1], "p", 1);
	ready = poll(mixed, 2, 1000);
	CHECK("poll() of a socket and a pipe sees the pipe data", ready == 1 && (mixed[1].revents & POLLIN) && mixed[0].revents == 0,
	      "poll %d, revents 0x%x 0x%x", ready, mixed[0].revents, mixed[1].revents);
	char byte;
	read(fds[0], &byte, 1);
	pthread_t pipe_writer = spawn([&fds] {
		Sleep(30);
		write(fds[1], "q", 1);
	});
	start = qpc_us();
	ready = poll(mixed, 2, 5000);
	elapsed = qpc_us() - start;
	join(pipe_writer);
	CHECK("a blocked poll() of a socket and a pipe wakes for the pipe", ready == 1 && elapsed < 30000 + handoff_late_us(),
	      "poll %d after %lld us", ready, elapsed);
	read(fds[0], &byte, 1);
	close(fds[0]);
	close(fds[1]);

	// addresses
	struct in_addr address {};
	CHECK("inet_aton()", inet_aton("127.0.0.1", &address) == 1 && address.s_addr == htonl(INADDR_LOOPBACK)
	      && inet_aton("not an address", &address) == 0, "failed");
	char printed[INET_ADDRSTRLEN] = "";
	inet_ntop(AF_INET, &a_address.sin_addr, printed, sizeof(printed));
	CHECK("inet_ntop()", strcmp(printed, "127.0.0.1") == 0, "'%s'", printed);

	closesocket(static_cast<SOCKET>(a));
	closesocket(static_cast<SOCKET>(b));

	// TCP over loopback
	const int listener = static_cast<int>(socket(AF_INET, SOCK_STREAM, IPPROTO_TCP));
	struct sockaddr_in listen_address {};
	listen_address.sin_family = AF_INET;
	listen_address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
	bind(listener, reinterpret_cast<struct sockaddr *>(&listen_address), sizeof(listen_address));
	socklen_t length = sizeof(listen_address);
	getsockname(listener, reinterpret_cast<struct sockaddr *>(&listen_address), &length);
	listen(listener, 1);
	const int client = static_cast<int>(socket(AF_INET, SOCK_STREAM, IPPROTO_TCP));
	const int connected = connect(client, reinterpret_cast<struct sockaddr *>(&listen_address), sizeof(listen_address));
	const int server = static_cast<int>(accept(listener, nullptr, nullptr));
	const uint8_t message[] = {'t', 'c', 'p'};
	const ssize_t tcp_sent = send(client, message, sizeof(message), 0);
	uint8_t tcp_in[8] = {};
	const ssize_t tcp_got = recv(server, tcp_in, sizeof(tcp_in), 0);
	shutdown(client, SHUT_WR);
	const ssize_t tcp_end = recv(server, tcp_in, sizeof(tcp_in), 0);
	CHECK("TCP over loopback: connect, accept, send, recv, shutdown",
	      connected == 0 && server >= 0 && tcp_sent == 3 && tcp_got == 3 && memcmp(tcp_in, "tcp", 3) == 0 && tcp_end == 0,
	      "connect %d, sent %lld, got %lld, end %lld", connected, static_cast<long long>(tcp_sent),
	      static_cast<long long>(tcp_got), static_cast<long long>(tcp_end));
	closesocket(static_cast<SOCKET>(server));
	closesocket(static_cast<SOCKET>(client));
	closesocket(static_cast<SOCKET>(listener));
}

// ---------------------------------------------------------------- files

void test_files()
{
	group("files");

	const std::string path = path_in_work("file.bin");
	const int fd = open(path.c_str(), O_RDWR | O_CREAT | O_TRUNC, 0644);
	CHECK("open(O_CREAT)", fd >= 0, "errno %d", errno);
	const char data[] = "line1\nline2\r\n\x1a""end";
	const int length = static_cast<int>(sizeof(data) - 1);
	const int written = write(fd, data, static_cast<unsigned>(length));
	struct stat status {};
	fstat(fd, &status);
	CHECK("write() is binary: no newline translation", written == length && status.st_size == length,
	      "wrote %d, size %ld of %d", written, static_cast<long>(status.st_size), length);
	lseek(fd, 0, SEEK_SET);
	char buffer[64] = {};
	const int count = read(fd, buffer, sizeof(buffer));
	CHECK("read() is binary: the bytes come back as written", count == length && memcmp(buffer, data, sizeof(data) - 1) == 0,
	      "read %d", count);

	const long position = lseek(fd, 3, SEEK_SET);
	const ssize_t pwritten = pwrite(fd, "ZZ", 2, 7);
	const long position_after = lseek(fd, 0, SEEK_CUR);
	char pread_buffer[3] = {};
	const ssize_t pread_count = pread(fd, pread_buffer, 2, 7);
	const long position_after_pread = lseek(fd, 0, SEEK_CUR);
	CHECK("pwrite() and pread() leave the file offset alone",
	      position == 3 && pwritten == 2 && position_after == 3 && pread_count == 2 && memcmp(pread_buffer, "ZZ", 2) == 0
	      && position_after_pread == 3, "offsets %ld %ld %ld, pwrite %lld, pread %lld", position, position_after,
	      position_after_pread, static_cast<long long>(pwritten), static_cast<long long>(pread_count));

	const int truncated = ftruncate(fd, 4);
	fstat(fd, &status);
	const long shrunk = static_cast<long>(status.st_size);
	const int extended = ftruncate(fd, 100);
	fstat(fd, &status);
	char tail[96] = {};
	pread(fd, tail, sizeof(tail), 4);
	bool zeros = true;

	for (char c : tail) {
		zeros = zeros && c == 0;
	}

	CHECK("ftruncate() shrinks and extends with zeros",
	      truncated == 0 && shrunk == 4 && extended == 0 && status.st_size == 100 && zeros, "%d %ld %d %ld", truncated, shrunk,
	      extended, static_cast<long>(status.st_size));
	CHECK("fsync()", fsync(fd) == 0, "errno %d", errno);
	close(fd);

	const int append = open(path.c_str(), O_WRONLY | O_APPEND);
	lseek(append, 0, SEEK_SET);
	write(append, "+", 1);
	close(append);
	stat(path.c_str(), &status);
	CHECK("O_APPEND writes at the end", status.st_size == 101 && read_file(path).back() == '+', "size %ld",
	      static_cast<long>(status.st_size));

	errno = 0;
	const int exclusive = open(path.c_str(), O_RDWR | O_CREAT | O_EXCL, 0644);
	CHECK("open(O_CREAT | O_EXCL) of an existing file fails with EEXIST", exclusive == -1 && errno == EEXIST,
	      "returned %d, errno %d", exclusive, errno);

	CHECK("access(F_OK, R_OK, W_OK)", access(path.c_str(), F_OK) == 0 && access(path.c_str(), R_OK) == 0
	      && access(path.c_str(), W_OK) == 0, "errno %d", errno);
	errno = 0;
	const int missing = access(path_in_work("missing").c_str(), F_OK);
	CHECK("access() of a missing file fails with ENOENT", missing == -1 && errno == ENOENT, "returned %d, errno %d", missing,
	      errno);

	const std::string fopen_path = path_in_work("stdio.txt");
	FILE *file = fopen(fopen_path.c_str(), "w");
	fputs("a\nb\n", file);
	fclose(file);
	stat(fopen_path.c_str(), &status);
	CHECK("fopen(\"w\") is binary: no newline translation", status.st_size == 4, "size %ld", static_cast<long>(status.st_size));

	file = fopen(fopen_path.c_str(), "a");
	fputs("c", file);
	fclose(file);
	CHECK("fopen(\"a\") appends", read_file(fopen_path) == "a\nb\nc", "holds '%s'", read_file(fopen_path).c_str());

	file = fopen(fopen_path.c_str(), "r+b");
	char first[2] = {};
	const bool updated = file != nullptr && fread(first, 1, 1, file) == 1 && fseek(file, 0, SEEK_SET) == 0
			     && fputc('A', file) == 'A';

	if (file != nullptr) {
		fclose(file);
	}

	CHECK("fopen(\"r+b\") reads and writes", updated && first[0] == 'a' && read_file(fopen_path) == "A\nb\nc", "holds '%s'",
	      read_file(fopen_path).c_str());

	const std::string text_path = path_in_work("text.txt");
	file = fopen(text_path.c_str(), "wt");
	fputs("a\n", file);
	fclose(file);
	CHECK("fopen(\"wt\") translates newlines", read_file(text_path) == "a\r\n", "holds %zu bytes",
	      read_file(text_path).size());
	unlink(text_path.c_str());

	errno = 0;
	file = fopen(fopen_path.c_str(), "wx");
	CHECK("fopen(\"wx\") of an existing file fails with EEXIST", file == nullptr && errno == EEXIST, "errno %d", errno);

	errno = 0;
	file = fopen(path_in_work("missing").c_str(), "r");
	CHECK("fopen(\"r\") of a missing file fails with ENOENT", file == nullptr && errno == ENOENT, "errno %d", errno);

	errno = 0;
	const int missing_fd = open(path_in_work("missing").c_str(), O_RDONLY);
	CHECK("open() of a missing file fails with ENOENT", missing_fd == -1 && errno == ENOENT, "returned %d, errno %d",
	      missing_fd, errno);

	const int emptied = open(fopen_path.c_str(), O_WRONLY | O_TRUNC);
	fstat(emptied, &status);
	close(emptied);
	CHECK("open(O_TRUNC) empties the file", emptied >= 0 && status.st_size == 0, "size %ld",
	      static_cast<long>(status.st_size));

	const std::string read_only = path_in_work("read_only");
	const int read_only_fd = open(read_only.c_str(), O_WRONLY | O_CREAT | O_EXCL, 0444);
	const int read_only_written = write(read_only_fd, "r", 1);
	close(read_only_fd);
	errno = 0;
	const int writable = access(read_only.c_str(), W_OK);
	CHECK("open(O_CREAT) with mode 0444 makes a read-only file, which the new descriptor writes",
	      read_only_fd >= 0 && read_only_written == 1 && writable == -1 && errno == EACCES && read_file(read_only) == "r",
	      "returned %d, wrote %d, access %d", read_only_fd, read_only_written, writable);
	chmod(read_only.c_str(), 0644);
	unlink(read_only.c_str());

	const std::string from = path_in_work("rename_from");
	const std::string to = path_in_work("rename_to");
	write_file(from, "new");
	write_file(to, "old");
	const int renamed = rename(from.c_str(), to.c_str());
	const int renamed_errno = errno;
	// the layer replaces the C runtime's rename(), which fails when the target exists
	CHECK("rename() replaces an existing file", renamed == 0 && read_file(to) == "new" && access(from.c_str(), F_OK) == -1,
	      "rename %d, errno %d, target holds '%s'", renamed, renamed_errno, read_file(to).c_str());

	const std::string fresh = path_in_work("rename_fresh");
	const int renamed_fresh = rename(to.c_str(), fresh.c_str());
	CHECK("rename() to a new name", renamed_fresh == 0 && read_file(fresh) == "new" && access(to.c_str(), F_OK) == -1,
	      "returned %d, errno %d", renamed_fresh, errno);

	errno = 0;
	const int renamed_missing = rename(to.c_str(), fresh.c_str());
	CHECK("rename() of a missing file fails with ENOENT", renamed_missing == -1 && errno == ENOENT,
	      "returned %d, errno %d", renamed_missing, errno);

	const std::string dir_from = path_in_work("rename_dir_from");
	const std::string dir_to = path_in_work("rename_dir_to");
	mkdir(dir_from.c_str(), 0755);
	mkdir(dir_to.c_str(), 0755);
	write_file(dir_from + "/inside", "x");
	const int renamed_dir = rename(dir_from.c_str(), dir_to.c_str());
	CHECK("rename() of a directory replaces an empty directory",
	      renamed_dir == 0 && read_file(dir_to + "/inside") == "x" && access(dir_from.c_str(), F_OK) == -1,
	      "returned %d, errno %d", renamed_dir, errno);

	mkdir(dir_from.c_str(), 0755);
	errno = 0;
	const int renamed_onto_full = rename(dir_from.c_str(), dir_to.c_str());
	CHECK("rename() of a directory onto a non-empty one fails with ENOTEMPTY",
	      renamed_onto_full == -1 && errno == ENOTEMPTY && read_file(dir_to + "/inside") == "x",
	      "returned %d, errno %d", renamed_onto_full, errno);

	errno = 0;
	const int renamed_file_onto_dir = rename(fresh.c_str(), dir_to.c_str());
	CHECK("rename() of a file onto a directory fails with EISDIR", renamed_file_onto_dir == -1 && errno == EISDIR,
	      "returned %d, errno %d", renamed_file_onto_dir, errno);
	unlink(fresh.c_str());

	// the layer opens files sharing deletion: a file can be renamed, replaced
	// and unlinked while it is open, and the descriptors keep the file
	write_file(from, "open");
	const int open_from = open(from.c_str(), O_RDONLY);
	const int renamed_open = rename(from.c_str(), to.c_str());
	const int renamed_open_errno = errno;
	char open_buffer[8] = {};
	const int open_read = read(open_from, open_buffer, sizeof(open_buffer));
	close(open_from);
	CHECK("rename() of an open file", renamed_open == 0 && read_file(to) == "open" && access(from.c_str(), F_OK) == -1
	      && open_read == 4 && memcmp(open_buffer, "open", 4) == 0, "returned %d, errno %d, read %d", renamed_open,
	      renamed_open_errno, open_read);

	write_file(from, "new");
	const int open_target = open(to.c_str(), O_RDONLY);
	const int replaced_open = rename(from.c_str(), to.c_str());
	const int replaced_open_errno = errno;
	char target_buffer[8] = {};
	const int target_read = read(open_target, target_buffer, sizeof(target_buffer));
	close(open_target);
	CHECK("rename() onto an open file replaces it, and the descriptor keeps the old file",
	      replaced_open == 0 && read_file(to) == "new" && target_read == 4 && memcmp(target_buffer, "open", 4) == 0,
	      "returned %d, errno %d, read %d", replaced_open, replaced_open_errno, target_read);

	FILE *stream = fopen(from.c_str(), "w");
	const bool stream_written = stream != nullptr && fputs("stream", stream) >= 0 && fflush(stream) == 0;
	const int stream_renamed = rename(from.c_str(), to.c_str());
	const int stream_unlinked = unlink(to.c_str());
	const int stream_errno = errno;
	const bool stream_closed = stream != nullptr && fputs(" on", stream) >= 0 && fclose(stream) == 0;
	CHECK("a file open with fopen() can be renamed and unlinked", stream_written && stream_renamed == 0
	      && stream_unlinked == 0 && stream_closed && access(to.c_str(), F_OK) == -1, "rename %d, unlink %d, errno %d",
	      stream_renamed, stream_unlinked, stream_errno);

	write_file(from, "crt");
	const int crt_fd = _open(from.c_str(), _O_RDONLY | _O_BINARY);
	const int crt_renamed = rename(from.c_str(), to.c_str());
	const int crt_errno = errno;
	close(crt_fd);
	CHECK("a file open with _open() can be renamed", crt_fd >= 0 && crt_renamed == 0 && read_file(to) == "crt",
	      "returned %d, rename %d, errno %d", crt_fd, crt_renamed, crt_errno);

	// another program's handle that does not share deletion keeps the name
	write_file(from, "held");
	HANDLE held = CreateFileW(widen(from).c_str(), GENERIC_READ, FILE_SHARE_READ | FILE_SHARE_WRITE, nullptr, OPEN_EXISTING,
				  FILE_ATTRIBUTE_NORMAL, nullptr);
	errno = 0;
	const int renamed_held = rename(from.c_str(), to.c_str());
	const int renamed_held_errno = errno;
	errno = 0;
	const int unlinked_held = unlink(from.c_str());
	const int unlinked_held_errno = errno;
	CloseHandle(held);
	CHECK("rename() of a file that another program holds without sharing deletion fails with EBUSY",
	      held != INVALID_HANDLE_VALUE && renamed_held == -1 && renamed_held_errno == EBUSY, "returned %d, errno %d",
	      renamed_held, renamed_held_errno);
	CHECK("unlink() of it fails", unlinked_held == -1 && access(from.c_str(), F_OK) == 0, "returned %d, errno %d",
	      unlinked_held, unlinked_held_errno);
	unlink(from.c_str());
	unlink(to.c_str());

	write_file(to, "new");
	const int truncate_result = truncate(to.c_str(), 1);
	CHECK("truncate()", truncate_result == 0 && read_file(to) == "n", "returned %d", truncate_result);

	const int open_fd = open(to.c_str(), O_RDONLY);
	errno = 0;
	const int unlinked_open = unlink(to.c_str());
	const int unlink_errno = errno;
	const bool name_gone = access(to.c_str(), F_OK) == -1;
	// with POSIX semantics, a new file can take the name at once
	const bool name_reused = name_gone && write_file(to, "other") && read_file(to) == "other";
	char unlinked_buffer[8] = {};
	const int unlinked_read = read(open_fd, unlinked_buffer, sizeof(unlinked_buffer));
	close(open_fd);
	CHECK("unlink() of an open file, whose descriptor keeps the file", unlinked_open == 0 && unlinked_read == 1
	      && unlinked_buffer[0] == 'n', "returned %d, errno %d, read %d", unlinked_open, unlink_errno, unlinked_read);
	KNOWN("unlink() of an open file frees its name at once", name_reused,
	      "the file system keeps the name until the file is closed (POSIX deletion needs NTFS)");
	unlink(to.c_str());

	// px4.manifest makes UTF-8 the code page, so names that aren't ASCII mean
	// the same to the C runtime (mkdir, stat, unlink) and to the layer
	CHECK("the process code page is UTF-8 (px4.manifest)", GetACP() == CP_UTF8, "code page %u", GetACP());
	const std::string utf8_dir = path_in_work("dir_\xc3\xab"); // e with diaeresis: in code page 1252
	const std::string utf8_leaf = "file_\xc5\x82_\xe4\xb8\xad"; // l with stroke and a CJK character: not in it
	const std::string utf8_name = utf8_dir + "/" + utf8_leaf;
	const std::string utf8_renamed = utf8_dir + "/renamed_\xc5\x82";
	const bool utf8_made = mkdir(utf8_dir.c_str(), 0755) == 0 && write_file(utf8_name, "utf8");
	struct stat utf8_status {};
	const bool utf8_stat = stat(utf8_name.c_str(), &utf8_status) == 0 && utf8_status.st_size == 4;
	std::string utf8_listed;

	if (DIR *utf8_listing = opendir(utf8_dir.c_str())) {
		while (struct dirent *entry = readdir(utf8_listing)) {
			if (entry->d_name[0] != '.') {
				utf8_listed = entry->d_name;
			}
		}

		closedir(utf8_listing);
	}

	char utf8_resolved[PATH_MAX] = {};
	const bool utf8_realpath = realpath(utf8_name.c_str(), utf8_resolved) != nullptr
				   && strstr(utf8_resolved, utf8_leaf.c_str()) != nullptr;
	const int utf8_rename = rename(utf8_name.c_str(), utf8_renamed.c_str());
	FILE *utf8_file = fopen(utf8_renamed.c_str(), "rb");
	char utf8_buffer[8] = {};
	const size_t utf8_read = utf8_file != nullptr ? fread(utf8_buffer, 1, sizeof(utf8_buffer), utf8_file) : 0;

	if (utf8_file != nullptr) {
		fclose(utf8_file);
	}

	const int utf8_unlink = unlink(utf8_renamed.c_str());
	const int utf8_rmdir = rmdir(utf8_dir.c_str());
	CHECK("names that aren't ASCII: mkdir(), open(), stat(), readdir(), realpath(), rename(), fopen(), unlink(), rmdir()",
	      utf8_made && utf8_stat && utf8_listed == utf8_leaf && utf8_realpath && utf8_rename == 0 && utf8_read == 4
	      && utf8_unlink == 0 && utf8_rmdir == 0,
	      "made %d, stat %d, listed '%s', realpath %d, rename %d, read %zu, unlink %d, rmdir %d", utf8_made, utf8_stat,
	      utf8_listed.c_str(), utf8_realpath, utf8_rename, utf8_read, utf8_unlink, utf8_rmdir);

	// px4 puts its own folder on PATH for the startup script
	setenv("PX4_WINDOWS_TEST_UTF8", "\xc5\x82", 1);
	wchar_t utf8_value[8] = {};
	const DWORD utf8_value_length = GetEnvironmentVariableW(L"PX4_WINDOWS_TEST_UTF8", utf8_value, 8);
	unsetenv("PX4_WINDOWS_TEST_UTF8");
	CHECK("setenv() of a value that isn't ASCII reaches the environment of child processes intact",
	      utf8_value_length == 1 && utf8_value[0] == 0x142, "length %lu, first character 0x%x", utf8_value_length,
	      static_cast<unsigned>(utf8_value[0]));

	CHECK("unlink()", unlink(path.c_str()) == 0 && access(path.c_str(), F_OK) == -1, "errno %d", errno);
}

// ---------------------------------------------------------------- directories

void test_directories()
{
	group("directories and junctions");

	const std::string dir = path_in_work("dir");
	CHECK("mkdir()", mkdir(dir.c_str(), 0755) == 0, "errno %d", errno);
	errno = 0;
	const int again = mkdir(dir.c_str(), 0755);
	CHECK("mkdir() of an existing directory fails with EEXIST", again == -1 && errno == EEXIST, "returned %d, errno %d", again,
	      errno);
	write_file(dir + "/f1", "1");
	write_file(dir + "/f2", "22");
	mkdir((dir + "/sub").c_str(), 0755);

	DIR *stream = opendir((dir + "/").c_str());
	std::set<std::string> names;
	int types_ok = 0;
	int entries = 0;

	if (stream) {
		while (struct dirent *entry = readdir(stream)) {
			entries++;
			names.insert(entry->d_name);
			const std::string name = entry->d_name;

			if ((name == "f1" || name == "f2") && entry->d_type == DT_REG) {
				types_ok++;
			}

			if ((name == "sub" || name == "." || name == "..") && entry->d_type == DT_DIR) {
				types_ok++;
			}
		}

		rewinddir(stream);
		int rewound = 0;

		while (readdir(stream)) {
			rewound++;
		}

		CHECK("rewinddir() restarts the listing", rewound == entries, "%d entries, then %d", entries, rewound);
		closedir(stream);
	}

	CHECK("readdir() lists ., .., the files (DT_REG) and the subdirectory (DT_DIR)",
	      stream && entries == 5 && names.count(".") && names.count("..") && names.count("f1") && names.count("f2")
	      && names.count("sub") && types_ok == 5, "%d entries, %d types right", entries, types_ok);

	errno = 0;
	DIR *not_dir = opendir((dir + "/f1").c_str());
	CHECK("opendir() of a file fails with ENOTDIR", not_dir == nullptr && errno == ENOTDIR, "errno %d", errno);
	errno = 0;
	DIR *missing = opendir((dir + "/missing").c_str());
	CHECK("opendir() of a missing path fails with ENOENT", missing == nullptr && errno == ENOENT, "errno %d", errno);

	errno = 0;
	const int not_empty = rmdir(dir.c_str());
	CHECK("rmdir() of a non-empty directory fails with ENOTEMPTY", not_empty == -1 && errno == ENOTEMPTY,
	      "returned %d, errno %d", not_empty, errno);
	struct stat status {};
	CHECK("stat() of a directory: S_ISDIR", stat(dir.c_str(), &status) == 0 && S_ISDIR(status.st_mode), "mode 0x%x",
	      status.st_mode);

	// junctions
	const std::string link = path_in_work("link");
	const int linked = px4_windows_link_directory(dir.c_str(), link.c_str());
	CHECK("px4_windows_link_directory()", linked == 0, "returned %d, errno %d", linked, errno);
	CHECK("a file reads through the junction", read_file(link + "/f2") == "22", "read '%s'", read_file(link + "/f2").c_str());
	CHECK("stat() of the junction: S_ISDIR", stat(link.c_str(), &status) == 0 && S_ISDIR(status.st_mode), "mode 0x%x",
	      status.st_mode);
	CHECK("lstat() of the junction: S_ISLNK", lstat(link.c_str(), &status) == 0 && S_ISLNK(status.st_mode), "mode 0x%x",
	      status.st_mode);
	write_file(link + "/through", "t");
	CHECK("a file written through the junction lands in the target", read_file(dir + "/through") == "t", "missing");

	DIR *work = opendir(work_dir.c_str());
	unsigned char link_type = DT_UNKNOWN;

	while (struct dirent *entry = work ? readdir(work) : nullptr) {
		if (strcmp(entry->d_name, "link") == 0) {
			link_type = entry->d_type;
		}
	}

	if (work) {
		closedir(work);
	}

	CHECK("readdir() reports the junction as DT_DIR", link_type == DT_DIR, "d_type %d", link_type);

	DIR *through = opendir(link.c_str());
	int through_entries = 0;

	while (through && readdir(through)) {
		through_entries++;
	}

	if (through) {
		closedir(through);
	}

	CHECK("opendir() through the junction lists the target", through_entries == 6, "%d entries", through_entries);

	errno = 0;
	const int exists = px4_windows_link_directory(dir.c_str(), link.c_str());
	CHECK("px4_windows_link_directory() onto an existing path fails with EEXIST", exists == -1 && errno == EEXIST,
	      "returned %d, errno %d", exists, errno);

	CHECK("rmdir() removes the junction and keeps the target", rmdir(link.c_str()) == 0
	      && access(link.c_str(), F_OK) == -1 && read_file(dir + "/f1") == "1", "errno %d", errno);

	// a relative target
	char cwd[PATH_MAX];
	getcwd(cwd, sizeof(cwd));
	chdir(work_dir.c_str());
	const int relative = px4_windows_link_directory("dir/sub", "rel_link");
	write_file("rel_link/inside", "r");
	chdir(cwd);
	CHECK("px4_windows_link_directory() with a relative target",
	      relative == 0 && read_file(dir + "/sub/inside") == "r", "returned %d", relative);
	rmdir(path_in_work("rel_link").c_str());

	// readlink()
	char target[PATH_MAX];
	const int relinked = px4_windows_link_directory(dir.c_str(), link.c_str());
	const ssize_t target_length = readlink(link.c_str(), target, sizeof(target));
	const std::string junction_target = target_length > 0 ? std::string(target, static_cast<size_t>(target_length)) : "";
	CHECK("readlink() of a junction gives its target", relinked == 0 && _stricmp(junction_target.c_str(), dir.c_str()) == 0,
	      "'%s'", junction_target.c_str());
	CHECK("readlink() truncates to the buffer size, without a null character", readlink(link.c_str(), target, 3) == 3
	      && memcmp(target, dir.c_str(), 3) == 0, "'%.3s'", target);
	rmdir(link.c_str());
	errno = 0;
	const ssize_t not_link = readlink(dir.c_str(), target, sizeof(target));
	CHECK("readlink() of a directory that is not a link fails with EINVAL", not_link == -1 && errno == EINVAL,
	      "returned %lld, errno %d", static_cast<long long>(not_link), errno);
	errno = 0;
	const ssize_t missing_link = readlink(path_in_work("missing").c_str(), target, sizeof(target));
	CHECK("readlink() of a missing path fails with ENOENT", missing_link == -1 && errno == ENOENT,
	      "returned %lld, errno %d", static_cast<long long>(missing_link), errno);

	// symlink(): a symbolic link with Developer Mode, else a junction for a directory
	const std::string sym = path_in_work("sym_dir");
	const int sym_created = symlink("dir", sym.c_str()); // relative to the link's directory
	CHECK("symlink() of a directory, with a target relative to the link", sym_created == 0
	      && read_file(sym + "/f2") == "22", "returned %d, errno %d", sym_created, errno);
	const ssize_t sym_length = readlink(sym.c_str(), target, sizeof(target));
	const std::string sym_target = sym_length > 0 ? std::string(target, static_cast<size_t>(sym_length)) : "";
	CHECK("readlink() of it gives the target (as given, or the junction's full path)", sym_target == "dir"
	      || _stricmp(sym_target.c_str(), dir.c_str()) == 0, "'%s'", sym_target.c_str());
	CHECK("lstat() of it: S_ISLNK", lstat(sym.c_str(), &status) == 0 && S_ISLNK(status.st_mode), "mode 0x%x",
	      status.st_mode);
	CHECK("rmdir() removes it and keeps the target", rmdir(sym.c_str()) == 0 && access(sym.c_str(), F_OK) == -1
	      && read_file(dir + "/f1") == "1", "errno %d", errno);
}

// ---------------------------------------------------------------- file locks

void test_locks()
{
	group("flock and fcntl locks");

	const std::string path = path_in_work("lockfile");
	write_file(path, "lock");
	const std::string quoted = "\"" + path + "\"";
	const int fd1 = open(path.c_str(), O_RDWR);
	const int fd2 = open(path.c_str(), O_RDWR);

	CHECK("flock(LOCK_EX | LOCK_NB)", flock(fd1, LOCK_EX | LOCK_NB) == 0, "errno %d", errno);
	errno = 0;
	int result = flock(fd2, LOCK_EX | LOCK_NB);
	CHECK("flock(LOCK_EX | LOCK_NB) of another open file fails with EWOULDBLOCK", result == -1 && errno == EWOULDBLOCK,
	      "returned %d, errno %d", result, errno);
	errno = 0;
	result = flock(fd2, LOCK_SH | LOCK_NB);
	CHECK("flock(LOCK_SH | LOCK_NB) against an exclusive lock fails with EWOULDBLOCK", result == -1 && errno == EWOULDBLOCK,
	      "returned %d, errno %d", result, errno);
	CHECK("another process cannot take the lock", run_child("flock-ex " + quoted) == 1, "child got it");
	result = flock(fd1, LOCK_EX | LOCK_NB);
	CHECK("flock() again on the descriptor that holds the lock succeeds", result == 0, "returned %d, errno %d", result, errno);
	CHECK("flock(LOCK_UN)", flock(fd1, LOCK_UN) == 0, "errno %d", errno);
	CHECK("another process takes the released lock", run_child("flock-ex " + quoted) == 0, "child did not");
	result = flock(fd1, LOCK_UN);
	CHECK("flock(LOCK_UN) without a lock succeeds", result == 0, "returned %d, errno %d", result, errno);

	const int shared1 = flock(fd1, LOCK_SH | LOCK_NB);
	const int shared2 = flock(fd2, LOCK_SH | LOCK_NB);
	CHECK("two shared flock() locks coexist", shared1 == 0 && shared2 == 0, "%d %d", shared1, shared2);
	CHECK("another process shares a shared lock", run_child("flock-sh " + quoted) == 0, "child could not");
	CHECK("another process cannot lock exclusively against shared locks", run_child("flock-ex " + quoted) == 1, "child did");
	flock(fd1, LOCK_SH | LOCK_NB); // again: converts, does not stack
	flock(fd1, LOCK_UN);
	flock(fd2, LOCK_UN);
	CHECK("one LOCK_UN releases a shared lock taken twice", run_child("flock-ex " + quoted) == 0, "still locked");

	flock(fd1, LOCK_SH);
	result = flock(fd1, LOCK_EX | LOCK_NB);
	errno = 0;
	const int other = flock(fd2, LOCK_SH | LOCK_NB);
	CHECK("flock() converts a shared lock to an exclusive one", result == 0 && other == -1, "convert %d, other %d", result,
	      other);
	flock(fd1, LOCK_UN);

	flock(fd1, LOCK_EX);
	std::atomic<bool> got{false};
	long long waited = 0;
	pthread_t waiter = spawn([&] {
		const long long start = qpc_us();
		flock(fd2, LOCK_EX);
		waited = qpc_us() - start;
		got = true;
		flock(fd2, LOCK_UN);
	});
	Sleep(50);
	const bool blocked = !got.load();
	flock(fd1, LOCK_UN);
	join(waiter);
	CHECK("a blocking flock() waits for the lock", blocked && got.load() && waited >= 45000, "blocked %d, waited %lld us",
	      blocked, waited);

	flock(fd1, LOCK_EX);
	close(fd1);
	result = flock(fd2, LOCK_EX | LOCK_NB);
	CHECK("close() releases a flock() lock", result == 0, "returned %d, errno %d", result, errno);
	flock(fd2, LOCK_UN);

	// fcntl() record locks
	const int fd3 = open(path.c_str(), O_RDWR);
	struct flock lock {};
	lock.l_type = F_WRLCK;
	lock.l_whence = SEEK_SET;
	CHECK("fcntl(F_SETLK, F_WRLCK) of the whole file", fcntl(fd3, F_SETLK, &lock) == 0, "errno %d", errno);
	CHECK("another process cannot take an fcntl() lock", run_child("setlk " + quoted + " 0 0") == 1, "child did");
	CHECK("fcntl(F_GETLK) in another process sees the lock", run_child("getlk " + quoted) == 1, "child did not");
	lock.l_type = F_UNLCK;
	CHECK("fcntl(F_SETLK, F_UNLCK)", fcntl(fd3, F_SETLK, &lock) == 0, "errno %d", errno);
	CHECK("another process takes the released fcntl() lock", run_child("setlk " + quoted + " 0 0") == 0, "child did not");
	CHECK("fcntl(F_GETLK) in another process sees no lock", run_child("getlk " + quoted) == 0, "child did");
	result = fcntl(fd3, F_SETLK, &lock);
	CHECK("fcntl(F_UNLCK) of an unlocked range succeeds", result == 0, "returned %d, errno %d", result, errno);

	lock.l_type = F_WRLCK;
	lock.l_start = 0;
	lock.l_len = 10;
	fcntl(fd3, F_SETLK, &lock);
	CHECK("another process locks a range next to a locked one", run_child("setlk " + quoted + " 10 10") == 0, "child could not");
	CHECK("another process cannot lock an overlapping range", run_child("setlk " + quoted + " 5 10") == 1, "child did");
	lock.l_type = F_UNLCK;
	fcntl(fd3, F_SETLK, &lock);

	lock.l_type = F_WRLCK;
	lock.l_whence = SEEK_END;
	lock.l_start = -2;
	lock.l_len = 2;
	const int from_end = fcntl(fd3, F_SETLK, &lock);
	CHECK("fcntl(F_SETLK) of a range relative to SEEK_END", from_end == 0 && run_child("setlk " + quoted + " 2 1") == 1
	      && run_child("setlk " + quoted + " 0 2") == 0, "returned %d", from_end);
	lock.l_type = F_UNLCK;
	fcntl(fd3, F_SETLK, &lock);

	lock.l_type = F_WRLCK;
	lock.l_whence = SEEK_SET;
	lock.l_start = 0;
	lock.l_len = 0;
	fcntl(fd3, F_SETLK, &lock);
	struct flock query {};
	query.l_type = F_WRLCK;
	query.l_whence = SEEK_SET;
	fcntl(fd3, F_GETLK, &query);
	KNOWN("fcntl(F_GETLK) does not report the caller's own lock", query.l_type == F_UNLCK,
	      "reports type %d: the lock is per handle, not per process", query.l_type);
	const int fd4 = open(path.c_str(), O_RDWR);
	const int same_process = fcntl(fd4, F_SETLK, &lock);
	KNOWN("fcntl() locks belong to the process: a second descriptor may lock again", same_process == 0,
	      "fails with errno %d: Windows locks belong to the open file", errno);
	close(fd4);
	close(fd3);
	close(fd2);
}

// ---------------------------------------------------------------- paths, temporary files, environment

void test_paths_and_environment()
{
	group("realpath, mkstemp, environment, sysconf");

	char cwd[PATH_MAX] = "";
	getcwd(cwd, sizeof(cwd));
	std::string expected = cwd;
	std::replace(expected.begin(), expected.end(), '\\', '/');
	char resolved[PATH_MAX] = "";
	const char *dot = realpath(".", resolved);
	CHECK("realpath(\".\") is the working directory with / separators", dot == resolved && expected == resolved,
	      "'%s' against '%s'", resolved, expected.c_str());

	const std::string file = path_in_work("real_file");
	write_file(file, "x");
	mkdir(path_in_work("real_dir").c_str(), 0755);
	char *allocated = realpath((work_dir + "/real_dir/../real_file").c_str(), nullptr);
	char expected_file[PATH_MAX];
	snprintf(expected_file, sizeof(expected_file), "%s", file.c_str());
	std::replace(expected_file, expected_file + strlen(expected_file), '\\', '/');
	CHECK("realpath() resolves .. and allocates the result", allocated && strcmp(allocated, expected_file) == 0
	      && strchr(allocated, '\\') == nullptr, "'%s'", allocated ? allocated : "(null)");
	free(allocated);
	errno = 0;
	char *missing = realpath(path_in_work("no_such_file").c_str(), resolved);
	CHECK("realpath() of a missing file fails with ENOENT", missing == nullptr && errno == ENOENT, "errno %d", errno);

	std::set<std::string> names;
	int failures = 0;
	std::vector<int> descriptors;

	for (int i = 0; i < 40; i++) {
		std::string name = path_in_work("tmpXXXXXX");
		const int fd = mkstemp(&name[0]);

		if (fd < 0) {
			failures++;

		} else {
			names.insert(name);
			descriptors.push_back(fd);
		}
	}

	CHECK("mkstemp() makes 40 different files from one template", failures == 0 && names.size() == 40,
	      "%d failures, %zu names", failures, names.size());
	bool usable = !descriptors.empty();

	if (usable) {
		usable = write(descriptors[0], "abc", 3) == 3 && lseek(descriptors[0], 0, SEEK_SET) == 0;
		char back[4] = {};
		usable = usable && read(descriptors[0], back, 3) == 3 && strcmp(back, "abc") == 0;
	}

	CHECK("a mkstemp() file is open for reading and writing", usable, "failed");

	for (int fd : descriptors) {
		close(fd);
	}

	for (const std::string &name : names) {
		unlink(name.c_str());
	}

	char no_x[] = "plain_name";
	errno = 0;
	int result = mkstemp(no_x);
	CHECK("mkstemp() of a template without XXXXXX fails with EINVAL", result == -1 && errno == EINVAL,
	      "returned %d, errno %d", result, errno);
	char x_inside[] = "XXXXXXname";
	errno = 0;
	result = mkstemp(x_inside);
	CHECK("mkstemp() of a template not ending in XXXXXX fails with EINVAL", result == -1 && errno == EINVAL,
	      "returned %d, errno %d", result, errno);

	// environment
	const char *variable = "PX4_WINDOWS_TEST_VARIABLE";
	const int set1 = setenv(variable, "1", 1);
	const std::string value1 = getenv(variable) ? getenv(variable) : "(null)";
	const int set2 = setenv(variable, "2", 0);
	const std::string value2 = getenv(variable) ? getenv(variable) : "(null)";
	const int set3 = setenv(variable, "3", 1);
	const std::string value3 = getenv(variable) ? getenv(variable) : "(null)";
	char win32_value[16] = "";
	GetEnvironmentVariableA(variable, win32_value, sizeof(win32_value));
	CHECK("setenv() sets, keeps (overwrite 0) and replaces (overwrite 1)",
	      set1 == 0 && set2 == 0 && set3 == 0 && value1 == "1" && value2 == "1" && value3 == "3", "'%s' '%s' '%s'",
	      value1.c_str(), value2.c_str(), value3.c_str());
	CHECK("setenv() reaches the process environment (child processes)", strcmp(win32_value, "3") == 0, "'%s'", win32_value);
	CHECK("unsetenv()", unsetenv(variable) == 0 && getenv(variable) == nullptr, "still set");
	errno = 0;
	result = setenv("A=B", "x", 1);
	CHECK("setenv() of a name with '=' fails with EINVAL", result == -1 && errno == EINVAL, "returned %d, errno %d", result,
	      errno);
	errno = 0;
	result = setenv("", "x", 1);
	CHECK("setenv() of an empty name fails with EINVAL", result == -1 && errno == EINVAL, "returned %d, errno %d", result,
	      errno);
	setenv(variable, "", 1);
	KNOWN("setenv() of an empty value keeps the variable", getenv(variable) != nullptr,
	      "the C runtime removes a variable set to an empty value");
	unsetenv(variable);

	// sysconf
	SYSTEM_INFO info;
	GetSystemInfo(&info);
	CHECK("sysconf(_SC_PAGESIZE) and getpagesize()", sysconf(_SC_PAGESIZE) == 4096 && getpagesize() == 4096, "%ld",
	      sysconf(_SC_PAGESIZE));
	CHECK("sysconf(_SC_NPROCESSORS_ONLN/CONF)", sysconf(_SC_NPROCESSORS_ONLN) == static_cast<long>(info.dwNumberOfProcessors)
	      && sysconf(_SC_NPROCESSORS_CONF) >= 1, "%ld", sysconf(_SC_NPROCESSORS_ONLN));
	CHECK("sysconf(_SC_CLK_TCK)", sysconf(_SC_CLK_TCK) == 100, "%ld", sysconf(_SC_CLK_TCK));
	CHECK("sysconf(_SC_OPEN_MAX) and _SC_PHYS_PAGES", sysconf(_SC_OPEN_MAX) > 0 && sysconf(_SC_PHYS_PAGES) > 0, "%ld %ld",
	      sysconf(_SC_OPEN_MAX), sysconf(_SC_PHYS_PAGES));
	errno = 0;
	const long unknown = sysconf(12345);
	CHECK("sysconf() of an unknown name fails with EINVAL", unknown == -1 && errno == EINVAL, "returned %ld, errno %d", unknown,
	      errno);
	CHECK("getuid() and getppid()", getuid() == 1000 && getppid() > 0, "uid %u ppid %d", getuid(), getppid());
}

// ---------------------------------------------------------------- signals

std::atomic<int> handler_calls{0};
std::atomic<int> handler_signal{0};
std::atomic<int> info_signal{0};

void signal_handler(int sig)
{
	handler_calls++;
	handler_signal = sig;
}

void info_handler(int sig, siginfo_t *info, void *)
{
	info_signal = info ? info->si_signo : -sig;
}

void test_signals()
{
	group("signals");

	struct sigaction action {};
	action.sa_handler = signal_handler;
	sigemptyset(&action.sa_mask);
	CHECK("sigaction(SIGUSR1)", sigaction(SIGUSR1, &action, nullptr) == 0, "errno %d", errno);
	CHECK("kill(getpid(), SIGUSR1) runs the handler", kill(getpid(), SIGUSR1) == 0 && handler_calls.load() == 1
	      && handler_signal.load() == SIGUSR1, "%d calls, signal %d", handler_calls.load(), handler_signal.load());

	struct sigaction previous {};
	struct sigaction ignore {};
	ignore.sa_handler = SIG_IGN;
	sigaction(SIGUSR1, &ignore, &previous);
	CHECK("sigaction() returns the previous action", previous.sa_handler == signal_handler, "different");
	CHECK("kill() of an ignored signal does nothing", kill(getpid(), SIGUSR1) == 0 && handler_calls.load() == 1, "handler ran");

	struct sigaction with_info {};
	with_info.sa_sigaction = info_handler;
	with_info.sa_flags = SA_SIGINFO;
	sigaction(SIGUSR2, &with_info, nullptr);
	CHECK("SA_SIGINFO handlers get si_signo", kill(getpid(), SIGUSR2) == 0 && info_signal.load() == SIGUSR2, "si_signo %d",
	      info_signal.load());

	CHECK("kill(getpid(), 0)", kill(getpid(), 0) == 0, "errno %d", errno);
	CHECK("kill(getpid(), SIGCONT) without a handler is ignored", kill(getpid(), SIGCONT) == 0, "errno %d", errno);
	errno = 0;
	int result = kill(0x7ffffff0, 0);
	CHECK("kill() of a missing process fails with ESRCH", result == -1 && errno == ESRCH, "returned %d, errno %d", result,
	      errno);
	errno = 0;
	result = sigaction(SIGKILL, &action, nullptr);
	CHECK("sigaction(SIGKILL) fails with EINVAL", result == -1 && errno == EINVAL, "returned %d, errno %d", result, errno);
	errno = 0;
	result = sigaction(65, &action, nullptr);
	CHECK("sigaction() of an invalid signal fails with EINVAL", result == -1 && errno == EINVAL, "returned %d, errno %d",
	      result, errno);

	sigset_t block, old, now;
	sigemptyset(&block);
	sigaddset(&block, SIGUSR1);
	sigprocmask(SIG_BLOCK, &block, &old);
	sigprocmask(SIG_SETMASK, nullptr, &now);
	const bool blocked = sigismember(&now, SIGUSR1) == 1;
	sigprocmask(SIG_SETMASK, &old, nullptr);
	sigprocmask(SIG_SETMASK, nullptr, &now);
	CHECK("sigprocmask() keeps the mask", blocked && sigismember(&now, SIGUSR1) == 0, "mask not kept");

	struct sigaction restore {};
	restore.sa_handler = SIG_DFL;
	sigaction(SIGUSR1, &restore, nullptr);
	sigaction(SIGUSR2, &restore, nullptr);

	// another process: kill(SIGTERM) ends it with 128 + 15
	PROCESS_INFORMATION child{};

	if (run_child("sleep", CREATE_NO_WINDOW, &child) == 0) {
		Sleep(100);
		const int killed = kill(static_cast<pid_t>(child.dwProcessId), SIGTERM);
		WaitForSingleObject(child.hProcess, 5000);
		DWORD code = 0;
		GetExitCodeProcess(child.hProcess, &code);
		CloseHandle(child.hThread);
		CloseHandle(child.hProcess);
		CHECK("kill(pid, SIGTERM) ends another process", killed == 0 && code == 128 + SIGTERM, "kill %d, exit code %lu", killed,
		      code);

	} else {
		SKIP("kill(pid, SIGTERM) ends another process", "could not start the child");
	}

	// another process on this console: a console break reaches its SIGINT handler
	DWORD console_processes[4];

	if (GetConsoleProcessList(console_processes, 4) == 0) {
		SKIP("a console break runs the SIGINT handler of another process", "no console");

	} else if (run_child("sigint", CREATE_NEW_PROCESS_GROUP, &child) == 0) {
		Sleep(500);
		const BOOL sent = GenerateConsoleCtrlEvent(CTRL_BREAK_EVENT, child.dwProcessId);
		WaitForSingleObject(child.hProcess, 10000);
		DWORD code = 99;
		GetExitCodeProcess(child.hProcess, &code);
		CloseHandle(child.hThread);
		CloseHandle(child.hProcess);

		if (sent) {
			CHECK("a console break runs the SIGINT handler of another process", code == 0, "child exit code %lu", code);

		} else {
			SKIP("a console break runs the SIGINT handler of another process", "GenerateConsoleCtrlEvent failed (%lu)",
			     GetLastError());
		}
	}
}

// ---------------------------------------------------------------- strings

void test_strings()
{
	group("strings and paths");

	char list[] = "a,b,,c";
	char *cursor = list;
	std::vector<std::string> parts;

	while (char *part = strsep(&cursor, ",")) {
		parts.push_back(part);
	}

	CHECK("strsep()", parts.size() == 4 && parts[0] == "a" && parts[1] == "b" && parts[2].empty() && parts[3] == "c",
	      "%zu parts", parts.size());
	char *copy = strndup("abcdef", 3);
	CHECK("strndup()", copy && strcmp(copy, "abc") == 0, "'%s'", copy ? copy : "(null)");
	free(copy);

	static const struct {
		const char *path;
		const char *dir;
		const char *base;
	} cases[] = {
		{"/usr/lib", "/usr", "lib"},
		{"/usr/", "/", "usr"},
		{"usr", ".", "usr"},
		{"/", "/", "/"},
		{"C:/x/y", "C:/x", "y"},
		{"C:/x", "C:/", "x"},
		{"a/b//", "a", "b"},
	};

	int wrong = 0;

	for (const auto &item : cases) {
		char dir_buffer[64];
		char base_buffer[64];
		snprintf(dir_buffer, sizeof(dir_buffer), "%s", item.path);
		snprintf(base_buffer, sizeof(base_buffer), "%s", item.path);
		const char *dir = dirname(dir_buffer);
		const char *base = basename(base_buffer);

		if (strcmp(dir, item.dir) != 0 || strcmp(base, item.base) != 0) {
			wrong++;
			INFO("dirname/basename(\"%s\") = \"%s\", \"%s\"; expected \"%s\", \"%s\"", item.path, dir, base, item.dir, item.base);
		}
	}

	CHECK("dirname() and basename()", wrong == 0, "%d of %zu wrong", wrong, sizeof(cases) / sizeof(cases[0]));

	char tokens[] = "x y";
	char *save = nullptr;
	const char *first = strtok_r(tokens, " ", &save);
	const char *second = strtok_r(nullptr, " ", &save);
	CHECK("strtok_r()", first && second && strcmp(first, "x") == 0 && strcmp(second, "y") == 0, "failed");
}

// ---------------------------------------------------------------- child process modes

int child_main(int argc, char **argv)
{
	const std::string mode = argv[2];

	if (mode == "sleep") {
		Sleep(30000);
		return 0;
	}

	if (mode == "sigint") {
		static std::atomic<bool> interrupted{false};
		struct sigaction action {};
		action.sa_handler = [](int) { interrupted = true; };
		sigaction(SIGINT, &action, nullptr);
		const long long end = qpc_us() + 8000000;

		while (!interrupted.load() && qpc_us() < end) {
			Sleep(10);
		}

		return interrupted.load() ? 0 : 1;
	}

	if (argc < 4) {
		return 98;
	}

	const int fd = open(argv[3], O_RDWR);

	if (fd < 0) {
		return 10;
	}

	if (mode == "flock-ex" || mode == "flock-sh") {
		const int operation = (mode == "flock-ex" ? LOCK_EX : LOCK_SH) | LOCK_NB;
		return flock(fd, operation) == 0 ? 0 : (errno == EWOULDBLOCK ? 1 : 2);
	}

	struct flock lock {};

	lock.l_type = F_WRLCK;

	lock.l_whence = SEEK_SET;

	if (mode == "setlk") {
		lock.l_start = argc > 4 ? atol(argv[4]) : 0;
		lock.l_len = argc > 5 ? atol(argv[5]) : 0;
		return fcntl(fd, F_SETLK, &lock) == 0 ? 0 : ((errno == EAGAIN || errno == EACCES) ? 1 : 2);
	}

	if (mode == "getlk") {
		if (fcntl(fd, F_GETLK, &lock) != 0) {
			return 2;
		}

		return lock.l_type == F_UNLCK ? 0 : 1;
	}

	return 99;
}

} // namespace

int main(int argc, char **argv)
{
	if (argc >= 3 && strcmp(argv[1], "--child") == 0) {
		return child_main(argc, argv);
	}

	setvbuf(stdout, nullptr, _IONBF, 0);
	GetModuleFileNameA(nullptr, exe_path, sizeof(exe_path));
	const bool with_load = !(argc >= 2 && strcmp(argv[1], "--no-load") == 0);

	char cwd[PATH_MAX] = "";
	getcwd(cwd, sizeof(cwd));
	work_dir = std::string(cwd) + "/px4_windows_test_" + std::to_string(getpid());
	std::replace(work_dir.begin(), work_dir.end(), '\\', '/');
	mkdir(work_dir.c_str(), 0755);

	watchdog_event = CreateEventW(nullptr, FALSE, FALSE, nullptr);
	CreateThread(nullptr, 0, watchdog_main, nullptr, 0, nullptr);

	printf("POSIX layer test, %lu logical processors, work directory %s\n", GetActiveProcessorCount(ALL_PROCESSOR_GROUPS),
	       work_dir.c_str());

	test_clocks();
	test_sleep();
	test_kill();
	test_mutex();
	test_rwlock();
	test_cond();
	test_semaphores();
	test_threads();
	test_pipes();
	test_sockets();
	test_files();
	test_directories();
	test_locks();
	test_paths_and_environment();
	test_signals();
	test_strings();

	if (with_load) {
		const unsigned busy = 2 * GetActiveProcessorCount(ALL_PROCESSOR_GROUPS);
		printf("\nStarting %u busy threads\n", busy);
		CpuLoad load;
		load.start(busy);
		loaded = true;
		test_sleep();
		test_kill();
		test_mutex();
		test_rwlock();
		test_cond();
		test_semaphores();
		test_threads();
		test_pipes();
		test_sockets();
		loaded = false;
		load.stop();
	}

	remove_tree(widen(work_dir));

	int pass = 0;
	int fail = 0;
	int known = 0;
	int skip = 0;
	printf("\n%-44s %5s %5s %6s %5s\n", "group", "pass", "fail", "known", "skip");

	for (const Group &g : groups) {
		printf("%-44s %5d %5d %6d %5d\n", g.name.c_str(), g.pass, g.fail, g.known, g.skip);
		pass += g.pass;
		fail += g.fail;
		known += g.known;
		skip += g.skip;
	}

	printf("%-44s %5d %5d %6d %5d\n", "total", pass, fail, known, skip);
	printf("%s\n", fail == 0 ? "RESULT: PASS" : "RESULT: FAIL");
	return fail == 0 ? 0 : 1;
}
