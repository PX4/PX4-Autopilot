/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file test_libc.cpp
 *
 * Text, numbers, memory, sorting, options, logging and loading: what <string.h>, <stdlib.h> and small headers offer.
 */

#include "files.h"
#include "reference_gaps.h"

#include <ctype.h>
#include <dlfcn.h>
#ifndef LACKS_ENDIAN
#include <endian.h>
#endif
#include <fnmatch.h>
#include <getopt.h>
#include <libgen.h>
#include <limits.h>
#include <locale.h>
#include <signal.h>
#include <stdint.h>
#include <stdlib.h>
#include <strings.h>
#include <syslog.h>
#include <wchar.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <deque>
#include <functional>
#include <memory>
#include <set>
#include <thread>

using conformance::Fd;
using conformance::Pipe;

namespace
{

/** What a function writes to the standard error output. */
std::string errors_of(const std::function<void()> &function)
{
	Pipe pipe;
	fflush(stderr);
	const Fd saved{dup(STDERR_FILENO)};
	EXPECT_EQ(dup2(pipe.writer, STDERR_FILENO), STDERR_FILENO);
	function();
	fflush(stderr);
	EXPECT_EQ(dup2(saved, STDERR_FILENO), STDERR_FILENO);
	pipe.writer.reset();
	char text[5000] {};
	const ssize_t length = read(pipe.reader, text, sizeof(text) - 1);
	return std::string(text, std::max<ssize_t>(length, 0));
}

int sign(int value) { return (value > 0) - (value < 0); }

} // namespace

TEST(String, CopiesTellWhereTheyEnd)
{
	char text[20];
	EXPECT_EQ(stpcpy(text, "abc"), text + 3);
	EXPECT_STREQ(text, "abc");
	memset(text, '#', sizeof(text));
	EXPECT_EQ(stpncpy(text, "ab", 4), text + 2);
	EXPECT_EQ(std::string(text, 5), std::string("ab\0\0#", 5));
	EXPECT_EQ(stpncpy(text, "abcdef", 3), text + 3);
	EXPECT_EQ(memccpy(text, "a:b", ':', 10), text + 2);
	EXPECT_EQ(memccpy(text, "abc", 'x', 3), nullptr);

#ifndef LACKS_STRLCPY
	// THEN: the bounded ones close the text and return the length that it should have
	EXPECT_EQ(strlcpy(text, "abcdef", 4), 6u);
	EXPECT_STREQ(text, "abc");
	EXPECT_EQ(strlcpy(text, "ab", sizeof(text)), 2u);
	EXPECT_EQ(strlcat(text, "cdef", 5), 6u);
	EXPECT_STREQ(text, "abcd");
	EXPECT_EQ(strlcat(text, "x", 2), 3u);
	EXPECT_EQ(strlcpy(text, "abc", 0), 3u);
	EXPECT_STREQ(text, "abcd");
#endif
}

TEST(String, CopiesCanBeAllocated)
{
	const std::unique_ptr<char, decltype(&free)> whole(strdup("text"), free), part(strndup("text", 2), free), all(strndup("text", 10), free);
	EXPECT_STREQ(whole.get(), "text");
	EXPECT_STREQ(part.get(), "te");
	EXPECT_STREQ(all.get(), "text");
	const char unterminated[] {'a', 'b', 'c'};
	EXPECT_EQ(strnlen(unterminated, 3), 3u);
	EXPECT_EQ(strnlen("ab", 10), 2u);
}

TEST(String, FindsBytes)
{
	const char data[] = "ab\0cdcde";
	EXPECT_EQ(memmem(data, 8, "cd", 2), data + 3);
	EXPECT_EQ(memmem(data, 8, "cde", 3), data + 5);
	EXPECT_EQ(memmem(data, 8, "\0c", 2), data + 2);
	EXPECT_EQ(memmem(data, 8, "x", 1), nullptr);
	EXPECT_EQ(memmem(data, 8, "ab\0cdcdef", 9), nullptr);
#ifndef LACKS_EMPTY_NEEDLE
	EXPECT_EQ(memmem(data, 8, "x", 0), data);
#endif
	EXPECT_EQ(memchr(data, 'd', 8), data + 4);
	EXPECT_EQ(memchr(data, 'd', 4), nullptr);
	EXPECT_EQ(sign(memcmp("ab\x7f", "ab\x80", 3)), -1);

	const char *const text = "/fs/microsd/log";
	EXPECT_EQ(strchr(text, 's'), text + 2);
	EXPECT_EQ(strrchr(text, '/'), text + 11);
	EXPECT_EQ(strchr(text, '\0'), text + 15);
	EXPECT_EQ(strstr(text, "micro"), text + 4);
	EXPECT_EQ(strstr(text, ""), text);
	EXPECT_EQ(strstr(text, "nano"), nullptr);
	EXPECT_EQ(strpbrk(text, "dm"), text + 4);
	EXPECT_EQ(strspn(text, "/fs"), 4u);
	EXPECT_EQ(strcspn(text, "m"), 4u);
	EXPECT_EQ(index(text, 'm'), text + 4);
	EXPECT_EQ(rindex(text, 'l'), text + 12);
}

TEST(String, PairsOfBytesCanBeSwapped)
{
	char swapped[] = "......";
	swab("abcdef", swapped, 4);
	EXPECT_STREQ(swapped, "badc..");

	// WHEN: the count is odd
	// THEN: only the last byte within it is open
	swab("123456", swapped, 3);
	EXPECT_EQ(std::string(swapped, 2) + (swapped + 3), "21c..");

	// WHEN: the count is negative
	volatile ssize_t negative = -2;
	swab("xy", swapped, negative);
	EXPECT_EQ(swapped[0], '2');
}

TEST(String, MovesAndCompares)
{
	char data[] = "0123456789";
	EXPECT_EQ(memmove(data + 2, data, 5), data + 2);
	EXPECT_STREQ(data, "0101234789");
	bcopy(data, data + 1, 4);
	EXPECT_STREQ(data, "0010134789");
	bzero(data, 2);
	EXPECT_EQ(memcmp(data, "\0\0" "10", 4), 0);
	EXPECT_EQ(bcmp("ab", "ab", 2), 0);
	EXPECT_NE(bcmp("ab", "ac", 2), 0);
	EXPECT_EQ(memcpy(data, "xy", 2), data);
	EXPECT_EQ(memset(data, 'z', 3), data);

	char text[10] = "ab";
	EXPECT_EQ(strcat(text, "cd"), text);
	EXPECT_EQ(strncat(text, "efgh", 2), text);
	EXPECT_STREQ(text, "abcdef");
	EXPECT_EQ(sign(strcmp("abc", "abd")), -1);
	EXPECT_EQ(sign(strncmp("abc", "abd", 2)), 0);
	EXPECT_EQ(strcpy(text, "x"), text);
	const std::string longer = "abcdef";
	strncpy(text, longer.c_str(), 3);
	EXPECT_EQ(std::string(text, 4), "abcd");
	EXPECT_EQ(strlen(text), 6u);
	EXPECT_EQ(sign(strcoll("abc", "abd")), -1);
	char transformed[10];
	EXPECT_EQ(strxfrm(transformed, "abc", sizeof(transformed)), 3u);

	// THEN: case can be left out
	EXPECT_EQ(strcasecmp("MAVLink", "mavlink"), 0);
	EXPECT_EQ(sign(strcasecmp("a", "B")), -1);
	EXPECT_EQ(sign(strcasecmp("_", "A")), -1);
	EXPECT_EQ(strncasecmp("LOG1", "log2", 3), 0);
	EXPECT_EQ(sign(strncasecmp("LOG1", "log2", 4)), -1);
	EXPECT_EQ(strncasecmp("a", "b", 0), 0);
}

TEST(String, IsTakenApart)
{
	// GIVEN: two texts that are split at the same time
	char outer[] = "a:1;b:2", inner_saved[1] {};
	char *outer_state = nullptr;
	std::string result;

	for (char *part = strtok_r(outer, ";", &outer_state); part; part = strtok_r(nullptr, ";", &outer_state)) {
		char *inner_state = inner_saved;

		for (char *item = strtok_r(part, ":", &inner_state); item; item = strtok_r(nullptr, ":", &inner_state)) {
			result += std::string("[") + item + "]";
		}
	}

	EXPECT_EQ(result, "[a][1][b][2]");
	char text[] = ",,a,,b,";
	EXPECT_STREQ(strtok(text, ","), "a");
	EXPECT_STREQ(strtok(nullptr, ","), "b");
	EXPECT_EQ(strtok(nullptr, ","), nullptr);

	// THEN: strsep() keeps empty parts
	char fields[] = "a,,b";
	char *rest = fields;
	EXPECT_STREQ(strsep(&rest, ","), "a");
	EXPECT_STREQ(strsep(&rest, ","), "");
	EXPECT_STREQ(strsep(&rest, ","), "b");
	EXPECT_EQ(rest, nullptr);
	EXPECT_EQ(strsep(&rest, ","), nullptr);
}

TEST(String, ErrorsAndSignalsHaveTexts)
{
	// THEN: every error of POSIX has a text of its own
	std::set<std::string> texts;
	const int errors[] {E2BIG, EACCES, EADDRINUSE, EADDRNOTAVAIL, EAFNOSUPPORT, EAGAIN, EALREADY, EBADF, EBADMSG, EBUSY, ECANCELED, ECHILD,
			    ECONNABORTED, ECONNREFUSED, ECONNRESET, EDEADLK, EDESTADDRREQ, EDOM, EEXIST, EFAULT, EFBIG, EHOSTUNREACH, EIDRM, EILSEQ, EINPROGRESS,
			    EINTR, EINVAL, EIO, EISCONN, EISDIR, ELOOP, EMFILE, EMLINK, EMSGSIZE, ENAMETOOLONG, ENETDOWN, ENETRESET, ENETUNREACH, ENFILE,
			    ENOBUFS, ENODEV, ENOENT, ENOEXEC, ENOLCK, ENOMEM, ENOMSG, ENOPROTOOPT, ENOSPC, ENOSYS, ENOTCONN, ENOTDIR, ENOTEMPTY, ENOTRECOVERABLE,
			    ENOTSOCK, ENOTSUP, ENOTTY, ENXIO, EOVERFLOW, EOWNERDEAD, EPERM, EPIPE, EPROTO, EPROTONOSUPPORT, EPROTOTYPE, ERANGE, EROFS, ESPIPE,
			    ESRCH, ETIMEDOUT, ETXTBSY, EXDEV
			   };

	for (int error : errors) {
		const std::string text = strerror(error);
		EXPECT_NE(text, "") << error;
		EXPECT_EQ(text.find("nknown"), std::string::npos) << error << " " << text;
		EXPECT_TRUE(texts.insert(text).second) << error << " " << text;
	}

	EXPECT_STRNE(strerror(0), "");
	EXPECT_STRNE(strerror(99999), "");
	const std::string interrupt = strsignal(SIGINT);
	EXPECT_NE(interrupt, "");
	EXPECT_NE(interrupt, strsignal(SIGTERM));
}

#ifndef LACKS_POSIX_STRERROR_R
TEST(String, TheReentrantTextOfAnErrorFitsOrFails)
{
	char text[200];
	EXPECT_EQ(strerror_r(ENOENT, text, sizeof(text)), 0);
	EXPECT_STREQ(text, strerror(ENOENT));
	EXPECT_EQ(strerror_r(ENOENT, text, 4), ERANGE);
}
#endif

TEST(String, CharactersHaveKinds)
{
	const struct {
		int (*test)(int);
		const char *members;
	} kinds[] {
		{isdigit, "0123456789"}, {isxdigit, "0123456789abcdefABCDEF"}, {islower, "abcdefghijklmnopqrstuvwxyz"}, {isupper, "ABCDEFGHIJKLMNOPQRSTUVWXYZ"},
		{isspace, " \t\n\v\f\r"}, {isblank, " \t"}, {ispunct, "!\"#$%&'()*+,-./:;<=>?@[\\]^_`{|}~"},
	};

	for (int c = 0; c < 128; c++) {
		for (const auto &kind : kinds) {
			EXPECT_EQ(kind.test(c) != 0, c != 0 && strchr(kind.members, c) != nullptr) << c;
		}

		EXPECT_EQ(isalpha(c) != 0, islower(c) || isupper(c)) << c;
		EXPECT_EQ(isalnum(c) != 0, isalpha(c) || isdigit(c)) << c;
		EXPECT_EQ(isgraph(c) != 0, isalnum(c) || ispunct(c)) << c;
		EXPECT_EQ(isprint(c) != 0, isgraph(c) || c == ' ') << c;
		EXPECT_EQ(iscntrl(c) != 0, !isprint(c)) << c;
		EXPECT_EQ(toupper(c), islower(c) ? c - 32 : c);
		EXPECT_EQ(tolower(c), isupper(c) ? c + 32 : c);
	}

	EXPECT_FALSE(isalpha(EOF) || isprint(EOF));
}

#ifdef LC_ALL_MASK
TEST(Locale, FunctionsCanTakeOne)
{
	const locale_t c = newlocale(LC_ALL_MASK, "C", static_cast<locale_t>(nullptr));
	ASSERT_NE(c, static_cast<locale_t>(nullptr));

	for (int i = 0; i < 128; i++) {
		EXPECT_EQ(isalnum_l(i, c) != 0, isalnum(i) != 0);
		EXPECT_EQ(isalpha_l(i, c) != 0, isalpha(i) != 0);
		EXPECT_EQ(isblank_l(i, c) != 0, isblank(i) != 0);
		EXPECT_EQ(iscntrl_l(i, c) != 0, iscntrl(i) != 0);
		EXPECT_EQ(isdigit_l(i, c) != 0, isdigit(i) != 0);
		EXPECT_EQ(isgraph_l(i, c) != 0, isgraph(i) != 0);
		EXPECT_EQ(islower_l(i, c) != 0, islower(i) != 0);
		EXPECT_EQ(isprint_l(i, c) != 0, isprint(i) != 0);
		EXPECT_EQ(ispunct_l(i, c) != 0, ispunct(i) != 0);
		EXPECT_EQ(isspace_l(i, c) != 0, isspace(i) != 0);
		EXPECT_EQ(isupper_l(i, c) != 0, isupper(i) != 0);
		EXPECT_EQ(isxdigit_l(i, c) != 0, isxdigit(i) != 0);
		EXPECT_EQ(tolower_l(i, c), tolower(i));
		EXPECT_EQ(toupper_l(i, c), toupper(i));
	}

	EXPECT_EQ(strcasecmp_l("ABC", "abc", c), 0);
	EXPECT_EQ(strncasecmp_l("ABx", "aby", 2, c), 0);
	EXPECT_EQ(sign(strcoll_l("a", "b", c)), -1);
	char text[100];
	EXPECT_EQ(strxfrm_l(text, "abc", sizeof(text), c), 3u);
#ifndef LACKS_STRERROR_L
	EXPECT_STREQ(strerror_l(ENOENT, c), strerror(ENOENT));
#endif
	tm value {};
	value.tm_mday = 1;
	EXPECT_EQ(strftime_l(text, sizeof(text), "%d", &value, c), 2u);
	freelocale(c);
}
#endif

TEST(Locale, TheProgramStartsInThatOfC)
{
	EXPECT_STREQ(setlocale(LC_ALL, nullptr), "C");
	EXPECT_STREQ(localeconv()->decimal_point, ".");
	EXPECT_EQ(setlocale(LC_ALL, "conformance"), nullptr);
	EXPECT_STREQ(setlocale(LC_ALL, "C"), "C");

	wchar_t wide[4] {};
	char narrow[4] {};
	EXPECT_EQ(mblen("a", 1), 1);
	EXPECT_EQ(mbtowc(wide, "b", 1), 1);
	EXPECT_EQ(wide[0], L'b');
	EXPECT_EQ(wctomb(narrow, L'c'), 1);
	EXPECT_EQ(narrow[0], 'c');
	EXPECT_ERRNO(wctomb(narrow, L'\x20ac'), EILSEQ);
	EXPECT_EQ(mbstowcs(wide, "abc", 4), 3u);
	EXPECT_EQ(wcstombs(narrow, L"xyz", 4), 3u);
	EXPECT_STREQ(narrow, "xyz");
}

TEST(Number, TextIsRead)
{
	char *end = nullptr;
	const char *const text = "  -12abc";
	EXPECT_EQ(strtol(text, &end, 10), -12);
	EXPECT_EQ(end, text + 5);
	EXPECT_EQ(strtol("0x1F", nullptr, 0), 31);
	EXPECT_EQ(strtol("017", nullptr, 0), 15);
	EXPECT_EQ(strtoul("ffffffff", nullptr, 16), 0xffffffffu);
	EXPECT_EQ(strtoll("-9223372036854775808", nullptr, 10), INT64_MIN);
	EXPECT_EQ(strtoull("18446744073709551615", nullptr, 10), UINT64_MAX);
	errno = 0;
	EXPECT_EQ(strtol("99999999999999999999", nullptr, 10), LONG_MAX);
	EXPECT_EQ(errno, ERANGE);
	errno = 0;
	EXPECT_EQ(strtoull("99999999999999999999", nullptr, 10), UINT64_MAX);
	EXPECT_EQ(errno, ERANGE);
	EXPECT_EQ(strtol("none", &end, 10), 0);
	EXPECT_DOUBLE_EQ(strtod("1.5e3xyz", &end), 1500);
	EXPECT_STREQ(end, "xyz");
	EXPECT_FLOAT_EQ(strtof("-0.25", nullptr), -0.25f);
	EXPECT_DOUBLE_EQ(static_cast<double>(strtold("0x1.8p1", nullptr)), 3);
	EXPECT_TRUE(std::isinf(strtod("inf", nullptr)) && std::isnan(strtod("nan", nullptr)));
	EXPECT_EQ(atoi("42x"), 42);
	EXPECT_EQ(atol("-7"), -7);
	EXPECT_EQ(atoll("123456789012"), 123456789012);
	EXPECT_DOUBLE_EQ(atof("2.5"), 2.5);
	EXPECT_EQ(abs(-3) + labs(-4L) + llabs(-5LL), 12);
	EXPECT_EQ(div(-7, 2).rem, -1);
	EXPECT_EQ(ldiv(7L, 2L).quot, 3);
	EXPECT_EQ(lldiv(-9LL, 4LL).quot, -2);
}

TEST(Number, BitsAreFound)
{
	EXPECT_EQ(ffs(0), 0);
	EXPECT_EQ(ffs(1), 1);
	EXPECT_EQ(ffs(INT_MIN), 32);
	EXPECT_EQ(ffsl(0L), 0);
	EXPECT_EQ(ffsl(2L), 2);
	EXPECT_EQ(ffsll(1LL << 40), 41);
}

#ifndef LACKS_ENDIAN
TEST(Number, ByteOrderCanBeChosen)
{
	const uint64_t value = 0x0102030405060708;
	const uint64_t big = htobe64(value), little = htole64(value);
	EXPECT_EQ(memcmp(&big, "\x01\x02\x03\x04\x05\x06\x07\x08", 8), 0);
	EXPECT_EQ(memcmp(&little, "\x08\x07\x06\x05\x04\x03\x02\x01", 8), 0);
	EXPECT_EQ(be64toh(big), value);
	EXPECT_EQ(le64toh(little), value);
	const uint32_t big32 = htobe32(0x01020304);
	const uint16_t little16 = htole16(0x0102);
	EXPECT_EQ(memcmp(&big32, "\x01\x02\x03\x04", 4), 0);
	EXPECT_EQ(memcmp(&little16, "\x02\x01", 2), 0);
	EXPECT_EQ(be32toh(big32) + le32toh(htole32(1)) + be16toh(htobe16(2)) + le16toh(little16), 0x01020304u + 1 + 2 + 0x0102);
}
#endif

TEST(Number, RandomSequencesCanBeRepeated)
{
	srandom(1);
	const long first = random(), second = random();
	EXPECT_NE(first, second);
	srandom(1);
	EXPECT_EQ(random(), first);
	EXPECT_EQ(random(), second);
	long highest = 0;

	for (int i = 0; i < 1000; i++) {
		const long value = random();
		EXPECT_GE(value, 0);
		highest = std::max(highest, value);
	}

	// THEN: the values use 31 bits
	EXPECT_GT(highest, 1L << 30);
	EXPECT_LE(highest, 0x7fffffffL);

	unsigned state = 5, same = 5;
	EXPECT_EQ(rand_r(&state), rand_r(&same));
	EXPECT_EQ(state, same);
	srand(3);
	const int value = rand();
	srand(3);

	// THEN: the sequence belongs to the process, and not to the thread that has chosen it
	std::thread([value] { EXPECT_EQ(rand(), value); }).join();
	EXPECT_GE(RAND_MAX, 32767);
	int largest = 0;

	for (int i = 0; i < 1000; i++) {
		largest = std::max(largest, rand());
	}

	// THEN: they reach as far as RAND_MAX promises
	EXPECT_GT(largest, RAND_MAX / 2);
}

TEST(Memory, IsGivenOutAndTakenBack)
{
	char *const cleared = static_cast<char *>(calloc(100, 10));
	ASSERT_NE(cleared, nullptr);
	EXPECT_EQ(std::count(cleared, cleared + 1000, '\0'), 1000);
	strcpy(cleared, "kept");
	char *const larger = static_cast<char *>(realloc(cleared, 100000));
	ASSERT_NE(larger, nullptr);
	EXPECT_STREQ(larger, "kept");
	EXPECT_EQ(reinterpret_cast<uintptr_t>(larger) % alignof(max_align_t), 0u);
	free(larger);
	free(nullptr);

	// THEN: a size that overflows is an error
	volatile size_t half = SIZE_MAX / 2 + 1;
	EXPECT_NULL_ERRNO(calloc(half, 2), ENOMEM);
	EXPECT_NULL_ERRNO(malloc(half), ENOMEM);
#ifndef LACKS_REALLOCARRAY
	EXPECT_NULL_ERRNO(reallocarray(nullptr, half, 2), ENOMEM);
	void *const array = reallocarray(nullptr, 10, 10);
	EXPECT_NE(array, nullptr);
	free(array);
#endif
}

TEST(Memory, CanHaveAnAlignment)
{
	void *memory = nullptr;

	for (size_t alignment : {sizeof(void *), size_t(16), size_t(64), size_t(4096)}) {
		SCOPED_TRACE(alignment);

		// THEN: posix_memalign() can do each of them
		memory = nullptr;
		EXPECT_EQ(posix_memalign(&memory, alignment, 100), 0);

		if (memory) {
			EXPECT_EQ(reinterpret_cast<uintptr_t>(memory) % alignment, 0u);
			memset(memory, 1, 100);
			free(memory);
		}

		// THEN: aligned_alloc() may refuse those that no type has
		errno = 0;
		memory = aligned_alloc(alignment, 2 * alignment);

		if (memory) {
			EXPECT_EQ(reinterpret_cast<uintptr_t>(memory) % alignment, 0u);
			memset(memory, 1, 2 * alignment);
			free(memory);

		} else {
			EXPECT_EQ(errno, EINVAL);
			EXPECT_GT(alignment, alignof(std::max_align_t));
		}
	}

	EXPECT_EQ(posix_memalign(&memory, 3, 100), EINVAL);
	EXPECT_EQ(posix_memalign(&memory, 0, 100), EINVAL);
}

TEST(Sorting, OrdersAndFinds)
{
	int numbers[] {5, 3, 9, 1, 7, 3};
	const auto ascending = [](const void *a, const void *b) { return *static_cast<const int *>(a) - *static_cast<const int *>(b); };
	qsort(numbers, 6, sizeof(int), ascending);
	EXPECT_TRUE(std::is_sorted(numbers, numbers + 6));
	int wanted = 7;
	EXPECT_EQ(bsearch(&wanted, numbers, 6, sizeof(int), ascending), numbers + 4);
	wanted = 8;
	EXPECT_EQ(bsearch(&wanted, numbers, 6, sizeof(int), ascending), nullptr);

#ifndef LACKS_POSIX_QSORT_R
	// THEN: a comparison can have an argument
	int direction = -1;
	qsort_r(numbers, 6, sizeof(int), [](const void *a, const void *b, void *factor) {
		return *static_cast<int *>(factor) * (*static_cast<const int *>(a) - *static_cast<const int *>(b));
	}, &direction);
	EXPECT_TRUE(std::is_sorted(numbers, numbers + 6, std::greater<>()));
#endif
}

TEST(Environment, VariablesCanBeSetAndRemoved)
{
	EXPECT_EQ(getenv("CONFORMANCE_X"), nullptr);
	EXPECT_EQ(setenv("CONFORMANCE_X", "one", 0), 0);
	EXPECT_STREQ(getenv("CONFORMANCE_X"), "one");
	EXPECT_EQ(setenv("CONFORMANCE_X", "two", 0), 0);
	EXPECT_STREQ(getenv("CONFORMANCE_X"), "one");
	EXPECT_EQ(setenv("CONFORMANCE_X", "two=\xc3\xa9", 1), 0);
	EXPECT_STREQ(getenv("CONFORMANCE_X"), "two=\xc3\xa9");
#ifndef LACKS_SECURE_GETENV
	EXPECT_STREQ(secure_getenv("CONFORMANCE_X"), "two=\xc3\xa9");
#endif

	// THEN: an empty value is a value
	EXPECT_EQ(setenv("CONFORMANCE_X", "", 1), 0);
	ASSERT_NE(getenv("CONFORMANCE_X"), nullptr);
	EXPECT_STREQ(getenv("CONFORMANCE_X"), "");
	EXPECT_EQ(unsetenv("CONFORMANCE_X"), 0);
	EXPECT_EQ(unsetenv("CONFORMANCE_X"), 0);
	EXPECT_EQ(getenv("CONFORMANCE_X"), nullptr);

	EXPECT_ERRNO(setenv("A=B", "x", 1), EINVAL);
	EXPECT_ERRNO(setenv("", "x", 1), EINVAL);
	EXPECT_ERRNO(unsetenv("A=B"), EINVAL);
	EXPECT_ERRNO(unsetenv(""), EINVAL);

	static char assignment[] = "CONFORMANCE_Y=put";
	EXPECT_EQ(putenv(assignment), 0);
	EXPECT_STREQ(getenv("CONFORMANCE_Y"), "put");
	EXPECT_EQ(unsetenv("CONFORMANCE_Y"), 0);
}

/** The arguments as main() has them. They stay valid, because getopt() of glibc remembers its place in the last one. */
static std::vector<char *> argv_of(const std::vector<std::string> &arguments)
{
	static std::deque<std::string> kept;
	std::vector<char *> argv;
	argv.reserve(arguments.size() + 1);

	for (const std::string &argument : arguments) {
		argv.push_back(kept.emplace_back(argument).data());
	}

	argv.push_back(nullptr);
	return argv;
}

TEST(Options, AreReadOneByOne)
{
	const auto parse = [](const std::vector<std::string> &arguments, const char *letters) {
		const std::vector<char *> argv = argv_of(arguments);
		std::string result;
		int option;
		optind = 1;

		while ((option = getopt(static_cast<int>(arguments.size()), argv.data(), letters)) != -1) {
			result += static_cast<char>(option);
			result += option == '?' || option == ':' ? std::string(1, static_cast<char>(optopt)) : optarg ? "=" + std::string(optarg) : "";
			result += ' ';
			optarg = nullptr;
		}

		// The index may be one too large when the argument of the last option is missing
		return result + "| " + (optind < static_cast<int>(arguments.size()) ? std::to_string(optind) : "end");
	};
	opterr = 0;

	EXPECT_EQ(parse({"px4", "-d", "-i", "3", "etc"}, "di:"), "d i=3 | 4");
	EXPECT_EQ(parse({"px4", "-di3", "etc"}, "di:"), "d i=3 | 2");
	EXPECT_EQ(parse({"px4", "-d", "--", "-i"}, "di:"), "d | 3");
	EXPECT_EQ(parse({"px4", "-x", "-d"}, "di:"), "?x d | end");
	EXPECT_EQ(parse({"px4", "-i"}, "di:"), "?i | end");
	EXPECT_EQ(parse({"px4", "-i"}, ":di:"), ":i | end");
	EXPECT_EQ(parse({"px4", "-"}, "d"), "| 1");

	// THEN: a mistake is reported unless that is switched off
	opterr = 1;
	EXPECT_NE(errors_of([&] { parse({"px4", "-x"}, "d"); }).find('x'), std::string::npos);
	EXPECT_EQ(errors_of([&] { parse({"px4", "-x"}, ":d"); }), "");
}

TEST(Options, CanBeWords)
{
	int flag = 0;
	const option words[] {{"name", required_argument, nullptr, 'n'}, {"level", optional_argument, nullptr, 'l'}, {"verbose", no_argument, &flag, 7},
		{nullptr, 0, nullptr, 0}
	};
	const auto parse = [&](const std::vector<std::string> &arguments) {
		const std::vector<char *> argv = argv_of(arguments);
		std::string result;
		int found, position = -1;
		optind = 1;
		opterr = 0;
		optarg = nullptr;

		while ((found = getopt_long(static_cast<int>(arguments.size()), argv.data(), "n:v", words, &position)) != -1) {
			result += found == 0 ? "0" : std::string(1, static_cast<char>(found));
			result += optarg ? "=" + std::string(optarg) + " " : " ";
			optarg = nullptr;
		}

		return result + "| " + (argv[optind] ? argv[optind] : "");
	};

	EXPECT_EQ(parse({"px4", "--name=x", "--name", "y", "-n", "z"}), "n=x n=y n=z | ");
	EXPECT_EQ(parse({"px4", "--level", "--level=3"}), "l l=3 | ");
	EXPECT_EQ(parse({"px4", "--verbose", "rest"}), "0 | rest");
	EXPECT_EQ(flag, 7);

	// THEN: a word can be shortened as long as it is unique
	EXPECT_EQ(parse({"px4", "--na", "x"}), "n=x | ");
	EXPECT_EQ(parse({"px4", "--unknown"}), "? | ");
	EXPECT_EQ(parse({"px4", "--name"}), "? | ");
}

TEST(Options, CanBeListsInOneArgument)
{
	// GIVEN: the example of the standard
	char ro[] = "ro", rsize[] = "rsize";
	char *const tokens[] {ro, rsize, nullptr};
	char list[] = "ro,rsize=512,other=5";
	char *rest = list, *value = nullptr;
	EXPECT_EQ(getsubopt(&rest, tokens, &value), 0);
	EXPECT_EQ(value, nullptr);
	EXPECT_EQ(getsubopt(&rest, tokens, &value), 1);
	EXPECT_STREQ(value, "512");
	EXPECT_EQ(getsubopt(&rest, tokens, &value), -1);
	EXPECT_EQ(*rest, '\0');
}

TEST(Path, HasADirectoryAndAName)
{
	// GIVEN: the examples of the standard
	const struct {
		const char *path, *directory, *name;
	} examples[] {
		{"/usr/lib", "/usr", "lib"}, {"/usr/", "/", "usr"}, {"usr", ".", "usr"}, {"/", "/", "/"}, {".", ".", "."}, {"..", ".", ".."},
		{"/usr/lib//", "/usr", "lib"}, {"a/b", "a", "b"}, {"", ".", "."}, {"//a", "/", "a"}, {"a\\b/c\\", "a\\b", "c\\"},
	};

	for (const auto &example : examples) {
		char first[20], second[20];
		strcpy(first, example.path);
		strcpy(second, example.path);
		const std::string directory = dirname(first);
		EXPECT_EQ(directory == "//" ? "/" : directory, example.directory) << example.path;
		EXPECT_STREQ(basename(second), example.name) << example.path;
	}

	char *volatile nothing = nullptr;
	EXPECT_STREQ(basename(nothing), ".");
	EXPECT_STREQ(dirname(nothing), ".");
}

TEST(Path, MatchesPatterns)
{
	EXPECT_EQ(fnmatch("*.ulg", "log.ulg", 0), 0);
	EXPECT_EQ(fnmatch("l?g.[tu]l[!x]", "log.ulg", 0), 0);
	EXPECT_EQ(fnmatch("*.ulg", "log.txt", 0), FNM_NOMATCH);
	EXPECT_EQ(fnmatch("a*c", "a/b/c", 0), 0);
	EXPECT_EQ(fnmatch("a*c", "a/b/c", FNM_PATHNAME), FNM_NOMATCH);
	EXPECT_EQ(fnmatch("a/*/c", "a/b/c", FNM_PATHNAME), 0);
	EXPECT_EQ(fnmatch("*", ".hidden", 0), 0);
	EXPECT_EQ(fnmatch("*", ".hidden", FNM_PERIOD), FNM_NOMATCH);
	EXPECT_EQ(fnmatch("a\\*", "a*", 0), 0);
	EXPECT_EQ(fnmatch("a\\*", "ab", 0), FNM_NOMATCH);
	EXPECT_EQ(fnmatch("a\\*", "a\\b", FNM_NOESCAPE), 0);
	EXPECT_EQ(fnmatch("[[:digit:]]*", "7up", 0), 0);
	EXPECT_EQ(fnmatch("LOG*", "log1", 0), FNM_NOMATCH);
}

TEST(Syslog, WritesToTheErrorOutputIfAsked)
{
	// GIVEN: a log with a name, the number of the process and a copy on the error output
	openlog("conformance", LOG_PERROR | LOG_PID, LOG_USER);
	const std::string format = "value %d, error %m, %s";
	const std::string text = errors_of([&] {
		errno = ENOENT;
		syslog(LOG_WARNING, format.c_str(), 42, "end");
	});
	EXPECT_NE(text.find("conformance[" + std::to_string(getpid()) + "]"), std::string::npos) << text;
	EXPECT_NE(text.find(": value 42, error " + std::string(strerror(ENOENT)) + ", end\n"), std::string::npos) << text;

	// WHEN: only important messages are wanted
	const int before = setlogmask(LOG_UPTO(LOG_ERR));
	EXPECT_EQ(setlogmask(0), LOG_UPTO(LOG_ERR));
	EXPECT_EQ(errors_of([] { syslog(LOG_INFO, "not important"); }), "");
	EXPECT_NE(errors_of([] { syslog(LOG_CRIT, "important"); }), "");
	setlogmask(before);
	closelog();

	// THEN: the log can be opened again under another name
	openlog("other", LOG_PERROR, LOG_USER);
	const std::string other = errors_of([] { syslog(LOG_ERR, "text"); });
	EXPECT_NE(other.find("other"), std::string::npos) << other;
	EXPECT_NE(other.find(": text\n"), std::string::npos) << other;
	closelog();
}

TEST(Library, TheProgramKnowsItsOwnFunctions)
{
	// WHEN: functions are looked up in everything that is loaded
	void *const all = dlopen(nullptr, RTLD_NOW);
	ASSERT_NE(all, nullptr) << dlerror();
	EXPECT_NE(dlsym(all, "malloc"), nullptr);
	EXPECT_NE(dlsym(RTLD_DEFAULT, "malloc"), nullptr);
	EXPECT_EQ(dlclose(all), 0);

	// THEN: an error has a text, once and for the thread only
	dlerror();
	EXPECT_EQ(dlsym(RTLD_DEFAULT, "conformance_no_such_function"), nullptr);
	std::thread([] { EXPECT_EQ(dlerror(), nullptr); }).join();
	const char *const error = dlerror();
	ASSERT_NE(error, nullptr);
	EXPECT_NE(std::string(error), "");
	EXPECT_EQ(dlerror(), nullptr);
	EXPECT_EQ(dlopen("./conformance-no-such-library", RTLD_NOW | RTLD_LOCAL), nullptr);
	EXPECT_NE(dlerror(), nullptr);
}

TEST(Library, AModuleCanBeLoaded)
{
	// GIVEN: a module next to this program, with the ending that PX4 uses
	const std::string &program = conformance::program();
	const std::string path = program.substr(0, program.rfind('/') + 1) + "conformance_module.px4mod";
	void *const module = dlopen(path.c_str(), RTLD_NOW);
	ASSERT_NE(module, nullptr) << dlerror();
	const auto answer = reinterpret_cast<int (*)()>(dlsym(module, "conformance_answer"));
	ASSERT_NE(answer, nullptr) << dlerror();
	EXPECT_EQ(answer(), 42);

	// THEN: an address leads back to its module
	Dl_info info{};
	EXPECT_NE(dladdr(reinterpret_cast<const void *>(answer), &info), 0);
	EXPECT_NE(std::string(info.dli_fname).find("conformance_module.px4mod"), std::string::npos) << info.dli_fname;
	EXPECT_NE(info.dli_fbase, nullptr);
	EXPECT_STREQ(info.dli_sname, "conformance_answer");
	int local = 0;
	EXPECT_EQ(dladdr(&local, &info), 0);

	EXPECT_EQ(dlsym(module, "conformance_question"), nullptr);
	EXPECT_NE(dlerror(), nullptr);
	EXPECT_EQ(dlclose(module), 0);
}
