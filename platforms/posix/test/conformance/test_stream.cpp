/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file test_stream.cpp
 *
 * Streams of <stdio.h>: on files, pipes, sockets and the standard descriptors, with formats and buffers.
 */

#include "blocking.h"
#include "clocks.h"
#include "files.h"
#include "processes.h"
#include "reference_gaps.h"
#include "signals.h"
#include "sockets.h"
#include "threads.h"

#include <inttypes.h>
#include <limits.h>
#include <math.h>
#include <poll.h>
#include <stdarg.h>
#include <stdlib.h>

#include <atomic>
#include <functional>
#include <memory>
#include <thread>

#pragma GCC diagnostic ignored "-Wdeprecated-declarations" // Apple advises against sprintf(), tmpnam() and vsprintf()

using conformance::exists;
using conformance::Fd;
using conformance::Handler;
using conformance::Pipe;
using conformance::read_file;
using conformance::size_of;
using conformance::Stopwatch;
using conformance::Thread;
using conformance::write_file;

using Stream = conformance::TempDirectory;

namespace
{

struct Close {
	void operator()(FILE *stream) const { EXPECT_EQ(fclose(stream), 0) << strerror(errno); }
};

using File = std::unique_ptr<FILE, Close>;

File open_stream(const std::string &path, const char *mode)
{
	File stream{fopen(path.c_str(), mode)};
	EXPECT_NE(stream, nullptr) << path << ": " << strerror(errno);
	return stream;
}

/** Calls a function that takes a list of arguments. What stands in front of the dots must not be a class. */
template<typename Function>
struct Listed {
	Function function; // no std::function, because va_list has attributes on Windows, which GCC drops with a warning

	int with(int count, ...) const
	{
		va_list list;
		va_start(list, count);
		const int result = function(list);
		va_end(list);
		return result;
	}
};

template<typename Function>
Listed(Function) -> Listed<Function>;

/** Everything that can be read from a descriptor until its end. */
std::string rest_of(int fd)
{
	std::string content;
	char block[4096];
	ssize_t length;

	while ((length = read(fd, block, sizeof(block))) > 0) {
		content.append(block, length);
	}

	return content;
}

/** A function that waits for input, or for room when the mode is "w". */
struct Wait {
	const char *name;
	const char *mode;
	bool (*succeeds)(FILE *stream);
};

const Wait kWaits[] {
	{"fgetc", "r", [](FILE * stream) { return fgetc(stream) != EOF; }},
	{"fread", "r", [](FILE * stream) { char c; return fread(&c, 1, 1, stream) == 1; }},
	{"fgets", "r", [](FILE * stream) { char line[10]; return fgets(line, sizeof(line), stream) != nullptr; }},
	{"fscanf", "r", [](FILE * stream) { char word[10]; return fscanf(stream, "%9s", word) == 1; }},
	{"fputc", "w", [](FILE * stream) { return setvbuf(stream, nullptr, _IONBF, 0) == 0 && fputc('x', stream) != EOF; }},
	{"fflush", "w", [](FILE * stream) { return fputs("text", stream) >= 0 && fflush(stream) == 0; }},
};

} // namespace

TEST_F(Stream, TranslatesNothing)
{
	// GIVEN: a text with both kinds of line ends and the end-of-file sign of DOS, written without the letter b
	const std::string text = "one\ntwo\r\nthree\x1a" "four\n";
	{
		const File stream = open_stream(path("text"), "w");
		EXPECT_EQ(fwrite(text.data(), 1, text.size(), stream.get()), text.size());
		EXPECT_EQ(fprintf(stream.get(), "%s\n", "five"), 5);
	}

	// THEN: the file has exactly these bytes, and reading gives them back
	EXPECT_EQ(size_of(path("text")), static_cast<off_t>(text.size() + 5));
	EXPECT_EQ(read_file(path("text")), text + "five\n");
	const File stream = open_stream(path("text"), "r");
	char data[100] {};
	EXPECT_EQ(fread(data, 1, sizeof(data), stream.get()), text.size() + 5);
	EXPECT_EQ(data, text + "five\n");
	EXPECT_NE(feof(stream.get()), 0);
	EXPECT_EQ(ferror(stream.get()), 0);
	clearerr(stream.get());
	EXPECT_EQ(feof(stream.get()), 0);
}

TEST_F(Stream, OpensInEveryMode)
{
	const std::string name = path("data");
	EXPECT_NULL_ERRNO(fopen(name.c_str(), "r"), ENOENT);
	EXPECT_NULL_ERRNO(fopen(name.c_str(), "r+"), ENOENT);
	EXPECT_NULL_ERRNO(fopen(path("missing/data").c_str(), "w"), ENOENT);
	EXPECT_NULL_ERRNO(fopen(directory().c_str(), "w"), EISDIR);
	EXPECT_NULL_ERRNO(fopen(name.c_str(), "z"), EINVAL);

	// WHEN: a file is created, extended and read
	fputs("one", open_stream(name, "wx").get());
	EXPECT_NULL_ERRNO(fopen(name.c_str(), "wx"), EEXIST);
	fputs("two", open_stream(name, "a").get());
	EXPECT_EQ(read_file(name), "onetwo");
	{
		const File stream = open_stream(name, "r+");
		EXPECT_EQ(fputs("ONE", stream.get()) >= 0, true);
		EXPECT_EQ(fseek(stream.get(), 0, SEEK_CUR), 0);
		EXPECT_EQ(fgetc(stream.get()), 't');
		rewind(stream.get());
		EXPECT_EQ(fgetc(stream.get()), 'O');
	}
	{
		// THEN: writing in append mode goes to the end, wherever the position is. Its first value is not specified
		const File stream = open_stream(name, "a+");
		rewind(stream.get());
		EXPECT_EQ(fgetc(stream.get()), 'O');
		EXPECT_EQ(fseek(stream.get(), 0, SEEK_SET), 0);
		EXPECT_EQ(fputc('!', stream.get()), '!');
	}
	EXPECT_EQ(read_file(name), "ONEtwo!");
	{
		const File stream = open_stream(name, "w+b");
		EXPECT_EQ(fputs("new", stream.get()) >= 0, true);
		rewind(stream.get());
		char data[4] {};
		EXPECT_EQ(fgets(data, sizeof(data), stream.get()), data);
		EXPECT_STREQ(data, "new");
	}

	// THEN: a stream for one direction refuses the other
	const File reader = open_stream(name, "r");
	EXPECT_EQ(fputc('x', reader.get()), EOF);
	EXPECT_NE(ferror(reader.get()), 0);
}

TEST_F(Stream, CanBeKeptFromChildren)
{
	const std::string name = path("data");
	EXPECT_EQ(fcntl(fileno(open_stream(name, "w").get()), F_GETFD), 0);
#ifndef LACKS_FOPEN_CLOEXEC
	EXPECT_EQ(fcntl(fileno(open_stream(name, "we").get()), F_GETFD), FD_CLOEXEC);
	EXPECT_EQ(fcntl(fileno(open_stream(name, "re").get()), F_GETFD), FD_CLOEXEC);
#endif
}

TEST_F(Stream, TheFileCanBeRenamedAndRemovedMeanwhile)
{
	// GIVEN: a log that is written while MAVLink renames and deletes it
	const std::string foreign = path("\xc3\xa9\xe6\x97\xa5\xf0\x9f\x9a\x81.ulg");
	const File stream = open_stream(foreign, "w+");
	EXPECT_EQ(fputs("a", stream.get()) >= 0, true);
	EXPECT_EQ(fflush(stream.get()), 0);
	EXPECT_EQ(rename(foreign.c_str(), path("new").c_str()), 0);
	EXPECT_EQ(fputs("b", stream.get()) >= 0, true);
	EXPECT_EQ(fflush(stream.get()), 0);
	EXPECT_EQ(read_file(path("new")), "ab");
	EXPECT_EQ(remove(path("new").c_str()), 0);
	EXPECT_FALSE(exists(path("new")));
	rewind(stream.get());
	EXPECT_EQ(fgetc(stream.get()), 'a');
}

TEST_F(Stream, WritesWhatIsBufferedWhenAsked)
{
	const std::string name = path("data");
	const File stream = open_stream(name, "w");
	char buffer[1000];
	EXPECT_EQ(setvbuf(stream.get(), buffer, _IOFBF, sizeof(buffer)), 0);

	// WHEN: little is written
	EXPECT_EQ(fputs("line\n", stream.get()) >= 0, true);
	EXPECT_EQ(size_of(name), 0);

	// THEN: it is in the file after a flush, also one of all streams
	EXPECT_EQ(fflush(stream.get()), 0);
	EXPECT_EQ(size_of(name), 5);
	EXPECT_EQ(fputs("next", stream.get()) >= 0, true);
	EXPECT_EQ(fflush(nullptr), 0);
	EXPECT_EQ(size_of(name), 9);
	EXPECT_EQ(fsync(fileno(stream.get())), 0);
}

TEST_F(Stream, WritesEachLineOrByteAtOnceIfAsked)
{
	// GIVEN: a stream like that of a px4 client, with a line as its unit
	const std::string name = path("data");
	{
		const File stream = open_stream(name, "w");
		EXPECT_EQ(setvbuf(stream.get(), nullptr, _IOLBF, BUFSIZ), 0);
		EXPECT_EQ(fputs("half a line", stream.get()) >= 0, true);
		EXPECT_EQ(size_of(name), 0);
		EXPECT_EQ(fputs(", the rest\n", stream.get()) >= 0, true);
		EXPECT_EQ(size_of(name), 22);
	}
	{
		const File stream = open_stream(name, "w");
		setbuf(stream.get(), nullptr);
		EXPECT_EQ(fputc('x', stream.get()), 'x');
		EXPECT_EQ(size_of(name), 1);
		EXPECT_EQ(fprintf(stream.get(), "%d", 12), 2);
		EXPECT_EQ(size_of(name), 3);
	}
}

TEST_F(Stream, CanUseADescriptor)
{
	// WHEN: streams are made for a socket, as for a client of px4
	conformance::UnixPair pair;
	FILE *const output = fdopen(pair.first, "w");
	ASSERT_NE(output, nullptr);
	EXPECT_EQ(fileno(output), pair.first);
	EXPECT_EQ(setvbuf(output, nullptr, _IOLBF, BUFSIZ), 0);
	EXPECT_EQ(fprintf(output, "%s %d\n", "answer", 42), 10);
	char data[20] {};
	EXPECT_EQ(read(pair.second, data, sizeof(data)), 10);
	EXPECT_STREQ(data, "answer 42\n");

	// THEN: closing the stream closes the descriptor
	EXPECT_EQ(fclose(output), 0);
	const int number = pair.first.release();
	EXPECT_ERRNO(fcntl(number, F_GETFD), EBADF);
	EXPECT_EQ(read(pair.second, data, sizeof(data)), 0);

	// WHEN: a stream reads from a pipe
	Pipe pipe;
	FILE *const input = fdopen(pipe.reader.release(), "r");
	ASSERT_NE(input, nullptr);
	EXPECT_EQ(write(pipe.writer, "first\nsecond", 12), 12);
	pipe.writer.reset();
	EXPECT_EQ(fgets(data, sizeof(data), input), data);
	EXPECT_STREQ(data, "first\n");
	EXPECT_EQ(fgets(data, sizeof(data), input), data);
	EXPECT_STREQ(data, "second");
	EXPECT_EQ(fgets(data, sizeof(data), input), nullptr);
	EXPECT_NE(feof(input), 0);
	EXPECT_EQ(fclose(input), 0);

	EXPECT_NULL_ERRNO(fdopen(-1, "r"), EBADF);
	EXPECT_NULL_ERRNO(fdopen(STDOUT_FILENO, "z"), EINVAL);
}

TEST_F(Stream, TheStandardOutputFollowsItsDescriptor)
{
	// GIVEN: a pipe in the place of the standard output, as for the MAVLink shell
	Pipe pipe;
	EXPECT_EQ(fflush(stdout), 0);
	const Fd saved{dup(STDOUT_FILENO)};
	ASSERT_EQ(dup2(pipe.writer, STDOUT_FILENO), STDOUT_FILENO);

	// WHEN: every function for it writes something
	const int length = printf("%s-%d ", "printf", 7);
	const int more = Listed{[](va_list list) { return vprintf("%s ", list); }}.with(1, "vprintf");
	puts("puts");
	putchar('a');
	putchar_unlocked('b');
	putc('c', stdout);
	putc_unlocked('d', stdout);
	EXPECT_EQ(fflush(stdout), 0);
	EXPECT_EQ(dup2(saved, STDOUT_FILENO), STDOUT_FILENO);
	pipe.writer.reset();

	// THEN: it arrives in the pipe
	EXPECT_EQ(rest_of(pipe.reader), "printf-7 vprintf puts\nabcd");
	EXPECT_EQ(length, 9);
	EXPECT_EQ(more, 8);
}

/** Reads from the standard input in every way and prints what it got. */
CHILD(read_standard_input)
{
	int number = 0, other = 0;
	const int first = getchar(), second = getchar_unlocked(), third = getc(stdin), fourth = getc_unlocked(stdin);
	const int scanned = scanf(" %d", &number);
	const int more = Listed{[](va_list list) { return vscanf(" %x", list); }}.with(1, &other);
	char word[10] {};
	EXPECT_NE(fgets(word, sizeof(word), stdin), nullptr);
	printf("%c%c%c%c %d %d %d %x %s", first, second, third, fourth, scanned, more, number, other, word);
	return 0;
}

TEST_F(Stream, TheStandardInputCanBeRead)
{
	conformance::PipedChild child("read_standard_input");
	const std::string input = "abcd 42 ff end\n";
	EXPECT_EQ(write(child.to_child, input.data(), input.size()), static_cast<ssize_t>(input.size()));
	child.to_child.reset();
	EXPECT_EQ(rest_of(child.from_child), "abcd 1 1 42 ff  end\n");
	EXPECT_EQ(child.finish(), 0);
}

TEST_F(Stream, FormatsAreThoseOfTheStandard)
{
	char text[200];
	EXPECT_EQ(snprintf(text, sizeof(text), "%zu %zd %jd %td", SIZE_MAX, ssize_t(-1), INTMAX_MIN, ptrdiff_t(-5)), 47);
	EXPECT_STREQ(text, "18446744073709551615 -1 -9223372036854775808 -5");
	const std::string lengths = "%hhd %hu %ld %lld %llu %" PRIu64 " %" PRIx64; // clang refuses 300 for %hhd in a literal
	snprintf(text, sizeof(text), lengths.c_str(), 300, 70000, -5L, -5LL, 5ULL, UINT64_MAX, uint64_t(255));
	EXPECT_STREQ(text, "44 4464 -5 -5 5 18446744073709551615 ff");
	snprintf(text, sizeof(text), "[%5d] [%-5d] [%05d] [%+d] [% d] [%#x] [%#o] [%*d] [%.3d]", 42, 42, 42, 42, 42, 42, 8, 4, 7, 5);
	EXPECT_STREQ(text, "[   42] [42   ] [00042] [+42] [ 42] [0x2a] [010] [   7] [005]");
	snprintf(text, sizeof(text), "%.3f %e %g %G %.0f %5.1f|%-7.2f|", 3.14159, 12345.678, 0.0001, 1e-10, 2.5, 9.96, 1.0);
	EXPECT_STREQ(text, "3.142 1.234568e+04 0.0001 1E-10 2  10.0|1.00   |");
	snprintf(text, sizeof(text), "%.1a %f %F %s %.2s %c %%", 1.0, static_cast<double>(NAN), static_cast<double>(INFINITY), "text", "text", 'x');
	EXPECT_STREQ(text, "0x1.0p+0 nan INF text te x %");

	// THEN: arguments can be named by their position
	const std::string by_position = "%2$s %1$d %2$s";
	snprintf(text, sizeof(text), by_position.c_str(), 1, "two");
	EXPECT_STREQ(text, "two 1 two");

	// THEN: a short buffer is filled and closed, and the whole length is returned
	const std::string longer = "1234567";
	EXPECT_EQ(snprintf(text, 5, "%s", longer.c_str()), 7);
	EXPECT_STREQ(text, "1234");
	EXPECT_EQ(snprintf(nullptr, 0, "%d", 12345), 5);
	EXPECT_EQ((Listed{[&](va_list list) { return vsnprintf(text, sizeof(text), "%s", list); }}.with(1, "abc")), 3);
	EXPECT_EQ((Listed{[&](va_list list) { return vsprintf(text, "%s!", list); }}.with(1, "abc")), 4);
	EXPECT_STREQ(text, "abc!");
	EXPECT_EQ(sprintf(text, "%s", "xyz"), 3);
}

TEST_F(Stream, NumbersAndWordsCanBeScanned)
{
	int a = 0, b = 0, position = 0;
	unsigned hexadecimal = 0;
	long long large = 0;
	size_t size = 0;
	float single = 0;
	double twice = 0;
	char word[10] {}, set[10] {};
	EXPECT_EQ(sscanf("12 -7 ff 123456789012345 99 1.5 2.5e3 word abc123", "%d %d %x %lld %zu %f %lf %9s %9[a-c]%n",
			 &a, &b, &hexadecimal, &large, &size, &single, &twice, word, set, &position), 9);
	EXPECT_EQ(a, 12);
	EXPECT_EQ(b, -7);
	EXPECT_EQ(hexadecimal, 0xffu);
	EXPECT_EQ(large, 123456789012345);
	EXPECT_EQ(size, 99u);
	EXPECT_FLOAT_EQ(single, 1.5f);
	EXPECT_DOUBLE_EQ(twice, 2500);
	EXPECT_STREQ(word, "word");
	EXPECT_STREQ(set, "abc");
	EXPECT_EQ(position, 46);
	EXPECT_EQ(sscanf("x", "%d", &a), 0);
	EXPECT_EQ(sscanf("", "%d", &a), EOF);
	EXPECT_EQ((Listed{[](va_list list) { return vsscanf("5", "%d", list); }}.with(1, &a)), 1);
	EXPECT_EQ(a, 5);

	// THEN: a file is scanned in the same way
	write_file(path("numbers"), "1,2\n3");
	const File stream = open_stream(path("numbers"), "r");
	EXPECT_EQ(fscanf(stream.get(), "%d,%d", &a, &b), 2);
	EXPECT_EQ(a + b, 3);
	EXPECT_EQ((Listed{[&](va_list list) { return vfscanf(stream.get(), "%d", list); }}.with(1, &a)), 1);
	EXPECT_EQ(a, 3);
	EXPECT_EQ(fscanf(stream.get(), "%d", &a), EOF);
}

TEST_F(Stream, LinesCanHaveAnyLength)
{
	const std::string very_long(100000, 'x');
	write_file(path("lines"), "\n" + very_long + "\nlast");
	const File stream = open_stream(path("lines"), "r");
	char *line = nullptr;
	size_t size = 0;
	EXPECT_EQ(getline(&line, &size, stream.get()), 1);
	EXPECT_STREQ(line, "\n");
	EXPECT_EQ(getline(&line, &size, stream.get()), static_cast<ssize_t>(very_long.size() + 1));
	EXPECT_EQ(line, very_long + "\n");
	EXPECT_GE(size, very_long.size() + 2);
	EXPECT_EQ(getline(&line, &size, stream.get()), 4);
	EXPECT_STREQ(line, "last");
	EXPECT_EQ(getline(&line, &size, stream.get()), -1);
	EXPECT_NE(feof(stream.get()), 0);

	// THEN: any byte can end a part
	write_file(path("parts"), std::string("a\0bc\0", 5));
	const File parts = open_stream(path("parts"), "r");
	EXPECT_EQ(getdelim(&line, &size, '\0', parts.get()), 2);
	EXPECT_EQ(getdelim(&line, &size, '\0', parts.get()), 3);
	EXPECT_STREQ(line, "bc");
	EXPECT_EQ(getdelim(&line, &size, '\0', parts.get()), -1);

	// WHEN: there is no place for the line or its size
	char **volatile no_line = nullptr;
	size_t *volatile no_size = nullptr;
	rewind(parts.get());
	EXPECT_ERRNO(getline(no_line, &size, parts.get()), EINVAL);
	rewind(parts.get());
	EXPECT_ERRNO(getline(&line, no_size, parts.get()), EINVAL);
	rewind(parts.get());
	EXPECT_ERRNO(getdelim(no_line, &size, ' ', parts.get()), EINVAL);
	free(line);
}

TEST_F(Stream, PositionsCountIn64Bits)
{
	constexpr off_t kFar = (off_t(5) << 30) + 3;
	const File stream = open_stream(path("large"), "w+");
	EXPECT_EQ(ftruncate(fileno(stream.get()), kFar), 0);
	EXPECT_EQ(fseeko(stream.get(), 0, SEEK_END), 0);
	EXPECT_EQ(ftello(stream.get()), kFar);
	EXPECT_EQ(fseeko(stream.get(), kFar - 1, SEEK_SET), 0);
	EXPECT_EQ(fgetc(stream.get()), 0);
	EXPECT_EQ(fgetc(stream.get()), EOF);
	EXPECT_EQ(ftello(stream.get()), kFar);
	fpos_t position;
	EXPECT_EQ(fseeko(stream.get(), kFar - 2, SEEK_SET), 0);
	EXPECT_EQ(fgetpos(stream.get(), &position), 0);
	EXPECT_EQ(fseek(stream.get(), 0, SEEK_SET), 0);
	EXPECT_EQ(ftell(stream.get()), 0);
	EXPECT_EQ(fsetpos(stream.get(), &position), 0);
	EXPECT_EQ(ftello(stream.get()), kFar - 2);
	EXPECT_ERRNO(fseeko(stream.get(), -1, SEEK_SET), EINVAL);
	EXPECT_ERRNO(fseek(stream.get(), -1, SEEK_SET), EINVAL);
	EXPECT_ERRNO(fseek(stream.get(), 0, 77), EINVAL);

	// THEN: a pipe has no positions
	const Pipe pipe;
	const File unseekable{fdopen(dup(pipe.writer), "w")};
	EXPECT_ERRNO(fseek(unseekable.get(), 0, SEEK_SET), ESPIPE);
	EXPECT_ERRNO(fseeko(unseekable.get(), 0, SEEK_SET), ESPIPE);
	EXPECT_ERRNO(ftell(unseekable.get()), ESPIPE);
	EXPECT_ERRNO(ftello(unseekable.get()), ESPIPE);
	EXPECT_ERRNO(fgetpos(unseekable.get(), &position) ? -1 : 0, ESPIPE);
}

TEST_F(Stream, ACharacterCanBePushedBack)
{
	write_file(path("data"), "bc");
	const File stream = open_stream(path("data"), "r");
	EXPECT_EQ(ungetc('a', stream.get()), 'a');
	EXPECT_EQ(fgetc(stream.get()), 'a');
	EXPECT_EQ(fgetc(stream.get()), 'b');
	EXPECT_EQ(fgetc(stream.get()), 'c');
	EXPECT_EQ(fgetc(stream.get()), EOF);
	EXPECT_EQ(ungetc('d', stream.get()), 'd');
	EXPECT_EQ(feof(stream.get()), 0);
	EXPECT_EQ(fgetc(stream.get()), 'd');
}

TEST_F(Stream, CanMoveToAnotherFile)
{
	FILE *stream = fopen(path("one").c_str(), "w");
	ASSERT_NE(stream, nullptr);
	fputs("1", stream);
	EXPECT_EQ(freopen(path("two").c_str(), "w", stream), stream);
	fputs("2", stream);
	EXPECT_EQ(fclose(stream), 0);
	EXPECT_EQ(read_file(path("one")), "1");
	EXPECT_EQ(read_file(path("two")), "2");
}

TEST_F(Stream, TemporaryFilesHaveNoNameOrANewOne)
{
	const File stream{tmpfile()};
	ASSERT_NE(stream, nullptr) << strerror(errno);
	EXPECT_EQ(fputs("temporary", stream.get()) >= 0, true);
	rewind(stream.get());
	char data[20] {};
	EXPECT_EQ(fgets(data, sizeof(data), stream.get()), data);
	EXPECT_STREQ(data, "temporary");

	char name[L_tmpnam] {};
	EXPECT_EQ(tmpnam(name), name);
	EXPECT_FALSE(exists(name));
}

TEST_F(Stream, DescriptorsCanBeWrittenWithFormats)
{
	Pipe pipe;
	EXPECT_EQ(dprintf(pipe.writer, "%d %s\n", 5, "text"), 7);
	EXPECT_EQ((Listed{[&](va_list list) { return vdprintf(pipe.writer, "%s", list); }}.with(1, "more")), 4);

	// THEN: a long text is written completely
	std::string received;
	std::thread reader([&] { received = rest_of(pipe.reader); });
	const std::string text(300000, 'x');
	EXPECT_EQ(dprintf(pipe.writer, "%s", text.c_str()), 300000);
	pipe.writer.reset();
	reader.join();
	EXPECT_EQ(received, "5 text\nmore" + text);
	EXPECT_ERRNO(dprintf(-1, "x") < 0 ? -1 : 0, EBADF);
}

TEST_F(Stream, AThreadCanKeepItForSeveralCalls)
{
	const std::string name = path("log");
	{
		const File stream = open_stream(name, "w");
		std::vector<std::thread> threads;

		// WHEN: threads write lines in two parts while they have the stream locked
		for (char mark = 'a'; mark < 'e'; mark++) {
			threads.emplace_back([&stream, mark] {
				for (int i = 0; i < 500; i++)
				{
					flockfile(stream.get());
					fprintf(stream.get(), "%c", mark);
					putc_unlocked(mark, stream.get());
					putc_unlocked('\n', stream.get());
					funlockfile(stream.get());
				}
			});
		}

		for (std::thread &thread : threads) {
			thread.join();
		}
	}

	// THEN: no line has parts of two threads
	const std::string content = read_file(name);
	ASSERT_EQ(content.size(), 4u * 500 * 3);
	int mixed = 0;

	for (size_t i = 0; i < content.size(); i += 3) {
		mixed += content[i] != content[i + 1] || content[i + 2] != '\n';
	}

	EXPECT_EQ(mixed, 0);
}

TEST_F(Stream, TheLockCanBeTried)
{
	const File stream = open_stream(path("file"), "w");
	auto elsewhere = [&stream] {
		int result = -1;
		std::thread([&] {
			result = ftrylockfile(stream.get());

			if (result == 0)
			{
				funlockfile(stream.get());
			}
		}).join();
		return result;
	};

	// WHEN: this thread holds the lock twice
	flockfile(stream.get());
	EXPECT_EQ(ftrylockfile(stream.get()), 0);

	// THEN: another one gets it only after the lock is given back as often
	EXPECT_NE(elsewhere(), 0);
	funlockfile(stream.get());
	EXPECT_NE(elsewhere(), 0);
	funlockfile(stream.get());
	EXPECT_EQ(elsewhere(), 0);
}

TEST_F(Stream, CanReadMemory)
{
	// GIVEN: five bytes with a zero among them
	char text[] = "ab\0cd";
	const File stream{fmemopen(text, 5, "r")};
	ASSERT_NE(stream, nullptr) << strerror(errno);

	// THEN: all of them are read before the end
	char seen[10] {};
	EXPECT_EQ(fread(seen, 1, sizeof(seen), stream.get()), 5u);
	EXPECT_EQ(memcmp(seen, "ab\0cd", 5), 0);
	EXPECT_NE(feof(stream.get()), 0);

	// THEN: positions count from both ends and stay inside
	EXPECT_EQ(fseek(stream.get(), -2, SEEK_END), 0);
	EXPECT_EQ(fgetc(stream.get()), 'c');
	EXPECT_EQ(fseek(stream.get(), -1, SEEK_SET), -1);
	EXPECT_EQ(fseek(stream.get(), 6, SEEK_SET), -1);
	EXPECT_EQ(ftell(stream.get()), 4);

	// THEN: there is no descriptor behind it
	errno = 0;
	EXPECT_EQ(fileno(stream.get()), -1);
#ifndef LACKS_FILENO_EBADF
	EXPECT_EQ(errno, EBADF);
#endif
}

TEST_F(Stream, CanWriteToMemory)
{
	{
		// WHEN: a text is written to a buffer of eight bytes
		// THEN: it is there with a zero behind it, and can be read again
		char buffer[] = "123456789";
		FILE *const stream = fmemopen(buffer, 8, "w+");
		ASSERT_NE(stream, nullptr) << strerror(errno);
		EXPECT_EQ(buffer[0], 0);
		EXPECT_GE(fputs("abc", stream), 0);
		EXPECT_EQ(fflush(stream), 0);
		EXPECT_STREQ(buffer, "abc");
		rewind(stream);
		EXPECT_EQ(fgetc(stream), 'a');

		// WHEN: more is written than there is room for
		// THEN: that is an error, and the byte behind the buffer stays as it is
		EXPECT_EQ(fseek(stream, 0, SEEK_END), 0);
		errno = 0;
		EXPECT_FALSE(fputs("defghijkl", stream) >= 0 && fflush(stream) == 0);
#ifndef LACKS_FULL_BUFFER_ERROR
		EXPECT_EQ(errno, ENOSPC);
#endif
		fclose(stream);
		EXPECT_EQ(buffer[8], '9');
	}
	{
		// WHEN: a text is added
		// THEN: it starts at the first zero
		char buffer[10] = "ab";
		File stream{fmemopen(buffer, sizeof(buffer), "a")};
		ASSERT_NE(stream, nullptr) << strerror(errno);
		EXPECT_GE(fputs("cd", stream.get()), 0);
		stream.reset();
		EXPECT_STREQ(buffer, "abcd");
	}
	{
		// WHEN: no buffer is given
		// THEN: the stream brings its own
		const File stream{fmemopen(nullptr, 100, "w+")};
		ASSERT_NE(stream, nullptr) << strerror(errno);
		EXPECT_EQ((Listed{[&](va_list list) { return vfprintf(stream.get(), "%d", list); }}.with(1, 12345)), 5);
		rewind(stream.get());
		int number = 0;
		EXPECT_EQ(fscanf(stream.get(), "%d", &number), 1);
		EXPECT_EQ(number, 12345);
	}
}

TEST_F(Stream, CanWriteToMemoryThatGrows)
{
	// GIVEN: a stream that allocates what it needs
	char *text = nullptr;
	size_t size = 77;
	FILE *const stream = open_memstream(&text, &size);
	ASSERT_NE(stream, nullptr) << strerror(errno);

	// WHEN: it is flushed
	// THEN: text and size are there
	EXPECT_EQ(fprintf(stream, "hello my world"), 14);
	EXPECT_EQ(fflush(stream), 0);
	EXPECT_STREQ(text, "hello my world");
	EXPECT_EQ(size, 14u);

	// WHEN: the beginning is written again
	// THEN: the size is that up to the position
	const off_t end = ftello(stream);
	EXPECT_EQ(end, 14);
	EXPECT_EQ(fseeko(stream, 0, SEEK_SET), 0);
	EXPECT_GE(fputs("good-bye", stream), 0);
	EXPECT_EQ(fflush(stream), 0);
	EXPECT_EQ(size, 8u);
	EXPECT_EQ(strncmp(text, "good-bye world", 14), 0);

	// WHEN: much more follows after a gap
	// THEN: the gap is filled with zeros, and nothing is lost
	EXPECT_EQ(fseeko(stream, end + 3, SEEK_SET), 0);
	const std::string more(100000, 'x');
	EXPECT_EQ(fwrite(more.data(), 1, more.size(), stream), more.size());
	EXPECT_EQ(fclose(stream), 0);
	ASSERT_EQ(size, 14u + 3 + more.size());
	EXPECT_EQ(std::string(text, size), "good-bye world" + std::string(3, 0) + more);
	EXPECT_EQ(text[size], 0);
	free(text);
}

TEST_F(Stream, ErrorsHaveATextOnTheErrorOutput)
{
	Pipe pipe;
	const Fd saved{dup(STDERR_FILENO)};
	ASSERT_EQ(dup2(pipe.writer, STDERR_FILENO), STDERR_FILENO);
	errno = ENOENT;
	perror("open");
	errno = ENOENT;
	perror(nullptr);
	fflush(stderr);
	EXPECT_EQ(dup2(saved, STDERR_FILENO), STDERR_FILENO);
	pipe.writer.reset();
	const std::string text = strerror(ENOENT);
	EXPECT_EQ(rest_of(pipe.reader), "open: " + text + "\n" + text + "\n");
}

TEST_F(Stream, WritingErrorsAreReported)
{
	const auto handler = signal(SIGPIPE, SIG_IGN);
	enum { Broken, Full, Closed };

	for (int state : {Broken, Full, Closed}) {
		// GIVEN: a stream whose reader is gone, does not read, or whose descriptor is closed
		Pipe pipe;

		if (state == Broken) {
			pipe.reader.reset();

		} else if (state == Full) {
			conformance::fill(pipe.writer);
		}

		const int fd = pipe.writer.release();
		FILE *const stream = fdopen(fd, "w");
		ASSERT_NE(stream, nullptr);
		EXPECT_GE(fputs("lost", stream), 0);

		if (state == Closed) {
			EXPECT_EQ(close(fd), 0);
		}

		// THEN: that comes out when the text is written, and the stream remembers it
		const int error = state == Broken ? EPIPE : state == Full ? EAGAIN : EBADF;
		EXPECT_ERRNO(fflush(stream), error);
		EXPECT_NE(ferror(stream), 0);
		clearerr(stream);
		EXPECT_EQ(ferror(stream), 0);

		// THEN: a stream without a buffer tells it at once
		EXPECT_EQ(setvbuf(stream, nullptr, _IONBF, 0), 0);
		EXPECT_ERRNO(fputc('x', stream), error);
		fclose(stream);
	}

	signal(SIGPIPE, handler);
}

TEST_F(Stream, ASignalEndsAWaitUnlessTheHandlerRestartsIt)
{
	for (const Wait &wait : kWaits) {
		for (int flags : {0, SA_RESTART}) {
			SCOPED_TRACE(std::string(wait.name) + (flags ? " with SA_RESTART" : ""));

			// GIVEN: a stream on a pipe with nothing to read, or without room, and a thread that uses it
			const Handler handler(SIGUSR1, flags);
			const bool writes = *wait.mode == 'w';
			Pipe pipe;

			if (writes) {
				conformance::fill(pipe.writer);
				EXPECT_EQ(fcntl(pipe.writer, F_SETFL, 0), 0);
			}

			FILE *const stream = fdopen(writes ? pipe.writer.release() : pipe.reader.release(), wait.mode);
			ASSERT_NE(stream, nullptr);
			std::atomic<int> result{-1};
			Thread waiting([&] {
				errno = 0;
				result = wait.succeeds(stream) ? 0 : errno;
			});

			// WHEN: signals come. The first one may be earlier than the wait
			const Stopwatch time;

			do {
				std::this_thread::sleep_for(std::chrono::milliseconds(10));
				pthread_kill(waiting.id(), SIGUSR1);
			} while (result == -1 && time.seconds() < 10 && (!flags || Handler::calls < 3));

			// THEN: they end the call, or it goes on until there is something to read or room
			EXPECT_EQ(result, flags ? -1 : EINTR);

			if (writes) {
				conformance::drain(pipe.reader);

			} else {
				EXPECT_EQ(write(pipe.writer, "word\n", 5), 5);
			}

			waiting.join();
			EXPECT_EQ(result, flags ? 0 : EINTR);
			EXPECT_EQ(ferror(stream) != 0, flags == 0);
			EXPECT_EQ(feof(stream), 0);

			if (!writes && !flags) {
				// THEN: an interrupted stream has lost nothing
				clearerr(stream);
				EXPECT_EQ(fgetc(stream), 'w');
			}

			fclose(stream);
		}
	}
}

TEST_F(Stream, ReadingErrorsAreReported)
{
	enum { Empty, Closed, WriteOnly };
	char text[10];
	const std::function<bool(FILE *)> reads[] {
		[](FILE * stream) { return fgetc(stream) != EOF; },
		[&](FILE * stream) { return fread(text, 1, 1, stream) != 0; },
		[&](FILE * stream) { return fgets(text, sizeof(text), stream) != nullptr; },
		[&](FILE * stream) { return fscanf(stream, "%9s", text) == 1; },
	};

	for (int state : {Empty, Closed, WriteOnly}) {
		for (const auto &read_something : reads) {
			// GIVEN: a stream that has nothing for the moment, whose descriptor is closed, or that is for writing
			Pipe pipe;
			EXPECT_EQ(fcntl(pipe.reader, F_SETFL, O_NONBLOCK), 0);
			const int fd = state == WriteOnly ? pipe.writer.release() : pipe.reader.release();
			FILE *const stream = fdopen(fd, state == WriteOnly ? "w" : "r");
			ASSERT_NE(stream, nullptr);

			if (state == Closed) {
				EXPECT_EQ(close(fd), 0);
			}

			// THEN: that is an error and not the end
			errno = 0;
			EXPECT_FALSE(read_something(stream));
			EXPECT_EQ(errno, state == Empty ? EAGAIN : EBADF) << state;
			EXPECT_EQ(feof(stream), 0);

			if (state != WriteOnly) {
				EXPECT_NE(ferror(stream), 0);
			}

			if (state == Closed) {
				fpos_t position;
				EXPECT_ERRNO(ftello(stream), EBADF);
				EXPECT_ERRNO(fseeko(stream, 0, SEEK_SET), EBADF);
				EXPECT_ERRNO(fgetpos(stream, &position) ? -1 : 0, EBADF);
			}

			fclose(stream);
		}
	}
}
