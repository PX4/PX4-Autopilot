/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file stream.h
 *
 * A stream of <stdio.h>.
 */

#pragma once

#include "descriptor.h"

#include <fcntl.h>
#include <pthread.h>
#include <stdio.h>

namespace px4_posix
{

/** What fmemopen() and open_memstream() read and write instead of a file. */
class Memory
{
public:
	/** Memory of the caller, or memory that disappears with the stream if `data` is null. */
	Memory(char *data, size_t capacity, int flags);

	/** Memory that grows and belongs to the caller after fclose(). */
	Memory(char **data, size_t *length);

	~Memory();

	Memory(const Memory &) = delete;
	Memory &operator=(const Memory &) = delete;

	explicit operator bool() const { return _data != nullptr; } ///< false if there is no memory left

	ssize_t read(char *to, size_t count);
	ssize_t write(const char *from, size_t count);
	off_t seek(off_t offset, int whence);

	/** Tells the caller of open_memstream() where the data is. */
	void publish();

private:
	bool grow(size_t capacity);

	char *_data{nullptr};
	size_t _capacity{0};
	size_t _length{0};
	size_t _position{0};
	const bool _is_appending{false};
	const bool _is_own{false};
	char **const _user_data{nullptr};
	size_t *const _user_length{nullptr};
};

/** Its address is the first member of every stream of the layer. In a FILE of the runtime there is a buffer. */
extern const char stream_mark;

} // namespace px4_posix

/**
 * The buffer of a stream holds either bytes that have been read ahead or bytes that wait to be
 * written. The caller of a function has locked the stream. A function that returns false has set errno
 * and the error indicator.
 */
struct px4_posix_stream {
	/** @param open_flags the access mode, and O_APPEND */
	constexpr px4_posix_stream(int descriptor, int open_flags, int buffer_mode, px4_posix_stream *following)
		: flags(open_flags), fd(descriptor)
	{
		buffering = buffer_mode;
		next = following;
	}

	// Code for Windows uses _fileno(stdout), which reads the member of a FILE. So the descriptor has the
	// same place here: the fifth member of struct _iobuf, after two pointers and two numbers
	const void *const mark{&px4_posix::stream_mark};
#ifdef _UCRT
	px4_posix_stream *next {nullptr};
	int buffering{0}; ///< _IOFBF, _IOLBF, _IONBF or UNDECIDED
#else
	int buffering {0};
	px4_posix_stream *next{nullptr};
#endif
	int flags;
	int fd; ///< -1 if there is none

	static constexpr int UNDECIDED = -1; ///< until the first use: line by line for a terminal, or in blocks

	px4_posix::Memory *memory{nullptr};
	pid_t child{0}; ///< of popen()
	pthread_mutex_t mutex{PTHREAD_RECURSIVE_MUTEX_INITIALIZER};
	bool is_at_end{false};
	bool has_failed{false};
	std::atomic<size_t> filled{0}; ///< bytes that wait to be written

	int get();
	bool unget(int character);
	size_t read(char *data, size_t count);
	size_t write(const char *data, size_t count);

	/** Writes out what waits in the buffer. After an error it is lost, as with other C libraries. */
	bool flush();

	/**
	 * Sets the position of the file back to that of the stream and forgets what was read ahead.
	 * False if that is impossible, as for a pipe. Then the bytes stay in the buffer.
	 */
	bool stop_reading();

	bool seek(off_t offset, int whence);
	off_t tell();

	/** Chooses the buffer. Without memory of the caller it gets its own with the next use. */
	void set_buffer(char *memory_for_it, int mode, size_t buffer_size);

	/** Makes the stream ready for another file. False if the last write failed. */
	bool reset();

	/** Gives up the file. False if that or the last write failed. */
	bool close();

private:
	ssize_t receive(char *data, size_t count);
	bool send(const char *data, size_t count);
	off_t move(off_t offset, int whence);
	void prepare_buffer();
	void drop_buffer();

	/** Bytes that the program has not read, although the file is beyond them. */
	off_t ahead() const { return static_cast<off_t>(_end - _position) + _pushed_count; }

	char *_buffer{nullptr};
	size_t _size{0};
	size_t _position{0}; ///< of the next byte to read
	size_t _end{0};      ///< of the bytes that have been read ahead
	bool _is_own_buffer{false};
	char _single{0};     ///< the buffer of an unbuffered stream
	int _pushed_count{0};
	unsigned char _pushed[8] {}; ///< what ungetc() has put back
};

namespace px4_posix
{

using Stream = px4_posix_stream;

/** A FILE in use. It is locked, and a thread that is cancelled meanwhile unlocks it. */
class Access
{
public:
	explicit Access(FILE *file);
	~Access();

	Access(const Access &) = delete;
	Access &operator=(const Access &) = delete;

	/** The stream of the layer, or null if the FILE is one of the C runtime. */
	Stream *stream() const { return _stream; }

	int get();
	bool unget(int character);
	size_t read(char *data, size_t count);
	size_t write(const char *data, size_t count);

private:
	void unlock();

	FILE *const _file;
	Stream *const _stream;
	bool _is_locked{true};
	px4_posix_cleanup_t _cleanup;
};

/** Makes a stream and adds it to those that exit() flushes. */
Stream *open_stream(int fd, int flags);

/** What scanf() reads from. */
class Source
{
public:
	virtual int get() = 0;
	virtual void unget(int character) = 0;

protected:
	~Source() = default;
};

/** The function behind all functions of the scanf() family. In scan.cpp. */
int scan(Source &source, const char *format, va_list arguments);

} // namespace px4_posix
