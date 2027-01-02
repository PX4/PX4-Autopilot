/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file stream.cpp
 *
 * The streams of <stdio.h>, see there.
 */

#include "stream.h"
#include "path.h"
#include "runtime.h"

#include <px4_posix/descriptors.h>
#include <px4_posix/files.h>

#include <limits.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include <algorithm>
#include <iterator>
#include <new>

using namespace px4_posix;

px4_posix_stream px4_posix_stderr{STDERR_FILENO, O_WRONLY, _IONBF, nullptr};
px4_posix_stream px4_posix_stdout{STDOUT_FILENO, O_WRONLY, px4_posix_stream::UNDECIDED, &px4_posix_stderr};
px4_posix_stream px4_posix_stdin{STDIN_FILENO, O_RDONLY, px4_posix_stream::UNDECIDED, &px4_posix_stdout};

namespace px4_posix
{

extern const char stream_mark = 0;

namespace
{

// A thread that holds this mutex may lock a stream, but not the other way round
pthread_mutex_t list_mutex = PTHREAD_RECURSIVE_MUTEX_INITIALIZER;
Stream *streams = &px4_posix_stdin;
std::atomic<bool> is_ending{false};

/** Waits a moment for a mutex. At the end of the program a thread that is stuck can have it for good. */
bool lock_soon(pthread_mutex_t &mutex)
{
	for (int attempt = 0; pthread_mutex_trylock(&mutex) != 0; attempt++) {
		if (attempt == 100) {
			return false;
		}

		Sleep(1);
	}

	return true;
}

/**
 * Runs at the end of the program, after the functions that it has given to atexit(). What is written
 * later, by destructors of static objects, does not wait in a buffer any more.
 */
void finish()
{
	is_ending = true;
	const bool has_list = lock_soon(list_mutex);

	for (Stream *stream = streams; stream != nullptr; stream = stream->next) {
		// A thread that waits for input keeps its stream locked, but has nothing to write
		const bool has_stream = stream->filled != 0 ? lock_soon(stream->mutex) : pthread_mutex_trylock(&stream->mutex) == 0;
		stream->flush(); // in any case: there is no later chance

		if (has_stream) {
			stream->stop_reading();
			pthread_mutex_unlock(&stream->mutex);
		}
	}

	if (has_list) {
		pthread_mutex_unlock(&list_mutex);
	}
}

const bool is_registered = atexit(finish) == 0; // before main(), so that the functions of the program come first

/** False if the stream has been closed already. */
bool remove_from_list(const Stream *stream)
{
	pthread_mutex_lock(&list_mutex);
	Stream **link = &streams;

	while (*link != nullptr && *link != stream) { link = &(*link)->next; }

	const bool is_open = *link != nullptr;

	if (is_open) {
		*link = stream->next;
	}

	pthread_mutex_unlock(&list_mutex);
	return is_open;
}

bool is_standard(const Stream *stream)
{
	return stream == &px4_posix_stdin || stream == &px4_posix_stdout || stream == &px4_posix_stderr;
}

/** The stream of the layer that is behind a FILE, or null if the runtime has made it. */
Stream *own(FILE *file)
{
	Stream *const stream = reinterpret_cast<Stream *>(file);
	return stream->mark == &stream_mark ? stream : nullptr;
}

/** The flags of open() for a mode of fopen(). False with errno if it is none. */
bool parse_mode(const char *mode, int &flags)
{
	switch (*mode) {
	case 'r': flags = O_RDONLY; break;

	case 'w': flags = O_WRONLY | O_CREAT | O_TRUNC; break;

	case 'a': flags = O_WRONLY | O_CREAT | O_APPEND; break;

	default: return fail(EINVAL) == 0;
	}

	while (*++mode != '\0' && *mode != ',') { // Microsoft's ",ccs=UTF-8" is for text files, and there are none here
		if (*mode == '+') {
			flags = (flags & ~O_ACCMODE) | O_RDWR;

		} else if (*mode == 'e') {
			flags |= O_CLOEXEC;

		} else if (*mode == 'x' && (flags & O_CREAT)) {
			flags |= O_EXCL;
		}
	}

	return true;
}

/** The text of a function of the printf() family. */
class Text
{
public:
	Text(const char *format, va_list arguments)
	{
		va_list again;
		va_copy(again, arguments);
		_length = vsnprintf(_short, sizeof(_short), format, arguments);

		if (_length >= static_cast<int>(sizeof(_short))) {
			_long = static_cast<char *>(malloc(static_cast<size_t>(_length) + 1));
			_length = _long != nullptr ? vsnprintf(_long, static_cast<size_t>(_length) + 1, format, again) : -1;
		}

		va_end(again);
	}

	~Text() { free(_long); }

	Text(const Text &) = delete;
	Text &operator=(const Text &) = delete;

	int length() const { return _length; } ///< -1 with errno after an error
	const char *data() const { return _long != nullptr ? _long : _short; }

private:
	char _short[512];
	char *_long{nullptr};
	int _length;
};

} // namespace

Stream *open_stream(int fd, int flags)
{
	Stream *const stream = new (std::nothrow) Stream(fd, flags & (O_ACCMODE | O_APPEND), Stream::UNDECIDED, nullptr);

	if (stream == nullptr) {
		errno = ENOMEM;
		return nullptr;
	}

	pthread_mutex_lock(&list_mutex);
	stream->next = streams;
	streams = stream;
	pthread_mutex_unlock(&list_mutex);
	return stream;
}

static FILE *open_memory(Memory *memory, int flags)
{
	Stream *const stream = memory != nullptr && *memory ? open_stream(-1, flags) : nullptr;

	if (stream == nullptr) {
		delete memory;
		errno = ENOMEM;
		return nullptr;
	}

	stream->memory = memory;
	return reinterpret_cast<FILE *>(stream);
}

// Memory

Memory::Memory(char *data, size_t capacity, int flags)
	: _data(data != nullptr ? data : static_cast<char *>(calloc(capacity, 1))), _capacity(capacity), _is_appending(flags & O_APPEND),
	  _is_own(data == nullptr)
{
	if (_data == nullptr) {
		return;
	}

	if (flags & O_TRUNC) {
		_data[0] = '\0';

	} else {
		_length = _is_appending ? strnlen(_data, capacity) : capacity;
	}

	_position = _is_appending ? _length : 0;
}

Memory::Memory(char **data, size_t *length) : _user_data(data), _user_length(length)
{
	grow(64);

	if (_data != nullptr) {
		publish();
	}
}

Memory::~Memory()
{
	if (_is_own) {
		free(_data);
	}
}

bool Memory::grow(size_t capacity)
{
	char *const data = static_cast<char *>(realloc(_data, capacity));

	if (data == nullptr) {
		return false; // with errno ENOMEM
	}

	memset(data + _capacity, 0, capacity - _capacity);
	_data = data;
	_capacity = capacity;
	return true;
}

ssize_t Memory::read(char *to, size_t count)
{
	count = _position < _length ? std::min(count, _length - _position) : 0;
	memcpy(to, _data + _position, count);
	_position += count;
	return static_cast<ssize_t>(count);
}

ssize_t Memory::write(const char *from, size_t count)
{
	if (_is_appending) {
		_position = _length;
	}

	if (_user_data != nullptr && _position + count >= _capacity && !grow(std::max(_position + count + 1, 2 * _capacity))) {
		return -1; // with errno ENOMEM
	}

	count = std::min(count, _capacity - _position);

	if (count == 0) {
		return fail(ENOSPC);
	}

	memcpy(_data + _position, from, count);
	_position += count;

	if (_position > _length) {
		_length = _position;

		if (_length < _capacity) {
			_data[_length] = '\0'; // not a part of the content, but the end of the text for a program that reads the memory
		}
	}

	return static_cast<ssize_t>(count);
}

off_t Memory::seek(off_t offset, int whence)
{
	const off_t position = offset + static_cast<off_t>(whence == SEEK_CUR ? _position : whence == SEEK_END ? _length : 0);

	if (position < 0 || (_user_data == nullptr && position > static_cast<off_t>(_capacity))) {
		return fail(EINVAL);
	}

	_position = static_cast<size_t>(position);
	return position;
}

void Memory::publish()
{
	if (_user_data != nullptr) {
		*_user_data = _data;
		*_user_length = std::min(_length, _position);
	}
}

// Access

Access::Access(FILE *file) : _file(file), _stream(own(file))
{
	if (_stream != nullptr) {
		pthread_mutex_lock(&_stream->mutex);

	} else {
		runtime::lock(_file);
	}

	px4_posix_cleanup_push(&_cleanup, [](void *access) { static_cast<Access *>(access)->unlock(); }, this);
}

Access::~Access()
{
	if (_is_locked) { // not if the thread is cancelled, see <pthread.h>
		px4_posix_cleanup_pop(&_cleanup, 1);
	}
}

void Access::unlock()
{
	_is_locked = false;

	if (_stream != nullptr) {
		pthread_mutex_unlock(&_stream->mutex);

	} else {
		runtime::unlock(_file);
	}
}

int Access::get() { return _stream != nullptr ? _stream->get() : runtime::get(_file); }

bool Access::unget(int character)
{
	return _stream != nullptr ? _stream->unget(character) : runtime::unget(character, _file) != EOF;
}

size_t Access::read(char *data, size_t count)
{
	return _stream != nullptr ? _stream->read(data, count) : runtime::read(data, count, _file);
}

size_t Access::write(const char *data, size_t count)
{
	return _stream != nullptr ? _stream->write(data, count) : runtime::write(data, count, _file);
}

} // namespace px4_posix

// The buffer

void Stream::prepare_buffer()
{
	if (buffering == UNDECIDED) {
		const int error = errno;
		buffering = px4_posix_isatty(fd) ? _IOLBF : _IOFBF;
		errno = error;
	}

	if (_buffer == nullptr) {
		_buffer = buffering != _IONBF ? static_cast<char *>(malloc(BUFSIZ)) : nullptr;
		_is_own_buffer = _buffer != nullptr;
		_size = _is_own_buffer ? BUFSIZ : 1;
		_buffer = _is_own_buffer ? _buffer : &_single;
	}
}

void Stream::set_buffer(char *memory_for_it, int mode, size_t buffer_size)
{
	drop_buffer();
	buffering = mode;

	if (mode != _IONBF && memory_for_it != nullptr && buffer_size > 0) {
		_buffer = memory_for_it;
		_size = buffer_size;
	}
}

void Stream::drop_buffer()
{
	if (_is_own_buffer) {
		free(_buffer);
		_is_own_buffer = false;
	}

	_buffer = nullptr;
}

ssize_t Stream::receive(char *data, size_t count)
{
	if ((flags & O_ACCMODE) == O_WRONLY) {
		has_failed = true;
		return fail(EBADF);
	}

	if (is_at_end || !flush()) {
		return is_at_end ? 0 : -1;
	}

	if (buffering != _IOFBF && filled == 0 && pthread_mutex_trylock(&px4_posix_stdout.mutex) == 0) {
		px4_posix_stdout.flush(); // a question that has to be on the screen before the answer
		pthread_mutex_unlock(&px4_posix_stdout.mutex);
	}

	const ssize_t length = memory != nullptr ? memory->read(data, count) : px4_posix_read(fd, data, std::min<size_t>(count, INT_MAX));
	is_at_end = length == 0;
	has_failed = has_failed || length < 0;
	return length;
}

bool Stream::send(const char *data, size_t count)
{
	while (count > 0) {
		const ssize_t length = memory != nullptr ? memory->write(data, count)
				       : px4_posix_write(fd, data, std::min<size_t>(count, INT_MAX));

		if (length < 0) {
			has_failed = true;
			return false;
		}

		data += length;
		count -= static_cast<size_t>(length);
	}

	return true;
}

off_t Stream::move(off_t offset, int whence)
{
	return memory != nullptr ? memory->seek(offset, whence) : px4_posix_lseek(fd, offset, whence);
}

int Stream::get()
{
	if (_pushed_count > 0) {
		return _pushed[--_pushed_count];
	}

	if (_position == _end) {
		prepare_buffer();
		const ssize_t length = receive(_buffer, _size);

		if (length <= 0) {
			return EOF;
		}

		_position = 0;
		_end = static_cast<size_t>(length);
	}

	return static_cast<unsigned char>(_buffer[_position++]);
}

bool Stream::unget(int character)
{
	if (character == EOF || _pushed_count == static_cast<int>(sizeof(_pushed)) || (flags & O_ACCMODE) == O_WRONLY || !flush()) {
		return false;
	}

	_pushed[_pushed_count++] = static_cast<unsigned char>(character);
	is_at_end = false;
	return true;
}

size_t Stream::read(char *data, size_t count)
{
	size_t done = 0;

	while (done < count) {
		if (_pushed_count == 0 && _position < _end) {
			const size_t part = std::min(count - done, _end - _position);
			memcpy(data + done, _buffer + _position, part);
			_position += part;
			done += part;
			continue;
		}

		prepare_buffer();

		if (_pushed_count == 0 && count - done >= _size) { // no detour through the buffer
			const ssize_t length = receive(data + done, count - done);

			if (length <= 0) {
				break;
			}

			done += static_cast<size_t>(length);
			continue;
		}

		const int character = get();

		if (character == EOF) {
			break;
		}

		data[done++] = static_cast<char>(character);
	}

	return done;
}

size_t Stream::write(const char *data, size_t count)
{
	if ((flags & O_ACCMODE) == O_RDONLY) {
		has_failed = true;
		errno = EBADF;
		return 0;
	}

	if (!stop_reading()) { // a connection: the buffer keeps what has arrived
		return send(data, count) ? count : 0;
	}

	prepare_buffer();

	for (size_t done = 0; done < count;) {
		if (filled == 0 && count - done >= _size) {
			return send(data + done, count - done) ? count : done;
		}

		const size_t part = std::min(count - done, _size - filled);
		memcpy(_buffer + filled, data + done, part);
		filled += part;

		if (filled == _size && !flush()) {
			return done;
		}

		done += part;
	}

	if ((buffering == _IOLBF && memchr(data, '\n', count) != nullptr) || is_ending) {
		return flush() ? count : 0;
	}

	return count;
}

bool Stream::flush()
{
	const size_t count = filled.exchange(0);
	const bool is_done = count == 0 || send(_buffer, count);

	if (memory != nullptr) {
		memory->publish();
	}

	return is_done;
}

bool Stream::stop_reading()
{
	const off_t distance = ahead();

	if (distance != 0) {
		const int error = errno;

		if (move(-distance, SEEK_CUR) == -1) {
			errno = error;
			return _position == _end;
		}

		_pushed_count = 0;
		_position = _end = 0;
	}

	return true;
}

bool Stream::seek(off_t offset, int whence)
{
	if (!flush() || move(whence == SEEK_CUR ? offset - ahead() : offset, whence) == -1) {
		return false;
	}

	_pushed_count = 0;
	_position = _end = 0;
	is_at_end = false;
	return true;
}

off_t Stream::tell()
{
	// What waits for a file with O_APPEND goes to its end, wherever the position is now
	const off_t position = move(0, filled != 0 && (flags & O_APPEND) ? SEEK_END : SEEK_CUR);
	return position == -1 ? -1 : position - ahead() + static_cast<off_t>(filled);
}

bool Stream::reset()
{
	const bool is_done = flush();
	stop_reading();
	drop_buffer(); // the next one is chosen for the next file
	buffering = this == &px4_posix_stderr ? _IONBF : UNDECIDED;
	_position = _end = 0;
	_pushed_count = 0;
	is_at_end = has_failed = false;
	return is_done;
}

bool Stream::close()
{
	const bool is_done = reset();

	if (memory != nullptr) {
		delete memory;
		memory = nullptr;
		return is_done;
	}

	const int number = fd;
	fd = -1;
	return px4_posix_close(number) == 0 && is_done;
}

// <stdio.h>

FILE *px4_posix_fopen(const char *path, const char *mode)
{
	int flags;

	if (!parse_mode(mode, flags)) {
		return nullptr;
	}

	const int fd = px4_posix_open(AT_FDCWD, path, flags, 0666);

	if (fd == -1) {
		return nullptr;
	}

	Stream *const stream = open_stream(fd, flags);

	if (stream == nullptr) {
		px4_posix_close(fd);

	} else if ((flags & O_APPEND) && (flags & O_ACCMODE) == O_WRONLY) {
		stream->seek(0, SEEK_END); // for ftell()
	}

	return reinterpret_cast<FILE *>(stream);
}

/** Whether a descriptor allows what a stream with these flags may do. If not, errno is EBADF or `error`. */
static bool allows(int fd, int flags, int error)
{
	const int now = px4_posix_fcntl(fd, F_GETFL, 0);

	if (now != -1 && (now & O_ACCMODE) != O_RDWR && (now & O_ACCMODE) != (flags & O_ACCMODE)) {
		errno = error;
		return false;
	}

	if (now != -1 && (flags & ~now & O_APPEND)) {
		px4_posix_fcntl(fd, F_SETFL, now | O_APPEND);
	}

	return now != -1;
}

FILE *px4_posix_fdopen(int fd, const char *mode)
{
	int flags;

	if (!parse_mode(mode, flags) || !allows(fd, flags, EINVAL)) {
		return nullptr;
	}

	if (flags & O_CLOEXEC) {
		px4_posix_fcntl(fd, F_SETFD, FD_CLOEXEC);
	}

	return reinterpret_cast<FILE *>(open_stream(fd, flags));
}

FILE *px4_posix_freopen(const char *path, const char *mode, FILE *file)
{
	const Access access(file);
	Stream *const stream = access.stream();
	int flags;

	if (stream == nullptr || !parse_mode(mode, flags)) {
		errno = EINVAL;
		return nullptr;
	}

	stream->reset();
	stream->flags = flags & (O_ACCMODE | O_APPEND);

	if (path == nullptr) { // only the mode changes
		if (!allows(stream->fd, flags, EBADF)) {
			stream->close();
			return nullptr;
		}

		return file;
	}

	const int opened = px4_posix_open(AT_FDCWD, path, flags, 0666);

	if (opened == -1 || stream->fd == -1) {
		const int error = errno;
		stream->close();
		stream->fd = opened;
		errno = error;

	} else {
		// The number stays: child processes and the C runtime know the standard streams by it
		px4_posix_dup3(opened, stream->fd, flags & O_CLOEXEC);
		px4_posix_close(opened);
	}

	return opened != -1 ? file : nullptr;
}

int px4_posix_fclose(FILE *file)
{
	Stream *const stream = own(file);
	bool is_done;

	if (stream == nullptr) {
		return runtime::close(file);
	}

	const bool is_open = remove_from_list(stream);
	{
		const Access access(file);
		is_done = stream->close();
	}

	if (is_open && !is_standard(stream)) {
		// The server of px4 closes the stream of a client that has left, and the thread of that client may still use
		// it. For it the stream is closed and not a piece of free memory, until 64 others are closed too
		static std::atomic<Stream *> closed[64];
		static std::atomic<unsigned int> count{0};
		delete closed[count++ % std::size(closed)].exchange(stream);
	}

	return is_done ? 0 : EOF;
}

int px4_posix_fflush(FILE *file)
{
	if (file != nullptr) {
		const Access access(file);
		Stream *const stream = access.stream();

		if (stream == nullptr) {
			return runtime::flush(file);
		}

		return stream->flush() && (stream->stop_reading(), true) ? 0 : EOF;
	}

	int result = 0;
	pthread_mutex_lock(&list_mutex);

	for (Stream *stream = streams; stream != nullptr; stream = stream->next) {
		if (stream->filled != 0) { // a thread that waits for input keeps its stream locked, but has nothing to write
			result |= px4_posix_fflush(reinterpret_cast<FILE *>(stream));
		}
	}

	pthread_mutex_unlock(&list_mutex);
	return result;
}

FILE *px4_posix_fmemopen(void *buffer, size_t size, const char *mode)
{
	int flags;

	if (!parse_mode(mode, flags)) {
		return nullptr;
	}

	if (size == 0) {
		errno = EINVAL;
		return nullptr;
	}

	return open_memory(new (std::nothrow) Memory(static_cast<char *>(buffer), size, flags), flags);
}

FILE *px4_posix_open_memstream(char **data, size_t *size)
{
	return open_memory(new (std::nothrow) Memory(data, size), O_WRONLY);
}

void px4_posix_clearerr(FILE *file)
{
	const Access access(file);

	if (Stream *stream = access.stream()) {
		stream->is_at_end = stream->has_failed = false;

	} else {
		runtime::clear_error(file);
	}
}

int px4_posix_feof(FILE *file)
{
	const Access access(file);
	return access.stream() != nullptr ? access.stream()->is_at_end : runtime::is_at_end(file);
}

int px4_posix_ferror(FILE *file)
{
	const Access access(file);
	return access.stream() != nullptr ? access.stream()->has_failed : runtime::has_failed(file);
}

int px4_posix_fileno(FILE *file)
{
	// Without the lock, which a thread that waits for input has. The number stays the same while the stream is open
	const Stream *const stream = own(file);
	const int fd = stream != nullptr ? stream->fd : runtime::number(file);
	return fd >= 0 ? fd : fail(EBADF);
}

int px4_posix_fseeko(FILE *file, off_t offset, int whence)
{
	const Access access(file);

	if (whence < SEEK_SET || whence > SEEK_END) {
		return fail(EINVAL);
	}

	return access.stream() == nullptr ? runtime::seek(file, offset, whence) : access.stream()->seek(offset, whence) ? 0 : -1;
}

off_t px4_posix_ftello(FILE *file)
{
	const Access access(file);
	return access.stream() != nullptr ? access.stream()->tell() : runtime::tell(file);
}

int px4_posix_setvbuf(FILE *file, char *buffer, int mode, size_t size)
{
	const Access access(file);
	Stream *const stream = access.stream();

	if (mode != _IOFBF && mode != _IOLBF && mode != _IONBF) {
		return fail(EINVAL);
	}

	if (stream == nullptr) {
		return runtime::set_buffer(file, buffer, mode, size);
	}

	if (!stream->flush() || !stream->stop_reading()) {
		return -1;
	}

	stream->set_buffer(buffer, mode, size);
	return 0;
}

void px4_posix_flockfile(FILE *file)
{
	Stream *const stream = own(file);
	stream != nullptr ? static_cast<void>(pthread_mutex_lock(&stream->mutex)) : runtime::lock(file);
}

int px4_posix_ftrylockfile(FILE *file)
{
	Stream *const stream = own(file);
	return stream != nullptr ? pthread_mutex_trylock(&stream->mutex) : EBUSY; // the runtime has nothing for this
}

void px4_posix_funlockfile(FILE *file)
{
	Stream *const stream = own(file);
	stream != nullptr ? static_cast<void>(pthread_mutex_unlock(&stream->mutex)) : runtime::unlock(file);
}

int px4_posix_fgetc(FILE *file) { return Access(file).get(); }

int px4_posix_ungetc(int character, FILE *file) { return Access(file).unget(character) ? static_cast<unsigned char>(character) : EOF; }

char *px4_posix_fgets(char *text, int size, FILE *file)
{
	Access access(file);
	int length = 0;

	while (length < size - 1) {
		const int character = access.get();

		if (character == EOF) {
			// The end is no reason to throw away what was before it, but an error is
			if (length == 0 || px4_posix_ferror(file)) {
				return nullptr;
			}

			break;
		}

		text[length++] = static_cast<char>(character);

		if (character == '\n') {
			break;
		}
	}

	text[length] = '\0';
	return text;
}

ssize_t px4_posix_getdelim(char **line, size_t *size, int delimiter, FILE *file)
{
	if (line == nullptr || size == nullptr) {
		return fail(EINVAL);
	}

	Access access(file);
	size_t length = 0;
	int character;

	do {
		character = access.get();

		if (character == EOF && (length == 0 || px4_posix_ferror(file))) {
			return -1;
		}

		if (*line == nullptr || length + 2 > *size) {
			const size_t larger = std::max<size_t>(120, 2 * length);
			char *const memory = static_cast<char *>(realloc(*line, larger));

			if (memory == nullptr) {
				return -1; // with errno ENOMEM
			}

			*line = memory;
			*size = larger;
		}

		if (character != EOF) {
			(*line)[length++] = static_cast<char>(character);
		}
	} while (character != EOF && character != delimiter);

	(*line)[length] = '\0';
	return static_cast<ssize_t>(length);
}

size_t px4_posix_fread(void *data, size_t size, size_t count, FILE *file)
{
	return size != 0 ? Access(file).read(static_cast<char *>(data), size * count) / size : 0;
}

size_t px4_posix_fwrite(const void *data, size_t size, size_t count, FILE *file)
{
	return size != 0 ? Access(file).write(static_cast<const char *>(data), size * count) / size : 0;
}

int px4_posix_fputc(int character, FILE *file)
{
	const char byte = static_cast<char>(character);
	return Access(file).write(&byte, 1) == 1 ? static_cast<unsigned char>(byte) : EOF;
}

int px4_posix_fputs(const char *text, FILE *file)
{
	const size_t length = strlen(text);
	return Access(file).write(text, length) == length ? 0 : EOF;
}

int px4_posix_puts(const char *text)
{
	const Access access(stdout); // no other thread gets between the text and the end of the line
	return px4_posix_fputs(text, stdout) == 0 && px4_posix_fputc('\n', stdout) == '\n' ? 0 : EOF;
}

int px4_posix_vfprintf(FILE *file, const char *format, va_list arguments)
{
	const Text text(format, arguments);
	const size_t length = static_cast<size_t>(std::max(text.length(), 0));
	return Access(file).write(text.data(), length) == length ? text.length() : -1;
}

int px4_posix_vdprintf(int fd, const char *format, va_list arguments)
{
	const Text text(format, arguments);

	for (int written = 0; written < text.length();) {
		const ssize_t part = px4_posix_write(fd, text.data() + written, static_cast<size_t>(text.length() - written));

		if (part == -1) {
			return -1;
		}

		written += static_cast<int>(part);
	}

	return text.length();
}

int px4_posix_vasprintf(char **result, const char *format, va_list arguments)
{
	const Text text(format, arguments);
	*result = text.length() >= 0 ? strndup(text.data(), static_cast<size_t>(text.length())) : nullptr;
	return *result != nullptr ? text.length() : -1;
}

int px4_posix_vfscanf(FILE *file, const char *format, va_list arguments)
{
	class StreamSource : public Source
	{
	public:
		explicit StreamSource(FILE *file) : _access(file) {}

		int get() override { return _access.get(); }
		void unget(int character) override { _access.unget(character); }

	private:
		Access _access;
	};

	StreamSource source(file);
	return scan(source, format, arguments);
}

void px4_posix_perror(const char *text)
{
	const int error = errno;
	const bool has_text = text != nullptr && *text != '\0';
	fprintf(stderr, "%s%s%s\n", has_text ? text : "", has_text ? ": " : "", strerror(error));
	errno = error;
}

char *px4_posix_ctermid(char *name)
{
	static char own_name[L_ctermid];
	return strcpy(name != nullptr ? name : own_name, "/dev/tty");
}

char *px4_posix_tmpnam(char *name)
{
	static char own_name[L_tmpnam];
	char *const result = name != nullptr ? name : own_name;

	do {
		unsigned int number[2];
		getentropy(number, sizeof(number));
		snprintf(result, L_tmpnam, P_tmpdir "/%07x%07x", number[0] >> 4, number[1] >> 4);
	} while (access(result, F_OK) == 0);

	return result;
}

FILE *px4_posix_tmpfile(void)
{
	char name[] = P_tmpdir "/tmpfile-XXXXXX";
	const int fd = px4_posix_mkostemp(name, 0);

	if (fd == -1) {
		return nullptr;
	}

	unlink(name); // it lives until it is closed
	return px4_posix_fdopen(fd, "w+");
}
