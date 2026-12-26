/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file parts.h
 *
 * The buffers of readv(), writev(), recvmsg() and sendmsg().
 */

#pragma once

#include <errno.h>
#include <limits.h>
#include <sys/types.h>
#include <sys/uio.h>

#include <algorithm>
#include <memory>
#include <new>

namespace px4_posix
{

/**
 * One buffer in place of several. An object transfers one buffer at a time, and what these functions
 * transfer has to stay together: a datagram, or a short write to a pipe.
 */
class Parts
{
public:
	Parts(const struct iovec *parts, int count) : _parts(parts), _count(count) {}

	/** False with errno. `invalid` is errno for a number of parts out of range. */
	bool allocate(int invalid)
	{
		if (_count < 1 || _count > IOV_MAX) {
			errno = invalid;
			return false;
		}

		for (int i = 0; i < _count; ++i) {
			if (_parts[i].iov_len > static_cast<size_t>(SSIZE_MAX) - _size) {
				errno = EINVAL;
				return false;
			}

			_size += _parts[i].iov_len;
		}

		_data.reset(new (std::nothrow) char[_size + 1]);

		if (!_data) {
			errno = ENOMEM;
			return false;
		}

		return true;
	}

	char *data() const { return _data.get(); }
	size_t size() const { return _size; }

	/** Copies the parts to the buffer. */
	void gather()
	{
		char *position = data();

		for (int i = 0; i < _count; ++i) {
			position = std::copy_n(static_cast<const char *>(_parts[i].iov_base), _parts[i].iov_len, position);
		}
	}

	/** Copies the first `length` bytes of the buffer to the parts. */
	void scatter(ssize_t length)
	{
		const char *position = data();

		for (int i = 0; i < _count && length > 0; ++i) {
			const size_t part = std::min(_parts[i].iov_len, static_cast<size_t>(length));
			std::copy_n(position, part, static_cast<char *>(_parts[i].iov_base));
			position += part;
			length -= part;
		}
	}

private:
	const struct iovec *_parts;
	int _count;
	size_t _size{0};
	std::unique_ptr<char[]> _data;
};

} // namespace px4_posix
