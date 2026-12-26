/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file aligned_memory.cpp
 *
 * Memory with an alignment.
 *
 * malloc() of the runtime gives multiples of 16. For more there is _aligned_malloc(), but then only
 * _aligned_free() takes the memory back, and POSIX promises that free() and realloc() do. So the layer
 * has these two as well. They look whether a block is one of those, and pass on all others.
 */

#define PX4_POSIX_RUNTIME_STDLIB // <stdlib.h> declares the functions of the runtime in this file,
#define PX4_POSIX_RUNTIME_STDIO  // and so does <stdio.h>, because perror() is in both

#include "lock.h"

#include <errno.h>
#include <malloc.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include <algorithm>
#include <atomic>
#include <unordered_map>

using px4_posix::LockGuard;

namespace
{

constexpr size_t USUAL_ALIGNMENT = 16;

using Blocks = std::unordered_map<void *, size_t>;

SRWLOCK lock = SRWLOCK_INIT;
std::atomic<size_t> count{0}; ///< without such a block free() has nothing to look for

/** The blocks with a larger alignment and their sizes. They stay until the end, because objects can free memory after main(). */
Blocks &blocks()
{
	static Blocks *const all = new Blocks;
	return *all;
}

bool can_be_aligned(void *memory) { return count != 0 && reinterpret_cast<uintptr_t>(memory) % (2 * USUAL_ALIGNMENT) == 0; }

} // namespace

extern "C" void *px4_posix_aligned_alloc(size_t alignment, size_t size)
{
	if (alignment == 0 || (alignment & (alignment - 1)) != 0) {
		errno = EINVAL;
		return nullptr;
	}

	if (alignment <= USUAL_ALIGNMENT) {
		return malloc(size);
	}

	void *const memory = _aligned_malloc(std::max<size_t>(size, 1), alignment);

	if (memory == nullptr) {
		errno = ENOMEM;
		return nullptr;
	}

	const LockGuard guard(lock);
	blocks()[memory] = size;
	count = blocks().size();
	return memory;
}

extern "C" int px4_posix_posix_memalign(void **memory, size_t alignment, size_t size)
{
	const int error = errno; // the result says it all
	void *const block = alignment % sizeof(void *) == 0 ? px4_posix_aligned_alloc(alignment, size) : (errno = EINVAL, nullptr);
	const int reason = errno;
	errno = error;

	if (block == nullptr) {
		return reason;
	}

	*memory = block;
	return 0;
}

extern "C" void px4_posix_free(void *memory)
{
	if (can_be_aligned(memory)) {
		const LockGuard guard(lock);

		if (blocks().erase(memory) != 0) {
			count = blocks().size();
			_aligned_free(memory);
			return;
		}
	}

	free(memory);
}

extern "C" void *px4_posix_realloc(void *memory, size_t size)
{
	size_t old_size = SIZE_MAX;

	if (can_be_aligned(memory)) {
		const LockGuard guard(lock);
		const auto found = blocks().find(memory);
		old_size = found != blocks().end() ? found->second : SIZE_MAX;
	}

	const bool is_aligned = old_size != SIZE_MAX;
	void *const result = is_aligned ? malloc(size) : realloc(memory, size); // the alignment is lost, as on other systems

	if (result == nullptr && size != 0) {
		errno = ENOMEM; // Wine does not say so
	}

	if (is_aligned && result != nullptr) {
		memcpy(result, memory, std::min(old_size, size));
		px4_posix_free(memory);
	}

	return result;
}
