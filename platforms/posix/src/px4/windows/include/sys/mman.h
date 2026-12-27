/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file mman.h
 *
 * <sys/mman.h>: files and memory in the address space.
 *
 * Limits against POSIX:
 *
 *  - A file can be mapped up to the end of its last page and not beyond: ENXIO.
 *  - MAP_FIXED puts anonymous memory, or a private copy of a file, into memory that mmap() has given
 *    out as anonymous. Everything else fails with EINVAL, because Windows places files in steps of
 *    64 KiB and nothing over something else.
 *  - A file cannot be mapped with PROT_EXEC: ENOTSUP.
 *  - A file cannot get shorter while it is mapped, in any program: EBUSY.
 *  - A shared memory object is a file in /tmp. It survives a restart of the computer.
 *  - Windows can lock single pages into memory, but not all that a process has or will have. So there
 *    is no mlockall().
 */

#pragma once

#include <px4_posix/linkage.h>

#include <errno.h>
#include <stddef.h>
#include <sys/types.h>

#define PROT_NONE  0
#define PROT_READ  1
#define PROT_WRITE 2
#define PROT_EXEC  4

#define MAP_SHARED    0x01
#define MAP_PRIVATE   0x02
#define MAP_FIXED     0x10
#define MAP_ANONYMOUS 0x20
#define MAP_ANON      MAP_ANONYMOUS

#define MAP_FAILED ((void *)-1)

#define MS_ASYNC      1
#define MS_INVALIDATE 2
#define MS_SYNC       4

#define POSIX_MADV_NORMAL     0
#define POSIX_MADV_RANDOM     1
#define POSIX_MADV_SEQUENTIAL 2
#define POSIX_MADV_WILLNEED   3
#define POSIX_MADV_DONTNEED   4

// Those of the BSDs and Linux that only advise. There, MADV_DONTNEED throws the content away
#define MADV_NORMAL     POSIX_MADV_NORMAL
#define MADV_RANDOM     POSIX_MADV_RANDOM
#define MADV_SEQUENTIAL POSIX_MADV_SEQUENTIAL
#define MADV_WILLNEED   POSIX_MADV_WILLNEED

PX4_POSIX_C_BEGIN

int px4_posix_madvise(void *address, size_t length, int advice);
int px4_posix_mlock(const void *address, size_t length);
void *px4_posix_mmap(void *address, size_t length, int protection, int flags, int fd, off_t offset);
int px4_posix_mprotect(void *address, size_t length, int protection);
int px4_posix_msync(void *address, size_t length, int flags);
int px4_posix_munlock(const void *address, size_t length);
int px4_posix_munmap(void *address, size_t length);
int px4_posix_shm_open(const char *name, int flags, mode_t mode);
int px4_posix_shm_unlink(const char *name);

PX4_POSIX_C_END

PX4_POSIX_INLINE_BEGIN

PX4_POSIX_INLINE int madvise(void *address, size_t length, int advice)
{
	const int error = advice != POSIX_MADV_DONTNEED ? px4_posix_madvise(address, length, advice) : EINVAL;

	if (error != 0) {
		errno = error;
	}

	return error != 0 ? -1 : 0;
}

PX4_POSIX_INLINE int mlock(const void *address, size_t length) { return px4_posix_mlock(address, length); }

PX4_POSIX_INLINE void *mmap(void *address, size_t length, int protection, int flags, int fd, off_t offset)
{
	return px4_posix_mmap(address, length, protection, flags, fd, offset);
}

PX4_POSIX_INLINE int mprotect(void *address, size_t length, int protection) { return px4_posix_mprotect(address, length, protection); }
PX4_POSIX_INLINE int msync(void *address, size_t length, int flags) { return px4_posix_msync(address, length, flags); }
PX4_POSIX_INLINE int munlock(const void *address, size_t length) { return px4_posix_munlock(address, length); }
PX4_POSIX_INLINE int munmap(void *address, size_t length) { return px4_posix_munmap(address, length); }
PX4_POSIX_INLINE int posix_madvise(void *address, size_t length, int advice) { return px4_posix_madvise(address, length, advice); }
PX4_POSIX_INLINE int shm_open(const char *name, int flags, mode_t mode) { return px4_posix_shm_open(name, flags, mode); }
PX4_POSIX_INLINE int shm_unlink(const char *name) { return px4_posix_shm_unlink(name); }

PX4_POSIX_INLINE_END
