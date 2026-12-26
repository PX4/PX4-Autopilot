/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file runtime.cpp
 */

#define PX4_POSIX_RUNTIME_STDIO // <stdio.h> declares the functions of the runtime in this file

#include "descriptor.h"
#include "runtime.h"

namespace px4_posix
{
namespace runtime
{

void clear_error(FILE *file) { clearerr(file); }

int close(FILE *file)
{
	forget(_fileno(file)); // the runtime closes the descriptor itself
	return fclose(file);
}

int flush(FILE *file) { return fflush(file); }
int get(FILE *file) { return getc(file); }
bool has_failed(FILE *file) { return ferror(file); }
bool is_at_end(FILE *file) { return feof(file); }
void lock(FILE *file) { _lock_file(file); }
int number(FILE *file) { return _fileno(file); }

size_t read(void *data, size_t count, FILE *file) { return fread(data, 1, count, file); }
int seek(FILE *file, off_t offset, int whence) { return _fseeki64(file, offset, whence); }
int set_buffer(FILE *file, char *buffer, int mode, size_t size) { return setvbuf(file, buffer, mode, size); }
off_t tell(FILE *file) { return _ftelli64(file); }
int unget(int character, FILE *file) { return ungetc(character, file); }
void unlock(FILE *file) { _unlock_file(file); }
size_t write(const void *data, size_t count, FILE *file) { return fwrite(data, 1, count, file); }

} // namespace runtime
} // namespace px4_posix
