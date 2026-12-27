/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file runtime.h
 *
 * The stream functions of the C runtime, whose names the layer uses for its own.
 *
 * They are for a FILE that the runtime has made. Libraries get one from fopen_s() or _wfopen(), and
 * then read and close it with the functions of <stdio.h>, which are those of the layer.
 */

#pragma once

#include <stdio.h>
#include <sys/types.h>

namespace px4_posix
{
namespace runtime
{

void clear_error(FILE *file);
int close(FILE *file);
int flush(FILE *file);
int get(FILE *file);
bool has_failed(FILE *file);
bool is_at_end(FILE *file);
void lock(FILE *file);
int number(FILE *file);
size_t read(void *data, size_t count, FILE *file);
int seek(FILE *file, off_t offset, int whence);
int set_buffer(FILE *file, char *buffer, int mode, size_t size);
off_t tell(FILE *file);
int unget(int character, FILE *file);
void unlock(FILE *file);
size_t write(const void *data, size_t count, FILE *file);

} // namespace runtime
} // namespace px4_posix
