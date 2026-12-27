/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file getopt.h
 *
 * <getopt.h> of GNU and BSD: long options. getopt() itself stops at the first argument that is not an
 * option, as POSIX says; getopt_long() goes on and moves such arguments to the end.
 */

#pragma once

#include <px4_posix/files.h> // getopt(), optarg, optind, opterr, optopt

struct option {
	const char *name;
	int has_arg;
	int *flag;
	int val;
};

#define no_argument       0
#define required_argument 1
#define optional_argument 2

PX4_POSIX_C_BEGIN

int px4_posix_getopt_long(int argc, char *const argv[], const char *options, const struct option *long_options, int *index,
			  int is_long_only);

PX4_POSIX_C_END

PX4_POSIX_INLINE_BEGIN

PX4_POSIX_INLINE int getopt_long(int argc, char *const argv[], const char *options, const struct option *long_options, int *index)
{
	return px4_posix_getopt_long(argc, argv, options, long_options, index, 0);
}

PX4_POSIX_INLINE int getopt_long_only(int argc, char *const argv[], const char *options, const struct option *long_options,
				      int *index)
{
	return px4_posix_getopt_long(argc, argv, options, long_options, index, 1);
}

PX4_POSIX_INLINE_END
