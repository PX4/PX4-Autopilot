/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file test_jump.cpp
 *
 * Jumps of <setjmp.h>. They have a file of their own, because test_libc.cpp is built with -fno-builtin, and clang has to
 * know setjmp() on Windows to pass on where the frame of the caller is.
 */

#include "conformance.h"

#include <setjmp.h>

TEST(Jump, GoesBackWithAValue)
{
	static jmp_buf place;
	volatile int passes = 0;
	const int value = setjmp(place);
	passes = passes + 1;

	if (value == 0) {
		longjmp(place, 7);
	}

	EXPECT_EQ(value, 7);
	EXPECT_EQ(passes, 2);
	const int zero = setjmp(place);

	if (zero == 0) {
		longjmp(place, 0);
	}

	EXPECT_EQ(zero, 1);
}
