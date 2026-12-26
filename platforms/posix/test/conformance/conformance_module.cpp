/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file conformance_module.cpp
 *
 * A module that a test loads while it runs.
 */

extern "C" int conformance_answer()
{
	return 42;
}
