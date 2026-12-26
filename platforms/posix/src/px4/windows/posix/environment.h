/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file environment.h
 *
 * The environment, for child processes.
 */

#pragma once

#include <string>
#include <vector>

namespace px4_posix
{

/** What CreateProcessW() takes as the environment of a child that gets these strings "NAME=value". */
std::wstring environment_block(char *const variables[]);

/** The directories of the variable PATH. */
std::vector<std::string> search_path();

} // namespace px4_posix
