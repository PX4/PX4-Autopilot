/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file filesystem.h
 *
 * What more than one file of the layer needs to know about the entries of a directory.
 */

#pragma once

#include "path.h"

#include <sys/stat.h>

namespace px4_posix
{

/** The type of a file, S_IFREG and so on, from its attributes and the tag of its reparse point. */
mode_t file_type(DWORD attributes, DWORD reparse_tag);

/** The type of an open file, or 0 if Windows does not tell. */
mode_t file_type(HANDLE handle);

/** The target of a link as readlink() returns it. False if the open file is not a link. */
bool link_target(HANDLE link, std::string &target);

/** True if umask() leaves the owner the right to write in a file that is created with this mode. */
bool is_created_writable(mode_t mode);

/** Fills in what stat() returns for an open file or directory. */
int stat_handle(HANDLE handle, struct stat &status);

/** Removes a file or an empty directory at once, also while it is open. Needs DELETE access. */
bool remove_name(HANDLE handle);

/** A name that no other file has, from 128 random bits. For files that no program looks for by name. */
std::wstring unique_name();

} // namespace px4_posix
