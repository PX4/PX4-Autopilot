/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file linkage.h
 *
 * How the POSIX names reach the layer.
 *
 * read(), bind(), unlink() and many other names exist on Windows as well, as C functions of the
 * C runtime or of Winsock with other types and another behaviour. The headers of the layer define
 * them as inline functions that forward to functions with the prefix px4_posix_, so that the two
 * never meet in the linker:
 *
 *  - In C++ they have C++ linkage, also inside an extern "C" block of the including file. Every
 *    file sees the same function, and &read is the same address everywhere.
 *  - In C they are static inline functions.
 *
 * No macro renames anything: members called open(), close() or poll() stay what they are.
 */

#pragma once

#ifdef __cplusplus

#define PX4_POSIX_C_BEGIN extern "C" {
#define PX4_POSIX_C_END }

#define PX4_POSIX_INLINE_BEGIN extern "C++" {
#define PX4_POSIX_INLINE_END }
#define PX4_POSIX_INLINE inline

#else

#define PX4_POSIX_C_BEGIN
#define PX4_POSIX_C_END

#define PX4_POSIX_INLINE_BEGIN
#define PX4_POSIX_INLINE_END
#define PX4_POSIX_INLINE static inline

#endif

// Not _Noreturn: cl.exe has it from C11 on, and libraries are built as older C
#ifdef _MSC_VER
#define PX4_POSIX_NO_RETURN __declspec(noreturn)
#else
#define PX4_POSIX_NO_RETURN __attribute__((noreturn))
#endif
