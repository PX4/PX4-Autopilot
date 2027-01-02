/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file endian.h
 *
 * <endian.h>: the byte order. Windows is little-endian on every machine it runs on.
 */

#pragma once

#include <px4_posix/linkage.h>

#include <stdint.h>
#include <stdlib.h> // _byteswap_ushort() and the others

#undef BIG_ENDIAN
#undef BYTE_ORDER
#undef LITTLE_ENDIAN
#undef PDP_ENDIAN

#define LITTLE_ENDIAN 1234
#define BIG_ENDIAN    4321
#define PDP_ENDIAN    3412
#define BYTE_ORDER    LITTLE_ENDIAN

#define __LITTLE_ENDIAN LITTLE_ENDIAN
#define __BIG_ENDIAN    BIG_ENDIAN
#define __BYTE_ORDER    BYTE_ORDER

PX4_POSIX_INLINE_BEGIN

PX4_POSIX_INLINE uint16_t be16toh(uint16_t value) { return _byteswap_ushort(value); }
PX4_POSIX_INLINE uint32_t be32toh(uint32_t value) { return _byteswap_ulong(value); }
PX4_POSIX_INLINE uint64_t be64toh(uint64_t value) { return _byteswap_uint64(value); }
PX4_POSIX_INLINE uint16_t htobe16(uint16_t value) { return _byteswap_ushort(value); }
PX4_POSIX_INLINE uint32_t htobe32(uint32_t value) { return _byteswap_ulong(value); }
PX4_POSIX_INLINE uint64_t htobe64(uint64_t value) { return _byteswap_uint64(value); }
PX4_POSIX_INLINE uint16_t htole16(uint16_t value) { return value; }
PX4_POSIX_INLINE uint32_t htole32(uint32_t value) { return value; }
PX4_POSIX_INLINE uint64_t htole64(uint64_t value) { return value; }
PX4_POSIX_INLINE uint16_t le16toh(uint16_t value) { return value; }
PX4_POSIX_INLINE uint32_t le32toh(uint32_t value) { return value; }
PX4_POSIX_INLINE uint64_t le64toh(uint64_t value) { return value; }

PX4_POSIX_INLINE_END
