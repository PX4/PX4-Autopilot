/****************************************************************************
 *
 *   Copyright (c) 2023 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

#ifndef DDS_CDRSTREAM_SERDER_H
#define DDS_CDRSTREAM_SERDER_H

#include <stdlib.h>
#include <dds/cdr/dds_cdrstream.h>

extern const struct dds_cdrstream_allocator dds_allocator;
extern const uint8_t ros2_header[4];

#ifdef __cplusplus
extern "C" {
#endif

// Returns the exact number of bytes dds_stream_write(ops, ...) will write
// for a sample of the type ops describes, by walking the same ops table
// dds_stream_write() does -- recursing through DDS_OP_TYPE_EXT (nested
// structs) and DDS_OP_TYPE_ARR of a struct subtype -- and tracking the
// resulting XCDR1 position instead of writing bytes.
//
// This does NOT include the leading 4-byte ros2_header.
//
// This is exact, not an upper bound, for every ops table PX4's uORB message
// generator currently produces: none of them contain a string, sequence,
// union, enum or bitmask field, an optional or external field, or use
// XCDR2-only appendable/mutable extensibility. See dds_serializer.c for
// what happens if one ever does.
uint32_t dds_stream_calc_wire_size(const uint32_t *ops);

#ifdef __cplusplus
}
#endif

#endif //DDS_CDRSTREAM_SERDER_H
