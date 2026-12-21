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
#include <stdint.h>
#include <dds/cdr/dds_cdrstream.h>

extern const struct dds_cdrstream_allocator dds_allocator;
extern const uint8_t ros2_header[4];

#ifdef __cplusplus
extern "C" {
#endif

// Exact XCDR1 body size of a fixed-size type from its generated ops table.
// Returns UINT32_MAX for ops outside the fixed-layout subset px4_msgs
// generates (primitives, bool, fixed arrays, nested structs and arrays of
// structs).
uint32_t dds_stream_fixed_size_xcdr1(const uint32_t *ops);

#ifdef __cplusplus
}
#endif

// Max bytes the XCDR1 wire size can exceed the in-memory uORB struct (o_size):
// CDR pads in declaration order while the struct is packed sorted-by-size.
// Sizes outbound buffers and bounds inbound payloads before stack allocation.
#define CDR_SAFETY_MARGIN 24

#endif //DDS_CDRSTREAM_SERDER_H
