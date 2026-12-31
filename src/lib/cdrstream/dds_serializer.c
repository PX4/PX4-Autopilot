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

#include "dds_serializer.h"


void *dds_malloc(size_t size)
{
	return NULL;
}
void *dds_realloc(void *ptr, size_t new_size)
{
	printf("Error CDR buffer is too small\n");
	return NULL;
}
void dds_free(void *pt)
{

}
const struct dds_cdrstream_allocator dds_allocator = { dds_malloc, dds_realloc, dds_free };

// CDR Xtypes header {0x00, 0x01} indicates it's Little Endian (CDR_LE representation)
const uint8_t ros2_header[4] = {0x00, 0x01, 0x00, 0x00};

// XCDR1 aligns a {1,2,4,8}-byte value to its own size (dds_cdr_get_align() in
// dds_cdrstream.c, for xcdr_version == DDSI_RTPS_CDR_ENC_VERSION_1 -- the only version
// this codebase uses; its ">4 -> 8" cap is a no-op here since every primitive size
// below is already its own alignment).
static uint32_t dds_cdr_align_up(uint32_t pos, uint32_t align)
{
	return (pos + align - 1) & ~(align - 1);
}

// Walks ops the way dds_stream_write_implBO()/dds_stream_write_adrBO()/dds_stream_write_arrBO()
// do, tracking the resulting XCDR1 stream position instead of writing bytes. Mirrors their
// control flow instruction-for-instruction so the result matches exactly, including the
// ops-pointer arithmetic (DDS_OP_ADR_JSR/DDS_OP_ADR_JMP) used to recurse into a nested struct.
//
// abort()s on any opcode, type or flag PX4's uORB message generator does not currently
// produce (confirmed by grepping every generated ops table: no DDS_OP_JSR/JEQ/JEQ4/DLC/
// PLC/PLM/KOF, no DDS_OP_VAL_STR/BST/SEQ/BSQ/UNI/ENU/BMK field, and no DDS_OP_FLAG_OPT/EXT
// field) -- rather than silently under-sizing the caller's buffer if one ever does.
static uint32_t dds_stream_calc_size(const uint32_t *ops, uint32_t pos)
{
	uint32_t insn;

	while (ops && (insn = *ops) != DDS_OP_RTS) {
		if (DDS_OP(insn) != DDS_OP_ADR) {
			abort();
		}

		// Optional fields are present/absent per-instance data, not a fixed size, and
		// external (pointer-stored) fields take a different path in dds_stream_write_adrBO()
		// (dds_cdrstream_write.part.c) that this function doesn't account for -- both are
		// flags on the same insn word, orthogonal to DDS_OP_TYPE, so the switch below can't
		// catch them on its own.
		if ((DDS_OP_FLAGS(insn) & DDS_OP_FLAG_OPT) || (DDS_OP_TYPE_FLAGS(insn) & DDS_OP_FLAG_EXT)) {
			abort();
		}

		switch (DDS_OP_TYPE(insn)) {
		case DDS_OP_VAL_BLN:
		case DDS_OP_VAL_1BY:
			pos = dds_cdr_align_up(pos, 1) + 1;
			ops += 2;
			break;

		case DDS_OP_VAL_2BY:
			pos = dds_cdr_align_up(pos, 2) + 2;
			ops += 2;
			break;

		case DDS_OP_VAL_4BY:
			pos = dds_cdr_align_up(pos, 4) + 4;
			ops += 2;
			break;

		case DDS_OP_VAL_8BY:
			pos = dds_cdr_align_up(pos, 8) + 8;
			ops += 2;
			break;

		case DDS_OP_VAL_ARR: {
				const enum dds_stream_typecode subtype = DDS_OP_SUBTYPE(insn);
				const uint32_t num = ops[2];

				switch (subtype) {
				case DDS_OP_VAL_BLN:
				case DDS_OP_VAL_1BY:
					pos = dds_cdr_align_up(pos, 1) + num * 1;
					ops += 3;
					break;

				case DDS_OP_VAL_2BY:
					pos = dds_cdr_align_up(pos, 2) + num * 2;
					ops += 3;
					break;

				case DDS_OP_VAL_4BY:
					pos = dds_cdr_align_up(pos, 4) + num * 4;
					ops += 3;
					break;

				case DDS_OP_VAL_8BY:
					pos = dds_cdr_align_up(pos, 8) + num * 8;
					ops += 3;
					break;

				case DDS_OP_VAL_STU: {
						const uint32_t *jsr_ops = ops + DDS_OP_ADR_JSR(ops[3]);
						const uint32_t jmp = DDS_OP_ADR_JMP(ops[3]);

						for (uint32_t i = 0; i < num; i++) {
							pos = dds_stream_calc_size(jsr_ops, pos);
						}

						ops += jmp ? jmp : 5;
						break;
					}

				default:
					abort(); // SEQ/BSQ/UNI/ARR/STR/BST/ENU/BMK as an array element

				}

				break;
			}

		case DDS_OP_VAL_EXT: {
				const uint32_t *jsr_ops = ops + DDS_OP_ADR_JSR(ops[2]);
				const uint32_t jmp = DDS_OP_ADR_JMP(ops[2]);

				pos = dds_stream_calc_size(jsr_ops, pos);
				ops += jmp ? jmp : 3;
				break;
			}

		default:
			abort(); // STR/BST/SEQ/BSQ/UNI/ENU/BMK/STU as a direct field

		}
	}

	return pos;
}

uint32_t dds_stream_calc_wire_size(const uint32_t *ops)
{
	return dds_stream_calc_size(ops, 0);
}
