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

static uint32_t fixed_size_add(uint32_t offset, uint32_t n)
{
	return offset > UINT32_MAX - n ? UINT32_MAX : offset + n;
}

static uint32_t fixed_size_align(uint32_t offset, uint32_t align)
{
	return fixed_size_add(offset, (align - (offset & (align - 1))) & (align - 1));
}

static uint32_t fixed_size_prim(enum dds_stream_typecode type)
{
	switch (type) {
	case DDS_OP_VAL_1BY: return 1;

	case DDS_OP_VAL_2BY: return 2;

	case DDS_OP_VAL_4BY: return 4;

	case DDS_OP_VAL_8BY: return 8;

	default: return 0;
	}
}

static uint32_t dds_stream_fixed_size_impl(const uint32_t *ops, uint32_t offset)
{
	while (*ops != DDS_OP_RTS) {
		const uint32_t insn = *ops;

		if (DDS_OP(insn) != DDS_OP_ADR
		    || (DDS_OP_TYPE_FLAGS(insn) & DDS_OP_FLAG_EXT)
		    || (DDS_OP_FLAGS(insn) & DDS_OP_FLAG_OPT)) {
			return UINT32_MAX;
		}

		switch (DDS_OP_TYPE(insn)) {
		case DDS_OP_VAL_1BY:
		case DDS_OP_VAL_2BY:
		case DDS_OP_VAL_4BY:
		case DDS_OP_VAL_8BY: {
				const uint32_t size = fixed_size_prim(DDS_OP_TYPE(insn));
				offset = fixed_size_add(fixed_size_align(offset, size), size);
				ops += 2;
				break;
			}

		case DDS_OP_VAL_BLN:
			offset = fixed_size_add(offset, 1);
			ops += 2;
			break;

		case DDS_OP_VAL_ARR: {
				const uint32_t num = ops[2];
				const enum dds_stream_typecode subtype = DDS_OP_SUBTYPE(insn);

				if (subtype == DDS_OP_VAL_BLN) {
					offset = fixed_size_add(offset, num);
					ops += 3;

				} else if (subtype == DDS_OP_VAL_STU) {
					const uint32_t *elem_ops = ops + DDS_OP_ADR_JSR(ops[3]);
					const uint32_t jmp = DDS_OP_ADR_JMP(ops[3]);

					for (uint32_t i = 0; i < num; i++) {
						offset = dds_stream_fixed_size_impl(elem_ops, offset);

						if (offset == UINT32_MAX) {
							return UINT32_MAX;
						}
					}

					ops += jmp ? jmp : 5;

				} else {
					const uint32_t elem = fixed_size_prim(subtype);

					if (elem == 0 || num > UINT32_MAX / elem) {
						return UINT32_MAX;
					}

					const uint32_t align = elem > 4 ? 8 : elem;
					offset = fixed_size_add(fixed_size_align(offset, align), num * elem);
					ops += 3;
				}

				break;
			}

		case DDS_OP_VAL_EXT: {
				const uint32_t *sub_ops = ops + DDS_OP_ADR_JSR(ops[2]);
				const uint32_t jmp = DDS_OP_ADR_JMP(ops[2]);

				if ((DDS_OP_FLAGS(insn) & DDS_OP_FLAG_BASE) && sub_ops[0] == DDS_OP_DLC) {
					sub_ops++;
				}

				offset = dds_stream_fixed_size_impl(sub_ops, offset);

				if (offset == UINT32_MAX) {
					return UINT32_MAX;
				}

				ops += jmp ? jmp : 3;
				break;
			}

		default:
			return UINT32_MAX;
		}

		if (offset == UINT32_MAX) {
			return UINT32_MAX;
		}
	}

	return offset;
}

uint32_t dds_stream_fixed_size_xcdr1(const uint32_t *ops)
{
	return dds_stream_fixed_size_impl(ops, 0);
}
