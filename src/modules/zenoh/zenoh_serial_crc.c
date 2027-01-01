/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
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

/**
 * Table-driven replacement for zenoh-pico's bitwise _z_crc32 (src/utils/checksum.c).
 *
 * The serial wire format (zenoh-pico and the router's z-serial crate) uses a reflected
 * CRC-32 shift with the unreflected polynomial 0x04C11DB7, so the standard CRC-32 in
 * NuttX (crc32part) or PX4 (crc32_signature) gives a different result and cannot be used.
 * The table below is z-serial's table for that polynomial.
 */

#include <stddef.h>
#include <stdint.h>

#include "zenoh-pico/utils/checksum.h"

static const uint32_t crc_table[256] = {
	0x00000000, 0x06233697, 0x05c45641, 0x03e760d6, 0x020a97ed, 0x0429a17a,
	0x07cec1ac, 0x01edf73b, 0x04152fda, 0x0236194d, 0x01d1799b, 0x07f24f0c,
	0x061fb837, 0x003c8ea0, 0x03dbee76, 0x05f8d8e1, 0x01a864db, 0x078b524c,
	0x046c329a, 0x024f040d, 0x03a2f336, 0x0581c5a1, 0x0666a577, 0x004593e0,
	0x05bd4b01, 0x039e7d96, 0x00791d40, 0x065a2bd7, 0x07b7dcec, 0x0194ea7b,
	0x02738aad, 0x0450bc3a, 0x0350c9b6, 0x0573ff21, 0x06949ff7, 0x00b7a960,
	0x015a5e5b, 0x077968cc, 0x049e081a, 0x02bd3e8d, 0x0745e66c, 0x0166d0fb,
	0x0281b02d, 0x04a286ba, 0x054f7181, 0x036c4716, 0x008b27c0, 0x06a81157,
	0x02f8ad6d, 0x04db9bfa, 0x073cfb2c, 0x011fcdbb, 0x00f23a80, 0x06d10c17,
	0x05366cc1, 0x03155a56, 0x06ed82b7, 0x00ceb420, 0x0329d4f6, 0x050ae261,
	0x04e7155a, 0x02c423cd, 0x0123431b, 0x0700758c, 0x06a1936c, 0x0082a5fb,
	0x0365c52d, 0x0546f3ba, 0x04ab0481, 0x02883216, 0x016f52c0, 0x074c6457,
	0x02b4bcb6, 0x04978a21, 0x0770eaf7, 0x0153dc60, 0x00be2b5b, 0x069d1dcc,
	0x057a7d1a, 0x03594b8d, 0x0709f7b7, 0x012ac120, 0x02cda1f6, 0x04ee9761,
	0x0503605a, 0x032056cd, 0x00c7361b, 0x06e4008c, 0x031cd86d, 0x053feefa,
	0x06d88e2c, 0x00fbb8bb, 0x01164f80, 0x07357917, 0x04d219c1, 0x02f12f56,
	0x05f15ada, 0x03d26c4d, 0x00350c9b, 0x06163a0c, 0x07fbcd37, 0x01d8fba0,
	0x023f9b76, 0x041cade1, 0x01e47500, 0x07c74397, 0x04202341, 0x020315d6,
	0x03eee2ed, 0x05cdd47a, 0x062ab4ac, 0x0009823b, 0x04593e01, 0x027a0896,
	0x019d6840, 0x07be5ed7, 0x0653a9ec, 0x00709f7b, 0x0397ffad, 0x05b4c93a,
	0x004c11db, 0x066f274c, 0x0588479a, 0x03ab710d, 0x02468636, 0x0465b0a1,
	0x0782d077, 0x01a1e6e0, 0x04c11db7, 0x02e22b20, 0x01054bf6, 0x07267d61,
	0x06cb8a5a, 0x00e8bccd, 0x030fdc1b, 0x052cea8c, 0x00d4326d, 0x06f704fa,
	0x0510642c, 0x033352bb, 0x02dea580, 0x04fd9317, 0x071af3c1, 0x0139c556,
	0x0569796c, 0x034a4ffb, 0x00ad2f2d, 0x068e19ba, 0x0763ee81, 0x0140d816,
	0x02a7b8c0, 0x04848e57, 0x017c56b6, 0x075f6021, 0x04b800f7, 0x029b3660,
	0x0376c15b, 0x0555f7cc, 0x06b2971a, 0x0091a18d, 0x0791d401, 0x01b2e296,
	0x02558240, 0x0476b4d7, 0x059b43ec, 0x03b8757b, 0x005f15ad, 0x067c233a,
	0x0384fbdb, 0x05a7cd4c, 0x0640ad9a, 0x00639b0d, 0x018e6c36, 0x07ad5aa1,
	0x044a3a77, 0x02690ce0, 0x0639b0da, 0x001a864d, 0x03fde69b, 0x05ded00c,
	0x04332737, 0x021011a0, 0x01f77176, 0x07d447e1, 0x022c9f00, 0x040fa997,
	0x07e8c941, 0x01cbffd6, 0x002608ed, 0x06053e7a, 0x05e25eac, 0x03c1683b,
	0x02608edb, 0x0443b84c, 0x07a4d89a, 0x0187ee0d, 0x006a1936, 0x06492fa1,
	0x05ae4f77, 0x038d79e0, 0x0675a101, 0x00569796, 0x03b1f740, 0x0592c1d7,
	0x047f36ec, 0x025c007b, 0x01bb60ad, 0x0798563a, 0x03c8ea00, 0x05ebdc97,
	0x060cbc41, 0x002f8ad6, 0x01c27ded, 0x07e14b7a, 0x04062bac, 0x02251d3b,
	0x07ddc5da, 0x01fef34d, 0x0219939b, 0x043aa50c, 0x05d75237, 0x03f464a0,
	0x00130476, 0x063032e1, 0x0130476d, 0x071371fa, 0x04f4112c, 0x02d727bb,
	0x033ad080, 0x0519e617, 0x06fe86c1, 0x00ddb056, 0x052568b7, 0x03065e20,
	0x00e13ef6, 0x06c20861, 0x072fff5a, 0x010cc9cd, 0x02eba91b, 0x04c89f8c,
	0x009823b6, 0x06bb1521, 0x055c75f7, 0x037f4360, 0x0292b45b, 0x04b182cc,
	0x0756e21a, 0x0175d48d, 0x048d0c6c, 0x02ae3afb, 0x01495a2d, 0x076a6cba,
	0x06879b81, 0x00a4ad16, 0x0343cdc0, 0x0560fb57,
};

uint32_t _z_crc32(const uint8_t *message, size_t len)
{
	uint32_t crc = 0xFFFFFFFF;

	for (size_t i = 0; i < len; i++) {
		crc = (crc >> 8) ^ crc_table[(crc ^ message[i]) & 0xFF];
	}

	return ~crc;
}
