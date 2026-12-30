#!/usr/bin/env python3

############################################################################
#
#   Copyright (c) 2026 PX4 Development Team. All rights reserved.
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions
# are met:
#
# 1. Redistributions of source code must retain the above copyright
#    notice, this list of conditions and the following disclaimer.
# 2. Redistributions in binary form must reproduce the above copyright
#    notice, this list of conditions and the following disclaimer in
#    the documentation and/or other materials provided with the
#    distribution.
# 3. Neither the name PX4 nor the names of its contributors may be
#    used to endorse or promote products derived from this software
#    without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
# "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
# LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
# FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
# COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
# INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
# BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
# OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
# AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
# LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
# ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.
#
############################################################################

"""Select the exact Q15 coefficient pairs used by PX4's forward real FFTs."""

import re
import sys
from pathlib import Path


def compact_table(source, name):
    # Keep pairs together: the 1024-point FFT visits every eighth complex
    # coefficient in Arm's 8192-point table. Shorter FFTs use this same subset.
    table = re.search(rf"\b{name}\[8192\][^=]*=\s*{{([^}}]+)}};", source)
    values = re.findall(r"\(q15_t\)(0x[0-9a-fA-F]{1,4})", table[1]) if table else []
    if len(values) != 8192:
        raise ValueError(f"Unexpected CMSIS table format for {name}")
    return [int(value, 16) for i, value in enumerate(values) if (i // 2) % 8 == 0]


def main():
    source = Path(sys.argv[1]).read_text()
    lines = [
        "// SPDX-License-Identifier: Apache-2.0",
        "// Copyright (C) 2010-2021 ARM Limited or its affiliates. All rights reserved.",
        "// Subsampled from CMSIS-DSP arm_common_tables.c by generate_rfft_tables.py.",
        "#include <cmsis_dsp/RfftQ15.hpp>",
        "namespace cmsis_dsp {",
    ]
    for name in ("realCoefAQ15", "realCoefBQ15"):
        values = compact_table(source, name)
        lines.append(f"alignas(4) const q15_t {name}[1024] = {{")
        signed = [str(v if v < 32768 else v - 65536) for v in values]
        for i in range(0, len(signed), 8):
            lines.append(", ".join(signed[i : i + 8]) + ",")
        lines.append("};")
    lines.append("}")
    Path(sys.argv[2]).write_text("\n".join(lines) + "\n")


if __name__ == "__main__":
    main()
