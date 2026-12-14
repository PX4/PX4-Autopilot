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

"""Verify or refresh the PX4 subset from a local Arm CMSIS_5 Git repository.

    git clone --depth 1 --branch 5.9.0 https://github.com/ARM-software/CMSIS_5.git
    python3 src/lib/cmsis_dsp/vendor.py /path/to/CMSIS_5

For an upgrade, update the tag and commit together, adjust manifest.txt for any
dependency changes, then run with --refresh and review the diff. Normal builds
do not need Git access to Arm or run this script.
"""

import argparse
import subprocess
import sys
from pathlib import Path

# CMSIS-Core 5.6.0 and CMSIS-DSP 1.10.0.
TAG = "5.9.0"
COMMIT = "2b7495b8535bdcb306dac29b9ded4cfb679d7e5c"
ROOT = Path(__file__).resolve().parent
VENDOR = ROOT / "CMSIS_5"


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument(
        "repository",
        type=Path,
        help="local CMSIS_5 Git repository containing the pinned tag",
    )
    parser.add_argument(
        "--refresh",
        action="store_true",
        help="replace missing or changed files with pinned blobs",
    )
    args = parser.parse_args()

    def git(*command):
        return subprocess.check_output(["git", "-C", args.repository, *command])

    revision = (
        git("rev-parse", "--verify", f"refs/tags/{TAG}^{{commit}}").decode().strip()
    )
    if revision != COMMIT:
        sys.exit(f"CMSIS_5 {TAG} resolves to {revision}, expected {COMMIT}")

    paths = [ROOT / name for name in (ROOT / "manifest.txt").read_text().splitlines()]
    if len(paths) != len(set(paths)) or VENDOR / "LICENSE" not in paths:
        sys.exit("Invalid CMSIS manifest: duplicate entries or missing license")

    # Read every blob before writing anything. Never import edits from the upstream working tree.
    changed = {}
    for path in paths:
        if VENDOR not in path.parents or path.resolve() != path:
            sys.exit(f"Invalid CMSIS path: {path}")
        source = path.relative_to(VENDOR).as_posix()
        if source == "LICENSE":
            source = "LICENSE.txt"
        data = git("cat-file", "blob", f"{COMMIT}:{source}")
        if not path.is_file() or path.read_bytes() != data:
            changed[path] = data

    extra = {p for p in VENDOR.rglob("*") if p.is_file() or p.is_symlink()} - set(paths)
    for path in sorted(extra):
        print(f"Unexpected: {path.relative_to(ROOT)}")
    if extra:
        sys.exit("Remove unexpected files or update manifest.txt before refreshing")

    for path, data in changed.items():
        if args.refresh:
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_bytes(data)
            print(f"Restored: {path.relative_to(ROOT)}")
        else:
            print(f"Missing or modified: {path.relative_to(ROOT)}")
    if changed and not args.refresh:
        sys.exit("CMSIS verification failed")
    print(f"CMSIS_5 {TAG} ({COMMIT}): {len(paths)} files match")


if __name__ == "__main__":
    try:
        main()
    except (OSError, subprocess.CalledProcessError) as error:
        sys.exit(str(error))
