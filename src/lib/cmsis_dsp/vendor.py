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

"""Verify or refresh the PX4 subset from local Arm CMSIS Git repositories.

    git clone --depth 1 --branch v6.4.0 https://github.com/ARM-software/CMSIS_6.git
    git clone --depth 1 --branch v1.18.0 https://github.com/ARM-software/CMSIS-DSP.git
    python3 src/lib/cmsis_dsp/vendor.py --CMSIS_6 /path/to/CMSIS_6 --CMSIS-DSP /path/to/CMSIS-DSP

Each manifest.txt entry starts with the directory named after its source below,
followed by the path in that repository. For an upgrade, update a tag and commit
together, adjust manifest.txt for any dependency changes, then run with --refresh
and review the diff. Normal builds do not need Git access to Arm or run this script.
"""

import argparse
import subprocess
import sys
from pathlib import Path

# Directory under src/lib/cmsis_dsp: (tag, commit)
SOURCES = {
    "CMSIS_6": ("v6.4.0", "af1b110e46a1720349f6f125e386e126767699bd"),
    "CMSIS-DSP": ("v1.18.0", "4b6f26593e9d3b24a9bc93b3646a3a859238eae2"),
}
ROOT = Path(__file__).resolve().parent


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    for name, (tag, _) in SOURCES.items():
        parser.add_argument(
            f"--{name}",
            dest=name,
            type=Path,
            required=True,
            help=f"local {name} Git repository containing tag {tag}",
        )
    parser.add_argument(
        "--refresh",
        action="store_true",
        help="replace missing or changed files with pinned blobs",
    )
    args = parser.parse_args()

    def git(name, *command):
        return subprocess.check_output(["git", "-C", getattr(args, name), *command])

    for name, (tag, commit) in SOURCES.items():
        revision = git(name, "rev-parse", "--verify", f"refs/tags/{tag}^{{commit}}").decode().strip()
        if revision != commit:
            sys.exit(f"{name} {tag} resolves to {revision}, expected {commit}")

    entries = (ROOT / "manifest.txt").read_text().splitlines()
    paths = [ROOT / entry for entry in entries]
    if len(paths) != len(set(paths)):
        sys.exit("Invalid CMSIS manifest: duplicate entries")

    vendors = {name: ROOT / name for name in SOURCES}
    for name, vendor in vendors.items():
        if vendor / "LICENSE" not in paths:
            sys.exit(f"Invalid CMSIS manifest: missing {name}/LICENSE")

    # Read every blob before writing anything. Never import edits from an upstream working tree.
    changed = {}
    for path in paths:
        name = path.relative_to(ROOT).parts[0]
        if name not in vendors or path.resolve() != path:
            sys.exit(f"Invalid CMSIS path: {path}")
        source = path.relative_to(vendors[name]).as_posix()
        data = git(name, "cat-file", "blob", f"{SOURCES[name][1]}:{source}")
        if not path.is_file() or path.read_bytes() != data:
            changed[path] = data

    present = {p for vendor in vendors.values() for p in vendor.rglob("*") if p.is_file() or p.is_symlink()}
    extra = present - set(paths)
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
    pins = ", ".join(f"{name} {tag} ({commit[:8]})" for name, (tag, commit) in SOURCES.items())
    print(f"{pins}: {len(paths)} files match")


if __name__ == "__main__":
    try:
        main()
    except (OSError, subprocess.CalledProcessError) as error:
        sys.exit(str(error))
