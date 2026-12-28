#!/usr/bin/env python3
"""
Report whitespace errors in the lines of the given files changed against HEAD,
as git diff --check does.

Only the given files that changed are passed to git, which matches every
tracked file against every path argument.
"""

import subprocess
import sys


def main():
    changed = subprocess.run(['git', 'diff', '--name-only', '-z', 'HEAD'],
                             capture_output=True, check=True).stdout.decode().split('\0')
    files = sorted(set(sys.argv[1:]) & set(changed))

    if not files:
        return 0

    return subprocess.run(['git', 'diff', '--check', 'HEAD', '--', *files]).returncode


if __name__ == '__main__':
    sys.exit(main())
