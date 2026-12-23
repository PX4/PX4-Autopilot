#!/usr/bin/env python3
"""Check board defconfigs against the Dronecode USB ID registry
(https://github.com/Dronecode/usb-ids).

Meant for the usb_ids.yml workflow; run from the repository root.
A pull request checks the defconfigs it adds or modifies, or every board
defconfig when it changes the USB ID tooling itself. A manual run checks
every board defconfig.

A pull request also fails if it adds a board to a USB VID/PID pair that
another board uses, whatever the vendor ID. Boards that share a pair on the
base branch already are left alone.

On a pull request, actions/checkout checks out the test merge commit,
whose first parent is the base branch; the checkout needs fetch-depth 2
so the PR's changes can be diffed locally against it.
"""

import glob
import os
import re
import subprocess
import sys
from typing import Dict, List, Mapping, Set, Tuple

import check_usb_ids

DEFCONFIG_RE = re.compile(r'^boards/[^/]+/[^/]+/nuttx-config/.+/defconfig$')
GUIDE_URL = 'https://docs.px4.io/main/en/hardware/board_support_guide'
# Keep in sync with the pull_request paths filter in usb_ids.yml
TOOLING = frozenset((
    '.github/workflows/usb_ids.yml',
    'Tools/ci/check_usb_ids.py',
    'Tools/ci/test_check_usb_ids.py',
    'Tools/ci/test_usb_ids_runner.py',
    'Tools/ci/usb_ids_runner.py',
))


def all_defconfigs() -> List[str]:
    return sorted(glob.glob('boards/*/*/nuttx-config/*/defconfig'))


def pr_files() -> List[str]:
    """Files the checked-out PR merge commit adds or modifies."""
    diff = subprocess.run(
        ['git', 'diff', '--name-only', '--diff-filter=d', 'HEAD^1', 'HEAD'],
        capture_output=True, text=True)
    if diff.returncode != 0:
        sys.exit(f'error: cannot diff the PR merge commit against its base '
                 f'(is fetch-depth 2?): {diff.stderr.strip()}')
    return diff.stdout.splitlines()


def changed_files(env: Mapping[str, str]) -> Tuple[List[str], bool]:
    """Return (paths, full_tree) for the triggering event."""
    if env.get('GITHUB_EVENT_NAME') != 'pull_request':
        return all_defconfigs(), True

    files = pr_files()
    if TOOLING.intersection(files):
        # a change to the checker itself is proven against every board
        return all_defconfigs(), True
    return files, False


def usb_pairs(rev: str) -> Dict[Tuple[int, int], Set[str]]:
    """Map each (VID, PID) in the boards of a git revision to its boards."""
    grep = subprocess.run(
        ['git', 'grep', '-E', '^CONFIG_CDCACM_(VENDORID|PRODUCTID)=', rev,
         '--', 'boards/*/nuttx-config/*/defconfig'],
        capture_output=True, text=True)
    if grep.returncode > 1:  # 1 is no match
        sys.exit(f'error: cannot read USB IDs at {rev}: '
                 f'{grep.stderr.strip()}')

    ids: Dict[str, Dict[str, int]] = {}  # path -> VENDORID/PRODUCTID
    for line in grep.stdout.splitlines():
        _, path, config = line.split(':', 2)
        match = check_usb_ids.CONFIG_RE.match(config)
        value = check_usb_ids.parse_hex(match.group(3)) if match else None
        if match and value is not None:
            ids.setdefault(path, {})[match.group(1)] = value

    pairs: Dict[Tuple[int, int], Set[str]] = {}
    for path, values in ids.items():
        board = check_usb_ids.board_path(path)
        if board and len(values) == 2:
            pair = (values['VENDORID'], values['PRODUCTID'])
            pairs.setdefault(pair, set()).add(board)
    return pairs


def check_new_duplicates() -> int:
    """Fail if the PR makes more boards share a VID/PID pair than before."""
    base = usb_pairs('HEAD^1')
    violations = 0
    for (vid, pid), boards in sorted(usb_pairs('HEAD').items()):
        before = base.get((vid, pid), set())
        # comparing counts lets a board directory be renamed
        if len(boards) > max(1, len(before)):
            violations += 1
            print(f'error: USB VID/PID 0x{vid:04X}:0x{pid:04X} of '
                  f'{", ".join(sorted(boards - before))} is shared by '
                  f'{len(boards)} boards: {", ".join(sorted(boards))}. '
                  f'Each board needs its own pair, see {GUIDE_URL}',
                  file=sys.stderr)
    print(f'{violations} newly shared VID/PID pair(s)')
    return 1 if violations else 0


def main() -> int:
    paths, full_tree = changed_files(os.environ)
    defconfigs = [p for p in paths if DEFCONFIG_RE.match(p)]
    if not defconfigs:
        print('No board defconfig changes, nothing to check.')
        return 0

    if full_tree:
        print(f'Checking all {len(defconfigs)} board defconfigs.')
    else:
        print('Changed defconfigs:')
        print('\n'.join(defconfigs))

    duplicates = 0
    if os.environ.get('GITHUB_EVENT_NAME') == 'pull_request':
        duplicates = check_new_duplicates()
    registry = check_usb_ids.cmd_check(check_usb_ids.load_registry(),
                                       defconfigs)
    return 1 if duplicates or registry else 0


if __name__ == '__main__':
    sys.exit(main())
