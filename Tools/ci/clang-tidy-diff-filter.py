#!/usr/bin/env python3
"""
Filter a git diff for consumption by clang-tidy-diff.

Produces a unified diff containing only files that clang-tidy can
actually analyze against the current compilation database:

  - C/C++ source files (.c, .cpp, .cc, .cxx, .m, .mm) must be present
    in compile_commands.json. Files absent from the database are test
    files, excluded code, or platform-specific sources that were not
    compiled. Feeding them to clang-tidy-diff produces spurious
    "header not found" errors (gtest/gtest.h in particular).

  - C++ headers (.hpp, .hxx) pass through. clang-tidy-diff parses each
    one on its own, with flags borrowed from a nearby source file.
    Those under boards/ or platforms/nuttx/ are dropped: they are not
    built for SITL, so the borrowed flags are not theirs.

  - .h headers are dropped. Many are shared with C or are board/NuttX
    configuration, and parsed alone as C++ they draw findings that do
    not apply. The gating clang-tidy run's header filter only matches
    .hpp, so it never lints them either.

  - All other files (CMakeLists.txt, .yml, .md, etc.) are dropped.

Output is a unified diff suitable for piping into clang-tidy-diff.py.
If nothing remains, the output file is empty.

Used by .github/workflows/clang-tidy.yml as a pre-filter for the
`pr-review` artifact producer. Python stdlib only.
"""

import argparse
import importlib.util
import json
import os
import subprocess
import sys


SOURCE_EXTS = {'.c', '.cpp', '.cc', '.cxx', '.m', '.mm'}
HEADER_EXTS = {'.hpp', '.hxx'}
EXCLUDED_HEADER_DIRS = ('boards/', 'platforms/nuttx/')


def load_db_files(build_dir):
    """Return the set of source paths (repo-relative) in compile_commands.json."""
    path = os.path.join(build_dir, 'compile_commands.json')
    with open(path) as f:
        db = json.load(f)
    root = os.path.abspath('.')
    prefix = root + os.sep
    paths = set()
    for entry in db:
        p = entry.get('file', '')
        if p.startswith(prefix):
            paths.add(p[len(prefix):])
        else:
            # Relative or external path; record as-is
            paths.add(p)
    return paths


def vendored_dirs():
    """Vendored directories, from the gating run's list, matched on a '/' boundary."""
    path = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'run-clang-tidy-pr.py')
    spec = importlib.util.spec_from_file_location('run_clang_tidy_pr', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return tuple(d.rstrip('/') + '/' for d in module.VENDORED)


def changed_files(base_ref):
    out = subprocess.check_output(
        ['git', 'diff', '--name-only', '{}...HEAD'.format(base_ref)],
        text=True,
    )
    return [line.strip() for line in out.splitlines() if line.strip()]


def keep_file(path, db_files, vendored):
    """Decide whether to keep this path in the filtered diff."""
    if path.startswith(vendored):
        return False
    ext = os.path.splitext(path)[1].lower()
    if ext in HEADER_EXTS:
        return not path.startswith(EXCLUDED_HEADER_DIRS)
    if ext in SOURCE_EXTS:
        return path in db_files
    return False


def filtered_diff(base_ref, keep_paths):
    if not keep_paths:
        return ''
    cmd = ['git', 'diff', '-U0', '{}...HEAD'.format(base_ref), '--'] + sorted(keep_paths)
    return subprocess.check_output(cmd, text=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--build-dir', required=True,
                        help='CMake build dir containing compile_commands.json')
    parser.add_argument('--base-ref', required=True,
                        help='Git ref to diff against (e.g. origin/main)')
    parser.add_argument('--out', required=True,
                        help='Output path for the filtered unified diff')
    args = parser.parse_args()

    db_files = load_db_files(args.build_dir)
    changed = changed_files(args.base_ref)

    vendored = vendored_dirs()
    keep = [p for p in changed if keep_file(p, db_files, vendored)]
    dropped = [p for p in changed if p not in keep]

    print('clang-tidy-diff-filter: kept {} of {} changed files'.format(
        len(keep), len(changed)))
    if dropped:
        print('  dropped (vendored, not in compile_commands.json, or not source/header):')
        for p in dropped:
            print('    {}'.format(p))

    diff = filtered_diff(args.base_ref, keep)
    with open(args.out, 'w') as f:
        f.write(diff)
    return 0


if __name__ == '__main__':
    sys.exit(main())
