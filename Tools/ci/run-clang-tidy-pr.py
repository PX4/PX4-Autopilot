#!/usr/bin/env python3
"""
Run clang-tidy incrementally on files changed in a PR.

Usage: run-clang-tidy-pr.py <base-ref>
  base-ref: e.g. origin/main

Computes the set of translation units (TUs) affected by the PR diff,
then invokes Tools/run-clang-tidy.py on that subset only, and checks the
changed files for comparisons on unsigned timestamp differences.
Exits 0 silently when no C++ files were changed.
"""

import argparse
import json
import os
import re
import shutil
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor

EXTENSIONS_CPP = {'.cpp', '.c'}
EXTENSIONS_HDR = {'.hpp', '.h'}
# Vendored code stays byte-identical to upstream. clang-tidy-diff-filter.py
# reuses this list so review comments skip it too.
VENDORED = [
    'src/lib/cmsis_dsp/CMSIS_6',
    'src/lib/cmsis_dsp/CMSIS-DSP',
]
# Manual exclusions from Makefile:508
EXCLUDE_EXTRA = '|'.join([
    'src/systemcmds/tests',
    'src/examples',
    *VENDORED,
    'src/lib/drivers/smbus',
    'src/drivers/gpio',
    r'src/modules/commander/failsafe/emscripten',
    r'failsafe_test\.dir',
])
# `now - ts < timeout` on 64-bit timestamps wraps if ts is newer than now and
# reads a fresh sample as very old; `now < ts + timeout` cannot wrap
TIMESTAMP_DIFF_MATCHER = (
    'binaryOperator(hasAnyOperatorName("<", ">", "<=", ">="), hasEitherOperand(ignoringParenImpCasts('
    'binaryOperator(hasOperatorName("-"), hasType(isUnsignedInteger()), hasEitherOperand('
    'expr(hasType(hasDeclaration(typedefNameDecl(hasAnyName("hrt_abstime", "uint64_t"))))))))))'
)


def repo_root():
    try:
        return subprocess.check_output(
            ['git', 'rev-parse', '--show-toplevel'], text=True).strip()
    except subprocess.CalledProcessError:
        print('error: not inside a git repository', file=sys.stderr)
        sys.exit(1)


def changed_files(base_ref, root):
    try:
        out = subprocess.check_output(
            ['git', 'diff', '--name-only', f'{base_ref}...HEAD',
             '--', '*.cpp', '*.hpp', '*.h', '*.c'],
            text=True, cwd=root).strip()
        return out.splitlines() if out else []
    except subprocess.CalledProcessError:
        print(f'error: could not diff against "{base_ref}" — '
              'is the ref valid and fetched?', file=sys.stderr)
        sys.exit(1)


def submodule_paths(root):
    # Returns [] if .gitmodules is absent or has no paths — both valid
    try:
        out = subprocess.check_output(
            ['git', 'config', '--file', '.gitmodules',
             '--get-regexp', 'path'],
            text=True, cwd=root).strip()
        return [line.split()[1] for line in out.splitlines()]
    except subprocess.CalledProcessError:
        return []


def build_exclude(root):
    submodules = '|'.join(submodule_paths(root))
    return f'{submodules}|{EXCLUDE_EXTRA}' if submodules else EXCLUDE_EXTRA


def load_db(build_dir):
    db_path = os.path.join(build_dir, 'compile_commands.json')
    if not os.path.isfile(db_path):
        print(f'error: {db_path} not found', file=sys.stderr)
        print('Run "make px4_sitl_default-clang" first to generate '
              'the compilation database', file=sys.stderr)
        sys.exit(1)
    try:
        with open(db_path) as f:
            return json.load(f)
    except json.JSONDecodeError as e:
        print(f'error: compile_commands.json is malformed: {e}', file=sys.stderr)
        sys.exit(1)


def find_tus(changed, db, root):
    db_files = {e['file'] for e in db}
    result = set()
    for f in changed:
        abs_path = os.path.join(root, f)
        ext = os.path.splitext(f)[1]
        if ext in EXTENSIONS_CPP:
            if abs_path in db_files:
                result.add(abs_path)
        elif ext in EXTENSIONS_HDR:
            hdr = os.path.basename(f)
            for e in db:
                try:
                    if hdr in open(e['file']).read():
                        result.add(e['file'])
                except OSError:
                    pass  # file deleted in PR — skip
    return sorted(result)


def check_timestamp_comparisons(changed, tus, build_dir, root):
    """Print timestamp difference comparisons in the changed files and clang-query failures, return their count."""
    clang_query = shutil.which('clang-query-18') or 'clang-query'
    cmd = [clang_query, '-p', build_dir, '-c', 'set output diag', '-c', f'match {TIMESTAMP_DIFF_MATCHER}']
    # clang-query keeps every parsed TU in memory (~20 MB each), small chunks bound the peak
    chunk_size = 8
    chunks = [tus[i:i + chunk_size] for i in range(0, len(tus), chunk_size)]

    with ThreadPoolExecutor(os.cpu_count()) as pool:
        results = list(pool.map(lambda chunk: subprocess.run(cmd + chunk, capture_output=True, text=True), chunks))

    # clang-query exits 0 on parse errors
    failed = [r for r in results if r.returncode != 0 or 'error:' in r.stderr]

    for r in failed:
        print(r.stderr or f'error: clang-query exited with {r.returncode}', file=sys.stderr)

    changed_abs = {os.path.join(root, f) for f in changed}
    found = set()

    for line in ''.join(r.stdout for r in results).splitlines():
        m = re.match(r'(.+?):(\d+):(\d+): note: "root" binds here', line)

        if m and os.path.normpath(m.group(1)) in changed_abs:
            found.add((os.path.relpath(os.path.normpath(m.group(1)), root), int(m.group(2)), int(m.group(3))))

    for path, line, col in sorted(found):
        print(f'{path}:{line}:{col}: error: unsigned timestamp difference in comparison wraps if the subtracted '
              'timestamp is newer, write it as `now < ts + timeout`')

    return len(found) + len(failed)


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('base_ref',
                        help='Git ref to diff against, e.g. origin/main')
    args = parser.parse_args()

    root = repo_root()
    build_dir = os.path.join(root, 'build', 'px4_sitl_default-clang')

    run_tidy = os.path.join(root, 'Tools', 'run-clang-tidy.py')
    if not os.path.isfile(run_tidy):
        print(f'error: {run_tidy} not found', file=sys.stderr)
        sys.exit(1)

    changed = changed_files(args.base_ref, root)
    if not changed:
        print('No C++ files changed — skipping clang-tidy')
        sys.exit(0)

    db = load_db(build_dir)
    tus = find_tus(changed, db, root)

    if not tus:
        print('No matching TUs in compile_commands.json — skipping clang-tidy')
        sys.exit(0)

    print(f'Running clang-tidy on {len(tus)} translation unit(s)')

    exclude = build_exclude(root)
    result = subprocess.run(
        [sys.executable, run_tidy,
         '-header-filter=.*\\.hpp',
         '-j0',
         f'-exclude={exclude}',
         '-p', build_dir] + tus
    )

    print('Checking timestamp comparisons')
    timestamp_findings = check_timestamp_comparisons(
        changed, [tu for tu in tus if not re.search(exclude, tu)], build_dir, root)

    sys.exit(result.returncode or (1 if timestamp_findings else 0))


if __name__ == '__main__':
    main()
