"""Shared helpers for loading PX4 board configs and the Kconfig tree.

The single supported way to parse the PX4 Kconfig tree outside of CMake.
src/modules/zenoh/Kconfig sources a generated topic catalog through the
ZENOH_KCONFIG_TOPICS environment variable; CMake generates the catalog and
exports the variable (cmake/kconfig.cmake), so tools that parse Kconfig
without a CMake build must go through ensure_env()/load_kconfig() to get
the same environment.
"""

import atexit
import glob
import os
import shutil
import subprocess
import sys
import tempfile
from collections import namedtuple

import kconfiglib

PX4_ROOT = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..'))
BOARDS_DIR = os.path.join(PX4_ROOT, 'boards')

_ZENOH_GENERATOR = os.path.join(PX4_ROOT, 'Tools', 'zenoh', 'px_generate_zenoh_topic_files.py')
_ZENOH_TEMPLATES = os.path.join(PX4_ROOT, 'Tools', 'zenoh', 'templates', 'zenoh')

# Labels that load standalone; any other label overlays default.px4board
STANDALONE_LABELS = ('default', 'performance-test', 'bootloader', 'canbootloader')

Board = namedtuple('Board', ['manufacturer', 'board', 'path'])
BoardTarget = namedtuple('BoardTarget', ['manufacturer', 'board', 'label', 'path', 'name'])


def ensure_env():
    """Make the Kconfig tree parseable in this process.

    Honors an existing ZENOH_KCONFIG_TOPICS (the CMake case); otherwise
    generates the topic catalog into a temporary directory, exactly as
    cmake/kconfig.cmake does, and exports the variable so child processes
    and later Kconfig constructions inherit it.
    """
    if os.environ.get('ZENOH_KCONFIG_TOPICS'):
        return
    out_dir = tempfile.mkdtemp(prefix='px4_zenoh_kconfig_')
    atexit.register(shutil.rmtree, out_dir, ignore_errors=True)
    msg_files = sorted(glob.glob(os.path.join(PX4_ROOT, 'msg', '*.msg')) +
                       glob.glob(os.path.join(PX4_ROOT, 'msg', 'versioned', '*.msg')))
    # stdout must stay clean: several callers print machine-parsed output.
    # Capture rather than discard it, because the generator reports missing
    # imports on stdout; discarding left a CalledProcessError whose argv dump
    # (every .msg path, ~9kB on one line) buried the actual cause.
    result = subprocess.run([sys.executable, _ZENOH_GENERATOR, '--zenoh-config',
                             '-f'] + msg_files + ['-o', out_dir, '-e', _ZENOH_TEMPLATES],
                            stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
    if result.returncode != 0:
        detail = ((result.stdout or '') + (result.stderr or '')).strip()
        sys.exit('loadconfig: {} failed (exit {})\n{}'.format(
            os.path.basename(_ZENOH_GENERATOR), result.returncode,
            detail or '(no output)'))
    os.environ['ZENOH_KCONFIG_TOPICS'] = os.path.join(out_dir, 'Kconfig.topics')


def load_kconfig(suppress_warnings=False, vendor=None, model=None):
    """Load the PX4 Kconfig tree.

    Must run with the PX4 source root as working directory: relative
    `source` statements resolve against it.

    The tree sources boards/$(VENDOR)/$(MODEL)/Kconfig. Pass vendor and
    model to include the symbols that board defines for itself, as the
    build does (cmake/kconfig.cmake).
    """
    ensure_env()
    if not os.path.isfile('Kconfig'):
        sys.exit('loadconfig: run from the PX4 source root (no Kconfig in {})'.format(os.getcwd()))
    board_env = {'VENDOR': vendor, 'MODEL': model} if vendor and model else {}
    saved_env = {name: os.environ.get(name) for name in board_env}
    os.environ.update(board_env)
    try:
        kconf = kconfiglib.Kconfig()
    finally:
        for name, value in saved_env.items():
            if value is None:
                os.environ.pop(name, None)
            else:
                os.environ[name] = value
    if suppress_warnings:
        kconf.warn_assign_undef = False
        kconf.warn_assign_override = False
        kconf.warn_assign_redun = False
    return kconf


def enumerate_boards():
    """Yield a Board for every boards/<manufacturer>/<board> directory, sorted."""
    for manufacturer in sorted(os.scandir(BOARDS_DIR), key=lambda e: e.name):
        if not manufacturer.is_dir():
            continue
        for board in sorted(os.scandir(manufacturer.path), key=lambda e: e.name):
            if board.is_dir():
                yield Board(manufacturer.name, board.name, board.path)


def enumerate_targets():
    """Yield a BoardTarget for every *.px4board file, sorted."""
    for board in enumerate_boards():
        for entry in sorted(os.scandir(board.path), key=lambda e: e.name):
            if entry.is_file() and entry.name.endswith('.px4board'):
                label = entry.name[:-len('.px4board')]
                yield BoardTarget(board.manufacturer, board.board, label, entry.path,
                                  '_'.join((board.manufacturer, board.board, label)))


def load_target_config(kconf, px4board_path):
    """Load a target's config into kconf, replacing any previous state.

    Exits if the file assigns a value Kconfig cannot use. kconfiglib
    downgrades that to a warning and keeps the symbol's default, so the
    resulting config silently differs from what the file asks for and
    nothing downstream can tell.

    Also exits if the file assigns a symbol that no Kconfig file defines.
    kconfiglib drops such a line, so it is usually left over from a symbol
    that was renamed or removed.
    """
    label = os.path.basename(px4board_path)[:-len('.px4board')]
    first_warning = len(kconf.warnings)
    # Callers may turn this warning off, but it is the only report that
    # names the file and line of an undefined symbol.
    warn_assign_undef = kconf.warn_assign_undef
    kconf.warn_assign_undef = True
    try:
        if label in STANDALONE_LABELS:
            kconf.load_config(px4board_path, replace=True)
        else:
            default_config = os.path.join(os.path.dirname(px4board_path), 'default.px4board')
            kconf.load_config(default_config, replace=True)
            kconf.load_config(px4board_path, replace=False)
    finally:
        kconf.warn_assign_undef = warn_assign_undef

    warnings = kconf.warnings[first_warning:]
    ignored = [w for w in warnings if 'assignment ignored' in w]
    if ignored:
        sys.exit('loadconfig: {}: kconfig discarded an assignment, so the config would '
                 'not match the file\n{}'.format(
                     px4board_path, '\n'.join(w.strip() for w in ignored)))

    undefined = [w for w in warnings if 'to the undefined symbol' in w]
    if undefined:
        sys.exit('loadconfig: {}: assigns a symbol that no Kconfig file defines; '
                 'remove the line or use the new name\n{}'.format(
                     px4board_path, '\n'.join(w.strip() for w in undefined)))


def chip_family(board_path):
    """Chip family of a board, from its NuttX defconfig.

    Returns one of: stm32h7, stm32f7, stm32f4, stm32f1, imxrt, imx9, kinetis,
    s32k, rp2040, native.
    """
    nsh_defconfig = os.path.join(board_path, 'nuttx-config', 'nsh', 'defconfig')
    if not os.path.exists(nsh_defconfig):
        bl_defconfig = os.path.join(board_path, 'nuttx-config', 'bootloader', 'defconfig')
        if os.path.exists(bl_defconfig):
            nsh_defconfig = bl_defconfig
        else:
            return 'native'

    arch_chip = None
    specific_chip = None
    with open(nsh_defconfig) as f:
        for line in f:
            line = line.strip()
            if line.startswith('CONFIG_ARCH_CHIP='):
                arch_chip = line.split('=')[1].strip('"')
            elif line.startswith('CONFIG_ARCH_CHIP_STM32F') and line.endswith('=y'):
                specific_chip = line.split('=')[0].replace('CONFIG_ARCH_CHIP_', '')

    if arch_chip is None:
        return 'native'

    if arch_chip in ('stm32h7', 'stm32f7', 'imxrt', 'imx9', 'kinetis', 'rp2040'):
        return arch_chip
    elif arch_chip.startswith('s32k'):
        return 's32k'
    elif arch_chip == 'stm32':
        if specific_chip and specific_chip.startswith('STM32F1'):
            return 'stm32f1'
        return 'stm32f4'
    return 'native'
