#!/usr/bin/env python3
"""Check that MAVLink WIP commands are handled only in mavlink-dev builds.

PX4 handles MAV_CMDs by number (VEHICLE_CMD_* in VehicleCommand.msg), which
the MAVLink dialect and the compiler cannot see. This lint finds the
VEHICLE_CMD_* constants whose number is a WIP MAV_CMD, and fails on each use
in the source that is not inside an "#if PX4_MAVLINK_DEV" block.

LEGACY lists WIP commands that shipped before this rule. Don't add to it.
"""

import argparse
import re
import subprocess
import sys
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Dict, List, Set, Tuple

ROOT = Path(__file__).resolve().parents[2]
XML_DIR = ROOT / "src/modules/mavlink/mavlink/message_definitions/v1.0"
XML_FILES = ["minimal.xml", "standard.xml", "common.xml", "development.xml"]
VEHICLE_COMMAND_MSG = ROOT / "msg/versioned/VehicleCommand.msg"

# WIP commands that ship in every build. Remove an entry when MAVLink
# releases the command, or when its uses are guarded with PX4_MAVLINK_DEV.
LEGACY = {
    "MAV_CMD_ACTUATOR_GROUP_TEST",
    "MAV_CMD_EXTERNAL_ATTITUDE_ESTIMATE",
    "MAV_CMD_ESTIMATOR_SENSOR_ENABLE",
}

GUARD = re.compile(r"#\s*if\s+PX4_MAVLINK_DEV\b")


def wip_commands() -> Dict[int, str]:
    """MAV_CMD value -> name, for every WIP MAV_CMD."""
    wip: Dict[int, str] = {}
    for name in XML_FILES:
        root = ET.parse(XML_DIR / name).getroot()
        for enum in root.iter("enum"):
            if enum.get("name") != "MAV_CMD":
                continue
            for entry in enum.iter("entry"):
                if entry.find("wip") is not None:
                    value = int(entry.get("value", "-1"))
                    wip[value] = entry.get("name", "")
    return wip


def vehicle_command_constants() -> Dict[str, int]:
    """VEHICLE_CMD_* name -> value."""
    pattern = re.compile(r"\s*uint\d+\s+(VEHICLE_CMD_\w+)\s*=\s*(\d+)")
    constants: Dict[str, int] = {}
    for line in VEHICLE_COMMAND_MSG.read_text().splitlines():
        match = pattern.match(line)
        if match:
            constants[match.group(1)] = int(match.group(2))
    return constants


def unguarded_uses(path: Path, names: Set[str]) -> List[Tuple[int, str]]:
    """(line, name) of each use of names outside #if PX4_MAVLINK_DEV."""
    use = re.compile(r"\b(" + "|".join(sorted(names)) + r")\b")
    guarded: List[bool] = []  # per #if level: is this branch guarded?
    uses = []
    text = path.read_text(errors="replace")
    for number, line in enumerate(text.splitlines(), 1):
        stripped = line.strip()
        if re.match(r"#\s*if", stripped):
            guarded.append(bool(GUARD.match(stripped)))
        elif re.match(r"#\s*(else|elif)", stripped) and guarded:
            guarded[-1] = False
        elif re.match(r"#\s*endif", stripped) and guarded:
            guarded.pop()
        if stripped.startswith(("*", "/*")):
            continue  # comment
        match = use.search(line.split("//")[0])
        if match and not any(guarded):
            uses.append((number, match.group(1)))
    return uses


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--no-legacy", action="store_true",
                        help="ignore LEGACY: list the uses still to guard")
    args = parser.parse_args()
    legacy: Set[str] = set() if args.no_legacy else LEGACY

    wip = wip_commands()
    errors = []

    for name in sorted(legacy - set(wip.values())):
        errors.append(f"{name} is no longer WIP: remove it from LEGACY in "
                      f"{Path(__file__).name}")

    checked = {constant: wip[value]
               for constant, value in vehicle_command_constants().items()
               if value in wip and wip[value] not in legacy}

    if checked:
        files = subprocess.run(
            ["git", "ls-files", "*.c", "*.cpp", "*.h", "*.hpp"],
            cwd=ROOT, check=True, capture_output=True, text=True)
        for name in files.stdout.split():
            for number, constant in unguarded_uses(ROOT / name, set(checked)):
                errors.append(
                    f"{name}:{number}: {constant} is WIP ({checked[constant]})"
                    " and used outside '#if PX4_MAVLINK_DEV': handle it only"
                    " in the mavlink-dev variant")

    for error in errors:
        print(error)
    return 1 if errors else 0


if __name__ == "__main__":
    sys.exit(main())
