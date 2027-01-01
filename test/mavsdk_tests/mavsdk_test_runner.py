#!/usr/bin/env python3

import argparse
import json
import os
import psutil  # type: ignore
import signal
import subprocess
import sys
from integration_test_runner import test_runner, logger_helper
import integration_test_runner.process_helper as ph
from typing import Any, Dict, List, NoReturn, Tuple

TEST_DIR = os.path.dirname(os.path.abspath(__file__))

# pytest exit code when no test matches the filter.
PYTEST_NO_TESTS_COLLECTED = 5


# MAVLink offboard port of PX4 instance 0, see init.d-posix/px4-rc.mavlink.
OFFBOARD_PORT = 14540


class TesterInterfaceMavsdk(test_runner.TesterInterface):

    def __init__(self, px4_instance: int = 0):
        self._px4_instance = px4_instance

    def query_test_cases(self, build_dir: str, filter: str) -> List[str]:
        """Return the pytest node IDs matching a marker expression."""
        p = subprocess.run(
            [sys.executable, "-m", "pytest", "--collect-only", "-q",
             "-m", filter],
            cwd=TEST_DIR,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            universal_newlines=True)
        if p.returncode == PYTEST_NO_TESTS_COLLECTED:
            # Most likely a typo, which would otherwise silently skip tests.
            print("No tests match the filter '{}'".format(filter))
            sys.exit(1)
        if p.returncode != 0:
            print(p.stdout)
            print("Collecting tests with filter '{}' failed".format(filter))
            sys.exit(1)
        return [line for line in p.stdout.splitlines() if "::" in line]

    def create_test_runner(self,
                           workspace_dir: str,
                           log_dir: str,
                           model: str,
                           case: str,
                           config: Dict[str, Any],
                           speed_factor: float,
                           verbose: bool,
                           build_dir: str) -> ph.Runner:
        return ph.TestRunnerMavsdk(
            TEST_DIR,
            log_dir,
            model,
            case,
            config['mavlink_connection'].replace(
                str(OFFBOARD_PORT), str(OFFBOARD_PORT + self._px4_instance)),
            speed_factor,
            verbose,
            build_dir,
            self._px4_instance)

    def rootfs_base_dirname(self) -> str:
        if self._px4_instance == 0:
            return "tmp_mavsdk_tests"
        return "tmp_mavsdk_tests_{}".format(self._px4_instance)

    def px4_instance(self) -> int:
        return self._px4_instance


def main() -> NoReturn:
    parser = argparse.ArgumentParser()
    parser.add_argument("--log-dir",
                        help="Directory for log files", default="logs")
    parser.add_argument("--speed-factor", default=1,
                        help="how fast to run the simulation")
    parser.add_argument("--iterations", type=int, default=1,
                        help="how often to run all tests")
    parser.add_argument("--abort-early", action='store_true',
                        help="abort on first unsuccessful test")
    parser.add_argument("--gui", default=False, action='store_true',
                        help="display the visualization for a simulation")
    parser.add_argument("--model", type=str, default='all',
                        help="only run tests for one model")
    parser.add_argument("--case", type=str, default='all',
                        help="only run tests for one case "
                             "(or multiple cases with wildcard '*')")
    parser.add_argument("--debugger", default="",
                        help="choice from valgrind, callgrind, gdb, lldb")
    parser.add_argument("--upload", default=False, action='store_true',
                        help="Upload logs to logs.px4.io")
    parser.add_argument("--force-color", default=False, action='store_true',
                        help="Force colorized output")
    parser.add_argument("--verbose", default=False, action='store_true',
                        help="enable more verbose output")
    parser.add_argument("--shard", type=parse_shard, default=(0, 1), metavar="I/N",
                        help="only run every N-th case, starting at case I, "
                             "on PX4 instance I. Start one runner for each "
                             "I < N to run the cases in parallel")
    parser.add_argument("config_file", help="JSON config file to use")
    parser.add_argument("--build-dir", type=str,
                        default='build/px4_sitl_default/',
                        help="relative path where the built files are stored")
    args = parser.parse_args()

    if args.force_color:
        logger_helper.force_color = True

    with open(args.config_file) as json_file:
        config = json.load(json_file)

    if config["mode"] != "sitl" and args.gui:
        print("--gui is not compatible with the mode '{}'"
              .format(config["mode"]))
        sys.exit(1)

    shard_index, shard_count = args.shard

    if not is_everything_ready(config, args.build_dir, shard_count == 1):
        sys.exit(1)

    if args.verbose:
        print("Creating directory: {}".format(args.log_dir))
    os.makedirs(args.log_dir, exist_ok=True)

    tester_interface = TesterInterfaceMavsdk(shard_index)
    tester = test_runner.Tester(
        config,
        args.iterations,
        args.abort_early,
        args.speed_factor,
        args.model,
        args.case,
        args.debugger,
        args.log_dir,
        args.gui,
        args.verbose,
        args.upload,
        args.build_dir,
        tester_interface
    )
    had_cases = tester.num_cases() > 0
    select_shard(tester.tests, shard_index, shard_count)
    if had_cases and tester.num_cases() == 0:
        print("No test case left for shard {}/{}".format(shard_index, shard_count))
        sys.exit(0)
    signal.signal(signal.SIGINT, tester.sigint_handler)

    sys.exit(0 if tester.run() else 1)


def parse_shard(value: str) -> Tuple[int, int]:
    try:
        index, count = (int(part) for part in value.split("/"))
    except ValueError:
        raise argparse.ArgumentTypeError("expected I/N, got '{}'".format(value))
    if not 0 <= index < count:
        raise argparse.ArgumentTypeError("need 0 <= I < N, got '{}'".format(value))
    return index, count


def select_shard(tests: List[Dict[str, Any]], index: int, count: int) -> None:
    """Deselect all selected cases except every count-th one, starting at index."""
    position = 0
    for test in tests:
        for case in test['cases'].values():
            if case['selected']:
                case['selected'] = position % count == index
                position += 1


def is_running(process_name: str) -> bool:
    for proc in psutil.process_iter(attrs=['name']):
        if proc.info['name'] == process_name:
            return True
    return False


def is_everything_ready(config: Dict[str, str], build_dir: str,
                        require_no_px4: bool = True) -> bool:
    result = True

    if config['mode'] == 'sitl':
        # The other shards run their own PX4 instance.
        if require_no_px4 and is_running('px4'):
            print("px4 process already running\n"
                  "run `killall px4` and try again")
            result = False
        if not os.path.isfile(os.path.join(build_dir, 'bin/px4')):
            print("PX4 SITL is not built\n"
                  "run `DONT_RUN=1 make px4_sitl_default`")
            result = False
        if config.get('simulator') == 'gazebo':
            if is_running('gzserver'):
                print("gzserver process already running\n"
                      "run `killall gzserver` and try again")
                result = False
            if is_running('gzclient'):
                print("gzclient process already running\n"
                      "run `killall gzclient` and try again")
                result = False

    try:
        import mavsdk  # type: ignore # noqa: F401
        import pytest  # noqa: F401
    except ImportError as e:
        requirements = os.path.normpath(os.path.join(
            TEST_DIR, '..', '..', 'Tools', 'setup', 'test-requirements.txt'))
        print("{}\nrun `pip install -r {}`".format(e, requirements))
        result = False

    return result


if __name__ == '__main__':
    main()
