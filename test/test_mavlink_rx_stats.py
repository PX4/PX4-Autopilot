#!/usr/bin/env python3
"""Check RX statistics eviction on loopback after make px4_sitl_sih. Requires pymavlink."""

import os
from pathlib import Path
import re
import socket
import subprocess
import tempfile
import time

from pymavlink.dialects.v20 import common as mavlink


def test_rx_stats():
    px4 = Path("build/px4_sitl_sih/bin/px4").resolve(strict=True)
    instance = str(os.getpid())
    with tempfile.TemporaryDirectory() as directory, socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sender:
        sender.bind(("127.0.0.1", 0))
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as reserve:
            reserve.bind(("127.0.0.1", 0))
            address = reserve.getsockname()

        work = Path(directory)
        startup = work / "rcS"
        startup.write_text(
            'set -e\n'
            'px4-dataman --instance "$1" start\n'
            'px4-simulator_sih --instance "$1" start\n'
            'px4-mavlink --instance "$1" boot_complete\n'
            f'px4-mavlink --instance "$1" start -m custom -u {address[1]} -o {sender.getsockname()[1]} -t 127.0.0.1\n'
            'px4-mavlink --instance "$1" status\n'  # Enable per-message RX statistics.
            'touch ready\n'
        )
        server = subprocess.Popen([px4, "-d", "-i", instance, "-w", work, "-s", startup],
                                  stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                                  env={**os.environ, "PX4_SIM_SPEED_FACTOR": "1"})
        try:
            deadline = time.monotonic() + 10
            while not (work / "ready").exists():
                if server.poll() is not None or time.monotonic() >= deadline:
                    raise RuntimeError("PX4 failed to start")
                time.sleep(0.02)

            def send(component, sequence, message):
                encoder = mavlink.MAVLink(None, srcSystem=42, srcComponent=component)
                encoder.seq = sequence
                sender.sendto(message.pack(encoder), address)

            # Space out the heartbeats so the oldest entry has a distinct timestamp.
            heartbeat = mavlink.MAVLink_heartbeat_message(0, 0, 0, 0, 0, 3)
            for component in range(1, 17):
                send(component, 0, heartbeat)
                time.sleep(0.025)

            # Refresh component 1, then the 17th entry should replace component 2.
            send(1, 1, heartbeat)
            send(1, 2, mavlink.MAVLink_system_time_message(0, 0))
            time.sleep(0.2)
            status = subprocess.check_output([px4.with_name("px4-mavlink"), "--instance", instance, "status"],
                                             text=True, timeout=5)
        finally:
            server.terminate()
            try:
                output, _ = server.communicate(timeout=5)
            except subprocess.TimeoutExpired:
                server.kill()
                output, _ = server.communicate()

        # POSIX sends printf output to the server, not necessarily to the CLI client.
        rows = re.split(r"sysid:\s*42, compid:\s*(\d+)", output + status)
        stats = {int(key): set(map(int, re.findall(r"msgid:\s*(\d+)", value)))
                 for key, value in zip(rows[1::2], rows[2::2])}
        assert stats[1] == {mavlink.MAVLINK_MSG_ID_HEARTBEAT, mavlink.MAVLINK_MSG_ID_SYSTEM_TIME}, stats
        assert stats[2] == set(), stats
        assert all(stats[i] == {mavlink.MAVLINK_MSG_ID_HEARTBEAT} for i in range(3, 17)), stats


if __name__ == "__main__":
    test_rx_stats()
    print("PASS: component 2 was evicted, component 1 retained both messages")
