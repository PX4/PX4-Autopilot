#!/usr/bin/env python3
"""Compare PX4 TX statistics with serialized frames received on a loopback UDP link.

Usage: python3 test/test_mavlink_txstats.py [--px4 build/px4_sitl_default/bin/px4]
Requires pymavlink. Runs an isolated PX4 instance with a minimal startup script.
"""

import argparse
import os
from pathlib import Path
import random
import re
import socket
import subprocess
import tempfile
import time

from pymavlink.dialects.v20 import common as mavlink


def receive_frames(receiver, duration):
    decoder = mavlink.MAVLink(None)
    deadline = time.monotonic() + duration
    while (remaining := deadline - time.monotonic()) > 0:
        receiver.settimeout(remaining)
        try:
            datagram = receiver.recv(4096)
        except TimeoutError:
            break
        yield from decoder.parse_buffer(datagram) or []


def reported_rates(output, message_id):
    for line in output.splitlines():
        fields = line.split()
        if len(fields) == 4 and fields[1] == str(message_id):
            return float(fields[2]), float(fields[3])
    return None


def open_udp_socket():
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("127.0.0.1", 0))
    return sock


def verify_console(receiver, local_port):
    encoder = mavlink.MAVLink(None, srcSystem=255, srcComponent=190)
    command = f"mavlink txstats status -u {local_port}\n".encode()
    request = mavlink.MAVLink_serial_control_message(
        mavlink.SERIAL_CONTROL_DEV_SHELL, mavlink.SERIAL_CONTROL_FLAG_RESPOND,
        0, 0, len(command), command.ljust(70, b"\0"),
    )
    receiver.sendto(request.pack(encoder), ("127.0.0.1", local_port))
    reply = b""
    for msg in receive_frames(receiver, 3.0):
        if msg.get_type() == "SERIAL_CONTROL":
            reply += bytes(msg.data[:msg.count])
            if b"MAVLink TX statistics" in reply and b"OTHER" in reply:
                print("PASS: status query over the measured MAVLink console")
                return
    raise AssertionError(f"MAVLink console did not print the status table: {reply!r}")


def verify(command, receiver, local_port):
    selector = ("-u", str(local_port))
    time_message_id = mavlink.MAVLINK_MSG_ID_SYSTEM_TIME

    def rates_for(data_rate):
        command("start", *selector, "-o", str(receiver.getsockname()[1]),
                "-t", "127.0.0.1", "-m", "custom", "-r", str(data_rate))
        command("stream", *selector, "-s", "SYSTEM_TIME", "-r", "50")
        command("stream", *selector, "-s", "ATTITUDE", "-r", "50")
        command("txstats", "start", *selector)
        try:
            # Keep enough frames on both sides of a complete PX4 window.
            received = list(receive_frames(receiver, 3.3))
            output = command("txstats", "status", *selector)
            received.extend(receive_frames(receiver, 0.1))
            reported = reported_rates(output, time_message_id)
            assert reported is not None, output
            assert reported_rates(output, mavlink.MAVLINK_MSG_ID_ATTITUDE) in (None, (0.0, 0.0)), output
            window = re.search(r"PX4 time (\d+)\.\.(\d+) us", output)
            assert window is not None, output
            start, end = map(int, window.groups())
            frames = [
                msg for msg in received if msg.get_msgId() == time_message_id
                and start <= msg.time_boot_ms * 1000 < end
            ]
            elapsed = (end - start) / 1e6
            observed = (len(frames) / elapsed, sum(len(msg.get_msgbuf()) for msg in frames) / elapsed)
            assert all(abs(px4 - udp) < 0.006 for px4, udp in zip(reported, observed)), (
                reported, observed, output
            )
            print(f"{data_rate} B/s budget: PX4 {reported}, UDP {observed} (Hz, B/s)")

            if data_rate == 10000:
                verify_console(receiver, local_port)

            command("stream", *selector, "-s", "SYSTEM_TIME", "-r", "0")
            time.sleep(2.2)
            output = command("txstats", "status", *selector)
            assert reported_rates(output, time_message_id) == (0.0, 0.0), output
            command("txstats", "stop", *selector)
            disabled = command("txstats", "status", *selector, check=False)
            assert "statistics are disabled" in disabled, disabled
            return reported[0]
        finally:
            command("stop", *selector)

    full_rate = rates_for(10000)
    limited_rate = rates_for(200)
    assert 45.0 <= full_rate <= 55.0, full_rate
    assert 0.0 < limited_rate < full_rate / 2, limited_rate
    print("PASS: UDP counters, missing input, rate limiting, zero window and stop")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--px4", type=Path, default=Path("build/px4_sitl_default/bin/px4"))
    args = parser.parse_args()
    binary = args.px4.resolve(strict=True)
    instance = str(random.SystemRandom().randrange(1000, 30000))

    with tempfile.TemporaryDirectory(prefix="px4-txstats-") as directory, open_udp_socket() as receiver:
        directory = Path(directory)
        rc = directory / "rcS"
        rc.write_text(
            f"px4-dataman --instance {instance} start && "
            f"px4-simulator_sih --instance {instance} start && "
            f"px4-mavlink --instance {instance} boot_complete\n"
        )
        log_path = directory / "px4.log"
        with open_udp_socket() as reserved:
            local_port = reserved.getsockname()[1]
        with log_path.open("w") as log:
            server = subprocess.Popen(
                [str(binary), "-d", "-i", instance, "-s", str(rc), "-w", str(directory)],
                stdout=log, stderr=subprocess.STDOUT, env={**os.environ, "PX4_SIM_SPEED_FACTOR": "1"},
            )
            try:
                deadline = time.monotonic() + 10
                while "Startup script returned successfully" not in log_path.read_text(errors="replace"):
                    if server.poll() is not None or time.monotonic() >= deadline:
                        raise RuntimeError("PX4 did not start")
                    time.sleep(0.05)

                def command(*arguments, check=True):
                    result = subprocess.run(
                        [str(binary.with_name("px4-mavlink")), "--instance", instance, *arguments],
                        text=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=5,
                    )
                    if check and result.returncode != 0:
                        raise RuntimeError(f"mavlink {' '.join(arguments)}: {result.returncode=} {server.poll()=} {result.stdout}")
                    return result.stdout

                verify(command, receiver, local_port)
            except Exception:
                print(log_path.read_text(errors="replace"))
                raise
            finally:
                if server.poll() is None:
                    server.terminate()
                    try:
                        server.wait(timeout=5)
                    except subprocess.TimeoutExpired:
                        server.kill()
                        server.wait()


if __name__ == "__main__":
    main()
