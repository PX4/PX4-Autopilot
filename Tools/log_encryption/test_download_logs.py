#!/usr/bin/env python3
"""Tests of download_logs.py against a vehicle that loses messages."""

import os
import tempfile
import time
import types
import unittest
from unittest import mock

import download_logs
from pymavlink.dialects.v20 import common as mavlink


class Vehicle:
    """Stands in for the MAVLink connection. Answers log requests like PX4.

    lose and always_lose name the replies that get lost: the log ID for a
    LOG_ENTRY, the log ID and the offset for a LOG_DATA message.
    """

    target_system = 1
    target_component = 1

    def __init__(self, logs, lose=(), always_lose=()):
        self.mav = self
        self.logs = logs
        self.lose = set(lose)  # lost the first time they are sent
        self.always_lose = set(always_lose)
        self.queue = []
        self.now = 1000.0

    def send(self, key, msg):
        if key in self.lose:
            self.lose.remove(key)
        elif key not in self.always_lose:
            self.queue.append(msg)

    def log_request_list_send(self, system, component, start, end):
        for i, log in enumerate(self.logs):
            self.send(i, mavlink.MAVLink_log_entry_message(
                i, len(self.logs), len(self.logs), 0, len(log)))

    def log_request_data_send(self, system, component, log_id, ofs, count):
        log = self.logs[log_id]
        for i in range(ofs, min(ofs + count, len(log)), 90):
            data = log[i:i + 90]
            self.send((log_id, i), mavlink.MAVLink_log_data_message(
                log_id, i, len(data), data.ljust(90, b"\0")))

    def recv_match(self, type, blocking, timeout):
        while self.queue:
            msg = self.queue.pop(0)
            if msg.get_type() == type:
                return msg
        self.now += timeout
        return None


class DownloadLogsTest(unittest.TestCase):

    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.output_dir = tmp.name

    def download(self, vehicle):
        # Without __init__, which opens the connection and sleeps
        cls = download_logs.MavlinkLogDownloader
        downloader = cls.__new__(cls)
        downloader.mav = vehicle
        downloader.output_dir = self.output_dir
        downloader.encrypted_dir = os.path.join(self.output_dir, "encrypted")
        clock = types.SimpleNamespace(
            time=lambda: vehicle.now,
            strftime=time.strftime, gmtime=time.gmtime)
        with mock.patch.object(download_logs, "time", clock):
            return downloader.download_logs()

    def assert_downloaded(self, logs):
        names = sorted(os.listdir(self.output_dir))
        self.assertEqual(
            names, [f"log-1970-01-01_00-00-00_{i}.ulg" for i in logs])
        for name, log in zip(names, logs.values()):
            with open(os.path.join(self.output_dir, name), "rb") as f:
                self.assertTrue(f.read() == log, f"{name} differs")

    def test_nothing_lost(self):
        logs = [os.urandom(30000), os.urandom(90 * 128), b""]
        complete = self.download(Vehicle(logs))
        self.assert_downloaded(dict(enumerate(logs)))
        self.assertTrue(complete)

    def test_lost_data_is_requested_again(self):
        log = os.urandom(30000)
        # First, middle, two in a row, last of a request and last of the log
        lose = [(0, 90 * i) for i in (0, 40, 60, 61, 127, 333)]
        complete = self.download(Vehicle([log], lose))
        self.assert_downloaded({0: log})
        self.assertTrue(complete)

    def test_data_of_another_log_is_ignored(self):
        class SharedLink(Vehicle):
            def log_request_data_send(self, *request):
                log_id, ofs = request[2:4]
                self.queue.append(mavlink.MAVLink_log_data_message(
                    log_id + 1, ofs, 90, bytes(90)))
                super().log_request_data_send(*request)

        log = os.urandom(3000)
        complete = self.download(SharedLink([log]))
        self.assert_downloaded({0: log})
        self.assertTrue(complete)

    def test_log_that_grows_is_cut_at_the_listed_size(self):
        class Logging(Vehicle):
            def log_request_list_send(self, *request):
                super().log_request_list_send(*request)
                self.logs = [log + os.urandom(500) for log in self.logs]

        log = os.urandom(3000)
        complete = self.download(Logging([log]))
        self.assert_downloaded({0: log})
        self.assertTrue(complete)

    def test_lost_log_list_is_requested_again(self):
        log = os.urandom(3000)
        complete = self.download(Vehicle([log], lose=[0]))
        self.assert_downloaded({0: log})
        self.assertTrue(complete)

    def test_lost_log_entry_is_requested_again(self):
        logs = [os.urandom(3000), os.urandom(3000)]
        complete = self.download(Vehicle(logs, lose=[1]))
        self.assert_downloaded(dict(enumerate(logs)))
        self.assertTrue(complete)

    def test_incomplete_log_list_is_reported(self):
        logs = [os.urandom(3000), os.urandom(3000)]
        complete = self.download(Vehicle(logs, always_lose=[1]))
        self.assert_downloaded({0: logs[0]})
        self.assertFalse(complete)

    def test_incomplete_log_is_removed_and_reported(self):
        logs = [os.urandom(3000), os.urandom(3000)]
        complete = self.download(Vehicle(logs, always_lose=[(0, 900)]))
        self.assert_downloaded({1: logs[1]})
        self.assertFalse(complete)

    def test_silent_vehicle_is_reported(self):
        complete = self.download(Vehicle([b"log"], always_lose=[0]))
        self.assert_downloaded({})
        self.assertFalse(complete)


if __name__ == "__main__":
    unittest.main()
