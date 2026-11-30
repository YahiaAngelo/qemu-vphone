#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-or-later
"""Exercise battery configuration and PCI enumeration without Apple firmware."""

import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest


def start_paused(options=""):
    requests = [
        {"execute": "qmp_capabilities"},
        {"execute": "query-pci", "id": "pci"},
        {
            "execute": "x-query-virtio-status",
            "arguments": {"path": "/machine/peripheral/battery/virtio-backend"},
            "id": "battery-status",
        },
        {"execute": "quit"},
    ]
    return subprocess.run(
        [QEMU, "-machine", "virt", "-cpu", "cortex-a57", "-display", "none",
         "-nodefaults", "-S", "-qmp", "stdio",
         "-device", "vmapple-power-source-pci,id=battery" + options],
        input="".join(json.dumps(r) + "\n" for r in requests),
        capture_output=True, text=True, timeout=10,
    )


class PowerSource(unittest.TestCase):
    def assert_enumerates(self, result):
        self.assertEqual(result.returncode, 0, result.stderr)
        replies = [json.loads(line) for line in result.stdout.splitlines()]
        status = next(msg for msg in replies if msg.get("id") == "battery-status")
        self.assertEqual(status["return"]["device-id"], 0x1A07)
        buses = next(msg["return"] for msg in replies if msg.get("id") == "pci")
        device, = [item for bus in buses for item in bus["devices"]
                   if item.get("qdev_id") == "battery"]
        self.assertEqual(device["id"]["vendor"], 0x106B)
        self.assertEqual(device["id"]["device"], 0x1A07)

    def test_fixed_battery(self):
        self.assert_enumerates(start_paused())

    def test_host_battery(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            battery = root / "battery"
            mains = root / "ac"
            battery.mkdir()
            mains.mkdir()
            (battery / "capacity").write_text("73\n")
            (battery / "status").write_text("Charging\n")
            (mains / "online").write_text("1\n")
            options = f",host-battery={battery},host-ac={mains}"
            self.assert_enumerates(start_paused(options))
            (battery / "capacity").write_text("102\n")
            result = start_paused(options)
            self.assertNotEqual(result.returncode, 0)
            self.assertIn("cannot read battery", result.stderr)

    def test_incomplete_source(self):
        for prop in ("host-ac", "host-battery"):
            with self.subTest(prop=prop):
                result = start_paused(f",{prop}=/missing")
                self.assertNotEqual(result.returncode, 0)
                self.assertIn("must be set together", result.stderr)


if __name__ == "__main__":
    QEMU = str(Path(sys.argv.pop(1)).resolve(strict=True))
    unittest.main()
