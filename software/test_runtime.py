"""実機を使わない起動確認。python3 -m unittest test_runtime"""
import csv
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import config as cfg
import main
from landing import LandingDetector, WAITING
from navigation import distance_bearing, wrap180


class RuntimeTests(unittest.TestCase):
    def test_monitor_starts_without_devices(self):
        with tempfile.TemporaryDirectory() as directory:
            with patch.multiple(cfg, USE_GPS=False, USE_IMU=False, USE_BARO=False,
                                USE_CAMERA=False, USE_TELEMETRY=False, LOG_DIR=directory):
                with patch("sys.argv", ["main.py"]), patch("main.time.sleep", side_effect=KeyboardInterrupt):
                    main.main()
            path = next(Path(directory).glob("flight_*.csv"))
            with path.open(encoding="utf-8", newline="") as file:
                rows = list(csv.DictReader(file))
            self.assertEqual(rows[0]["state"], WAITING)
            self.assertEqual(rows[0]["cmd_left"], "0.0")

    def test_drive_requires_configuration(self):
        with patch.multiple(cfg, TARGET_LAT=None, TARGET_LON=None):
            with self.assertRaises(ValueError):
                main.validate_drive()

    def test_geometry(self):
        self.assertEqual(wrap180(350), -10)
        distance, bearing = distance_bearing(30, 130, 30.001, 130)
        self.assertGreater(distance, 100)
        self.assertAlmostEqual(bearing, 0)

    def test_landing_waits_without_evidence(self):
        detector = LandingDetector(cfg)
        self.assertEqual(detector.update(0, None, None, None, False), WAITING)


if __name__ == "__main__":
    unittest.main()
