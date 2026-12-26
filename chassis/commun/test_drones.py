"""Tests for chassis/commun/drones.py: the drone list comes from the interface files, not from a hand-written list."""
import sys
import tempfile
import unittest
from pathlib import Path

COMMUN = Path(__file__).resolve().parent
sys.path.insert(0, str(COMMUN))

import drones


class TestDrones(unittest.TestCase):
    def test_present_drones_are_found(self):
        self.assertEqual(drones.drones(), ["grand-drone", "petit-drone"])

    def test_third_drone_in_temp_folder_is_found(self):
        with tempfile.TemporaryDirectory() as tmp:
            d = Path(tmp)
            (d / "chassis.yaml").write_text("specs: {}\n")
            (d / "petit-drone").mkdir()
            (d / "petit-drone" / "chassis.yaml").write_text("specs: {}\n")
            (d / "moyen-drone").mkdir()
            (d / "moyen-drone" / "chassis.yaml").write_text("specs: {}\n")
            self.assertEqual(drones.drones(d), ["grand-drone", "moyen-drone", "petit-drone"])

    def test_folder_without_chassis_yaml_is_not_a_drone(self):
        with tempfile.TemporaryDirectory() as tmp:
            d = Path(tmp)
            (d / "chassis.yaml").write_text("specs: {}\n")
            (d / "petit-drone").mkdir()
            (d / "petit-drone" / "chassis.yaml").write_text("specs: {}\n")
            (d / "not-a-drone").mkdir()
            (d / "not-a-drone" / "electronique.yaml").write_text("specs: {}\n")
            (d / "not-a-drone" / "software.yaml").write_text("specs: {}\n")
            self.assertEqual(drones.drones(d), ["grand-drone", "petit-drone"])

    def test_no_root_chassis_yaml_means_no_grand_drone(self):
        with tempfile.TemporaryDirectory() as tmp:
            d = Path(tmp)
            (d / "petit-drone").mkdir()
            (d / "petit-drone" / "chassis.yaml").write_text("specs: {}\n")
            self.assertEqual(drones.drones(d), ["petit-drone"])

    def test_interface_returns_correct_directory(self):
        with tempfile.TemporaryDirectory() as tmp:
            d = Path(tmp)
            self.assertEqual(drones.interface("grand-drone", d), d)
            self.assertEqual(drones.interface("petit-drone", d), d / "petit-drone")
            self.assertEqual(drones.interface("moyen-drone", d), d / "moyen-drone")

    def test_interface_real_paths(self):
        root = Path(__file__).resolve().parents[2]
        self.assertEqual(drones.interface("grand-drone"), root / "partage" / "interfaces")
        self.assertEqual(drones.interface("petit-drone"), root / "partage" / "interfaces" / "petit-drone")


if __name__ == "__main__":
    unittest.main()
