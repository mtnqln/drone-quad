"""Tests for chassis/commun/motors.py and chassis/motors/ (one file per motor, #225)."""
import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from unittest import mock

import yaml

COMMUN = Path(__file__).resolve().parent
CHASSIS = COMMUN.parent
ROOT = CHASSIS.parent
sys.path.insert(0, str(COMMUN))
sys.path.insert(0, str(CHASSIS / "bench"))

import motors
from common import spec

ARES_NAME = "Ares Crossfire 280 2204 2300 KV"


class TestMotors(unittest.TestCase):
    def test_interface_motors_read_from_partage(self):
        for drone, name, iface_path in (
            ("grand-drone", "A2212 1000 KV", "partage/interfaces/electronique.yaml"),
            ("petit-drone", "RS2205 2300 KV", "partage/interfaces/petit-drone/electronique.yaml"),
        ):
            with self.subTest(drone):
                fam = motors.family(drone, "22xx")
                first = fam["motors"][0]
                self.assertEqual(first["name"], name)
                self.assertTrue(first["interface"])
                self.assertEqual(first["source"], iface_path)
                got = motors.motor(drone, spec, first)
                self.assertEqual(got["name"], name)
                self.assertEqual(got["diameter"], spec(drone, "electronique", "moteur.diametre")[0])
                self.assertEqual(got["pattern"], spec(drone, "electronique", "moteur.entraxes_fixation")[0])
                self.assertEqual(got["mass"], spec(drone, "electronique", "moteur.masse"))
                self.assertEqual(got["thrust"], spec(drone, "electronique", "moteur.poussee_max"))

    def test_helpers_and_bench_version(self):
        with mock.patch.dict(os.environ, {}, clear=False):
            os.environ.pop("BENCH_VERSION", None)
            self.assertEqual(motors.name("grand-drone"), "22xx")
            self.assertEqual(motors.name("petit-drone"), "22xx")
            self.assertEqual(motors.mount("petit-drone")["pad"], 29)
        with mock.patch.dict(os.environ, BENCH_VERSION="25xx"):
            self.assertEqual(motors.name("petit-drone"), "25xx")
            self.assertEqual(motors.mount("petit-drone")["pad"], 32)
        with self.assertRaisesRegex(ValueError, "unknown motor version"):
            motors.family("petit-drone", "99xx")
        self.assertEqual(motors.thrust_3s({"bench": [16, 0.70, 764, "prop"]}), 660)


class TestAresCrossfireMotor(unittest.TestCase):
    def setUp(self):
        fam = motors.family("petit-drone", "22xx")
        self.ares = next(m for m in fam["motors"] if m["name"] == ARES_NAME)

    def test_unmeasured_values_marked_and_no_fabricated_thrust(self):
        st = self.ares.get("status", {})
        for field in ("diameter", "pattern", "prop"):
            self.assertEqual(st.get(field), "hypothese", f"{field} must be hypothese")
        for field in ("mass", "thrust", "thread_depth", "shaft", "bearings"):
            self.assertEqual(st.get(field), "a_definir", f"{field} must be a_definir")
        self.assertIsNone(self.ares.get("mass"))
        self.assertNotIn("bench", self.ares)
        self.assertNotIn("full", self.ares)
        self.assertNotIn("mesure", st.values())

    def test_unknown_values_stay_unknown(self):
        res = motors.motor("petit-drone", spec, self.ares)
        self.assertIsNone(res["mass"])
        self.assertIsNone(res["thrust"])

    def test_active_unmeasured_motor_rejected_by_motor_fn(self):
        fake_table = {"petit-drone": {"22xx": {"mount": motors.mount("petit-drone"), "motors": [self.ares]}}}
        with mock.patch.object(motors, "table", return_value=fake_table):
            with self.assertRaisesRegex(ValueError, "not verified|cannot accept|a_definir"):
                motors.motor("petit-drone", spec)

    def test_cli_reports_not_verified(self):
        p = subprocess.run(
            [sys.executable, "-B", str(COMMUN / "motors.py")],
            capture_output=True, text=True, check=True,
        )
        self.assertIn(ARES_NAME, p.stdout)
        ares_line = next(l for l in p.stdout.splitlines() if ARES_NAME in l)
        self.assertIn("not verified", ares_line)
        self.assertIn("cannot accept", ares_line)


class TestValidationErrors(unittest.TestCase):
    def setUp(self):
        base = ROOT / "build"
        base.mkdir(exist_ok=True)
        self.tmp = tempfile.TemporaryDirectory(dir=base)
        self.addCleanup(self.tmp.cleanup)
        self.dir = Path(self.tmp.name)
        self.valid_mount = {
            "petit-drone": {
                "22xx": {
                    "patterns": [[16, 19]],
                    "screw": 3, "hole": 3.5, "head": 5.5, "bore": 7.2,
                    "pad": 29, "shaft": 8.9, "seat": 4.0, "prop": 16.7,
                    "lengths": [10, 8], "torque": 0.12,
                }
            }
        }
        self.valid_motor = {
            "name": "Test Motor 2205",
            "drone": "petit-drone",
            "family": "22xx",
            "diameter": 27.9,
            "pattern": [16, 19],
            "mass": 30,
            "source": "test source",
        }
        self.write_yaml("mounts.yaml", self.valid_mount)
        self.write_yaml("test-motor.yaml", self.valid_motor)

    def write_yaml(self, filename, data):
        (self.dir / filename).write_text(yaml.safe_dump(data, sort_keys=False))

    def assertRefused(self, pattern):
        with self.assertRaisesRegex(ValueError, pattern):
            motors.load(self.dir)

    def test_valid_temp_folder_loads(self):
        t = motors.load(self.dir)
        self.assertEqual(t["petit-drone"]["22xx"]["motors"][0]["name"], "Test Motor 2205")

    def test_missing_folder(self):
        with self.assertRaisesRegex(ValueError, "not found"):
            motors.load(self.dir / "missing")

    def test_missing_mounts_file(self):
        (self.dir / "mounts.yaml").unlink()
        self.assertRefused("mounts.yaml")

    def test_bad_yaml_syntax(self):
        (self.dir / "broken.yaml").write_text("name: [unclosed\n")
        self.assertRefused("broken.yaml")

    def test_non_mapping_root(self):
        (self.dir / "list.yaml").write_text("- a\n- b\n")
        self.assertRefused("mapping")

    def test_missing_required_motor_fields(self):
        for field in ("name", "drone", "family", "source", "diameter", "pattern", "mass"):
            with self.subTest(field):
                bad = dict(self.valid_motor)
                bad.pop(field)
                self.write_yaml("test-motor.yaml", bad)
                self.assertRefused(field)

    def test_duplicate_name_case_insensitive(self):
        dup = dict(self.valid_motor, name="test motor 2205")
        self.write_yaml("dup.yaml", dup)
        self.assertRefused("duplicate")

    def test_unknown_drone_and_family(self):
        self.write_yaml("test-motor.yaml", dict(self.valid_motor, drone="other-drone"))
        self.assertRefused("unknown drone")
        self.write_yaml("test-motor.yaml", dict(self.valid_motor, family="99xx"))
        self.assertRefused("unknown family")

    def test_unknown_extra_field_typo(self):
        self.write_yaml("test-motor.yaml", dict(self.valid_motor, diametre=27.9))
        self.assertRefused("unknown field")

    def test_bad_numeric_and_list_fields(self):
        cases = [
            ("diameter", -5),
            ("diameter", True),
            ("mass", 0),
            ("pattern", [16]),
            ("pattern", [16, -1]),
            ("prop", 0),
            ("order", "1"),
            ("order", True),
            ("interface", "yes"),
            ("bench", [16, 0.7, 700]),
            ("bench", [16, 1.5, 700, "p"]),
            ("full", [16]),
        ]
        for field, val in cases:
            with self.subTest((field, val)):
                self.write_yaml("test-motor.yaml", dict(self.valid_motor, **{field: val}))
                self.assertRefused(field)

    def test_bad_status_and_null_mismatch(self):
        self.write_yaml("test-motor.yaml", dict(self.valid_motor, status={"mass": "guessed"}))
        self.assertRefused("status")
        self.write_yaml("test-motor.yaml", dict(self.valid_motor, status="hypothese"))
        self.assertRefused("status")
        self.write_yaml("test-motor.yaml", dict(self.valid_motor, mass=None))
        self.assertRefused("a_definir")
        self.write_yaml("test-motor.yaml", dict(self.valid_motor, status={"mass": "a_definir"}))
        self.assertRefused("a_definir")

    def test_missing_and_invalid_mount_field(self):
        bad = {"petit-drone": {"22xx": dict(self.valid_mount["petit-drone"]["22xx"])}}
        bad["petit-drone"]["22xx"].pop("seat")
        self.write_yaml("mounts.yaml", bad)
        self.assertRefused("seat")

        bad2 = {"petit-drone": {"22xx": dict(self.valid_mount["petit-drone"]["22xx"], patterns=[])}}
        self.write_yaml("mounts.yaml", bad2)
        self.assertRefused("patterns")

        bad3 = {"petit-drone": {"22xx": dict(self.valid_mount["petit-drone"]["22xx"], lengths=[])}}
        self.write_yaml("mounts.yaml", bad3)
        self.assertRefused("lengths")


if __name__ == "__main__":
    unittest.main()
