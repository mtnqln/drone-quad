"""Issue 273: the drone list comes from the folders of partage/interfaces/.

grand-drone uses the YAML files at the root of partage/interfaces/; each
subfolder NAME is one more drone. Run from anywhere:
    python3 -B software/test_drone_list.py
"""
import subprocess
import sys
import tempfile
import unittest
from dataclasses import replace
from pathlib import Path
from unittest.mock import patch

RACINE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(RACINE))

from software import specs  # noqa: E402
from software.simu.reference import generer_params  # noqa: E402


class DroneListFromFolders(unittest.TestCase):
    def test_real_drones_found_in_order(self):
        # grand-drone first (root YAML files), then the subfolders in sorted order.
        self.assertEqual(specs.DRONES, ("grand-drone", "petit-drone"))
        self.assertEqual(specs.DRONES, specs.find_drones(specs.RACINE_PROJET))
        dossiers = {
            d.name for d in (RACINE / "partage" / "interfaces").iterdir() if d.is_dir()
        }
        self.assertEqual(set(specs.DRONES[1:]), dossiers)
        self.assertEqual(list(specs.DRONES[1:]), sorted(specs.DRONES[1:]))

    def test_third_drone_in_a_temporary_folder_is_found(self):
        with tempfile.TemporaryDirectory() as tmp:
            interfaces = Path(tmp) / "partage" / "interfaces"
            (interfaces / "zeta-drone").mkdir(parents=True)
            (interfaces / "alpha-drone").mkdir()
            # A root YAML file is not a drone of its own.
            (interfaces / "chassis.yaml").write_text("specs: {}\n", encoding="utf-8")
            self.assertEqual(
                specs.find_drones(Path(tmp)),
                ("grand-drone", "alpha-drone", "zeta-drone"),
            )

    def test_bench_arguments_keep_their_shape(self):
        # The Rust bench takes 1 number for the first drone, 3 for the others:
        # the essai frequency, plus the rotation band when the drone passes its own.
        for drone in specs.DRONES:
            with self.subTest(drone=drone):
                modele = specs.charger_specs(drone)
                sortie = subprocess.run(
                    [sys.executable, "-B", str(RACINE / "software" / "specs.py"), drone],
                    capture_output=True, text=True, check=True,
                ).stdout.split()
                attendu = 1 if drone == specs.DRONES[0] else 3
                self.assertEqual(len(sortie), attendu)
                self.assertAlmostEqual(float(sortie[0]), modele.essai_rpm_hz)
                if attendu == 3:
                    self.assertEqual(
                        [float(v) for v in sortie[1:]],
                        list(modele.rotation_stationnaire_hz),
                    )

    def test_generated_text_identical_to_committed_file(self):
        cible = RACINE / "software" / "simu" / "src" / "params_generes.rs"
        self.assertEqual(
            generer_params.generer(), cible.read_text(encoding="utf-8")
        )

    def test_generated_text_with_three_drones(self):
        # The order find_drones would give with an alpha-drone folder:
        # grand-drone first, then the subfolders sorted.
        drones = ("grand-drone", "alpha-drone", "petit-drone")

        def fake_charger(drone):
            if drone in specs.DRONES:
                return specs.charger_specs(drone)
            return replace(specs.charger_specs(specs.DRONES[0]), drone=drone)

        with patch.object(generer_params, "DRONES", drones), \
                patch.object(generer_params, "charger_specs", side_effect=fake_charger):
            texte = generer_params.generer()
        self.assertIn("pub const ALPHA_DRONE: ParamsDrone = ParamsDrone {", texte)
        self.assertIn('nom: "alpha-drone"', texte)
        self.assertIn("[&ParamsDrone; 3]", texte)
        self.assertIn(
            "pub const TOUS: [&ParamsDrone; 3] = "
            "[&GRAND_DRONE, &ALPHA_DRONE, &PETIT_DRONE];",
            texte,
        )

    def test_per_drone_descent_and_battery_loaded_from_profile(self):
        grand = specs.charger_specs("grand-drone")
        petit = specs.charger_specs("petit-drone")
        self.assertEqual(grand.fraction_descente, 0.746)
        self.assertEqual(petit.fraction_descente, 0.744)
        self.assertEqual(
            (
                grand.batterie.valid_min_v,
                grand.batterie.valid_max_v,
                grand.batterie.arm_min_v,
                grand.batterie.warn_v,
                grand.batterie.limit_v,
                grand.batterie.throttle_floor,
            ),
            (5.0, 14.0, 11.1, 10.65, 10.20, 0.85),
        )
        self.assertEqual(
            (
                petit.batterie.valid_min_v,
                petit.batterie.valid_max_v,
                petit.batterie.arm_min_v,
                petit.batterie.warn_v,
                petit.batterie.limit_v,
                petit.batterie.throttle_floor,
            ),
            (5.0, 14.0, 10.8, 10.50, 9.90, 0.85),
        )

    def test_fake_third_drone_loaded_from_temp_root(self):
        import shutil

        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            shutil.copytree(RACINE / "partage" / "interfaces", root / "partage" / "interfaces")
            shutil.copytree(
                RACINE / "partage" / "interfaces" / "petit-drone",
                root / "partage" / "interfaces" / "gamma-drone",
            )
            shutil.copytree(RACINE / "software" / "grand-drone", root / "software" / "grand-drone")
            shutil.copytree(RACINE / "software" / "petit-drone", root / "software" / "petit-drone")
            gamma_dir = root / "software" / "gamma-drone"
            gamma_dir.mkdir(parents=True)
            (gamma_dir / "profil.yaml").write_text(
                "rayon_corps_m: 0.05\n"
                "hauteur_corps_m: 0.03\n"
                "position_esc_sur_bras: 0.25\n"
                "facteurs_essai: [0.85, 0.95, 1, 1.05, 1.15]\n"
                "fraction_descente: 0.730\n"
                "batterie:\n"
                "  valid_min_v: 5.0\n"
                "  valid_max_v: 14.0\n"
                "  arm_min_v: 10.9\n"
                "  warn_v: 10.55\n"
                "  limit_v: 10.05\n"
                "  throttle_floor: 0.84\n",
                encoding="utf-8",
            )
            gamma = specs.charger_specs("gamma-drone", racine=root)
            self.assertEqual(gamma.drone, "gamma-drone")
            self.assertEqual(gamma.fraction_descente, 0.730)
            self.assertEqual(gamma.batterie.arm_min_v, 10.9)
            self.assertEqual(gamma.batterie.throttle_floor, 0.84)
            texte = generer_params.generer(racine=root)
            self.assertIn("pub const GAMMA_DRONE: ParamsDrone = ParamsDrone {", texte)
            self.assertIn("fraction_descente: 0.73,", texte)
            self.assertIn("arm_min_v: 10.9,", texte)
            self.assertIn(
                "pub const TOUS: [&ParamsDrone; 3] = "
                "[&GRAND_DRONE, &GAMMA_DRONE, &PETIT_DRONE];",
                texte,
            )

            cargo = shutil.which("cargo")
            if cargo is not None:
                import os

                env = dict(os.environ)
                env["DRONE"] = "gamma-drone"
                env["DRONE_ROOT"] = str(root)
                env.setdefault("CARGO_HOME", str(RACINE / "software" / "build" / "cargo"))
                env["CARGO_TARGET_DIR"] = str(RACINE / "software" / "target" / "third-drone-check")
                proc = subprocess.run(
                    [
                        cargo,
                        "test",
                        "--offline",
                        "--locked",
                        "--manifest-path",
                        str(RACINE / "software" / "boards" / "geprc-f405" / "Cargo.toml"),
                        "--test",
                        "profile",
                        "--test",
                        "battery",
                    ],
                    env=env,
                    capture_output=True,
                    text=True,
                )
                self.assertEqual(
                    proc.returncode,
                    0,
                    f"geprc-f405 failed for fake third drone:\n{proc.stdout}\n{proc.stderr}",
                )


if __name__ == "__main__":
    unittest.main()
