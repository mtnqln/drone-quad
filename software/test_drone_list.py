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


def _tous_with(extra: str) -> str:
    """The generated list: grand-drone first, then every other real drone and `extra`, sorted."""
    real = [p.name for p in (RACINE / "software").glob("*-drone") if p.name != "grand-drone"]
    names = ["grand-drone", *sorted([*real, extra])]
    items = ", ".join("&" + n.upper().replace("-", "_") for n in names)
    return f"pub const TOUS: [&ParamsDrone; {len(names)}] = [{items}];"


class DroneListFromFolders(unittest.TestCase):
    def _make_temp_root_with_third_drone(
        self,
        tmp: str,
        name: str = "gamma-drone",
        profil_yaml: str | None = None,
    ) -> Path:
        import shutil

        root = Path(tmp)
        shutil.copytree(RACINE / "partage" / "interfaces", root / "partage" / "interfaces")
        shutil.copytree(
            RACINE / "partage" / "interfaces" / "petit-drone",
            root / "partage" / "interfaces" / name,
        )
        # Every real drone, so that adding one does not break these fixtures.
        for folder in sorted((RACINE / "software").glob("*-drone")):
            shutil.copytree(folder, root / "software" / folder.name)
        third_dir = root / "software" / name
        third_dir.mkdir(parents=True)
        if profil_yaml is None:
            profil_yaml = (
                "rayon_corps_m: 0.05\n"
                "hauteur_corps_m: 0.03\n"
                "position_esc_sur_bras: 0.25\n"
                "facteurs_essai: [0.85, 0.95, 1, 1.05, 1.15]\n"
                "fraction_descente: 0.730\n"
                "flash_tag: GAMM\n"
                "batterie:\n"
                "  valid_min_v: 5.0\n"
                "  valid_max_v: 14.0\n"
                "  arm_min_v: 10.9\n"
                "  warn_v: 10.55\n"
                "  limit_v: 10.05\n"
                "  throttle_floor: 0.84\n"
            )
        (third_dir / "profil.yaml").write_text(profil_yaml, encoding="utf-8")
        return root

    def _run_geprc_f405_tests(self, root: Path, drone: str) -> subprocess.CompletedProcess | None:
        import os
        import shutil

        cargo = shutil.which("cargo")
        rustup = shutil.which("rustup")
        if cargo is None and rustup is None:
            return None
        env = dict(os.environ)
        env["DRONE"] = drone
        env["DRONE_ROOT"] = str(root)
        env.setdefault("CARGO_HOME", str(RACINE / "software" / "build" / "cargo"))
        env["CARGO_TARGET_DIR"] = str(RACINE / "software" / "target" / "third-drone-check")
        cmd = (
            [rustup, "run", "1.98.1", "cargo"]
            if rustup is not None and env.get("RUSTUP_HOME")
            else [cargo]
        )
        return subprocess.run(
            [
                *cmd,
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

    def test_real_drones_found_in_order(self):
        # grand-drone first (root YAML files), then the subfolders in sorted order.
        self.assertEqual(specs.DRONES[0], "grand-drone")
        self.assertIn("petit-drone", specs.DRONES)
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
        with tempfile.TemporaryDirectory() as tmp:
            root = self._make_temp_root_with_third_drone(tmp, name="copy-drone")
            copy_drone = specs.charger_specs("copy-drone", racine=root)
            self.assertEqual(copy_drone.drone, "copy-drone")
            self.assertEqual(copy_drone.fraction_descente, 0.730)
            self.assertEqual(copy_drone.batterie.arm_min_v, 10.9)
            self.assertEqual(copy_drone.batterie.throttle_floor, 0.84)
            texte = generer_params.generer(racine=root)
            self.assertIn("pub const COPY_DRONE: ParamsDrone = ParamsDrone {", texte)
            self.assertIn("fraction_descente: 0.73,", texte)
            self.assertIn("arm_min_v: 10.9,", texte)
            self.assertIn(_tous_with("copy-drone"), texte)

            proc = self._run_geprc_f405_tests(root, "copy-drone")
            if proc is not None:
                self.assertEqual(
                    proc.returncode,
                    0,
                    f"geprc-f405 failed for fake third drone:\n{proc.stdout}\n{proc.stderr}",
                )

    def test_duplicate_flash_tag_fails_specs_and_build(self):
        # Copying petit-drone with its PETT flash_tag must fail both Python and build.rs.
        bad_profil = (
            "rayon_corps_m: 0.05\n"
            "hauteur_corps_m: 0.03\n"
            "position_esc_sur_bras: 0.25\n"
            "facteurs_essai: [0.85, 0.95, 1, 1.05, 1.15]\n"
            "fraction_descente: 0.730\n"
            "flash_tag: PETT\n"
            "batterie:\n"
            "  valid_min_v: 5.0\n"
            "  valid_max_v: 14.0\n"
            "  arm_min_v: 10.9\n"
            "  warn_v: 10.55\n"
            "  limit_v: 10.05\n"
            "  throttle_floor: 0.84\n"
        )
        with tempfile.TemporaryDirectory() as tmp:
            root = self._make_temp_root_with_third_drone(
                tmp, name="copy-drone", profil_yaml=bad_profil
            )
            with self.assertRaises(ValueError):
                specs.charger_specs("copy-drone", racine=root)
            proc = self._run_geprc_f405_tests(root, "copy-drone")
            if proc is not None:
                self.assertNotEqual(
                    proc.returncode, 0, "duplicate flash_tag PETT must fail geprc-f405 build"
                )

    def test_missing_empty_or_malformed_flash_tag_fails_specs_and_build(self):
        base = (
            "rayon_corps_m: 0.05\n"
            "hauteur_corps_m: 0.03\n"
            "position_esc_sur_bras: 0.25\n"
            "facteurs_essai: [0.85, 0.95, 1, 1.05, 1.15]\n"
            "fraction_descente: 0.730\n"
            "{tag_line}"
            "batterie:\n"
            "  valid_min_v: 5.0\n"
            "  valid_max_v: 14.0\n"
            "  arm_min_v: 10.9\n"
            "  warn_v: 10.55\n"
            "  limit_v: 10.05\n"
            "  throttle_floor: 0.84\n"
        )
        cases = [
            ("missing", ""),
            ("empty", "flash_tag:\n"),
            ("space_before_colon", "flash_tag : COPY\n"),
            ("too_short", "flash_tag: COP\n"),
        ]
        for label, tag_line in cases:
            with self.subTest(case=label), tempfile.TemporaryDirectory() as tmp:
                root = self._make_temp_root_with_third_drone(
                    tmp, name="copy-drone", profil_yaml=base.format(tag_line=tag_line)
                )
                with self.assertRaises(ValueError, msg=f"specs.py accepted {label} flash_tag"):
                    specs.charger_specs("copy-drone", racine=root)
                proc = self._run_geprc_f405_tests(root, "copy-drone")
                if proc is not None:
                    self.assertNotEqual(
                        proc.returncode,
                        0,
                        f"geprc-f405 build accepted {label} flash_tag",
                    )

    def test_duplicate_yaml_key_fails_specs_and_build(self):
        dup_profil = (
            "rayon_corps_m: 0.05\n"
            "hauteur_corps_m: 0.03\n"
            "position_esc_sur_bras: 0.25\n"
            "facteurs_essai: [0.85, 0.95, 1, 1.05, 1.15]\n"
            "fraction_descente: 0.730\n"
            "flash_tag: COPY\n"
            "batterie:\n"
            "  valid_min_v: 5.0\n"
            "  valid_max_v: 14.0\n"
            "  arm_min_v: 10.9\n"
            "  arm_min_v: 11.2\n"
            "  warn_v: 10.55\n"
            "  limit_v: 10.05\n"
            "  throttle_floor: 0.84\n"
        )
        with tempfile.TemporaryDirectory() as tmp:
            root = self._make_temp_root_with_third_drone(
                tmp, name="copy-drone", profil_yaml=dup_profil
            )
            with self.assertRaises(ValueError):
                specs.charger_specs("copy-drone", racine=root)
            proc = self._run_geprc_f405_tests(root, "copy-drone")
            if proc is not None:
                self.assertNotEqual(
                    proc.returncode, 0, "duplicate arm_min_v must fail geprc-f405 build"
                )

    def test_copy_drone_before_petit_keeps_real_drones_unchanged(self):
        """Adding copy-drone (sorting before petit-drone) as data only must keep
        simu traces, origin/main bit-exact motor hashes, and contest ids/seeds unchanged."""
        import os
        import shutil

        cargo = shutil.which("cargo")
        rustup = shutil.which("rustup")
        if cargo is None and rustup is None:
            self.skipTest("cargo not available")

        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            shutil.copytree(RACINE / "partage" / "interfaces", root / "partage" / "interfaces")
            shutil.copytree(
                RACINE / "partage" / "interfaces" / "petit-drone",
                root / "partage" / "interfaces" / "copy-drone",
            )
            shutil.copytree(
                RACINE / "software",
                root / "software",
                ignore=shutil.ignore_patterns("target", "build", "__pycache__", "*.pyc"),
            )
            shutil.copytree(
                root / "software" / "petit-drone",
                root / "software" / "copy-drone",
            )
            copy_profil = root / "software" / "copy-drone" / "profil.yaml"
            copy_profil.write_text(
                copy_profil.read_text(encoding="utf-8").replace("flash_tag: PETT", "flash_tag: COPY"),
                encoding="utf-8",
            )

            # Regenerate params_generes.rs inside the temp copy: TOUS now has copy-drone at [1].
            gen = subprocess.run(
                [
                    sys.executable,
                    "-B",
                    str(root / "software" / "simu" / "reference" / "generer_params.py"),
                    "--ecrire",
                ],
                capture_output=True,
                text=True,
                check=True,
            )
            self.assertIn("params_generes.rs", gen.stdout)
            generated = (root / "software" / "simu" / "src" / "params_generes.rs").read_text(
                encoding="utf-8"
            )
            self.assertIn(_tous_with("copy-drone"), generated)

            env = dict(os.environ)
            env.setdefault("CARGO_HOME", str(RACINE / "software" / "build" / "cargo"))
            env["CARGO_TARGET_DIR"] = str(RACINE / "software" / "target" / "copy-drone-e2e")
            env["CARGO_PROFILE_TEST_OPT_LEVEL"] = "2"
            cmd = (
                [rustup, "run", "1.98.1", "cargo"]
                if rustup is not None and env.get("RUSTUP_HOME")
                else [cargo]
            )
            proc = subprocess.run(
                [
                    *cmd,
                    "test",
                    "--offline",
                    "--locked",
                    "--manifest-path",
                    str(root / "software" / "Cargo.toml"),
                    "-p",
                    "simu",
                    "--test",
                    "traces",
                    "--test",
                    "third_drone",
                    "-p",
                    "contest",
                    "--test",
                    "drone_ids",
                ],
                env=env,
                capture_output=True,
                text=True,
            )
            self.assertEqual(
                proc.returncode,
                0,
                f"copy-drone before petit-drone broke simu/contest:\n{proc.stdout}\n{proc.stderr}",
            )


if __name__ == "__main__":
    unittest.main()
