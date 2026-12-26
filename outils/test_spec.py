"""python3 -B -m unittest discover -s outils"""
import contextlib, copy, io, pathlib, shutil, sys, tempfile, unittest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import spec


class Spec(unittest.TestCase):
    def with_esc_dimensions(self, drone, dimensions):
        original = spec.charger

        def charger(partie, d=drone):
            y = copy.deepcopy(original(partie, d))
            if partie == "electronique":
                y["specs"]["esc"]["dimensions_LxlxH"].update(valeur=dimensions, statut="hypothese")
            return y

        spec.charger = charger
        try:
            return spec.check_drone(drone)
        finally:
            spec.charger = original

    def test_esc_message_names_centre_not_arm(self):
        err, _ = self.with_esc_dimensions("grand-drone", [100, 100, 100])
        esc = [e for e in err if "ESC" in e]
        self.assertTrue(esc, err)
        self.assertIn("centre", esc[0])
        self.assertNotIn("arm", esc[0])
        self.assertNotIn("bras", esc[0])

    def test_esc_fitting_in_centre_envelope_is_accepted(self):
        err, _ = self.with_esc_dimensions("grand-drone", [62, 62, 27])
        self.assertFalse([e for e in err if "ESC" in e], err)


class ThirdDrone(unittest.TestCase):
    """A made-up drone, copied from a real one: no change in spec.py must be needed."""
    def setUp(self):
        self.root, self.drones = spec.RACINE, spec.DRONES
        self.tmp = pathlib.Path(tempfile.mkdtemp())
        shutil.copytree(self.root / "partage", self.tmp / "partage")
        for d in ("grand-drone", "petit-drone"): self.copy_frame(d, d)

    def tearDown(self):
        spec.RACINE, spec.DRONES = self.root, self.drones
        shutil.rmtree(self.tmp)

    def copy_frame(self, source, name):
        (self.tmp / f"chassis/{name}/src").mkdir(parents=True)
        shutil.copy(self.root / f"chassis/{source}/src/frame.py", self.tmp / f"chassis/{name}/src/frame.py")

    def add(self, source, name="drone-3"):
        shutil.copytree(self.tmp / "partage/interfaces" / self.drones[source], self.tmp / "partage/interfaces" / name,
                        ignore=shutil.ignore_patterns("petit-drone"))
        self.copy_frame(source, name)

    def check(self):
        spec.RACINE = self.tmp; spec.DRONES = spec.find_drones(self.tmp)
        out = io.StringIO()
        with contextlib.redirect_stdout(out): failed = spec.check()
        return failed, out.getvalue()

    def test_real_drones_are_found(self):
        self.assertEqual(spec.find_drones(self.root), {"grand-drone": "", "petit-drone": "petit-drone/"})

    def test_new_drone_with_each_frame_type_is_accepted(self):
        self.add("grand-drone", "drone-3"); self.add("petit-drone", "drone-4")
        failed, out = self.check()
        self.assertFalse(failed, out)
        self.assertIn("[drone-3]", out); self.assertIn("[drone-4]", out)

    def test_wrong_value_of_the_new_drone_is_refused(self):
        self.add("petit-drone")
        f = self.tmp / "chassis/drone-3/src/frame.py"; t = f.read_text()
        self.assertIn("bat_h=30.0", t); f.write_text(t.replace("bat_h=30.0", "bat_h=31.0"))
        failed, out = self.check()
        self.assertTrue(failed); self.assertIn("drone-3: chassis.batterie.baie_largeur_x_hauteur", out)

    def test_missing_files_are_an_error_not_a_skip(self):
        self.add("petit-drone")
        (self.tmp / "partage/interfaces/drone-3/software.yaml").unlink()
        (self.tmp / "partage/interfaces/drone-4").mkdir()
        self.add("grand-drone", "drone-5"); (self.tmp / "chassis/drone-5/src/frame.py").unlink()
        failed, out = self.check()
        self.assertTrue(failed)
        self.assertIn("drone-3: software.yaml is missing", out)
        self.assertIn("drone-4: chassis.yaml is missing", out)
        self.assertIn("drone-5: chassis/drone-5/src/frame.py is missing", out)


if __name__ == "__main__":
    unittest.main()
