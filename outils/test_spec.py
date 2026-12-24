"""python3 -B -m unittest discover -s outils"""
import copy, pathlib, sys, unittest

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


if __name__ == "__main__":
    unittest.main()
