import math
import subprocess
import unittest
from pathlib import Path

from software.specs import charger_specs


class Profils(unittest.TestCase):
    def test_reference_grand(self):
        grand = charger_specs(drone="grand-drone")
        self.assertEqual(grand, charger_specs())
        self.assertAlmostEqual(grand.masse_totale_kg, 1.119)
        self.assertEqual(grand.frequences_rejeu_hz, (63, 68, 70, 77, 80))

    def test_petit(self):
        petit = charger_specs(drone="petit-drone")
        self.assertAlmostEqual(petit.masse_totale_kg, 0.54)
        self.assertAlmostEqual(petit.poussee_max_moteur_N, 4.905)
        self.assertAlmostEqual(petit.distance_moteurs_voisins_m, 0.26 / math.sqrt(2))
        self.assertEqual(petit.filtre_coupe_bande_hz, 45)
        self.assertEqual(petit.rotation_stationnaire_hz, (180, 220))
        self.assertNotIn("gps", petit.capteurs_vol)
        self.assertIsNone(petit.protocole_esc)
        self.assertIsNone(petit.bus_recepteur)
        self.assertIsNone(petit.courant_continu_esc_A)

    def test_inconnu(self):
        with self.assertRaises(ValueError):
            charger_specs(drone="../autre")
        cli = Path(__file__).with_name("drone")
        self.assertEqual(subprocess.run([cli, "backtest", "autre"], capture_output=True).returncode, 2)

    def test_petit_suit_les_interfaces(self):
        from unittest.mock import patch
        from software.specs import _charger_yaml

        def lire(base, partie):
            valeurs = _charger_yaml(base, partie)
            if partie == "petit-drone/chassis":
                valeurs["vibrations"]["premier_mode"]["valeur"] = 48
                valeurs["vibrations"]["rotation_stationnaire"]["valeur"] = [190, 230]
            if partie == "petit-drone/electronique":
                valeurs["moteur"]["poussee_max"]["valeur"] = 600
            return valeurs

        with patch("software.specs._charger_yaml", side_effect=lire):
            petit = charger_specs("petit-drone")
        self.assertEqual(petit.filtre_coupe_bande_hz, 48)
        self.assertIn(48, petit.frequences_rejeu_hz)
        self.assertEqual(petit.essai_rpm_hz, 210)
        self.assertAlmostEqual(petit.poussee_max_moteur_N, 5.886)
