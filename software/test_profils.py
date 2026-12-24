import math
import subprocess
import unittest
from pathlib import Path

from software.specs import _charger_yaml, charger_specs


def masse_publiee_kg(prefixe=""):
    """Somme indépendante des masses publiées dans partage/interfaces/."""
    racine = Path(__file__).resolve().parents[1]
    ch, el = (_charger_yaml(racine, prefixe + p) for p in ("chassis", "electronique"))
    grammes = [
        ch["masse"]["chassis_imprime"], ch["masse"]["visserie"], el["helice"]["masse_totale"],
        el["esc"]["masse_totale"], el["batterie"]["masse"], el["divers"]["masse_cablage_et_cartes"],
    ]
    return (sum(g["valeur"] for g in grammes) + 4 * el["moteur"]["masse"]["valeur"]) / 1000


class Profils(unittest.TestCase):
    def test_reference_grand(self):
        grand = charger_specs(drone="grand-drone")
        self.assertEqual(grand, charger_specs())
        self.assertAlmostEqual(grand.masse_totale_kg, masse_publiee_kg())
        self.assertEqual(grand.frequences_rejeu_hz, (63, 68, 70, 77, 80))

    def test_petit(self):
        petit = charger_specs(drone="petit-drone")
        self.assertAlmostEqual(petit.masse_totale_kg, masse_publiee_kg("petit-drone/"))
        self.assertAlmostEqual(petit.poussee_max_moteur_N, 4.905)
        self.assertAlmostEqual(petit.distance_moteurs_voisins_m, 0.26 / math.sqrt(2))
        self.assertEqual(petit.filtre_coupe_bande_hz, 45)
        self.assertEqual(petit.rotation_stationnaire_hz, (180, 220))
        self.assertNotIn("gps", petit.capteurs_vol)
        el = _charger_yaml(Path(__file__).resolve().parents[1], "petit-drone/electronique")
        self.assertEqual(petit.protocole_esc, el["esc"]["protocole"]["valeur"])
        self.assertEqual(petit.bus_recepteur, el["calcul"].get("bus_recepteur", {}).get("valeur"))
        self.assertEqual(petit.courant_continu_esc_A, el["esc"].get("courant_continu", {}).get("valeur"))

    def test_bus_petit(self):
        root = Path(__file__).resolve().parents[1]
        vol = _charger_yaml(root, "petit-drone/software")["vol"]
        el = _charger_yaml(root, "petit-drone/electronique")
        for key, spec in [("radio", el["calcul"]["bus_recepteur"]), ("sorties_esc", el["esc"]["protocole"])]:
            self.assertEqual(vol[key]["valeur"], spec["valeur"])
            self.assertEqual(vol[key]["statut"], "hypothese")
            self.assertIn("petit-drone/electronique.yaml", vol[key]["source"])

    def test_inconnu(self):
        with self.assertRaises(ValueError):
            charger_specs(drone="../autre")
        cli = Path(__file__).with_name("drone")
        self.assertEqual(subprocess.run([cli, "backtest", "autre"], capture_output=True).returncode, 2)

    def test_petit_suit_les_interfaces(self):
        from unittest.mock import patch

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
