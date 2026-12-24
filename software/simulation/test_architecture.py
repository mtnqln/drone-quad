"""Contrat de la proposition V1, sans accès au matériel."""
import subprocess
import unittest
from pathlib import Path

import yaml


ROOT = Path(__file__).resolve().parents[2]


def specs(partie):
    fichier = ROOT / "partage/interfaces" / f"{partie}.yaml"
    return yaml.safe_load(fichier.read_text(encoding="utf-8"))["specs"]


class ArchitectureV1(unittest.TestCase):
    def setUp(self):
        self.logiciel = specs("software")

    def test_propositions_tracees(self):
        for groupe, champs in {
            "vol": {"controleurs": 1,
                    "capteurs": ["gyroscope", "accelerometre"],
                    "radio": "i-BUS sur UART", "sorties_esc": "DShot"},
            "ia": {"fonctions": [], "capteurs_requis": [], "ordinateurs": 0},
        }.items():
            for nom, attendu in champs.items():
                with self.subTest(groupe=groupe, nom=nom):
                    champ = self.logiciel[groupe][nom]
                    self.assertIs(type(champ["valeur"]), type(attendu))
                    self.assertEqual(champ["valeur"], attendu)
                    self.assertEqual(champ["statut"], "hypothese")
                    self.assertEqual(champ["source"], "software/README.md")

    def test_pile_rust(self):
        pile = self.logiciel["vol"]["pile_logicielle"]
        self.assertEqual(pile["valeur"], "Rust")
        self.assertEqual(pile["statut"], "exigence")

    def test_geometrie_candidate(self):
        motif = specs("chassis")["carte"]["motif_controleur_vol"]
        self.assertEqual(motif["unite"], "mm")
        self.assertEqual(motif["valeur"], [30.5, 30.5])

    def test_bus_esc_si_renseigne(self):
        esc = specs("electronique")["esc"]["protocole"]
        if esc["statut"] == "a_definir":
            self.assertIsNone(esc["valeur"])
            self.skipTest("Protocole ESC encore inconnu")
        self.assertEqual(esc["valeur"], self.logiciel["vol"]["sorties_esc"]["valeur"])

    def test_reference_vibrations(self):
        mode = specs("chassis")["vibrations"]["premier_mode"]
        filtre = self.logiciel["vol"]["filtre_coupe_bande"]
        if filtre["statut"] == "hypothese" and filtre["source"] == "chassis.vibrations.premier_mode":
            self.assertEqual(filtre["unite"], mode["unite"])
            self.assertEqual(filtre["valeur"], mode["valeur"])

    def test_bus_radio(self):
        radio = specs("electronique")["calcul"]["bus_recepteur"]
        self.assertEqual(self.logiciel["vol"]["radio"]["valeur"], radio["valeur"])

    def test_carte_candidate(self):
        calcul = specs("electronique")["calcul"]
        carte = calcul["controleur_vol"]
        self.assertTrue(isinstance(carte["valeur"], str) and carte["valeur"].strip())
        self.assertTrue(carte["source"])
        fixation = calcul["fixation_controleur"]
        motif = specs("chassis")["carte"]["motif_controleur_vol"]
        for cle in ("unite", "valeur"):
            self.assertEqual(fixation[cle], motif[cle])

class PrecisionNoyau(unittest.TestCase):
    def test_sans_double(self):
        # Le code intermédiaire inclut aussi les types inférés, hors cfg(test).
        ir = subprocess.check_output([
            "rustc", "--edition=2021", "--crate-type=lib", "--emit=llvm-ir",
            "-o", "-", str(ROOT / "software/vol/src/lib.rs"),
        ], text=True)
        self.assertFalse(any("double" in line.split() for line in ir.splitlines()))
