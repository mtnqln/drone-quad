"""Injecter une seule anomalie à la fois, sans modifier les YAML."""
import unittest
from unittest.mock import patch

import test_architecture as contrat


class Mutations(unittest.TestCase):
    def test_incoherences(self):
        donnees = {p: contrat.specs(p) for p in ("software", "electronique", "chassis")}
        groupes = {
            ("software", "vol"): "controleurs radio sorties_esc capteurs pile_logicielle filtre_coupe_bande",
            ("software", "ia"): "ordinateurs fonctions capteurs_requis",
            ("electronique", "calcul"): "fixation_controleur controleur_vol bus_recepteur",
            ("electronique", "esc"): "protocole",
            ("chassis", "carte"): "motif_controleur_vol",
            ("chassis", "vibrations"): "premier_mode",
        }
        with patch.object(contrat, "specs", donnees.__getitem__):
            for (partie, groupe), champs in groupes.items():
                for champ in champs.split():
                    fiche = donnees[partie][groupe][champ]
                    for valeur in (None, False, "incompatible", -1):
                        # Le modèle de carte est un choix de l'électronique : tout nom est accepté.
                        if champ == "controleur_vol" and valeur == "incompatible":
                            continue
                        with self.subTest(partie=partie, champ=champ, valeur=valeur):
                            with patch.dict(fiche, valeur=valeur):
                                suite = unittest.defaultTestLoader.loadTestsFromTestCase(
                                    contrat.ArchitectureV1
                                )
                                resultat = suite.run(unittest.TestResult())
                                self.assertFalse(resultat.errors)
                                self.assertTrue(resultat.failures)
