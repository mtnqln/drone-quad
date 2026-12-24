"""Tests TDD pour le chargeur de spécifications et les contrats partagés software."""
from dataclasses import FrozenInstanceError
import math
import unittest

from software.contrats import (
    CommandeMoteurs,
    ConsigneIA,
    EtatDrone,
    EtatSecurite,
    MOTEURS_QUAD_X,
    MesureIMU,
    TelemetrieIA,
    TrameRadio,
    TypePanne,
)
from software.specs import GRAVITE_M_S2, charger_specs


class TestSpecsLoader(unittest.TestCase):
    def test_chargement_complet_et_unites_si(self):
        specs = charger_specs()
        self.assertAlmostEqual(specs.empattement_m, 0.440, places=6)
        self.assertAlmostEqual(specs.rayon_moteur_m, 0.220, places=6)
        self.assertAlmostEqual(specs.garde_au_sol_m, 0.020, places=6)
        self.assertAlmostEqual(specs.poussee_max_chassis_N, 12.0, places=6)
        self.assertAlmostEqual(specs.premier_mode_vibration_hz, 68.0, places=6)
        self.assertAlmostEqual(specs.filtre_coupe_bande_hz, 68.0, places=6)
        self.assertAlmostEqual(specs.timeout_failsafe_radio_s, 0.5, places=6)
        self.assertAlmostEqual(specs.timeout_superviseur_ia_s, 0.2, places=6)
        # Masse totale cohérente avec la somme exacte des composants YAML (châssis + électronique)
        somme_attendue_kg = (
            specs.masse_chassis_kg
            + specs.masse_visserie_kg
            + 4.0 * specs.masse_un_moteur_kg
            + specs.masse_helices_totale_kg
            + specs.masse_esc_totale_kg
            + specs.masse_batterie_kg
            + specs.masse_divers_kg
        )
        self.assertAlmostEqual(specs.masse_totale_kg, somme_attendue_kg, places=6)
        self.assertGreater(specs.masse_totale_kg, 0.5)
        # Poussée max par moteur = 800 g * 9.81e-3 = 7.848 N <= 12 N
        self.assertAlmostEqual(specs.poussee_max_moteur_N, 0.800 * GRAVITE_M_S2, places=6)
        self.assertLessEqual(specs.poussee_max_moteur_N, specs.poussee_max_chassis_N)
        self.assertGreater(specs.ratio_poussee_poids, 2.0)
        self.assertEqual(specs.pile_logicielle, "Betaflight")
        self.assertEqual(specs.protocole_esc, "DShot")
        self.assertEqual(specs.bus_recepteur, "i-BUS sur UART")
        self.assertFalse(specs.ia_active_v1)

    def test_inertie_calculee_et_tracabilite_statuts(self):
        specs = charger_specs()
        ixx, iyy, izz = specs.inertie_kg_m2
        self.assertGreater(ixx, 0.0)
        self.assertAlmostEqual(ixx, iyy, places=9)  # symétrie quad-X
        self.assertGreater(izz, ixx)  # axe perpendiculaire plus grand
        # Provenance explicite : aucune grandeur n'est faussement étiquetée 'mesure'
        self.assertIn("inertie_kg_m2", specs.provenance)
        self.assertEqual(specs.provenance["inertie_kg_m2"][0], "calcule")
        self.assertEqual(specs.provenance["masse_totale_kg"][0], "hypothese")
        self.assertEqual(specs.provenance["tension_nominale_V"][0], "exigence")

    def test_immutabilite_specs(self):
        specs = charger_specs()
        with self.assertRaises(FrozenInstanceError):
            specs.masse_totale_kg = 999.0  # type: ignore[misc]


class TestContrats(unittest.TestCase):
    def test_geometrie_quad_x_betaflight_coherente(self):
        self.assertEqual(len(MOTEURS_QUAD_X), 4)
        angles = sorted(m.angle_deg for m in MOTEURS_QUAD_X)
        self.assertEqual(angles, [45.0, 135.0, 225.0, 315.0])
        # Somme des signes de couple nulles en stationnaire uniforme
        self.assertEqual(sum(m.signe_roulis for m in MOTEURS_QUAD_X), 0)
        self.assertEqual(sum(m.signe_tangage for m in MOTEURS_QUAD_X), 0)
        self.assertEqual(sum(m.signe_lacet for m in MOTEURS_QUAD_X), 0)
        # Orthogonalité des colonnes du mixeur (produit scalaire nul)
        r = [m.signe_roulis for m in MOTEURS_QUAD_X]
        p = [m.signe_tangage for m in MOTEURS_QUAD_X]
        y = [m.signe_lacet for m in MOTEURS_QUAD_X]
        self.assertEqual(sum(a * b for a, b in zip(r, p)), 0)
        self.assertEqual(sum(a * b for a, b in zip(r, y)), 0)
        self.assertEqual(sum(a * b for a, b in zip(p, y)), 0)
        # Vérification r x F en repère FLU (+X avant, +Y gauche, +Z haut)
        for m in MOTEURS_QUAD_X:
            rad = math.radians(m.angle_deg)
            x_sign = 1 if math.cos(rad) > 0 else -1
            y_sign = 1 if math.sin(rad) > 0 else -1
            self.assertEqual(m.signe_roulis, y_sign)
            self.assertEqual(m.signe_tangage, -x_sign)

    def test_separation_consigne_ia_sans_acces_moteurs(self):
        consigne = ConsigneIA(
            timestamp_s=1.0,
            sequence=1,
            actif=True,
            roulis_rad=0.05,
            tangage_rad=-0.02,
            lacet_rad_s=0.1,
            poussee_norm=0.4,
        )
        for champ_interdit in ("moteurs", "esc", "pwm", "dshot", "poussees_moteurs_N"):
            self.assertFalse(hasattr(consigne, champ_interdit))

    def test_creation_contrats_nominaux(self):
        imu = MesureIMU(0.0, (0.0, 0.0, 0.0), (0.0, 0.0, GRAVITE_M_S2), True)
        radio = TrameRadio(0.0, True, False, False, 0.0, 0.0, 0.0, 0.0, 100.0)
        cmd = CommandeMoteurs(0.0, (0.0, 0.0, 0.0, 0.0), EtatSecurite.DESARME, "DESARME", (TypePanne.AUCUNE,))
        tel = TelemetrieIA(0.0, EtatSecurite.DESARME, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), 0.0, 0.0, 11.1, TypePanne.AUCUNE)
        etat = EtatDrone(0.0, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 0.0), True)
        self.assertTrue(imu.valide)
        self.assertFalse(radio.armement)
        self.assertEqual(cmd.etat_securite, EtatSecurite.DESARME)
        self.assertEqual(tel.tension_batterie_V, 11.1)
        self.assertTrue(etat.au_sol)


if __name__ == "__main__":
    unittest.main()
