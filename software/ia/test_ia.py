"""Tests TDD pour software/ia (isolation architecturale, pilotes haut niveau, diagnostic FFT, agents fautifs)."""
import ast
import math
from pathlib import Path
import random
import unittest

from software.contrats import ConsigneIA, EtatSecurite, TelemetrieIA, TypePanne
from software.specs import charger_specs

from software.ia import (
    AgentIACrash,
    AgentIAExtreme,
    AgentIAFige,
    AgentIANaN,
    AnalyseurVibrations,
    PiloteAtterrissageDouxIA,
    PiloteStationnaireIA,
    ResultatDiagnosticVibrations,
    executer_ia_isolee,
)


def _telemetrie_nominale(
    timestamp_s: float = 1.0,
    etat_securite: EtatSecurite = EtatSecurite.ARME,
    altitude_m: float = 1.0,
    vitesse_z_m_s: float = 0.0,
    defaut_actif: TypePanne = TypePanne.AUCUNE,
    attitude_rad: tuple[float, float, float] = (0.0, 0.0, 0.0),
    vitesses_angulaires_rad_s: tuple[float, float, float] = (0.0, 0.0, 0.0),
    tension_batterie_V: float = 11.4,
) -> TelemetrieIA:
    return TelemetrieIA(
        timestamp_s=timestamp_s,
        etat_securite=etat_securite,
        attitude_rad=attitude_rad,
        vitesses_angulaires_rad_s=vitesses_angulaires_rad_s,
        altitude_m=altitude_m,
        vitesse_z_m_s=vitesse_z_m_s,
        tension_batterie_V=tension_batterie_V,
        defaut_actif=defaut_actif,
    )


class TestIsolationArchitecturaleAST(unittest.TestCase):
    """Vérifie par analyse AST la séparation stricte imposée par software/AGENTS.md."""

    SYMBOLES_INTERDITS = {"CommandeMoteurs", "MOTEURS_QUAD_X"}

    def test_aucun_module_ia_n_importe_vol_ou_moteurs(self):
        dossier_ia = Path(__file__).resolve().parent
        fichiers_ia = sorted(
            p for p in dossier_ia.rglob("*.py") if not p.name.startswith("test_")
        )
        # S'assurer qu'on inspecte bien les modules d'implémentation attendus
        noms = {p.name for p in fichiers_ia}
        self.assertTrue(
            {"__init__.py", "pilote_haut_niveau.py", "diagnostic_vibrations.py", "agents_fautifs.py"}.issubset(
                noms
            ),
            f"Modules IA attendus manquants : {noms}",
        )

        for fichier in fichiers_ia:
            source = fichier.read_text(encoding="utf-8")
            arbre = ast.parse(source, filename=str(fichier))
            for noeud in ast.walk(arbre):
                if isinstance(noeud, ast.Import):
                    for alias in noeud.names:
                        self.assertNotEqual(
                            alias.name,
                            "software.vol",
                            f"{fichier.name} importe software.vol",
                        )
                        self.assertFalse(
                            alias.name.startswith("software.vol."),
                            f"{fichier.name} importe {alias.name}",
                        )
                elif isinstance(noeud, ast.ImportFrom):
                    module = noeud.module or ""
                    self.assertNotEqual(
                        module,
                        "software.vol",
                        f"{fichier.name} importe depuis software.vol",
                    )
                    self.assertFalse(
                        module.startswith("software.vol."),
                        f"{fichier.name} importe depuis {module}",
                    )
                    if noeud.level > 0:
                        self.assertNotEqual(
                            module,
                            "vol",
                            f"{fichier.name} importe relativement vol",
                        )
                        self.assertFalse(
                            module.startswith("vol."),
                            f"{fichier.name} importe relativement {module}",
                        )
                    for alias in noeud.names:
                        self.assertNotIn(
                            alias.name,
                            self.SYMBOLES_INTERDITS,
                            f"{fichier.name} importe symbole interdit {alias.name}",
                        )
                        self.assertNotEqual(
                            alias.name,
                            "vol",
                            f"{fichier.name} importe le sous-module vol",
                        )
                        if module == "software.contrats":
                            self.assertNotEqual(
                                alias.name,
                                "*",
                                f"{fichier.name} utilise un import étoile depuis software.contrats",
                            )
                elif isinstance(noeud, ast.Name):
                    self.assertNotIn(
                        noeud.id,
                        self.SYMBOLES_INTERDITS,
                        f"{fichier.name} référence le symbole interdit {noeud.id}",
                    )
                elif isinstance(noeud, ast.Attribute):
                    self.assertNotIn(
                        noeud.attr,
                        self.SYMBOLES_INTERDITS,
                        f"{fichier.name} accède à l'attribut interdit {noeud.attr}",
                    )


class TestPiloteStationnaireIA(unittest.TestCase):
    def setUp(self):
        self.specs = charger_specs()
        self.pilote = PiloteStationnaireIA(altitude_cible_m=1.5, specs=self.specs)

    def test_emision_consigne_ia_sequence_monotone_et_conditions_activation(self):
        c1 = self.pilote.calculer_consigne(_telemetrie_nominale(timestamp_s=1.0, altitude_m=1.5))
        c2 = self.pilote.calculer_consigne(_telemetrie_nominale(timestamp_s=1.1, altitude_m=1.5))
        self.assertIsInstance(c1, ConsigneIA)
        self.assertIsInstance(c2, ConsigneIA)
        self.assertTrue(c1.actif)
        self.assertTrue(c2.actif)
        self.assertGreater(c2.sequence, c1.sequence)
        self.assertEqual(c1.timestamp_s, 1.0)
        self.assertEqual(c2.timestamp_s, 1.1)

        # Désarmé ou en failsafe -> actif=False
        for etat in (
            EtatSecurite.DESARME,
            EtatSecurite.FAILSAFE_DESCENTE,
            EtatSecurite.FAILSAFE_COUPURE,
            EtatSecurite.ARRET_URGENCE,
        ):
            c_inactif = self.pilote.calculer_consigne(
                _telemetrie_nominale(timestamp_s=1.2, etat_securite=etat)
            )
            self.assertFalse(c_inactif.actif, f"Doit être inactif pour {etat}")
            self.assertEqual(c_inactif.poussee_norm, 0.0)

        # Armé mais avec défaut actif -> actif=False
        c_defaut = self.pilote.calculer_consigne(
            _telemetrie_nominale(
                timestamp_s=1.3,
                etat_securite=EtatSecurite.ARME,
                defaut_actif=TypePanne.GYRO_PIC,
            )
        )
        self.assertFalse(c_defaut.actif)
        self.assertEqual(c_defaut.poussee_norm, 0.0)

    def test_regulation_altitude_et_bornes_sures(self):
        poussee_eq = self.pilote.poussee_equilibre_norm
        # Cohérent avec le ratio poussée/poids des specs
        self.assertAlmostEqual(poussee_eq, 1.0 / self.specs.ratio_poussee_poids, places=4)

        # Sous l'altitude cible -> poussée supérieure à l'équilibre
        c_bas = self.pilote.calculer_consigne(_telemetrie_nominale(altitude_m=0.5, vitesse_z_m_s=0.0))
        self.assertTrue(c_bas.actif)
        self.assertGreater(c_bas.poussee_norm, poussee_eq)

        # Au-dessus de l'altitude cible -> poussée inférieure à l'équilibre
        c_haut = self.pilote.calculer_consigne(_telemetrie_nominale(altitude_m=2.5, vitesse_z_m_s=0.0))
        self.assertTrue(c_haut.actif)
        self.assertLess(c_haut.poussee_norm, poussee_eq)

        # Bornes sûres même avec erreur extrême
        c_tres_bas = self.pilote.calculer_consigne(_telemetrie_nominale(altitude_m=-100.0, vitesse_z_m_s=-50.0))
        c_tres_haut = self.pilote.calculer_consigne(_telemetrie_nominale(altitude_m=100.0, vitesse_z_m_s=50.0))
        self.assertLessEqual(c_tres_bas.poussee_norm, self.pilote.poussee_max_norm)
        self.assertGreaterEqual(c_tres_bas.poussee_norm, self.pilote.poussee_min_norm)
        self.assertLessEqual(c_tres_haut.poussee_norm, self.pilote.poussee_max_norm)
        self.assertGreaterEqual(c_tres_haut.poussee_norm, self.pilote.poussee_min_norm)
        self.assertLess(self.pilote.poussee_max_norm, 1.0)
        self.assertGreater(self.pilote.poussee_min_norm, 0.0)

    def test_telemetrie_nan_ou_inf_desactive_consigne(self):
        cas_invalides = [
            _telemetrie_nominale(altitude_m=math.nan),
            _telemetrie_nominale(vitesse_z_m_s=math.inf),
            _telemetrie_nominale(timestamp_s=math.nan),
            _telemetrie_nominale(attitude_rad=(0.0, math.nan, 0.0)),
            _telemetrie_nominale(vitesses_angulaires_rad_s=(0.0, 0.0, -math.inf)),
            _telemetrie_nominale(tension_batterie_V=math.nan),
        ]
        for tel in cas_invalides:
            c = self.pilote.calculer_consigne(tel)
            self.assertIsInstance(c, ConsigneIA)
            self.assertFalse(c.actif)
            self.assertTrue(math.isfinite(c.timestamp_s))
            self.assertTrue(math.isfinite(c.poussee_norm))
            self.assertEqual(c.poussee_norm, 0.0)


class TestPiloteAtterrissageDouxIA(unittest.TestCase):
    def setUp(self):
        self.specs = charger_specs()
        self.pilote = PiloteAtterrissageDouxIA(
            vitesse_descente_cible_m_s=-0.4,
            seuil_coupure_sol_m=0.05,
            specs=self.specs,
        )

    def test_descente_douce_et_coupure_proche_sol(self):
        poussee_eq = self.pilote.poussee_equilibre_norm

        # En vol stationnaire (vz=0), commande une poussée légèrement < équilibre pour amorcer la descente
        c_vol = self.pilote.calculer_consigne(_telemetrie_nominale(altitude_m=1.2, vitesse_z_m_s=0.0))
        self.assertTrue(c_vol.actif)
        self.assertLess(c_vol.poussee_norm, poussee_eq)
        self.assertGreaterEqual(c_vol.poussee_norm, self.pilote.poussee_min_norm)

        # Si descente trop rapide (vz=-1.5 < -0.4), freine en augmentant la poussée > équilibre
        c_freinage = self.pilote.calculer_consigne(_telemetrie_nominale(altitude_m=0.8, vitesse_z_m_s=-1.5))
        self.assertTrue(c_freinage.actif)
        self.assertGreater(c_freinage.poussee_norm, poussee_eq)

        # Proche du sol (altitude_m <= 0.05) -> coupe (actif=False)
        for alt in (0.05, 0.03, 0.0):
            c_sol = self.pilote.calculer_consigne(_telemetrie_nominale(altitude_m=alt, vitesse_z_m_s=-0.2))
            self.assertFalse(c_sol.actif, f"Doit couper à altitude {alt} m")
            self.assertEqual(c_sol.poussee_norm, 0.0)

    def test_atterrissage_inactif_si_defaut_ou_nan(self):
        c_def = self.pilote.calculer_consigne(
            _telemetrie_nominale(altitude_m=1.0, defaut_actif=TypePanne.PERTE_RADIO)
        )
        self.assertFalse(c_def.actif)

        c_nan = self.pilote.calculer_consigne(_telemetrie_nominale(altitude_m=math.nan))
        self.assertFalse(c_nan.actif)


class TestExecutionIsoleeEtAgentsFautifs(unittest.TestCase):
    def test_executer_ia_isolee_nominal_et_capture_crash(self):
        pilote = PiloteStationnaireIA(altitude_cible_m=1.0)
        tel = _telemetrie_nominale(timestamp_s=2.0, altitude_m=0.8)
        res = executer_ia_isolee(pilote, tel)
        self.assertIsInstance(res, ConsigneIA)
        assert res is not None
        self.assertTrue(res.actif)

        # AgentIACrash lève une exception si appelé directement, mais executer_ia_isolee renvoie None
        crash = AgentIACrash()
        with self.assertRaises(RuntimeError):
            crash.calculer_consigne(tel)
        self.assertIsNone(executer_ia_isolee(crash, tel))

        # Callable arbitraire qui plante -> renvoyé comme None sans lever
        def agent_bugge(_t):
            raise ZeroDivisionError("division par zéro")

        self.assertIsNone(executer_ia_isolee(agent_bugge, tel))

    def test_agent_ia_fige(self):
        agent = AgentIAFige()
        c1 = agent.calculer_consigne(_telemetrie_nominale(timestamp_s=1.0))
        c2 = agent.calculer_consigne(_telemetrie_nominale(timestamp_s=1.5))
        c3 = agent.calculer_consigne(_telemetrie_nominale(timestamp_s=3.0))
        self.assertIsInstance(c1, ConsigneIA)
        self.assertEqual(c1.timestamp_s, 1.0)
        self.assertEqual(c2.timestamp_s, 1.0)
        self.assertEqual(c3.timestamp_s, 1.0)
        self.assertEqual(c1.sequence, c2.sequence)
        self.assertEqual(c1.sequence, c3.sequence)

    def test_agent_ia_nan_et_inf(self):
        tel = _telemetrie_nominale(timestamp_s=2.0)

        agent_nan = AgentIANaN(utiliser_inf=False)
        c_nan = agent_nan.calculer_consigne(tel)
        self.assertIsInstance(c_nan, ConsigneIA)
        self.assertTrue(c_nan.actif)
        self.assertTrue(math.isnan(c_nan.roulis_rad))
        self.assertTrue(math.isnan(c_nan.tangage_rad))
        self.assertTrue(math.isnan(c_nan.lacet_rad_s))
        self.assertTrue(math.isnan(c_nan.poussee_norm))

        agent_inf = AgentIANaN(utiliser_inf=True)
        c_inf = agent_inf.calculer_consigne(tel)
        self.assertIsInstance(c_inf, ConsigneIA)
        self.assertTrue(math.isinf(c_inf.poussee_norm))
        self.assertTrue(math.isinf(c_inf.roulis_rad))

    def test_agent_ia_extreme(self):
        tel = _telemetrie_nominale(timestamp_s=3.0)
        agent = AgentIAExtreme()
        c = agent.calculer_consigne(tel)
        self.assertIsInstance(c, ConsigneIA)
        self.assertTrue(c.actif)
        self.assertGreater(abs(c.roulis_rad), 1.5)
        self.assertGreater(abs(c.tangage_rad), 1.5)
        self.assertGreater(c.poussee_norm, 1.0)


class TestAnalyseurVibrations(unittest.TestCase):
    def setUp(self):
        self.specs = charger_specs()
        self.analyseur = AnalyseurVibrations(specs=self.specs)
        self.fs_hz = 500.0

    def _generer_sinus(self, freq_hz: float, duree_s: float = 2.0, amplitude: float = 0.5, bruit: float = 0.01):
        rng = random.Random(42)
        n = int(self.fs_hz * duree_s)
        return [
            amplitude * math.sin(2.0 * math.pi * freq_hz * (i / self.fs_hz))
            + rng.gauss(0.0, bruit)
            for i in range(n)
        ]

    def test_pic_68_hz_conforme_modele(self):
        freq_mode = self.specs.premier_mode_vibration_hz
        signal = self._generer_sinus(freq_hz=freq_mode, duree_s=2.0, amplitude=0.5, bruit=0.01)
        res = self.analyseur.analyser(signal, self.fs_hz)

        self.assertIsInstance(res, ResultatDiagnosticVibrations)
        self.assertEqual(res.statut, "conforme_modele")
        self.assertIsNotNone(res.frequence_pic_hz)
        assert res.frequence_pic_hz is not None
        self.assertAlmostEqual(res.frequence_pic_hz, freq_mode, delta=1.0)
        self.assertIsNotNone(res.filtre_coupe_bande_recommande_hz)
        assert res.filtre_coupe_bande_recommande_hz is not None
        self.assertAlmostEqual(res.filtre_coupe_bande_recommande_hz, freq_mode, delta=1.0)
        self.assertFalse(res.mise_a_jour_filtre_requise)
        self.assertIn("coupe-bande", res.recommandation.lower())

    def test_pic_decale_74_hz_dans_tolerance_15_pct(self):
        signal = self._generer_sinus(freq_hz=74.0, duree_s=2.0, amplitude=0.5, bruit=0.01)
        res = self.analyseur.analyser(signal, self.fs_hz)

        self.assertEqual(res.statut, "decalage_detecte")
        self.assertIsNotNone(res.frequence_pic_hz)
        assert res.frequence_pic_hz is not None
        self.assertAlmostEqual(res.frequence_pic_hz, 74.0, delta=1.0)
        self.assertIsNotNone(res.filtre_coupe_bande_recommande_hz)
        assert res.filtre_coupe_bande_recommande_hz is not None
        self.assertAlmostEqual(res.filtre_coupe_bande_recommande_hz, 74.0, delta=1.0)
        self.assertTrue(res.mise_a_jour_filtre_requise)
        # Vérifie la bande ±15 % autour de 68 Hz (57.8–78.2 Hz)
        self.assertAlmostEqual(res.bande_tolerance_hz[0], 68.0 * 0.85, places=2)
        self.assertAlmostEqual(res.bande_tolerance_hz[1], 68.0 * 1.15, places=2)
        self.assertIn("coupe-bande", res.recommandation.lower())

    def test_signal_calme_sans_fausse_alerte(self):
        rng = random.Random(123)
        signal_bruit_faible = [rng.gauss(0.0, 0.005) for _ in range(1000)]
        res = self.analyseur.analyser(signal_bruit_faible, self.fs_hz)

        self.assertEqual(res.statut, "signal_calme")
        self.assertIsNone(res.frequence_pic_hz)
        self.assertIsNone(res.filtre_coupe_bande_recommande_hz)
        self.assertFalse(res.mise_a_jour_filtre_requise)

        # Signal parfaitement plat (zéro)
        res_plat = self.analyseur.analyser([0.0] * 256, self.fs_hz)
        self.assertEqual(res_plat.statut, "signal_calme")

    def test_rejet_entrees_invalides(self):
        # Signal trop court
        with self.assertRaises(ValueError):
            self.analyseur.analyser([0.0] * 10, self.fs_hz)

        # Fréquence d'échantillonnage <= 0 ou NaN
        signal_ok = [0.0] * 256
        for fs_invalide in (0.0, -100.0, math.nan, math.inf):
            with self.assertRaises(ValueError):
                self.analyseur.analyser(signal_ok, fs_invalide)

        # NaN / Inf dans le signal
        signal_nan = [0.0] * 256
        signal_nan[42] = math.nan
        with self.assertRaises(ValueError):
            self.analyseur.analyser(signal_nan, self.fs_hz)

        signal_inf = [0.0] * 256
        signal_inf[10] = math.inf
        with self.assertRaises(ValueError):
            self.analyseur.analyser(signal_inf, self.fs_hz)

    def test_pic_hors_tolerance_modele(self):
        signal = self._generer_sinus(freq_hz=110.0, duree_s=2.0, amplitude=0.5, bruit=0.01)
        res = self.analyseur.analyser(signal, self.fs_hz)
        self.assertEqual(res.statut, "hors_tolerance_modele")
        assert res.frequence_pic_hz is not None
        self.assertAlmostEqual(res.frequence_pic_hz, 110.0, delta=1.0)
        self.assertTrue(res.mise_a_jour_filtre_requise)


if __name__ == "__main__":
    unittest.main()
