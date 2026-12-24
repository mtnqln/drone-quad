"""Tests TDD de la simulation physique 6-DOF, capteurs IMU et injection de pannes.

Couvre :
- software.simulation.modele (DynamiqueQuadX, ParametresDynamique, poussee_equilibre_norm)
- software.simulation.capteurs (ConfigCapteurs, PanneProgrammee, InjecteurPannes, SimulateurCapteurs)
- software.simulation.scenarios (ResultatScenario, JournalSimulation, simuler_boucle_fermee,
  executer_scenarios_physique)
"""
from dataclasses import fields
import math
import unittest

import numpy as np

from software.contrats import (
    CommandeMoteurs,
    EtatDrone,
    EtatSecurite,
    MOTEURS_QUAD_X,
    MesureIMU,
    TrameRadio,
    TypePanne,
)
from software.specs import GRAVITE_M_S2, charger_specs

from software.simulation.capteurs import (
    ConfigCapteurs,
    InjecteurPannes,
    PanneProgrammee,
    SimulateurCapteurs,
)
from software.simulation.modele import (
    DynamiqueQuadX,
    ParametresDynamique,
    poussee_equilibre_norm,
)
from software.simulation.scenarios import (
    JournalSimulation,
    ResultatScenario,
    executer_scenarios_physique,
    simuler_boucle_fermee,
)


def _pic_fft_hz(signal: list[float], fs_hz: float, f_min_hz: float = 5.0) -> tuple[float, float]:
    """Retourne (frequence_pic_hz, ratio_pic_sur_mediane) par FFT réelle."""
    arr = np.asarray(signal, dtype=float)
    arr = arr - np.mean(arr)
    spectre = np.abs(np.fft.rfft(arr))
    freqs = np.fft.rfftfreq(len(arr), d=1.0 / fs_hz)
    masque = freqs >= f_min_hz
    freqs_f = freqs[masque]
    spectre_f = spectre[masque]
    idx = int(np.argmax(spectre_f))
    mediane = float(np.median(spectre_f)) + 1e-12
    return float(freqs_f[idx]), float(spectre_f[idx]) / mediane


def _etat_en_vol(altitude_m: float = 2.0, poussee_moteur_N: float = 0.0) -> EtatDrone:
    return EtatDrone(
        timestamp_s=0.0,
        position_m=(0.0, 0.0, altitude_m),
        vitesse_m_s=(0.0, 0.0, 0.0),
        attitude_rad=(0.0, 0.0, 0.0),
        vitesses_angulaires_rad_s=(0.0, 0.0, 0.0),
        poussees_moteurs_N=(poussee_moteur_N,) * 4,
        au_sol=False,
    )


class TestDynamiqueQuadX(unittest.TestCase):
    def setUp(self):
        self.specs = charger_specs()

    def test_au_sol_moteurs_coupes_ne_traverse_pas_le_sol(self):
        dyn = DynamiqueQuadX(self.specs)
        for _ in range(400):
            etat = dyn.pas((0.0, 0.0, 0.0, 0.0), dt_s=0.0025)
            self.assertEqual(etat.position_m[2], 0.0)
            self.assertEqual(etat.vitesse_m_s[2], 0.0)
            self.assertTrue(etat.au_sol)

        # Chute libre depuis 0.5 m : le drone s'arrête au sol (z >= 0) sans le traverser
        dyn_chute = DynamiqueQuadX(self.specs, etat_initial=_etat_en_vol(altitude_m=0.5))
        for _ in range(600):
            etat = dyn_chute.pas((0.0, 0.0, 0.0, 0.0), dt_s=0.0025)
            self.assertGreaterEqual(etat.position_m[2], 0.0)
        self.assertEqual(dyn_chute.etat.position_m[2], 0.0)
        self.assertTrue(dyn_chute.etat.au_sol)

    def test_poussee_equilibre_maintient_altitude_et_attitude(self):
        m_eq = poussee_equilibre_norm(self.specs)
        attendu = (self.specs.masse_totale_kg * GRAVITE_M_S2) / (4.0 * self.specs.poussee_max_moteur_N)
        self.assertAlmostEqual(m_eq, attendu, places=9)
        self.assertGreater(m_eq, 0.0)
        self.assertLess(m_eq, 1.0)

        # Cas 1 : départ à poussée déjà convergée -> altitude constante exacte
        f_eq = m_eq * self.specs.poussee_max_moteur_N
        dyn = DynamiqueQuadX(self.specs, etat_initial=_etat_en_vol(altitude_m=2.0, poussee_moteur_N=f_eq))
        for _ in range(800):
            etat = dyn.pas((m_eq, m_eq, m_eq, m_eq), dt_s=0.0025)
        self.assertAlmostEqual(etat.position_m[2], 2.0, places=5)
        self.assertAlmostEqual(etat.vitesse_m_s[2], 0.0, places=5)
        self.assertFalse(etat.au_sol)
        for angle in etat.attitude_rad:
            self.assertAlmostEqual(angle, 0.0, places=9)

        # Cas 2 : départ moteurs à 0 -> après convergence du lag moteur, poussée = poids/4 et dvz/dt ~ 0
        dyn_lag = DynamiqueQuadX(self.specs, etat_initial=_etat_en_vol(altitude_m=5.0, poussee_moteur_N=0.0))
        dt = 0.0025
        for _ in range(200):  # 0.5 s >> tau (25 ms)
            dyn_lag.pas((m_eq, m_eq, m_eq, m_eq), dt_s=dt)
        for f_i in dyn_lag.etat.poussees_moteurs_N:
            self.assertAlmostEqual(f_i, f_eq, places=4)
        # Après stabilisation de la poussée, si on annule vz transitoire, l'altitude reste stable sans dérive
        etat_post_lag = EtatDrone(
            timestamp_s=dyn_lag.etat.timestamp_s,
            position_m=(0.0, 0.0, 3.0),
            vitesse_m_s=(0.0, 0.0, 0.0),
            attitude_rad=dyn_lag.etat.attitude_rad,
            vitesses_angulaires_rad_s=dyn_lag.etat.vitesses_angulaires_rad_s,
            poussees_moteurs_N=dyn_lag.etat.poussees_moteurs_N,
            au_sol=False,
        )
        dyn_lag.reinitialiser(etat_post_lag)
        for _ in range(400):
            etat = dyn_lag.pas((m_eq, m_eq, m_eq, m_eq), dt_s=dt)
        self.assertAlmostEqual(etat.position_m[2], 3.0, places=4)
        for angle in etat.attitude_rad:
            self.assertAlmostEqual(angle, 0.0, places=9)

    def test_signes_physiques_coherents_moteurs_quad_x(self):
        m_eq = poussee_equilibre_norm(self.specs)
        f_eq = m_eq * self.specs.poussee_max_moteur_N
        delta = 0.05
        dt = 0.0025

        # Vérification cohérence contrat MOTEURS_QUAD_X
        self.assertEqual([m.signe_roulis for m in MOTEURS_QUAD_X], [-1, -1, +1, +1])
        self.assertEqual([m.signe_tangage for m in MOTEURS_QUAD_X], [+1, -1, +1, -1])
        self.assertEqual([m.signe_lacet for m in MOTEURS_QUAD_X], [+1, -1, -1, +1])

        # Plus de poussée sur M3, M4 (gauche) -> p > 0 (roulis positif)
        dyn_roulis = DynamiqueQuadX(self.specs, etat_initial=_etat_en_vol(2.0, f_eq))
        for _ in range(20):
            e_r = dyn_roulis.pas((m_eq - delta, m_eq - delta, m_eq + delta, m_eq + delta), dt_s=dt)
        self.assertGreater(e_r.vitesses_angulaires_rad_s[0], 0.0)
        self.assertAlmostEqual(e_r.vitesses_angulaires_rad_s[1], 0.0, places=6)
        self.assertAlmostEqual(e_r.vitesses_angulaires_rad_s[2], 0.0, places=6)

        # Plus de poussée sur M1, M3 (arrière) -> q > 0 (tangage positif)
        dyn_tangage = DynamiqueQuadX(self.specs, etat_initial=_etat_en_vol(2.0, f_eq))
        for _ in range(20):
            e_t = dyn_tangage.pas((m_eq + delta, m_eq - delta, m_eq + delta, m_eq - delta), dt_s=dt)
        self.assertAlmostEqual(e_t.vitesses_angulaires_rad_s[0], 0.0, places=6)
        self.assertGreater(e_t.vitesses_angulaires_rad_s[1], 0.0)
        self.assertAlmostEqual(e_t.vitesses_angulaires_rad_s[2], 0.0, places=6)

        # Plus de poussée sur M1, M4 (CW) -> r > 0 (lacet positif)
        dyn_lacet = DynamiqueQuadX(self.specs, etat_initial=_etat_en_vol(2.0, f_eq))
        for _ in range(20):
            e_l = dyn_lacet.pas((m_eq + delta, m_eq - delta, m_eq - delta, m_eq + delta), dt_s=dt)
        self.assertAlmostEqual(e_l.vitesses_angulaires_rad_s[0], 0.0, places=6)
        self.assertAlmostEqual(e_l.vitesses_angulaires_rad_s[1], 0.0, places=6)
        self.assertGreater(e_l.vitesses_angulaires_rad_s[2], 0.0)

    def test_entrees_invalides_levent_value_error(self):
        dyn = DynamiqueQuadX(self.specs)
        for dt_invalide in (0.0, -0.0025, math.nan, math.inf, -math.inf):
            with self.subTest(dt_s=dt_invalide):
                with self.assertRaises(ValueError):
                    dyn.pas((0.0, 0.0, 0.0, 0.0), dt_s=dt_invalide)

        commandes_invalides = [
            (-0.01, 0.0, 0.0, 0.0),
            (0.0, 1.01, 0.0, 0.0),
            (0.0, 0.0, math.nan, 0.0),
            (0.0, 0.0, 0.0, math.inf),
            (0.5, 0.5, 0.5),
        ]
        for cmd in commandes_invalides:
            with self.subTest(cmd=cmd):
                with self.assertRaises(ValueError):
                    dyn.pas(cmd, dt_s=0.0025)  # type: ignore[arg-type]

    def test_limite_structurale_poussee_max_chassis(self):
        # Plein gaz nominal : reste sous poussee_max_chassis_N (12 N)
        dyn = DynamiqueQuadX(self.specs, etat_initial=_etat_en_vol(2.0, 0.0))
        for _ in range(200):
            etat = dyn.pas((1.0, 1.0, 1.0, 1.0), dt_s=0.0025)
            for f_i in etat.poussees_moteurs_N:
                self.assertLessEqual(f_i, self.specs.poussee_max_chassis_N)

        # Même si un scénario surdimensionne la poussée moteur théorique au-delà de 12 N,
        # la dynamique sature strictement à specs.poussee_max_chassis_N.
        params_surpuissant = ParametresDynamique.depuis_specs(
            self.specs, poussee_max_moteur_N=20.0
        )
        dyn_sat = DynamiqueQuadX(
            self.specs, parametres=params_surpuissant, etat_initial=_etat_en_vol(2.0, 0.0)
        )
        for _ in range(200):
            etat = dyn_sat.pas((1.0, 1.0, 1.0, 1.0), dt_s=0.0025)
            for f_i in etat.poussees_moteurs_N:
                self.assertLessEqual(f_i, self.specs.poussee_max_chassis_N + 1e-12)
        self.assertAlmostEqual(
            max(dyn_sat.etat.poussees_moteurs_N), self.specs.poussee_max_chassis_N, places=3
        )

    def test_panne_partielle_moteur_couple_asymetrique(self):
        m_eq = poussee_equilibre_norm(self.specs)
        f_eq = m_eq * self.specs.poussee_max_moteur_N
        params = ParametresDynamique.depuis_specs(
            self.specs, facteurs_moteurs=(0.5, 1.0, 1.0, 1.0)
        )
        dyn = DynamiqueQuadX(self.specs, parametres=params, etat_initial=_etat_en_vol(2.0, f_eq))
        for _ in range(40):  # 0.1 s
            etat = dyn.pas((m_eq, m_eq, m_eq, m_eq), dt_s=0.0025)

        p, q, r = etat.vitesses_angulaires_rad_s
        # M1 (AR_DROIT, CW) a signes (-1 roulis, +1 tangage, +1 lacet).
        # Une perte de 50 % sur M1 crée donc un couple net (+roulis, -tangage, -lacet).
        self.assertGreater(p, 0.2)
        self.assertLess(q, -0.2)
        self.assertLess(r, -0.01)


class TestCapteursEtInjecteurPannes(unittest.TestCase):
    def setUp(self):
        self.specs = charger_specs()
        m_eq = poussee_equilibre_norm(self.specs)
        self.f_eq = m_eq * self.specs.poussee_max_moteur_N

    def test_reproductibilite_bit_a_bit_meme_graine(self):
        cfg = ConfigCapteurs.depuis_specs(self.specs)
        sim1 = SimulateurCapteurs(self.specs, config=cfg, graine=12345)
        sim2 = SimulateurCapteurs(self.specs, config=cfg, graine=12345)
        sim3 = SimulateurCapteurs(self.specs, config=cfg, graine=54321)

        ech1, ech2, ech3 = [], [], []
        for k in range(200):
            etat = EtatDrone(
                timestamp_s=k * 0.0025,
                position_m=(0.0, 0.0, 2.0),
                vitesse_m_s=(0.0, 0.0, 0.0),
                attitude_rad=(0.0, 0.0, 0.0),
                vitesses_angulaires_rad_s=(0.0, 0.0, 0.0),
                poussees_moteurs_N=(self.f_eq,) * 4,
                au_sol=False,
            )
            ech1.append(sim1.mesurer_imu(etat))
            ech2.append(sim2.mesurer_imu(etat))
            ech3.append(sim3.mesurer_imu(etat))

        self.assertEqual(ech1, ech2)
        self.assertNotEqual(ech1, ech3)

    def test_vibration_structurale_detectable_fft_nominale_et_decalee(self):
        dt = 0.0025
        fs_hz = 1.0 / dt  # 400 Hz
        n_ech = 800  # 2.0 s -> résolution 0.5 Hz

        for decalage_rel in (0.0, -0.12, +0.12):
            f_attendue = self.specs.premier_mode_vibration_hz * (1.0 + decalage_rel)
            with self.subTest(decalage_rel=decalage_rel, f_attendue=f_attendue):
                cfg = ConfigCapteurs.depuis_specs(
                    self.specs, decalage_vibration_rel=decalage_rel
                )
                sim = SimulateurCapteurs(self.specs, config=cfg, graine=77)
                gyros_x = []
                for k in range(n_ech):
                    etat = EtatDrone(
                        timestamp_s=k * dt,
                        position_m=(0.0, 0.0, 2.0),
                        vitesse_m_s=(0.0, 0.0, 0.0),
                        attitude_rad=(0.0, 0.0, 0.0),
                        vitesses_angulaires_rad_s=(0.0, 0.0, 0.0),
                        poussees_moteurs_N=(self.f_eq,) * 4,
                        au_sol=False,
                    )
                    gyros_x.append(sim.mesurer_imu(etat).gyro_rad_s[0])

                f_pic, snr = _pic_fft_hz(gyros_x, fs_hz=fs_hz)
                self.assertAlmostEqual(f_pic, f_attendue, delta=1.0)
                self.assertGreater(snr, 20.0)

    def test_injection_deterministe_toutes_pannes_fenetres_temporelles(self):
        pannes = (
            PanneProgrammee(TypePanne.PERTE_RADIO, debut_s=0.10, fin_s=0.20),
            PanneProgrammee(TypePanne.RADIO_INVALIDE, debut_s=0.25, fin_s=0.35),
            PanneProgrammee(TypePanne.GYRO_FIGE, debut_s=0.40, fin_s=0.50),
            PanneProgrammee(TypePanne.GYRO_PIC, debut_s=0.55, fin_s=0.60, amplitude=30.0),
            PanneProgrammee(TypePanne.GYRO_INVALIDE, debut_s=0.65, fin_s=0.75),
            PanneProgrammee(TypePanne.ACCEL_INVALIDE, debut_s=0.80, fin_s=0.90),
        )
        injecteur = InjecteurPannes(pannes)
        cfg = ConfigCapteurs.depuis_specs(self.specs)
        sim = SimulateurCapteurs(self.specs, config=cfg, graine=99, injecteur=injecteur)

        dt = 0.01
        echantillons_gyro_fige: list[tuple[float, float, float]] = []
        echantillons_pic: list[float] = []

        for k in range(100):  # 0.00 s -> 0.99 s
            t = round(k * dt, 6)
            etat = EtatDrone(
                timestamp_s=t,
                position_m=(0.0, 0.0, 2.0),
                vitesse_m_s=(0.0, 0.0, 0.0),
                attitude_rad=(0.0, 0.0, 0.0),
                vitesses_angulaires_rad_s=(0.1 * math.sin(10.0 * t), 0.0, 0.0),
                poussees_moteurs_N=(self.f_eq,) * 4,
                au_sol=False,
            )
            radio_nom = TrameRadio(t, True, True, False, 0.35, 0.0, 0.0, 0.0, 100.0)
            radio = sim.filtrer_radio(radio_nom)
            imu = sim.mesurer_imu(etat)

            # 1. PERTE_RADIO [0.10, 0.20)
            if 0.10 <= t < 0.20:
                self.assertFalse(radio.lien_ok)
                self.assertEqual(radio.rssi_pct, 0.0)
            elif not (0.25 <= t < 0.35):
                self.assertTrue(radio.lien_ok)

            # 2. RADIO_INVALIDE [0.25, 0.35)
            if 0.25 <= t < 0.35:
                self.assertTrue(math.isnan(radio.gaz) or math.isnan(radio.roulis_rad))
            else:
                self.assertTrue(math.isfinite(radio.gaz))

            # 3. GYRO_FIGE [0.40, 0.50)
            if 0.40 <= t < 0.50:
                self.assertTrue(imu.valide)
                echantillons_gyro_fige.append(imu.gyro_rad_s)

            # 4. GYRO_PIC [0.55, 0.60)
            if 0.55 <= t < 0.60:
                echantillons_pic.append(max(abs(v) for v in imu.gyro_rad_s))

            # 5. GYRO_INVALIDE [0.65, 0.75)
            if 0.65 <= t < 0.75:
                self.assertFalse(imu.valide)
                self.assertTrue(all(math.isnan(v) for v in imu.gyro_rad_s))

            # 6. ACCEL_INVALIDE [0.80, 0.90)
            if 0.80 <= t < 0.90:
                self.assertFalse(imu.valide)
                self.assertTrue(all(math.isnan(v) for v in imu.accel_m_s2))

            # Retour à la normale après 0.90 s
            if t >= 0.90:
                self.assertTrue(radio.lien_ok)
                self.assertTrue(imu.valide)
                self.assertTrue(all(math.isfinite(v) for v in imu.gyro_rad_s))
                self.assertTrue(all(math.isfinite(v) for v in imu.accel_m_s2))

        self.assertGreaterEqual(len(echantillons_gyro_fige), 5)
        self.assertEqual(len(set(echantillons_gyro_fige)), 1)
        self.assertGreaterEqual(len(echantillons_pic), 3)
        self.assertTrue(all(v > 20.0 for v in echantillons_pic))


class TestScenariosSimulation(unittest.TestCase):
    def setUp(self):
        self.specs = charger_specs()

    def test_contrat_resultat_scenario(self):
        noms_champs = {f.name for f in fields(ResultatScenario)}
        requis = {
            "nom",
            "graine",
            "parametres",
            "statuts_entrees",
            "attendu",
            "observe",
            "ecart",
            "reussi",
        }
        self.assertTrue(requis.issubset(noms_champs))

    def test_simuler_boucle_fermee_generique(self):
        m_eq = poussee_equilibre_norm(self.specs)
        f_eq = m_eq * self.specs.poussee_max_moteur_N

        appels = {"n": 0}

        def controleur_hover(
            radio: TrameRadio, imu: MesureIMU, etat_vrai: EtatDrone, t_s: float
        ) -> CommandeMoteurs:
            appels["n"] += 1
            if not radio.lien_ok:
                return CommandeMoteurs(
                    timestamp_s=t_s,
                    moteurs=(0.0, 0.0, 0.0, 0.0),
                    etat_securite=EtatSecurite.FAILSAFE_COUPURE,
                    source_consigne="FAILSAFE",
                    pannes_actives=(TypePanne.PERTE_RADIO,),
                )
            return CommandeMoteurs(
                timestamp_s=t_s,
                moteurs=(m_eq, m_eq, m_eq, m_eq),
                etat_securite=EtatSecurite.ARME,
                source_consigne="RADIO",
                pannes_actives=(TypePanne.AUCUNE,),
            )

        injecteur = InjecteurPannes(
            (PanneProgrammee(TypePanne.PERTE_RADIO, debut_s=0.30, fin_s=0.40),)
        )
        journal = simuler_boucle_fermee(
            specs=self.specs,
            controleur_fn=controleur_hover,
            duree_s=0.50,
            dt_s=0.0025,
            graine=42,
            injecteur=injecteur,
            etat_initial=_etat_en_vol(altitude_m=3.0, poussee_moteur_N=f_eq),
            radio_fn=lambda t: TrameRadio(t, True, True, False, m_eq, 0.0, 0.0, 0.0, 100.0),
        )

        self.assertIsInstance(journal, JournalSimulation)
        self.assertEqual(appels["n"], 200)
        self.assertEqual(len(journal.etats), 200)
        self.assertEqual(len(journal.mesures_imu), 200)
        self.assertEqual(len(journal.commandes), 200)
        # Avant la coupure radio (0.25 s), le drone maintient son altitude initiale
        self.assertAlmostEqual(journal.etats[99].position_m[2], 3.0, places=4)
        # Pendant la coupure radio, la sécurité passe en FAILSAFE_COUPURE
        etats_failsafe = [
            c for c in journal.commandes if c.etat_securite == EtatSecurite.FAILSAFE_COUPURE
        ]
        self.assertEqual(len(etats_failsafe), 40)
        # L'altitude chute pendant la coupure moteurs
        self.assertLess(journal.etats[-1].position_m[2], 3.0)

    def test_executer_scenarios_physique_tous_reussis(self):
        resultats = executer_scenarios_physique(self.specs)
        self.assertGreaterEqual(len(resultats), 5)
        for res in resultats:
            with self.subTest(scenario=res.nom):
                self.assertIsInstance(res, ResultatScenario)
                self.assertTrue(res.reussi, msg=f"Échec {res.nom}: observe={res.observe}, ecart={res.ecart}")
                self.assertIsInstance(res.graine, int)
                self.assertTrue(res.parametres)
                self.assertTrue(res.statuts_entrees)
                # Aucune entrée non mesurée ne doit être faussement déclarée 'mesure'
                for cle, statut in res.statuts_entrees.items():
                    self.assertIn(statut, ("hypothese", "calcule", "exigence", "mesure", "a_definir"))
                    self.assertNotEqual(statut, "mesure", msg=f"{cle} ne peut pas être 'mesure' en V1")


if __name__ == "__main__":
    unittest.main()
