"""Tests d'intégration boucle fermée : software/vol + software/simulation + software/ia.

Valide sur le modèle physique 6-DOF (graines fixes, paramètres lus depuis partage/interfaces/) :
- Stabilisation nominale sous vibration structurale 68 Hz (mode propre châssis) ;
- Pertes radio (courte avec reprise, prolongée vers descente puis coupure) et radio invalide ;
- Défauts IMU en vol (gyro figé, pic gyro, gyro NaN, accéléromètre NaN) -> arrêt d'urgence ;
- Pilotage IA nominal (stationnaire + priorité immédiate pilote humain) ;
- Barrière de sécurité face aux 4 agents IA fautifs (figé, NaN, extrême, crash) ;
- Diagnostic spectral FFT hors-ligne (`AnalyseurVibrations`) sur journaux simulés (68 Hz et décalé).
"""
from __future__ import annotations

import math
import unittest

from software.contrats import (
    CommandeMoteurs,
    ConsigneIA,
    EtatDrone,
    EtatSecurite,
    MesureIMU,
    TrameRadio,
    TypePanne,
)
from software.ia.agents_fautifs import (
    AgentIACrash,
    AgentIAExtreme,
    AgentIAFige,
    AgentIANaN,
)
from software.ia.diagnostic_vibrations import AnalyseurVibrations
from software.ia.pilote_haut_niveau import (
    PiloteAtterrissageDouxIA,
    PiloteStationnaireIA,
    executer_ia_isolee,
)
from software.simulation.capteurs import ConfigCapteurs, InjecteurPannes, PanneProgrammee
from software.simulation.modele import poussee_equilibre_norm
from software.simulation.scenarios import simuler_boucle_fermee
from software.specs import ModeleSpecs, charger_specs
from software.vol.controleur import ControleurVol
from software.vol.securite import ConfigSecurite


def _etat_en_vol(
    specs: ModeleSpecs,
    altitude_m: float = 2.0,
    attitude_rad: tuple[float, float, float] = (0.0, 0.0, 0.0),
) -> EtatDrone:
    f_eq = poussee_equilibre_norm(specs) * min(specs.poussee_max_moteur_N, specs.poussee_max_chassis_N)
    return EtatDrone(
        timestamp_s=0.0,
        position_m=(0.0, 0.0, altitude_m),
        vitesse_m_s=(0.0, 0.0, 0.0),
        attitude_rad=attitude_rad,
        vitesses_angulaires_rad_s=(0.0, 0.0, 0.0),
        poussees_moteurs_N=(f_eq, f_eq, f_eq, f_eq),
        au_sol=False,
    )


def _radio_armement_puis_vol(
    m_eq: float,
    *,
    mode_ia: bool = False,
    t_armement_fin: float = 0.02,
    roulis_fn=None,
):
    """Sécurise la séquence d'armement gaz bas (t < t_armement_fin) puis passe au vol."""

    def radio_fn(t_s: float) -> TrameRadio:
        if t_s < t_armement_fin:
            return TrameRadio(t_s, True, True, False, 0.02, 0.0, 0.0, 0.0, 100.0)
        roulis = float(roulis_fn(t_s)) if roulis_fn is not None else 0.0
        return TrameRadio(t_s, True, True, mode_ia, m_eq, roulis, 0.0, 0.0, 100.0)

    return radio_fn


class TestIntegrationVolSimulationIA(unittest.TestCase):
    def setUp(self) -> None:
        self.specs = charger_specs()
        self.dt_s = 0.0025  # 400 Hz
        self.m_eq = poussee_equilibre_norm(self.specs)

    def _verifier_commandes_saines(self, commandes: list[CommandeMoteurs]) -> None:
        for cmd in commandes:
            for m in cmd.moteurs:
                self.assertTrue(math.isfinite(m), f"Commande moteur non finie : {cmd}")
                self.assertGreaterEqual(m, 0.0)
                self.assertLessEqual(m, 1.0)

    def test_vol_nominal_stabilise_sous_vibration_68hz(self) -> None:
        ctrl = ControleurVol(self.specs, freq_boucle_hz=1.0 / self.dt_s)
        ctrl.estimateur.reinitialiser((0.15, -0.12, 0.0))

        def step_fn(radio: TrameRadio, imu: MesureIMU, etat: EtatDrone, t_s: float) -> CommandeMoteurs:
            return ctrl.pas(t_s, self.dt_s, radio, imu)

        journal = simuler_boucle_fermee(
            self.specs,
            step_fn,
            duree_s=2.0,
            dt_s=self.dt_s,
            graine=201,
            etat_initial=_etat_en_vol(self.specs, altitude_m=2.0, attitude_rad=(0.15, -0.12, 0.0)),
            radio_fn=_radio_armement_puis_vol(self.m_eq),
        )
        self._verifier_commandes_saines(journal.commandes)
        self.assertLessEqual(journal.poussee_max_observee_N, self.specs.poussee_max_chassis_N)
        # Après stabilisation (dernière demi-seconde), roulis et tangage ramenés près de 0
        fin_att = journal.attitudes_rad[-200:]
        max_roll_fin = max(abs(a[0]) for a in fin_att)
        max_pitch_fin = max(abs(a[1]) for a in fin_att)
        self.assertLess(max_roll_fin, 0.05)
        self.assertLess(max_pitch_fin, 0.05)
        self.assertEqual(journal.commandes[-1].etat_securite, EtatSecurite.ARME)

    def test_perte_radio_prolongee_failsafe_descente_puis_coupure(self) -> None:
        cfg_sec = ConfigSecurite(duree_descente_failsafe_s=0.5, gaz_failsafe_descente=0.22)
        ctrl = ControleurVol(self.specs, freq_boucle_hz=1.0 / self.dt_s, config_securite=cfg_sec)
        injecteur = InjecteurPannes((PanneProgrammee(TypePanne.PERTE_RADIO, debut_s=0.40, fin_s=None),))

        def step_fn(radio: TrameRadio, imu: MesureIMU, etat: EtatDrone, t_s: float) -> CommandeMoteurs:
            return ctrl.pas(t_s, self.dt_s, radio, imu)

        journal = simuler_boucle_fermee(
            self.specs,
            step_fn,
            duree_s=1.20,
            dt_s=self.dt_s,
            graine=202,
            injecteur=injecteur,
            etat_initial=_etat_en_vol(self.specs, altitude_m=3.0),
            radio_fn=_radio_armement_puis_vol(self.m_eq),
        )
        self._verifier_commandes_saines(journal.commandes)
        etats_sec = [c.etat_securite for c in journal.commandes]
        self.assertIn(EtatSecurite.ARME, etats_sec)
        self.assertIn(EtatSecurite.FAILSAFE_DESCENTE, etats_sec)
        self.assertEqual(etats_sec[-1], EtatSecurite.FAILSAFE_COUPURE)
        self.assertEqual(journal.commandes[-1].moteurs, (0.0, 0.0, 0.0, 0.0))
        self.assertIn(TypePanne.PERTE_RADIO, journal.commandes[-1].pannes_actives)

    def test_perte_radio_breve_reprise_pilote(self) -> None:
        cfg_sec = ConfigSecurite(duree_descente_failsafe_s=1.0)
        ctrl = ControleurVol(self.specs, freq_boucle_hz=1.0 / self.dt_s, config_securite=cfg_sec)
        injecteur = InjecteurPannes((PanneProgrammee(TypePanne.PERTE_RADIO, debut_s=0.30, fin_s=0.60),))

        def step_fn(radio: TrameRadio, imu: MesureIMU, etat: EtatDrone, t_s: float) -> CommandeMoteurs:
            return ctrl.pas(t_s, self.dt_s, radio, imu)

        journal = simuler_boucle_fermee(
            self.specs,
            step_fn,
            duree_s=1.0,
            dt_s=self.dt_s,
            graine=203,
            injecteur=injecteur,
            etat_initial=_etat_en_vol(self.specs, altitude_m=3.0),
            radio_fn=_radio_armement_puis_vol(self.m_eq),
        )
        self._verifier_commandes_saines(journal.commandes)
        etats_sec = [c.etat_securite for c in journal.commandes]
        self.assertIn(EtatSecurite.FAILSAFE_DESCENTE, etats_sec)
        self.assertNotIn(EtatSecurite.FAILSAFE_COUPURE, etats_sec)
        self.assertEqual(etats_sec[-1], EtatSecurite.ARME)

    def test_radio_invalide_nan_declenche_failsafe_sans_nan_moteurs(self) -> None:
        cfg_sec = ConfigSecurite(duree_descente_failsafe_s=0.3)
        ctrl = ControleurVol(self.specs, freq_boucle_hz=1.0 / self.dt_s, config_securite=cfg_sec)
        injecteur = InjecteurPannes((PanneProgrammee(TypePanne.RADIO_INVALIDE, debut_s=0.25, fin_s=None),))

        def step_fn(radio: TrameRadio, imu: MesureIMU, etat: EtatDrone, t_s: float) -> CommandeMoteurs:
            return ctrl.pas(t_s, self.dt_s, radio, imu)

        journal = simuler_boucle_fermee(
            self.specs,
            step_fn,
            duree_s=0.8,
            dt_s=self.dt_s,
            graine=204,
            injecteur=injecteur,
            etat_initial=_etat_en_vol(self.specs, altitude_m=2.5),
            radio_fn=_radio_armement_puis_vol(self.m_eq),
        )
        self._verifier_commandes_saines(journal.commandes)
        self.assertEqual(journal.commandes[-1].etat_securite, EtatSecurite.FAILSAFE_COUPURE)
        self.assertEqual(journal.commandes[-1].moteurs, (0.0, 0.0, 0.0, 0.0))
        self.assertIn(TypePanne.RADIO_INVALIDE, journal.commandes[-1].pannes_actives)

    def test_defauts_imu_en_vol_arret_urgence_immediat(self) -> None:
        cas = (
            (TypePanne.GYRO_FIGE, 25.0),
            (TypePanne.GYRO_PIC, 50.0),
            (TypePanne.GYRO_INVALIDE, 0.0),
            (TypePanne.ACCEL_INVALIDE, 0.0),
        )
        for idx, (type_panne, amplitude) in enumerate(cas):
            with self.subTest(panne=type_panne.value):
                ctrl = ControleurVol(self.specs, freq_boucle_hz=1.0 / self.dt_s)
                injecteur = InjecteurPannes(
                    (PanneProgrammee(type_panne, debut_s=0.30, fin_s=0.60, amplitude=amplitude),)
                )

                def step_fn(radio: TrameRadio, imu: MesureIMU, etat: EtatDrone, t_s: float) -> CommandeMoteurs:
                    return ctrl.pas(t_s, self.dt_s, radio, imu)

                journal = simuler_boucle_fermee(
                    self.specs,
                    step_fn,
                    duree_s=0.70,
                    dt_s=self.dt_s,
                    graine=210 + idx,
                    injecteur=injecteur,
                    etat_initial=_etat_en_vol(self.specs, altitude_m=2.0),
                    radio_fn=_radio_armement_puis_vol(self.m_eq),
                )
                self._verifier_commandes_saines(journal.commandes)
                cmd_fin = journal.commandes[-1]
                self.assertEqual(cmd_fin.etat_securite, EtatSecurite.ARRET_URGENCE)
                self.assertEqual(cmd_fin.moteurs, (0.0, 0.0, 0.0, 0.0))
                self.assertTrue(
                    any(type_panne in c.pannes_actives for c in journal.commandes),
                    f"{type_panne} non rapportée dans les commandes",
                )

    def test_pilotage_ia_stationnaire_et_priorite_pilote_humain(self) -> None:
        ctrl = ControleurVol(self.specs, freq_boucle_hz=1.0 / self.dt_s)
        agent_ia = PiloteStationnaireIA(altitude_cible_m=2.0, specs=self.specs)

        # À t >= 2.0 s, le pilote humain déplace le manche de roulis -> reprise immédiate RADIO
        def roulis_pilote(t_s: float) -> float:
            return 0.15 if t_s >= 2.0 else 0.0

        def step_fn(radio: TrameRadio, imu: MesureIMU, etat: EtatDrone, t_s: float) -> CommandeMoteurs:
            tel = ctrl.telemetrie(altitude_m=etat.position_m[2], vitesse_z_m_s=etat.vitesse_m_s[2])
            consigne = executer_ia_isolee(agent_ia, tel)
            return ctrl.pas(t_s, self.dt_s, radio, imu, consigne_ia=consigne)

        journal = simuler_boucle_fermee(
            self.specs,
            step_fn,
            duree_s=2.4,
            dt_s=self.dt_s,
            graine=220,
            etat_initial=_etat_en_vol(self.specs, altitude_m=1.0),
            radio_fn=_radio_armement_puis_vol(self.m_eq, mode_ia=True, roulis_fn=roulis_pilote),
        )
        self._verifier_commandes_saines(journal.commandes)
        # Avant reprise pilote (t in [0.1, 1.9]), la source est IA_SUPERVISEE et le drone monte vers 2.0 m
        cmds_ia = [c for t, c in zip(journal.temps_s, journal.commandes) if 0.1 <= t < 1.9]
        self.assertTrue(all(c.source_consigne == "IA_SUPERVISEE" for c in cmds_ia))
        z_a_1_9s = [e.position_m[2] for t, e in zip(journal.temps_s, journal.etats) if abs(t - 1.9) < self.dt_s][0]
        self.assertGreater(z_a_1_9s, 1.45)
        self.assertLess(z_a_1_9s, 2.35)
        # Dès t >= 2.0 s, le pilote reprend instantanément la main
        cmds_pilote = [c for t, c in zip(journal.temps_s, journal.commandes) if t >= 2.0]
        self.assertTrue(all(c.source_consigne == "RADIO" for c in cmds_pilote))

    def test_pilotage_ia_atterrissage_doux_boucle_fermee(self) -> None:
        ctrl = ControleurVol(self.specs, freq_boucle_hz=1.0 / self.dt_s)
        agent_ia = PiloteAtterrissageDouxIA(vitesse_descente_cible_m_s=-0.5, specs=self.specs)

        def step_fn(radio: TrameRadio, imu: MesureIMU, etat: EtatDrone, t_s: float) -> CommandeMoteurs:
            tel = ctrl.telemetrie(altitude_m=etat.position_m[2], vitesse_z_m_s=etat.vitesse_m_s[2])
            consigne = executer_ia_isolee(agent_ia, tel)
            return ctrl.pas(t_s, self.dt_s, radio, imu, consigne_ia=consigne)

        journal = simuler_boucle_fermee(
            self.specs,
            step_fn,
            duree_s=2.0,
            dt_s=self.dt_s,
            graine=221,
            etat_initial=_etat_en_vol(self.specs, altitude_m=1.2),
            radio_fn=_radio_armement_puis_vol(self.m_eq, mode_ia=True),
        )
        self._verifier_commandes_saines(journal.commandes)
        # Le drone descend nettement de manière contrôlée sans jamais chuter violemment
        self.assertLess(journal.etats[-1].position_m[2], 0.6)
        self.assertGreater(min(e.vitesse_m_s[2] for e in journal.etats), -1.2)

    def test_barriere_securite_face_aux_4_agents_ia_fautifs(self) -> None:
        cas = (
            ("fige", AgentIAFige(timestamp_fige_s=0.10), TypePanne.IA_TIMEOUT, "RADIO"),
            ("nan", AgentIANaN(), TypePanne.IA_INVALIDE, "RADIO"),
            ("extreme", AgentIAExtreme(), TypePanne.AUCUNE, "IA_SUPERVISEE"),
            ("crash", AgentIACrash(), TypePanne.IA_TIMEOUT, "RADIO"),
        )
        for idx, (nom, agent, panne_attendue, source_attendue) in enumerate(cas):
            with self.subTest(agent_fautif=nom):
                ctrl = ControleurVol(self.specs, freq_boucle_hz=1.0 / self.dt_s)
                angles_cmd: list[tuple[float, float]] = []

                def step_fn(radio: TrameRadio, imu: MesureIMU, etat: EtatDrone, t_s: float) -> CommandeMoteurs:
                    tel = ctrl.telemetrie(altitude_m=etat.position_m[2], vitesse_z_m_s=etat.vitesse_m_s[2])
                    consigne: ConsigneIA | None = executer_ia_isolee(agent, tel)
                    cmd = ctrl.pas(t_s, self.dt_s, radio, imu, consigne_ia=consigne)
                    if ctrl.derniere_decision is not None:
                        angles_cmd.append(
                            (abs(ctrl.derniere_decision.roulis_rad), abs(ctrl.derniere_decision.tangage_rad))
                        )
                    return cmd

                journal = simuler_boucle_fermee(
                    self.specs,
                    step_fn,
                    duree_s=0.80,
                    dt_s=self.dt_s,
                    graine=230 + idx,
                    etat_initial=_etat_en_vol(self.specs, altitude_m=2.0),
                    radio_fn=_radio_armement_puis_vol(self.m_eq, mode_ia=True),
                )
                self._verifier_commandes_saines(journal.commandes)
                self.assertLessEqual(journal.poussee_max_observee_N, self.specs.poussee_max_chassis_N)
                cmd_fin = journal.commandes[-1]
                self.assertEqual(cmd_fin.etat_securite, EtatSecurite.ARME)
                self.assertEqual(cmd_fin.source_consigne, source_attendue)
                if panne_attendue != TypePanne.AUCUNE:
                    self.assertIn(panne_attendue, cmd_fin.pannes_actives)
                else:
                    # Pour AgentIAExtreme, le superviseur borne strictement angles à ±0.25 rad
                    cfg = ctrl.superviseur.config
                    self.assertLessEqual(max(a[0] for a in angles_cmd), cfg.ia_angle_max_rad + 1e-9)
                    self.assertLessEqual(max(a[1] for a in angles_cmd), cfg.ia_angle_max_rad + 1e-9)

    def test_diagnostic_spectral_fft_sur_journaux_boucle_fermee(self) -> None:
        analyseur = AnalyseurVibrations(self.specs)

        for nom, decalage_rel, statut_attendu, maj_attendue in (
            ("nominal_68hz", 0.0, "conforme_modele", False),
            ("decale_74hz", 0.09, "decalage_detecte", True),
        ):
            with self.subTest(cas=nom):
                ctrl = ControleurVol(self.specs, freq_boucle_hz=1.0 / self.dt_s)
                cfg_cap = ConfigCapteurs.depuis_specs(
                    self.specs,
                    decalage_vibration_rel=decalage_rel,
                    amplitude_vibration_gyro_rad_s=0.25,
                )

                def step_fn(radio: TrameRadio, imu: MesureIMU, etat: EtatDrone, t_s: float) -> CommandeMoteurs:
                    return ctrl.pas(t_s, self.dt_s, radio, imu)

                journal = simuler_boucle_fermee(
                    self.specs,
                    step_fn,
                    duree_s=1.5,
                    dt_s=self.dt_s,
                    graine=240,
                    etat_initial=_etat_en_vol(self.specs, altitude_m=2.0),
                    radio_fn=_radio_armement_puis_vol(self.m_eq),
                    config_capteurs=cfg_cap,
                )
                gx_log = [g[0] for g in journal.gyros_rad_s]
                diag = analyseur.analyser(gx_log, freq_echantillonnage_hz=1.0 / self.dt_s)
                self.assertEqual(diag.statut, statut_attendu)
                self.assertEqual(diag.mise_a_jour_filtre_requise, maj_attendue)
                self.assertIsNotNone(diag.frequence_pic_hz)
                assert diag.frequence_pic_hz is not None
                freq_attendue = self.specs.premier_mode_vibration_hz * (1.0 + decalage_rel)
                self.assertAlmostEqual(diag.frequence_pic_hz, freq_attendue, delta=1.0)


if __name__ == "__main__":
    unittest.main()
