"""Suite de tests TDD pour software/vol/ (filtres, sécurité, contrôleur, Betaflight V1)."""
import math
import unittest

from software.contrats import (
    ConsigneIA,
    EtatSecurite,
    MOTEURS_QUAD_X,
    MesureIMU,
    TelemetrieIA,
    TrameRadio,
    TypePanne,
)
from software.specs import GRAVITE_M_S2, charger_specs
from software.vol.betaflight_v1 import (
    generer_config_betaflight_v1,
    valider_config_betaflight_v1,
)
from software.vol.controleur import ControleurVol, EstimateurAttitude, GainsPID
from software.vol.filtres import (
    FiltreCoupeBande,
    FiltreCoupeBandeDynamique,
    FiltreGyro3Axes,
    FiltrePasseBas,
)
from software.vol.securite import ConfigSecurite, DecisionSecurite, SuperviseurSecurite


def _radio_nominale(
    t_s: float = 0.0,
    lien_ok: bool = True,
    armement: bool = False,
    mode_ia: bool = False,
    gaz: float = 0.0,
    roulis_rad: float = 0.0,
    tangage_rad: float = 0.0,
    lacet_rad_s: float = 0.0,
    rssi_pct: float = 100.0,
) -> TrameRadio:
    return TrameRadio(
        timestamp_s=t_s,
        lien_ok=lien_ok,
        armement=armement,
        mode_ia=mode_ia,
        gaz=gaz,
        roulis_rad=roulis_rad,
        tangage_rad=tangage_rad,
        lacet_rad_s=lacet_rad_s,
        rssi_pct=rssi_pct,
    )


def _imu_nominale(
    t_s: float = 0.0,
    gyro: tuple[float, float, float] = (0.0, 0.0, 0.0),
    accel: tuple[float, float, float] = (0.0, 0.0, GRAVITE_M_S2),
    valide: bool = True,
) -> MesureIMU:
    return MesureIMU(
        timestamp_s=t_s,
        gyro_rad_s=gyro,
        accel_m_s2=accel,
        valide=valide,
    )


def _amplitude_regime_etabli(filtre, freq_signal_hz: float, fs_hz: float, duree_s: float = 2.0) -> float:
    n = int(duree_s * fs_hz)
    debut_mesure = n // 2
    max_sortie = 0.0
    for k in range(n):
        t = k / fs_hz
        x = math.sin(2.0 * math.pi * freq_signal_hz * t)
        y = filtre.filtrer(x)
        if k >= debut_mesure:
            max_sortie = max(max_sortie, abs(y))
    return max_sortie


class TestFiltres(unittest.TestCase):
    def setUp(self):
        self.specs = charger_specs()
        self.fs_hz = 400.0

    def test_coupe_bande_attenue_frequence_chassis_et_preserve_basse_frequence(self):
        f_notch = self.specs.filtre_coupe_bande_hz  # 68 Hz depuis software.yaml/chassis.yaml
        notch_68 = FiltreCoupeBande(f_notch, self.fs_hz, facteur_q=2.0)
        amp_68 = _amplitude_regime_etabli(notch_68, f_notch, self.fs_hz)
        self.assertGreater(amp_68, 0.0)
        attenuation_db = -20.0 * math.log10(amp_68)
        self.assertGreater(attenuation_db, 15.0)

        notch_2 = FiltreCoupeBande(f_notch, self.fs_hz, facteur_q=2.0)
        amp_2 = _amplitude_regime_etabli(notch_2, 2.0, self.fs_hz)
        self.assertGreater(amp_2, 0.90)

    def test_coupe_bande_rejette_frequences_invalides(self):
        for f_invalide in (0.0, -10.0, self.fs_hz / 2.0, self.fs_hz, float("nan"), float("inf")):
            with self.assertRaises(ValueError):
                FiltreCoupeBande(f_invalide, self.fs_hz)
        with self.assertRaises(ValueError):
            FiltreCoupeBande(self.specs.filtre_coupe_bande_hz, 0.0)
        with self.assertRaises(ValueError):
            FiltreCoupeBande(self.specs.filtre_coupe_bande_hz, self.fs_hz, facteur_q=0.0)

    def test_passe_bas_et_gyro_3_axes_filtrage_et_reinitialisation(self):
        lpf = FiltrePasseBas(freq_coupure_hz=20.0, freq_echantillonnage_hz=self.fs_hz)
        amp_bf = _amplitude_regime_etabli(lpf, 1.0, self.fs_hz)
        lpf.reinitialiser()
        amp_hf = _amplitude_regime_etabli(lpf, 120.0, self.fs_hz)
        self.assertGreater(amp_bf, 0.90)
        self.assertLess(amp_hf, 0.30)

        with self.assertRaises(ValueError):
            FiltrePasseBas(0.0, self.fs_hz)
        with self.assertRaises(ValueError):
            FiltrePasseBas(self.fs_hz / 2.0, self.fs_hz)

        filtre_3 = FiltreGyro3Axes.depuis_specs(self.specs, freq_echantillonnage_hz=self.fs_hz)
        sorties_1 = [filtre_3.filtrer((0.5, -0.3, 0.2)) for _ in range(10)]
        filtre_3.reinitialiser()
        sorties_2 = [filtre_3.filtrer((0.5, -0.3, 0.2)) for _ in range(10)]
        for a, b in zip(sorties_1, sorties_2):
            for ca, cb in zip(a, b):
                self.assertAlmostEqual(ca, cb, places=12)

        # Le coupe-bande 3 axes atténue bien la vibration châssis sur chaque axe
        filtre_3.reinitialiser()
        n = int(2.0 * self.fs_hz)
        max_axes = [0.0, 0.0, 0.0]
        f_notch = self.specs.filtre_coupe_bande_hz
        for k in range(n):
            t = k / self.fs_hz
            s = math.sin(2.0 * math.pi * f_notch * t)
            out = filtre_3.filtrer((s, -s, 0.5 * s))
            if k >= n // 2:
                for i in range(3):
                    max_axes[i] = max(max_axes[i], abs(out[i]))
        self.assertLess(max_axes[0], 0.15)
        self.assertLess(max_axes[1], 0.15)
        self.assertLess(max_axes[2], 0.10)

    def test_coupe_bande_dynamique_suit_regime_moteur_63_a_80_hz(self):
        # Répond à la demande 0003 : suivi du régime moteur sur 63-80 Hz (mode châssis 70 Hz ±10 %)
        filtre = FiltreCoupeBandeDynamique(
            freq_initiale_hz=self.specs.filtre_coupe_bande_hz,
            freq_echantillonnage_hz=self.fs_hz,
            freq_min_hz=55.0,
            freq_max_hz=120.0,
            facteur_q=3.0,
        )
        for freq_regime in (63.0, 70.0, 80.0):
            with self.subTest(freq_regime_hz=freq_regime):
                filtre.reinitialiser()
                filtre.regler_frequence(freq_regime)
                amp = _amplitude_regime_etabli(filtre, freq_regime, self.fs_hz)
                self.assertGreater(amp, 0.0)
                self.assertGreater(-20.0 * math.log10(amp), 15.0)

        # Bornage propre hors plage et rejet NaN/Inf
        filtre.regler_frequence(30.0)
        self.assertAlmostEqual(filtre.freq_centrale_hz, 55.0, places=6)
        filtre.regler_frequence(180.0)
        self.assertAlmostEqual(filtre.freq_centrale_hz, 120.0, places=6)
        with self.assertRaises(ValueError):
            filtre.regler_frequence(float("nan"))
        with self.assertRaises(ValueError):
            FiltreCoupeBandeDynamique(float("nan"), self.fs_hz)


class TestSuperviseurSecurite(unittest.TestCase):
    def setUp(self):
        self.config = ConfigSecurite()
        self.sup = SuperviseurSecurite(self.config)

    def _armer_nominal(self, t_s: float = 0.0) -> DecisionSecurite:
        dec = self.sup.evaluer(
            t_s,
            _radio_nominale(t_s=t_s, armement=True, gaz=0.0),
            _imu_nominale(t_s=t_s, gyro=(0.01, -0.01, 0.0)),
        )
        self.assertEqual(dec.etat, EtatSecurite.ARME)
        self.assertTrue(dec.autorise_moteurs)
        return dec

    def test_interdiction_armement_gaz_haut_radio_ou_imu_invalide(self):
        # Gaz > 0.05
        dec = self.sup.evaluer(
            0.0,
            _radio_nominale(t_s=0.0, armement=True, gaz=0.10),
            _imu_nominale(t_s=0.0),
        )
        self.assertEqual(dec.etat, EtatSecurite.DESARME)
        self.assertFalse(dec.autorise_moteurs)

        # Radio perdue
        dec = self.sup.evaluer(
            0.1,
            _radio_nominale(t_s=0.1, lien_ok=False, armement=True, gaz=0.0),
            _imu_nominale(t_s=0.1),
        )
        self.assertEqual(dec.etat, EtatSecurite.DESARME)
        self.assertFalse(dec.autorise_moteurs)
        self.assertIn(TypePanne.PERTE_RADIO, dec.pannes)

        # Radio NaN
        dec = self.sup.evaluer(
            0.2,
            _radio_nominale(t_s=0.2, armement=True, gaz=float("nan")),
            _imu_nominale(t_s=0.2),
        )
        self.assertEqual(dec.etat, EtatSecurite.DESARME)
        self.assertFalse(dec.autorise_moteurs)
        self.assertIn(TypePanne.RADIO_INVALIDE, dec.pannes)

        # IMU invalide / NaN
        dec = self.sup.evaluer(
            0.3,
            _radio_nominale(t_s=0.3, armement=True, gaz=0.0),
            _imu_nominale(t_s=0.3, valide=False),
        )
        self.assertEqual(dec.etat, EtatSecurite.DESARME)
        self.assertFalse(dec.autorise_moteurs)

        dec = self.sup.evaluer(
            0.4,
            _radio_nominale(t_s=0.4, armement=True, gaz=0.0),
            _imu_nominale(t_s=0.4, gyro=(float("nan"), 0.0, 0.0)),
        )
        self.assertEqual(dec.etat, EtatSecurite.DESARME)
        self.assertFalse(dec.autorise_moteurs)
        self.assertIn(TypePanne.GYRO_INVALIDE, dec.pannes)

    def test_passage_desarme_vers_arme_nominal(self):
        dec0 = self.sup.evaluer(
            0.0,
            _radio_nominale(t_s=0.0, armement=False, gaz=0.0),
            _imu_nominale(t_s=0.0),
        )
        self.assertEqual(dec0.etat, EtatSecurite.DESARME)
        self.assertFalse(dec0.autorise_moteurs)
        self.assertEqual(dec0.source_consigne, "DESARME")

        dec1 = self._armer_nominal(t_s=0.02)
        self.assertEqual(dec1.source_consigne, "RADIO")
        self.assertEqual(dec1.pannes, (TypePanne.AUCUNE,))

    def test_perte_radio_lien_et_timeout_vers_failsafe_descente_puis_coupure(self):
        self._armer_nominal(t_s=0.0)
        # Perte de lien explicite à t=0.1 s
        dec_fs = self.sup.evaluer(
            0.1,
            _radio_nominale(t_s=0.1, lien_ok=False, armement=True, gaz=0.6, roulis_rad=0.2, tangage_rad=-0.1, lacet_rad_s=0.5),
            _imu_nominale(t_s=0.1, gyro=(0.02, 0.01, 0.0)),
        )
        self.assertEqual(dec_fs.etat, EtatSecurite.FAILSAFE_DESCENTE)
        self.assertTrue(dec_fs.autorise_moteurs)
        self.assertEqual(dec_fs.source_consigne, "FAILSAFE")
        self.assertIn(TypePanne.PERTE_RADIO, dec_fs.pannes)
        self.assertEqual(dec_fs.roulis_rad, 0.0)
        self.assertEqual(dec_fs.tangage_rad, 0.0)
        self.assertEqual(dec_fs.lacet_rad_s, 0.0)
        self.assertGreater(dec_fs.gaz, 0.0)
        self.assertLess(dec_fs.gaz, 0.5)

        # Après duree_descente_failsafe_s -> FAILSAFE_COUPURE
        t_fin = 0.1 + self.config.duree_descente_failsafe_s + 0.01
        dec_cut = self.sup.evaluer(
            t_fin,
            _radio_nominale(t_s=t_fin, lien_ok=False, armement=True, gaz=0.6),
            _imu_nominale(t_s=t_fin, gyro=(0.03, 0.0, 0.0)),
        )
        self.assertEqual(dec_cut.etat, EtatSecurite.FAILSAFE_COUPURE)
        self.assertFalse(dec_cut.autorise_moteurs)
        self.assertEqual(dec_cut.gaz, 0.0)

        # Test timeout radio (> 0.5 s sans nouvelle trame fraîche)
        sup2 = SuperviseurSecurite(self.config)
        sup2.evaluer(0.0, _radio_nominale(t_s=0.0, armement=True, gaz=0.0), _imu_nominale(t_s=0.0, gyro=(0.01, 0.0, 0.0)))
        trame_vieille = _radio_nominale(t_s=0.0, lien_ok=True, armement=True, gaz=0.4)
        dec_to = sup2.evaluer(
            self.config.timeout_radio_s + 0.05,
            trame_vieille,
            _imu_nominale(t_s=self.config.timeout_radio_s + 0.05, gyro=(0.02, 0.0, 0.0)),
        )
        self.assertEqual(dec_to.etat, EtatSecurite.FAILSAFE_DESCENTE)
        self.assertIn(TypePanne.PERTE_RADIO, dec_to.pannes)

    def test_radio_invalide_nan_inf_ou_gaz_hors_bornes(self):
        cas_invalides = [
            _radio_nominale(t_s=0.1, armement=True, gaz=float("nan")),
            _radio_nominale(t_s=0.1, armement=True, roulis_rad=float("inf")),
            _radio_nominale(t_s=0.1, armement=True, gaz=-0.1),
            _radio_nominale(t_s=0.1, armement=True, gaz=1.2),
        ]
        for trame in cas_invalides:
            sup = SuperviseurSecurite(self.config)
            sup.evaluer(0.0, _radio_nominale(t_s=0.0, armement=True, gaz=0.0), _imu_nominale(t_s=0.0, gyro=(0.01, 0.0, 0.0)))
            dec = sup.evaluer(0.1, trame, _imu_nominale(t_s=0.1, gyro=(0.02, 0.0, 0.0)))
            self.assertIn(dec.etat, (EtatSecurite.FAILSAFE_DESCENTE, EtatSecurite.FAILSAFE_COUPURE))
            self.assertIn(TypePanne.RADIO_INVALIDE, dec.pannes)

    def test_defauts_imu_arret_urgence_immediat(self):
        # 1) imu.valide = False
        sup = SuperviseurSecurite(self.config)
        sup.evaluer(0.0, _radio_nominale(t_s=0.0, armement=True, gaz=0.0), _imu_nominale(t_s=0.0))
        dec = sup.evaluer(0.02, _radio_nominale(t_s=0.02, armement=True, gaz=0.4), _imu_nominale(t_s=0.02, valide=False))
        self.assertEqual(dec.etat, EtatSecurite.ARRET_URGENCE)
        self.assertFalse(dec.autorise_moteurs)
        self.assertEqual(dec.gaz, 0.0)

        # 2) NaN / Inf dans gyro ou accel
        for imu_bad in (
            _imu_nominale(t_s=0.02, gyro=(float("nan"), 0.0, 0.0)),
            _imu_nominale(t_s=0.02, accel=(0.0, float("inf"), GRAVITE_M_S2)),
        ):
            sup = SuperviseurSecurite(self.config)
            sup.evaluer(0.0, _radio_nominale(t_s=0.0, armement=True, gaz=0.0), _imu_nominale(t_s=0.0))
            dec = sup.evaluer(0.02, _radio_nominale(t_s=0.02, armement=True, gaz=0.4), imu_bad)
            self.assertEqual(dec.etat, EtatSecurite.ARRET_URGENCE)
            self.assertFalse(dec.autorise_moteurs)

        # 3) Gyro figé (N échantillons identiques en vol armé)
        sup = SuperviseurSecurite(self.config)
        sup.evaluer(0.0, _radio_nominale(t_s=0.0, armement=True, gaz=0.0), _imu_nominale(t_s=0.0, gyro=(0.123, -0.04, 0.02)))
        dec = None
        for i in range(1, self.config.nb_echantillons_gyro_fige + 2):
            t = i * 0.01
            dec = sup.evaluer(
                t,
                _radio_nominale(t_s=t, armement=True, gaz=0.4),
                _imu_nominale(t_s=t, gyro=(0.123, -0.04, 0.02)),
            )
            if dec.etat == EtatSecurite.ARRET_URGENCE:
                break
        self.assertIsNotNone(dec)
        self.assertEqual(dec.etat, EtatSecurite.ARRET_URGENCE)
        self.assertFalse(dec.autorise_moteurs)
        self.assertIn(TypePanne.GYRO_FIGE, dec.pannes)

        # 4) Pic gyro (> seuil)
        sup = SuperviseurSecurite(self.config)
        sup.evaluer(0.0, _radio_nominale(t_s=0.0, armement=True, gaz=0.0), _imu_nominale(t_s=0.0))
        dec = sup.evaluer(
            0.02,
            _radio_nominale(t_s=0.02, armement=True, gaz=0.4),
            _imu_nominale(t_s=0.02, gyro=(self.config.seuil_pic_gyro_rad_s + 5.0, 0.0, 0.0)),
        )
        self.assertEqual(dec.etat, EtatSecurite.ARRET_URGENCE)
        self.assertFalse(dec.autorise_moteurs)
        self.assertIn(TypePanne.GYRO_PIC, dec.pannes)

    def test_supervision_ia_bornage_priorite_pilote_et_repli_sur(self):
        self._armer_nominal(t_s=0.0)
        # Consigne IA excessive mais active, fraîche et finie -> bornée strictement
        ia_excessive = ConsigneIA(
            timestamp_s=0.05,
            sequence=1,
            actif=True,
            roulis_rad=0.90,
            tangage_rad=-0.80,
            lacet_rad_s=3.5,
            poussee_norm=0.98,
        )
        dec = self.sup.evaluer(
            0.10,
            _radio_nominale(t_s=0.10, armement=True, mode_ia=True, gaz=0.35),
            _imu_nominale(t_s=0.10, gyro=(0.01, 0.02, 0.0)),
            consigne_ia=ia_excessive,
        )
        self.assertEqual(dec.etat, EtatSecurite.ARME)
        self.assertEqual(dec.source_consigne, "IA_SUPERVISEE")
        self.assertAlmostEqual(dec.roulis_rad, 0.25, places=6)
        self.assertAlmostEqual(dec.tangage_rad, -0.25, places=6)
        self.assertAlmostEqual(dec.lacet_rad_s, 1.0, places=6)
        self.assertAlmostEqual(dec.gaz, 0.75, places=6)

        # Borne basse gaz IA -> 0.15
        ia_basse = ConsigneIA(
            timestamp_s=0.12,
            sequence=2,
            actif=True,
            roulis_rad=0.0,
            tangage_rad=0.0,
            lacet_rad_s=-2.5,
            poussee_norm=0.01,
        )
        dec_low = self.sup.evaluer(
            0.15,
            _radio_nominale(t_s=0.15, armement=True, mode_ia=True, gaz=0.35),
            _imu_nominale(t_s=0.15, gyro=(0.02, 0.01, 0.0)),
            consigne_ia=ia_basse,
        )
        self.assertEqual(dec_low.source_consigne, "IA_SUPERVISEE")
        self.assertAlmostEqual(dec_low.gaz, 0.15, places=6)
        self.assertAlmostEqual(dec_low.lacet_rad_s, -1.0, places=6)

        # Priorité immédiate pilote : manches hors zone morte
        dec_override = self.sup.evaluer(
            0.20,
            _radio_nominale(t_s=0.20, armement=True, mode_ia=True, gaz=0.40, roulis_rad=0.15),
            _imu_nominale(t_s=0.20, gyro=(0.03, 0.01, 0.0)),
            consigne_ia=ConsigneIA(0.19, 3, True, -0.1, 0.0, 0.0, 0.5),
        )
        self.assertEqual(dec_override.source_consigne, "RADIO")
        self.assertAlmostEqual(dec_override.roulis_rad, 0.15, places=6)

        # Priorité immédiate pilote : mode_ia = False
        dec_off = self.sup.evaluer(
            0.25,
            _radio_nominale(t_s=0.25, armement=True, mode_ia=False, gaz=0.42),
            _imu_nominale(t_s=0.25, gyro=(0.04, 0.01, 0.0)),
            consigne_ia=ConsigneIA(0.24, 4, True, 0.1, 0.1, 0.2, 0.6),
        )
        self.assertEqual(dec_off.source_consigne, "RADIO")
        self.assertAlmostEqual(dec_off.gaz, 0.42, places=6)

        # Timeout IA (age > 0.2 s) -> repli sûr sans couper si radio OK + TypePanne.IA_TIMEOUT
        dec_to = self.sup.evaluer(
            0.50,
            _radio_nominale(t_s=0.50, armement=True, mode_ia=True, gaz=0.38),
            _imu_nominale(t_s=0.50, gyro=(0.05, 0.01, 0.0)),
            consigne_ia=ConsigneIA(0.20, 5, True, 0.05, 0.0, 0.0, 0.5),
        )
        self.assertEqual(dec_to.etat, EtatSecurite.ARME)
        self.assertTrue(dec_to.autorise_moteurs)
        self.assertEqual(dec_to.source_consigne, "RADIO")
        self.assertIn(TypePanne.IA_TIMEOUT, dec_to.pannes)

        # Valeurs IA NaN/Inf -> repli sûr + TypePanne.IA_INVALIDE
        dec_nan = self.sup.evaluer(
            0.55,
            _radio_nominale(t_s=0.55, armement=True, mode_ia=True, gaz=0.38),
            _imu_nominale(t_s=0.55, gyro=(0.06, 0.01, 0.0)),
            consigne_ia=ConsigneIA(0.54, 6, True, float("nan"), 0.0, 0.0, 0.5),
        )
        self.assertEqual(dec_nan.etat, EtatSecurite.ARME)
        self.assertTrue(dec_nan.autorise_moteurs)
        self.assertEqual(dec_nan.source_consigne, "RADIO")
        self.assertIn(TypePanne.IA_INVALIDE, dec_nan.pannes)

        # Consigne IA inactive -> repli normal sur la radio sans panne
        dec_inactif = self.sup.evaluer(
            0.60,
            _radio_nominale(t_s=0.60, armement=True, mode_ia=True, gaz=0.38),
            _imu_nominale(t_s=0.60, gyro=(0.07, 0.01, 0.0)),
            consigne_ia=ConsigneIA(0.59, 7, False, 0.1, 0.0, 0.0, 0.5),
        )
        self.assertEqual(dec_inactif.source_consigne, "RADIO")
        self.assertEqual(dec_inactif.pannes, (TypePanne.AUCUNE,))

    def test_verrouillage_arret_urgence_et_reprise_failsafe_descente(self):
        # Arrêt d'urgence verrouillé tant que le pilote n'a pas désarmé
        self._armer_nominal(t_s=0.0)
        dec_u = self.sup.evaluer(
            0.05,
            _radio_nominale(t_s=0.05, armement=True, gaz=0.4),
            _imu_nominale(t_s=0.05, valide=False),
        )
        self.assertEqual(dec_u.etat, EtatSecurite.ARRET_URGENCE)
        # Même si l'IMU redevient bonne, impossible de repartir tant que armement=True
        dec_still = self.sup.evaluer(
            0.10,
            _radio_nominale(t_s=0.10, armement=True, gaz=0.4),
            _imu_nominale(t_s=0.10, gyro=(0.01, 0.0, 0.0)),
        )
        self.assertEqual(dec_still.etat, EtatSecurite.ARRET_URGENCE)
        self.assertFalse(dec_still.autorise_moteurs)
        # Désarmement explicite sur capteur sain -> retour DESARME
        dec_ok = self.sup.evaluer(
            0.15,
            _radio_nominale(t_s=0.15, armement=False, gaz=0.0),
            _imu_nominale(t_s=0.15, gyro=(0.02, 0.0, 0.0)),
        )
        self.assertEqual(dec_ok.etat, EtatSecurite.DESARME)

        # Reprise pilote pendant FAILSAFE_DESCENTE avant expiration
        self._armer_nominal(t_s=1.0)
        dec_fs = self.sup.evaluer(
            1.1,
            _radio_nominale(t_s=1.1, lien_ok=False, armement=True, gaz=0.5),
            _imu_nominale(t_s=1.1, gyro=(0.03, 0.0, 0.0)),
        )
        self.assertEqual(dec_fs.etat, EtatSecurite.FAILSAFE_DESCENTE)
        dec_rec = self.sup.evaluer(
            1.5,
            _radio_nominale(t_s=1.5, lien_ok=True, armement=True, gaz=0.45),
            _imu_nominale(t_s=1.5, gyro=(0.04, 0.0, 0.0)),
        )
        self.assertEqual(dec_rec.etat, EtatSecurite.ARME)
        self.assertEqual(dec_rec.source_consigne, "RADIO")


class TestControleurVol(unittest.TestCase):
    def setUp(self):
        self.specs = charger_specs()
        self.dt = 1.0 / 400.0
        self.ctrl = ControleurVol(specs=self.specs, freq_boucle_hz=400.0)

    def _armer_controleur(self):
        cmd = self.ctrl.pas(
            t_s=0.0,
            dt_s=self.dt,
            radio=_radio_nominale(t_s=0.0, armement=True, gaz=0.0),
            imu=_imu_nominale(t_s=0.0),
        )
        self.assertEqual(cmd.etat_securite, EtatSecurite.ARME)

    def test_desarme_moteurs_a_zero(self):
        cmd = self.ctrl.pas(
            t_s=0.0,
            dt_s=self.dt,
            radio=_radio_nominale(t_s=0.0, armement=False, gaz=0.5, roulis_rad=0.2),
            imu=_imu_nominale(t_s=0.0),
        )
        self.assertEqual(cmd.etat_securite, EtatSecurite.DESARME)
        self.assertEqual(cmd.moteurs, (0.0, 0.0, 0.0, 0.0))

    def test_mixeur_quad_x_coherence_signes_roulis_tangage_lacet(self):
        # Vérification des signes directement sur MOTEURS_QUAD_X
        self.assertEqual([m.numero_bf for m in MOTEURS_QUAD_X], [1, 2, 3, 4])

        # 1) Erreur positive de roulis -> M3, M4 augmentent ; M1, M2 réduisent
        ctrl_r = ControleurVol(specs=self.specs, freq_boucle_hz=400.0)
        ctrl_r.pas(0.0, self.dt, _radio_nominale(t_s=0.0, armement=True, gaz=0.0), _imu_nominale(t_s=0.0))
        cmd_r = ctrl_r.pas(
            self.dt,
            self.dt,
            _radio_nominale(t_s=self.dt, armement=True, gaz=0.5, roulis_rad=0.2),
            _imu_nominale(t_s=self.dt, gyro=(0.0, 0.0, 0.0)),
        )
        m1, m2, m3, m4 = cmd_r.moteurs
        self.assertGreater(m3, 0.5)
        self.assertGreater(m4, 0.5)
        self.assertLess(m1, 0.5)
        self.assertLess(m2, 0.5)

        # 2) Erreur positive de tangage -> M1, M3 augmentent ; M2, M4 réduisent
        ctrl_p = ControleurVol(specs=self.specs, freq_boucle_hz=400.0)
        ctrl_p.pas(0.0, self.dt, _radio_nominale(t_s=0.0, armement=True, gaz=0.0), _imu_nominale(t_s=0.0))
        cmd_p = ctrl_p.pas(
            self.dt,
            self.dt,
            _radio_nominale(t_s=self.dt, armement=True, gaz=0.5, tangage_rad=0.2),
            _imu_nominale(t_s=self.dt, gyro=(0.0, 0.0, 0.0)),
        )
        m1, m2, m3, m4 = cmd_p.moteurs
        self.assertGreater(m1, 0.5)
        self.assertGreater(m3, 0.5)
        self.assertLess(m2, 0.5)
        self.assertLess(m4, 0.5)

        # 3) Erreur positive de lacet -> M1, M4 augmentent ; M2, M3 réduisent
        ctrl_y = ControleurVol(specs=self.specs, freq_boucle_hz=400.0)
        ctrl_y.pas(0.0, self.dt, _radio_nominale(t_s=0.0, armement=True, gaz=0.0), _imu_nominale(t_s=0.0))
        cmd_y = ctrl_y.pas(
            self.dt,
            self.dt,
            _radio_nominale(t_s=self.dt, armement=True, gaz=0.5, lacet_rad_s=1.0),
            _imu_nominale(t_s=self.dt, gyro=(0.0, 0.0, 0.0)),
        )
        m1, m2, m3, m4 = cmd_y.moteurs
        self.assertGreater(m1, 0.5)
        self.assertGreater(m4, 0.5)
        self.assertLess(m2, 0.5)
        self.assertLess(m3, 0.5)

    def test_bornage_dshot_cas_limites(self):
        self._armer_controleur()
        for gaz, r, p, y in (
            (1.0, 0.5, 0.5, 3.0),
            (0.0, -0.5, -0.5, -3.0),
            (0.95, 0.6, -0.6, 4.0),
        ):
            t = 0.01
            cmd = self.ctrl.pas(
                t,
                self.dt,
                _radio_nominale(t_s=t, armement=True, gaz=gaz, roulis_rad=r, tangage_rad=p, lacet_rad_s=y),
                _imu_nominale(t_s=t, gyro=(0.01, -0.02, 0.03)),
            )
            for m in cmd.moteurs:
                self.assertGreaterEqual(m, 0.0)
                self.assertLessEqual(m, 1.0)
                self.assertTrue(math.isfinite(m))

    def test_estimateur_attitude_convention_flu(self):
        est = EstimateurAttitude(alpha=0.5)
        # Inclinaison roulis positif (+0.3 rad) : accel = (0, g*sin(0.3), g*cos(0.3))
        phi = 0.3
        for _ in range(50):
            est.mettre_a_jour((0.0, 0.0, 0.0), (0.0, GRAVITE_M_S2 * math.sin(phi), GRAVITE_M_S2 * math.cos(phi)), 0.01)
        self.assertAlmostEqual(est.attitude_rad[0], phi, places=2)

        est.reinitialiser()
        # Inclinaison tangage positif (+0.25 rad) : accel = (-g*sin(0.25), 0, g*cos(0.25))
        theta = 0.25
        for _ in range(50):
            est.mettre_a_jour((0.0, 0.0, 0.0), (-GRAVITE_M_S2 * math.sin(theta), 0.0, GRAVITE_M_S2 * math.cos(theta)), 0.01)
        self.assertAlmostEqual(est.attitude_rad[1], theta, places=2)

    def test_telemetrie_ia_et_tension_par_defaut_depuis_specs(self):
        self._armer_controleur()
        tel = self.ctrl.telemetrie(altitude_m=1.5, vitesse_z_m_s=0.2, tension_V=None)
        self.assertIsInstance(tel, TelemetrieIA)
        self.assertEqual(tel.etat_securite, EtatSecurite.ARME)
        self.assertAlmostEqual(tel.altitude_m, 1.5, places=6)
        self.assertAlmostEqual(tel.vitesse_z_m_s, 0.2, places=6)
        self.assertAlmostEqual(tel.tension_batterie_V, self.specs.tension_nominale_V, places=6)

        tel_v = self.ctrl.telemetrie(altitude_m=0.0, vitesse_z_m_s=0.0, tension_V=11.8)
        self.assertAlmostEqual(tel_v.tension_batterie_V, 11.8, places=6)

    def test_controleur_coupe_moteurs_sur_defaut_imu_et_rapporte_telemetrie(self):
        self._armer_controleur()
        cmd = self.ctrl.pas(
            t_s=0.01,
            dt_s=self.dt,
            radio=_radio_nominale(t_s=0.01, armement=True, gaz=0.5),
            imu=_imu_nominale(t_s=0.01, gyro=(float("nan"), 0.0, 0.0)),
        )
        self.assertEqual(cmd.etat_securite, EtatSecurite.ARRET_URGENCE)
        self.assertEqual(cmd.moteurs, (0.0, 0.0, 0.0, 0.0))
        tel = self.ctrl.telemetrie()
        self.assertEqual(tel.etat_securite, EtatSecurite.ARRET_URGENCE)
        self.assertEqual(tel.defaut_actif, TypePanne.GYRO_INVALIDE)


class TestBetaflightV1(unittest.TestCase):
    def setUp(self):
        self.specs = charger_specs()

    def test_generation_et_validation_config_nominale(self):
        texte = generer_config_betaflight_v1(self.specs)
        self.assertIn("SPEEDYBEEF405V5", texte)
        self.assertIn("DSHOT", texte)
        self.assertIn("IBUS", texte)
        self.assertIn(str(int(round(self.specs.filtre_coupe_bande_hz))), texte)
        self.assertIn("dyn_notch_min_hz", texte)
        self.assertIn("failsafe", texte.lower())
        self.assertIn("SANS HÉLICES", texte.upper())
        self.assertIn("HUMAIN", texte.upper())

        erreurs = valider_config_betaflight_v1(texte, self.specs)
        self.assertEqual(erreurs, [])

    def test_validation_detecte_elements_manquants(self):
        texte = generer_config_betaflight_v1(self.specs)

        sans_protocole = "\n".join(l for l in texte.splitlines() if "motor_pwm_protocol" not in l)
        self.assertTrue(len(valider_config_betaflight_v1(sans_protocole, self.specs)) > 0)

        sans_notch = "\n".join(l for l in texte.splitlines() if "gyro_notch1_hz" not in l)
        self.assertTrue(len(valider_config_betaflight_v1(sans_notch, self.specs)) > 0)

        sans_failsafe = "\n".join(l for l in texte.splitlines() if "failsafe" not in l.lower())
        self.assertTrue(len(valider_config_betaflight_v1(sans_failsafe, self.specs)) > 0)

        sans_ibus = "\n".join(l for l in texte.splitlines() if "IBUS" not in l)
        self.assertTrue(len(valider_config_betaflight_v1(sans_ibus, self.specs)) > 0)

        sans_dyn_notch = "\n".join(l for l in texte.splitlines() if "dyn_notch_min_hz" not in l)
        self.assertTrue(len(valider_config_betaflight_v1(sans_dyn_notch, self.specs)) > 0)


if __name__ == "__main__":
    unittest.main()
