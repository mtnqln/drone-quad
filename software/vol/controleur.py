"""Contrôleur de vol en cascade (attitude + vitesses angulaires) et mixeur Quad-X.

Convention repère corps FLU (+X avant, +Y gauche, +Z haut) et géométrie moteurs
lues directement depuis software.contrats.MOTEURS_QUAD_X et software.specs.
"""
from __future__ import annotations

from dataclasses import dataclass
import math

from software.contrats import (
    CommandeMoteurs,
    ConsigneIA,
    EtatSecurite,
    MOTEURS_QUAD_X,
    MesureIMU,
    TelemetrieIA,
    TrameRadio,
    TypePanne,
)
from software.specs import GRAVITE_M_S2, ModeleSpecs, charger_specs
from software.vol.filtres import FiltreGyro3Axes
from software.vol.securite import ConfigSecurite, DecisionSecurite, SuperviseurSecurite


def _clamp(val: float, borne_min: float, borne_max: float) -> float:
    if val < borne_min:
        return borne_min
    if val > borne_max:
        return borne_max
    return val


def _wrap_pi(angle_rad: float) -> float:
    return (angle_rad + math.pi) % (2.0 * math.pi) - math.pi


def _imu_finie(imu: MesureIMU | None) -> bool:
    return (
        imu is not None
        and imu.valide
        and len(imu.gyro_rad_s) == 3
        and len(imu.accel_m_s2) == 3
        and all(math.isfinite(v) for v in imu.gyro_rad_s)
        and all(math.isfinite(v) for v in imu.accel_m_s2)
    )


@dataclass(frozen=True)
class GainsPID:
    """Gains de stabilisation en cascade (angle -> vitesse angulaire -> mixeur)."""

    # Boucle externe : erreur d'angle (rad) -> consigne de vitesse angulaire (rad/s)
    kp_angle_roulis: float = 4.5
    kp_angle_tangage: float = 4.5
    vitesse_max_angle_rad_s: float = 4.0

    # Boucle interne : erreur de vitesse angulaire (rad/s) -> effort normalisé mixeur
    kp_roulis: float = 0.12
    ki_roulis: float = 0.04
    kd_roulis: float = 0.003

    kp_tangage: float = 0.12
    ki_tangage: float = 0.04
    kd_tangage: float = 0.003

    kp_lacet: float = 0.25
    ki_lacet: float = 0.05
    kd_lacet: float = 0.0

    limite_integrale: float = 0.20
    seuil_gaz_integrale: float = 0.08


class EstimateurAttitude:
    """Filtre complémentaire en repère corps FLU (+X avant, +Y gauche, +Z haut)."""

    def __init__(self, alpha: float | None = None, tau_accel_s: float = 2.0) -> None:
        if alpha is not None:
            if not math.isfinite(alpha) or not (0.0 <= alpha <= 1.0):
                raise ValueError(f"alpha doit être dans [0, 1] (reçu: {alpha!r})")
            self._alpha: float | None = float(alpha)
        else:
            self._alpha = None
        if not math.isfinite(tau_accel_s) or tau_accel_s <= 0.0:
            raise ValueError(f"tau_accel_s doit être strictement positif (reçu: {tau_accel_s!r})")
        self._tau_accel_s = float(tau_accel_s)
        self._roulis = 0.0
        self._tangage = 0.0
        self._lacet = 0.0

    @property
    def attitude_rad(self) -> tuple[float, float, float]:
        return (self._roulis, self._tangage, self._lacet)

    def reinitialiser(self, attitude_rad: tuple[float, float, float] = (0.0, 0.0, 0.0)) -> None:
        self._roulis, self._tangage, self._lacet = (
            float(attitude_rad[0]),
            float(attitude_rad[1]),
            float(attitude_rad[2]),
        )

    def mettre_a_jour(
        self,
        gyro_rad_s: tuple[float, float, float],
        accel_m_s2: tuple[float, float, float],
        dt_s: float,
    ) -> tuple[float, float, float]:
        if not math.isfinite(dt_s) or dt_s <= 0.0:
            raise ValueError(f"dt_s doit être strictement positif (reçu: {dt_s!r})")

        gx, gy, gz = gyro_rad_s
        ax, ay, az = accel_m_s2

        roulis_pred = self._roulis + gx * dt_s
        tangage_pred = self._tangage + gy * dt_s
        self._lacet = _wrap_pi(self._lacet + gz * dt_s)

        norme_accel = math.sqrt(ax * ax + ay * ay + az * az)
        if 0.5 * GRAVITE_M_S2 <= norme_accel <= 1.5 * GRAVITE_M_S2:
            # En repère corps FLU : force spécifique au repos = (0, 0, +g)
            # R_x(roll)^T R_y(pitch)^T (0, 0, g)^T = (-g*sin(pitch), g*cos(pitch)*sin(roll), g*cos(pitch)*cos(roll))
            alpha_eff = (
                self._alpha
                if self._alpha is not None
                else self._tau_accel_s / (self._tau_accel_s + dt_s)
            )
            roulis_acc = math.atan2(ay, az)
            tangage_acc = math.atan2(-ax, math.hypot(ay, az))
            self._roulis = alpha_eff * roulis_pred + (1.0 - alpha_eff) * roulis_acc
            self._tangage = alpha_eff * tangage_pred + (1.0 - alpha_eff) * tangage_acc
        else:
            self._roulis = roulis_pred
            self._tangage = tangage_pred

        return self.attitude_rad


class ControleurVol:
    """Contrôleur de vol complet : sécurité, filtrage, attitude, PID cascade et mixeur Quad-X."""

    def __init__(
        self,
        specs: ModeleSpecs | None = None,
        freq_boucle_hz: float = 400.0,
        gains: GainsPID | None = None,
        config_securite: ConfigSecurite | None = None,
    ) -> None:
        self._specs = specs if specs is not None else charger_specs()
        self._freq_boucle_hz = float(freq_boucle_hz)
        self._gains = gains if gains is not None else GainsPID()
        self._superviseur = SuperviseurSecurite(
            config_securite if config_securite is not None else ConfigSecurite.depuis_specs(self._specs)
        )
        self._filtre_gyro = FiltreGyro3Axes.depuis_specs(
            self._specs,
            freq_echantillonnage_hz=self._freq_boucle_hz,
        )
        self._estimateur = EstimateurAttitude()

        self._int_roulis = 0.0
        self._int_tangage = 0.0
        self._int_lacet = 0.0
        self._gyro_prec: tuple[float, float, float] | None = None

        self._dernier_t_s = 0.0
        self._dernier_gyro_filtre: tuple[float, float, float] = (0.0, 0.0, 0.0)
        self._dernier_etat = EtatSecurite.DESARME
        self._dernieres_pannes: tuple[TypePanne, ...] = (TypePanne.AUCUNE,)
        self._derniere_decision: DecisionSecurite | None = None

    @property
    def specs(self) -> ModeleSpecs:
        return self._specs

    @property
    def gains(self) -> GainsPID:
        return self._gains

    @property
    def superviseur(self) -> SuperviseurSecurite:
        return self._superviseur

    @property
    def estimateur(self) -> EstimateurAttitude:
        return self._estimateur

    @property
    def filtre_gyro(self) -> FiltreGyro3Axes:
        return self._filtre_gyro

    @property
    def derniere_decision(self) -> DecisionSecurite | None:
        return self._derniere_decision

    def _reinitialiser_pid(self) -> None:
        self._int_roulis = 0.0
        self._int_tangage = 0.0
        self._int_lacet = 0.0
        self._gyro_prec = None

    def reinitialiser(self) -> None:
        self._superviseur.reinitialiser()
        self._filtre_gyro.reinitialiser()
        self._estimateur.reinitialiser()
        self._reinitialiser_pid()
        self._dernier_t_s = 0.0
        self._dernier_gyro_filtre = (0.0, 0.0, 0.0)
        self._dernier_etat = EtatSecurite.DESARME
        self._dernieres_pannes = (TypePanne.AUCUNE,)
        self._derniere_decision = None

    def pas(
        self,
        t_s: float,
        dt_s: float,
        radio: TrameRadio | None,
        imu: MesureIMU | None,
        consigne_ia: ConsigneIA | None = None,
    ) -> CommandeMoteurs:
        """Exécute un cycle complet de la boucle de vol et retourne les commandes DShot [0, 1]."""
        if not math.isfinite(dt_s) or dt_s <= 0.0:
            raise ValueError(f"dt_s doit être strictement positif (reçu: {dt_s!r})")

        decision = self._superviseur.evaluer(t_s, radio, imu, consigne_ia=consigne_ia)
        self._derniere_decision = decision
        self._dernier_t_s = t_s if math.isfinite(t_s) else self._dernier_t_s
        self._dernier_etat = decision.etat
        self._dernieres_pannes = decision.pannes

        if _imu_finie(imu):
            assert imu is not None
            gyro_f = self._filtre_gyro.filtrer(imu.gyro_rad_s)
            self._dernier_gyro_filtre = gyro_f
            self._estimateur.mettre_a_jour(gyro_f, imu.accel_m_s2, dt_s)
        else:
            gyro_f = self._dernier_gyro_filtre

        if not decision.autorise_moteurs:
            self._reinitialiser_pid()
            return CommandeMoteurs(
                timestamp_s=self._dernier_t_s,
                moteurs=(0.0, 0.0, 0.0, 0.0),
                etat_securite=decision.etat,
                source_consigne=decision.source_consigne,
                pannes_actives=decision.pannes,
            )

        roulis_est, tangage_est, _ = self._estimateur.attitude_rad
        gx, gy, gz = gyro_f
        g = self._gains

        # Boucle externe : angle -> vitesse angulaire cible
        p_cible = _clamp(
            g.kp_angle_roulis * (decision.roulis_rad - roulis_est),
            -g.vitesse_max_angle_rad_s,
            g.vitesse_max_angle_rad_s,
        )
        q_cible = _clamp(
            g.kp_angle_tangage * (decision.tangage_rad - tangage_est),
            -g.vitesse_max_angle_rad_s,
            g.vitesse_max_angle_rad_s,
        )
        r_cible = decision.lacet_rad_s

        # Erreurs de vitesse angulaire
        err_p = p_cible - gx
        err_q = q_cible - gy
        err_r = r_cible - gz

        # Intégrales avec anti-windup (gelées au sol à très bas gaz)
        if decision.gaz >= g.seuil_gaz_integrale:
            self._int_roulis = _clamp(self._int_roulis + err_p * dt_s, -g.limite_integrale, g.limite_integrale)
            self._int_tangage = _clamp(self._int_tangage + err_q * dt_s, -g.limite_integrale, g.limite_integrale)
            self._int_lacet = _clamp(self._int_lacet + err_r * dt_s, -g.limite_integrale, g.limite_integrale)
        else:
            self._int_roulis = 0.0
            self._int_tangage = 0.0
            self._int_lacet = 0.0

        # Dérivée sur la mesure filtrée (sans derivative kick)
        if self._gyro_prec is None:
            dp_dt = dq_dt = dr_dt = 0.0
        else:
            dp_dt = (gx - self._gyro_prec[0]) / dt_s
            dq_dt = (gy - self._gyro_prec[1]) / dt_s
            dr_dt = (gz - self._gyro_prec[2]) / dt_s
        self._gyro_prec = gyro_f

        u_roulis = g.kp_roulis * err_p + g.ki_roulis * self._int_roulis - g.kd_roulis * dp_dt
        u_tangage = g.kp_tangage * err_q + g.ki_tangage * self._int_tangage - g.kd_tangage * dq_dt
        u_lacet = g.kp_lacet * err_r + g.ki_lacet * self._int_lacet - g.kd_lacet * dr_dt

        # Mixeur Quad-X directement issu de software.contrats.MOTEURS_QUAD_X
        m1, m2, m3, m4 = (
            _clamp(
                decision.gaz
                + m.signe_roulis * u_roulis
                + m.signe_tangage * u_tangage
                + m.signe_lacet * u_lacet,
                0.0,
                1.0,
            )
            for m in MOTEURS_QUAD_X
        )

        return CommandeMoteurs(
            timestamp_s=self._dernier_t_s,
            moteurs=(m1, m2, m3, m4),
            etat_securite=decision.etat,
            source_consigne=decision.source_consigne,
            pannes_actives=decision.pannes,
        )

    def telemetrie(
        self,
        altitude_m: float = 0.0,
        vitesse_z_m_s: float = 0.0,
        tension_V: float | None = None,
    ) -> TelemetrieIA:
        """Produit une vue lecture seule de l'état de vol destinée à software/ia."""
        tension = self._specs.tension_nominale_V if tension_V is None else float(tension_V)
        defaut = next((p for p in self._dernieres_pannes if p != TypePanne.AUCUNE), TypePanne.AUCUNE)
        return TelemetrieIA(
            timestamp_s=self._dernier_t_s,
            etat_securite=self._dernier_etat,
            attitude_rad=self._estimateur.attitude_rad,
            vitesses_angulaires_rad_s=self._dernier_gyro_filtre,
            altitude_m=float(altitude_m),
            vitesse_z_m_s=float(vitesse_z_m_s),
            tension_batterie_V=tension,
            defaut_actif=defaut,
        )
