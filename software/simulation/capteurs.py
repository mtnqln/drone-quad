"""Simulation de capteurs IMU (gyroscope + accéléromètre) et injection déterministe de pannes.

Points clés :
- Reproductibilité bit-à-bit grâce à un générateur pseudo-aléatoire isolé (`random.Random(graine)`).
- Injection de la vibration structurale du châssis autour de `specs.premier_mode_vibration_hz`
  (68 Hz nominal, décalable dans ±15 % pour tester la robustesse du filtre coupe-bande).
- Injection déterministe par fenêtres temporelles de pannes radio et IMU alignées sur `TypePanne`.
"""
from __future__ import annotations

from dataclasses import dataclass
import math
import random
from typing import Sequence

from software.contrats import EtatDrone, MesureIMU, TrameRadio, TypePanne
from software.specs import GRAVITE_M_S2, ModeleSpecs

_Vec3 = tuple[float, float, float]


def _force_specifique_depuis_etat(etat: EtatDrone, specs: ModeleSpecs) -> _Vec3:
    """Estime la force spécifique en repère corps FLU à partir d'un `EtatDrone`."""
    if etat.au_sol:
        roll, pitch, _ = etat.attitude_rad
        # Projection du vecteur gravité monde (0, 0, +g) en repère corps FLU :
        # R_x(-roll) @ R_y(-pitch) @ (0, 0, g)
        gx = -GRAVITE_M_S2 * math.sin(pitch)
        gy = GRAVITE_M_S2 * math.sin(roll) * math.cos(pitch)
        gz = GRAVITE_M_S2 * math.cos(roll) * math.cos(pitch)
        return (gx, gy, gz)
    f_tot = sum(etat.poussees_moteurs_N)
    return (0.0, 0.0, f_tot / specs.masse_totale_kg)


@dataclass(frozen=True)
class ConfigCapteurs:
    """Paramètres de bruit, biais et vibration structurale de l'IMU."""

    frequence_vibration_hz: float
    amplitude_vibration_gyro_rad_s: float = 0.15
    amplitude_vibration_accel_m_s2: float = 1.5
    bruit_gyro_rad_s: float = 0.004
    bruit_accel_m_s2: float = 0.05
    biais_gyro_rad_s: _Vec3 = (0.0, 0.0, 0.0)
    biais_accel_m_s2: _Vec3 = (0.0, 0.0, 0.0)
    ponderation_axes_vibration_gyro: _Vec3 = (1.0, 0.85, 0.35)
    ponderation_axes_vibration_accel: _Vec3 = (0.4, 0.4, 1.0)
    vibration_proportionnelle_poussee: bool = True
    statuts_parametres: tuple[tuple[str, str], ...] = ()

    def __post_init__(self) -> None:
        if not (math.isfinite(self.frequence_vibration_hz) and self.frequence_vibration_hz > 0.0):
            raise ValueError("frequence_vibration_hz doit être finie et > 0.")
        if not (math.isfinite(self.bruit_gyro_rad_s) and self.bruit_gyro_rad_s >= 0.0):
            raise ValueError("bruit_gyro_rad_s doit être fini et >= 0.")
        if not (math.isfinite(self.bruit_accel_m_s2) and self.bruit_accel_m_s2 >= 0.0):
            raise ValueError("bruit_accel_m_s2 doit être fini et >= 0.")
        if not (math.isfinite(self.amplitude_vibration_gyro_rad_s) and self.amplitude_vibration_gyro_rad_s >= 0.0):
            raise ValueError("amplitude_vibration_gyro_rad_s doit être finie et >= 0.")
        if not (math.isfinite(self.amplitude_vibration_accel_m_s2) and self.amplitude_vibration_accel_m_s2 >= 0.0):
            raise ValueError("amplitude_vibration_accel_m_s2 doit être finie et >= 0.")

    @classmethod
    def depuis_specs(
        cls,
        specs: ModeleSpecs,
        *,
        decalage_vibration_rel: float = 0.0,
        amplitude_vibration_gyro_rad_s: float = 0.15,
        amplitude_vibration_accel_m_s2: float = 1.5,
        bruit_gyro_rad_s: float = 0.004,
        bruit_accel_m_s2: float = 0.05,
        biais_gyro_rad_s: _Vec3 = (0.0, 0.0, 0.0),
        biais_accel_m_s2: _Vec3 = (0.0, 0.0, 0.0),
        vibration_proportionnelle_poussee: bool = True,
    ) -> ConfigCapteurs:
        """Construit la configuration capteurs depuis `ModeleSpecs`.

        `decalage_vibration_rel` permet de décaler la fréquence du mode structural
        (ex. ±0.15 pour ±15 % autour de `specs.premier_mode_vibration_hz`).
        """
        if not math.isfinite(decalage_vibration_rel) or decalage_vibration_rel <= -1.0:
            raise ValueError("decalage_vibration_rel doit être fini et > -1.0.")
        freq_hz = specs.premier_mode_vibration_hz * (1.0 + decalage_vibration_rel)
        statut_mode = specs.provenance.get("premier_mode_vibration_hz", ("calcule", ""))[0]
        statuts = (
            ("premier_mode_vibration_hz", statut_mode),
            ("amplitude_vibration_gyro_rad_s", "hypothese"),
            ("amplitude_vibration_accel_m_s2", "hypothese"),
            ("bruit_gyro_rad_s", "hypothese"),
            ("bruit_accel_m_s2", "hypothese"),
        )
        return cls(
            frequence_vibration_hz=freq_hz,
            amplitude_vibration_gyro_rad_s=amplitude_vibration_gyro_rad_s,
            amplitude_vibration_accel_m_s2=amplitude_vibration_accel_m_s2,
            bruit_gyro_rad_s=bruit_gyro_rad_s,
            bruit_accel_m_s2=bruit_accel_m_s2,
            biais_gyro_rad_s=biais_gyro_rad_s,
            biais_accel_m_s2=biais_accel_m_s2,
            vibration_proportionnelle_poussee=vibration_proportionnelle_poussee,
            statuts_parametres=statuts,
        )

    def dictionnaire_statuts(self) -> dict[str, str]:
        return dict(self.statuts_parametres)


@dataclass(frozen=True)
class PanneProgrammee:
    """Description déterministe d'une panne injectée sur la fenêtre `[debut_s, fin_s)`."""

    type_panne: TypePanne
    debut_s: float
    fin_s: float | None = None
    amplitude: float = 25.0
    axe: int | None = None

    def __post_init__(self) -> None:
        if not (math.isfinite(self.debut_s) and self.debut_s >= 0.0):
            raise ValueError("debut_s doit être fini et >= 0.")
        if self.fin_s is not None and not (math.isfinite(self.fin_s) and self.fin_s > self.debut_s):
            raise ValueError("fin_s doit être fini et strictement supérieur à debut_s.")
        if not math.isfinite(self.amplitude):
            raise ValueError("amplitude doit être finie.")
        if self.axe is not None and self.axe not in (0, 1, 2):
            raise ValueError("axe doit être None, 0, 1 ou 2.")

    def est_active(self, t_s: float) -> bool:
        eps = 1e-12
        if t_s < self.debut_s - eps:
            return False
        if self.fin_s is not None and t_s >= self.fin_s - eps:
            return False
        return True


class InjecteurPannes:
    """Injecte des pannes radio et IMU de manière déterministe selon le temps simulé."""

    def __init__(self, pannes: Sequence[PanneProgrammee] = ()) -> None:
        self.pannes: tuple[PanneProgrammee, ...] = tuple(pannes)
        self._dernier_gyro_sain: _Vec3 | None = None
        self._gyro_fige_valeur: _Vec3 | None = None

    def reinitialiser(self) -> None:
        """Réinitialise la mémoire interne (ex. échantillon figé pour GYRO_FIGE)."""
        self._dernier_gyro_sain = None
        self._gyro_fige_valeur = None

    def pannes_actives(self, t_s: float) -> tuple[TypePanne, ...]:
        actives: list[TypePanne] = []
        for p in self.pannes:
            if p.est_active(t_s) and p.type_panne not in actives:
                actives.append(p.type_panne)
        return tuple(actives)

    def est_active(self, type_panne: TypePanne, t_s: float) -> bool:
        return any(p.type_panne == type_panne and p.est_active(t_s) for p in self.pannes)

    def panne_active(self, type_panne: TypePanne, t_s: float) -> PanneProgrammee | None:
        for p in self.pannes:
            if p.type_panne == type_panne and p.est_active(t_s):
                return p
        return None

    def appliquer_radio(self, radio: TrameRadio, t_s: float | None = None) -> TrameRadio:
        """Applique les pannes radio (`PERTE_RADIO`, `RADIO_INVALIDE`) actives à `t_s`."""
        t = radio.timestamp_s if t_s is None else float(t_s)
        lien_ok = radio.lien_ok
        armement = radio.armement
        mode_ia = radio.mode_ia
        gaz = radio.gaz
        roulis = radio.roulis_rad
        tangage = radio.tangage_rad
        lacet = radio.lacet_rad_s
        rssi = radio.rssi_pct

        if self.est_active(TypePanne.PERTE_RADIO, t):
            lien_ok = False
            rssi = 0.0

        if self.est_active(TypePanne.RADIO_INVALIDE, t):
            gaz = math.nan
            roulis = math.nan
            tangage = math.nan
            lacet = math.nan
            rssi = -1.0

        return TrameRadio(
            timestamp_s=radio.timestamp_s,
            lien_ok=lien_ok,
            armement=armement,
            mode_ia=mode_ia,
            gaz=gaz,
            roulis_rad=roulis,
            tangage_rad=tangage,
            lacet_rad_s=lacet,
            rssi_pct=rssi,
        )

    def appliquer_imu(self, imu: MesureIMU, t_s: float | None = None) -> MesureIMU:
        """Applique les pannes IMU (`GYRO_FIGE`, `GYRO_PIC`, `GYRO_INVALIDE`, `ACCEL_INVALIDE`)."""
        t = imu.timestamp_s if t_s is None else float(t_s)
        gyro = imu.gyro_rad_s
        accel = imu.accel_m_s2
        valide = imu.valide

        panne_fige = self.panne_active(TypePanne.GYRO_FIGE, t)
        if panne_fige is not None:
            if self._gyro_fige_valeur is None:
                self._gyro_fige_valeur = (
                    self._dernier_gyro_sain if self._dernier_gyro_sain is not None else gyro
                )
            gyro = self._gyro_fige_valeur
        else:
            self._gyro_fige_valeur = None
            if valide and all(math.isfinite(v) for v in gyro):
                self._dernier_gyro_sain = gyro

        panne_pic = self.panne_active(TypePanne.GYRO_PIC, t)
        if panne_pic is not None:
            amp = panne_pic.amplitude
            if panne_pic.axe is None:
                gyro = (gyro[0] + amp, gyro[1] + amp, gyro[2] + amp)
            else:
                liste = list(gyro)
                liste[panne_pic.axe] += amp
                gyro = (liste[0], liste[1], liste[2])

        if self.est_active(TypePanne.GYRO_INVALIDE, t):
            gyro = (math.nan, math.nan, math.nan)
            valide = False

        if self.est_active(TypePanne.ACCEL_INVALIDE, t):
            accel = (math.nan, math.nan, math.nan)
            valide = False

        return MesureIMU(
            timestamp_s=imu.timestamp_s,
            gyro_rad_s=gyro,
            accel_m_s2=accel,
            valide=valide,
        )


class SimulateurCapteurs:
    """Simule une IMU bruitée soumise au mode structural et aux pannes injectées."""

    def __init__(
        self,
        specs: ModeleSpecs,
        config: ConfigCapteurs | None = None,
        graine: int = 42,
        injecteur: InjecteurPannes | None = None,
    ) -> None:
        self.specs = specs
        self.config = config if config is not None else ConfigCapteurs.depuis_specs(specs)
        self.graine = int(graine)
        self.injecteur = injecteur
        self._rng = random.Random(self.graine)
        self._phases_gyro: _Vec3 = (0.0, 0.0, 0.0)
        self._phases_accel: _Vec3 = (0.0, 0.0, 0.0)
        self._init_phases()

    def _init_phases(self) -> None:
        self._phases_gyro = (
            self._rng.uniform(0.0, 2.0 * math.pi),
            self._rng.uniform(0.0, 2.0 * math.pi),
            self._rng.uniform(0.0, 2.0 * math.pi),
        )
        self._phases_accel = (
            self._rng.uniform(0.0, 2.0 * math.pi),
            self._rng.uniform(0.0, 2.0 * math.pi),
            self._rng.uniform(0.0, 2.0 * math.pi),
        )

    def reinitialiser(self, graine: int | None = None) -> None:
        if graine is not None:
            self.graine = int(graine)
        self._rng = random.Random(self.graine)
        self._init_phases()
        if self.injecteur is not None:
            self.injecteur.reinitialiser()

    def mesurer_imu(
        self,
        etat: EtatDrone,
        force_specifique_corps_m_s2: _Vec3 | None = None,
    ) -> MesureIMU:
        """Génère une `MesureIMU` bruitée + vibration structurale + pannes éventuelles."""
        cfg = self.config
        t = etat.timestamp_s

        if cfg.vibration_proportionnelle_poussee:
            poids_N = self.specs.masse_totale_kg * GRAVITE_M_S2
            echelle = sum(etat.poussees_moteurs_N) / poids_N if poids_N > 0.0 else 0.0
        else:
            echelle = 1.0

        omega_v = 2.0 * math.pi * cfg.frequence_vibration_hz
        vrai_gyro = etat.vitesses_angulaires_rad_s
        vrai_accel = (
            force_specifique_corps_m_s2
            if force_specifique_corps_m_s2 is not None
            else _force_specifique_depuis_etat(etat, self.specs)
        )

        gyro_mes: list[float] = []
        accel_mes: list[float] = []
        for k in range(3):
            vib_g = (
                echelle
                * cfg.amplitude_vibration_gyro_rad_s
                * cfg.ponderation_axes_vibration_gyro[k]
                * math.sin(omega_v * t + self._phases_gyro[k])
            )
            bruit_g = self._rng.gauss(0.0, cfg.bruit_gyro_rad_s) if cfg.bruit_gyro_rad_s > 0.0 else 0.0
            gyro_mes.append(vrai_gyro[k] + cfg.biais_gyro_rad_s[k] + vib_g + bruit_g)

            vib_a = (
                echelle
                * cfg.amplitude_vibration_accel_m_s2
                * cfg.ponderation_axes_vibration_accel[k]
                * math.sin(omega_v * t + self._phases_accel[k])
            )
            bruit_a = self._rng.gauss(0.0, cfg.bruit_accel_m_s2) if cfg.bruit_accel_m_s2 > 0.0 else 0.0
            accel_mes.append(vrai_accel[k] + cfg.biais_accel_m_s2[k] + vib_a + bruit_a)

        imu = MesureIMU(
            timestamp_s=t,
            gyro_rad_s=(gyro_mes[0], gyro_mes[1], gyro_mes[2]),
            accel_m_s2=(accel_mes[0], accel_mes[1], accel_mes[2]),
            valide=True,
        )
        if self.injecteur is not None:
            return self.injecteur.appliquer_imu(imu, t)
        return imu

    def filtrer_radio(self, radio: TrameRadio) -> TrameRadio:
        """Applique l'injecteur de pannes sur une `TrameRadio`."""
        if self.injecteur is not None:
            return self.injecteur.appliquer_radio(radio, radio.timestamp_s)
        return radio
