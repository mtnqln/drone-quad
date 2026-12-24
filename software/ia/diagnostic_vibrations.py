"""Diagnostic spectral hors-ligne (FFT) des journaux gyroscope.

Outil d'analyse destiné à comparer les pics vibratoires mesurés en vol au premier
mode propre estimé du châssis (chassis.vibrations.premier_mode = 68 Hz ±15 %)
et à recommander le réglage du filtre coupe-bande (software.vol.filtre_coupe_bande).
"""
from collections.abc import Sequence
from dataclasses import dataclass
import math
import numpy as np

from software.specs import ModeleSpecs, charger_specs


@dataclass(frozen=True)
class ResultatDiagnosticVibrations:
    """Résultat structuré de l'analyse spectrale d'un journal gyroscopique."""

    statut: str  # "conforme_modele" | "decalage_detecte" | "hors_tolerance_modele" | "signal_calme"
    frequence_pic_hz: float | None
    amplitude_pic_rad_s: float
    rapport_pic_bruit: float
    mode_attendu_hz: float
    bande_tolerance_hz: tuple[float, float]
    filtre_coupe_bande_recommande_hz: float | None
    mise_a_jour_filtre_requise: bool
    recommandation: str


class AnalyseurVibrations:
    """Analyseur FFT hors-ligne pour détecter les modes vibratoires dans les logs gyro."""

    def __init__(
        self,
        specs: ModeleSpecs | None = None,
        tolerance_modele_pct: float = 0.15,
        ecart_conforme_hz: float = 2.0,
        seuil_amplitude_rad_s: float = 0.05,
        seuil_rapport_pic_bruit: float = 3.0,
        freq_min_hz: float = 10.0,
        min_echantillons: int = 64,
    ) -> None:
        if not math.isfinite(tolerance_modele_pct) or tolerance_modele_pct <= 0.0:
            raise ValueError("tolerance_modele_pct doit être fini et > 0")
        if not math.isfinite(ecart_conforme_hz) or ecart_conforme_hz < 0.0:
            raise ValueError("ecart_conforme_hz doit être fini et >= 0")
        if min_echantillons < 16:
            raise ValueError("min_echantillons doit être >= 16")

        modele = specs if specs is not None else charger_specs()
        self.mode_attendu_hz = float(modele.premier_mode_vibration_hz)
        self.filtre_initial_hz = float(modele.filtre_coupe_bande_hz)
        self.tolerance_modele_pct = float(tolerance_modele_pct)
        self.ecart_conforme_hz = float(ecart_conforme_hz)
        self.seuil_amplitude_rad_s = float(seuil_amplitude_rad_s)
        self.seuil_rapport_pic_bruit = float(seuil_rapport_pic_bruit)
        self.freq_min_hz = float(freq_min_hz)
        self.min_echantillons = int(min_echantillons)

    @property
    def bande_tolerance_hz(self) -> tuple[float, float]:
        return (
            self.mode_attendu_hz * (1.0 - self.tolerance_modele_pct),
            self.mode_attendu_hz * (1.0 + self.tolerance_modele_pct),
        )

    def analyser(
        self,
        signal_gyro_rad_s: Sequence[float],
        freq_echantillonnage_hz: float,
    ) -> ResultatDiagnosticVibrations:
        """Analyse un axe gyroscopique par FFT fenêtrée (Hann) avec interpolation parabolique."""
        if (
            not isinstance(freq_echantillonnage_hz, (int, float))
            or not math.isfinite(freq_echantillonnage_hz)
            or freq_echantillonnage_hz <= 0.0
        ):
            raise ValueError("freq_echantillonnage_hz doit être finie et > 0")

        if freq_echantillonnage_hz <= 2.0 * self.freq_min_hz:
            raise ValueError(
                f"freq_echantillonnage_hz ({freq_echantillonnage_hz} Hz) trop basse "
                f"pour analyser au-dessus de {self.freq_min_hz} Hz"
            )

        try:
            x = np.asarray(signal_gyro_rad_s, dtype=float)
        except (TypeError, ValueError) as exc:
            raise ValueError("signal_gyro_rad_s doit être une séquence numérique") from exc

        if x.ndim != 1 or x.size < self.min_echantillons:
            raise ValueError(
                f"signal_gyro_rad_s doit être 1D et contenir au moins {self.min_echantillons} échantillons"
            )

        if not np.all(np.isfinite(x)):
            raise ValueError("signal_gyro_rad_s contient des valeurs NaN ou Inf")

        n = x.size
        x_centre = x - float(np.mean(x))
        fenetre = np.hanning(n)
        somme_fenetre = float(np.sum(fenetre))
        spectre = np.abs(np.fft.rfft(x_centre * fenetre)) * (2.0 / somme_fenetre)
        freqs = np.fft.rfftfreq(n, d=1.0 / float(freq_echantillonnage_hz))

        masque = freqs >= self.freq_min_hz
        indices_valides = np.flatnonzero(masque)
        if indices_valides.size == 0:
            raise ValueError("Aucune composante fréquentielle dans la bande d'analyse")

        spectre_bande = spectre[indices_valides]
        idx_relatif = int(np.argmax(spectre_bande))
        idx_pic = int(indices_valides[idx_relatif])
        amplitude_pic = float(spectre[idx_pic])

        mediane_bruit = float(np.median(spectre_bande))
        if amplitude_pic == 0.0:
            rapport_pic_bruit = 0.0
        elif mediane_bruit <= 1e-12:
            rapport_pic_bruit = float("inf")
        else:
            rapport_pic_bruit = amplitude_pic / mediane_bruit

        bande_min, bande_max = self.bande_tolerance_hz

        if amplitude_pic < self.seuil_amplitude_rad_s or rapport_pic_bruit < self.seuil_rapport_pic_bruit:
            return ResultatDiagnosticVibrations(
                statut="signal_calme",
                frequence_pic_hz=None,
                amplitude_pic_rad_s=amplitude_pic,
                rapport_pic_bruit=rapport_pic_bruit,
                mode_attendu_hz=self.mode_attendu_hz,
                bande_tolerance_hz=(bande_min, bande_max),
                filtre_coupe_bande_recommande_hz=None,
                mise_a_jour_filtre_requise=False,
                recommandation=(
                    "Signal gyro calme : aucun pic vibratoire significatif détecté "
                    f"(amplitude max {amplitude_pic:.4f} rad/s). Aucune modification du filtre coupe-bande."
                ),
            )

        # Interpolation parabolique autour du bin du pic pour affiner la fréquence estimée
        df = float(freq_echantillonnage_hz) / float(n)
        freq_pic = float(freqs[idx_pic])
        if 0 < idx_pic < (spectre.size - 1):
            alpha = float(spectre[idx_pic - 1])
            beta = float(spectre[idx_pic])
            gamma = float(spectre[idx_pic + 1])
            denominateur = alpha - 2.0 * beta + gamma
            if denominateur < 0.0:
                delta = 0.5 * (alpha - gamma) / denominateur
                delta = max(-0.5, min(0.5, delta))
                freq_pic = float(freqs[idx_pic]) + delta * df

        freq_recommandee = round(freq_pic, 2)

        if abs(freq_pic - self.mode_attendu_hz) <= self.ecart_conforme_hz:
            return ResultatDiagnosticVibrations(
                statut="conforme_modele",
                frequence_pic_hz=freq_pic,
                amplitude_pic_rad_s=amplitude_pic,
                rapport_pic_bruit=rapport_pic_bruit,
                mode_attendu_hz=self.mode_attendu_hz,
                bande_tolerance_hz=(bande_min, bande_max),
                filtre_coupe_bande_recommande_hz=freq_recommandee,
                mise_a_jour_filtre_requise=False,
                recommandation=(
                    f"Pic vibratoire mesuré à {freq_pic:.1f} Hz, conforme au premier mode estimé "
                    f"({self.mode_attendu_hz:.1f} Hz). Maintenir un filtre coupe-bande centré sur ~{freq_recommandee:.1f} Hz."
                ),
            )

        if bande_min <= freq_pic <= bande_max:
            return ResultatDiagnosticVibrations(
                statut="decalage_detecte",
                frequence_pic_hz=freq_pic,
                amplitude_pic_rad_s=amplitude_pic,
                rapport_pic_bruit=rapport_pic_bruit,
                mode_attendu_hz=self.mode_attendu_hz,
                bande_tolerance_hz=(bande_min, bande_max),
                filtre_coupe_bande_recommande_hz=freq_recommandee,
                mise_a_jour_filtre_requise=True,
                recommandation=(
                    f"Décalage détecté : pic vibratoire à {freq_pic:.1f} Hz "
                    f"(dans la tolérance ±{self.tolerance_modele_pct * 100:.0f} % de {self.mode_attendu_hz:.1f} Hz : "
                    f"{bande_min:.1f}–{bande_max:.1f} Hz). "
                    f"Mettre à jour le filtre coupe-bande vers {freq_recommandee:.1f} Hz."
                ),
            )

        return ResultatDiagnosticVibrations(
            statut="hors_tolerance_modele",
            frequence_pic_hz=freq_pic,
            amplitude_pic_rad_s=amplitude_pic,
            rapport_pic_bruit=rapport_pic_bruit,
            mode_attendu_hz=self.mode_attendu_hz,
            bande_tolerance_hz=(bande_min, bande_max),
            filtre_coupe_bande_recommande_hz=freq_recommandee,
            mise_a_jour_filtre_requise=True,
            recommandation=(
                f"Pic vibratoire à {freq_pic:.1f} Hz hors bande attendue "
                f"({bande_min:.1f}–{bande_max:.1f} Hz). Vérifier le serrage mécanique/hélices "
                f"et ajuster le filtre coupe-bande vers {freq_recommandee:.1f} Hz si confirmé."
            ),
        )
