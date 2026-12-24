"""Filtres numériques temps réel pour le gyroscope (coupe-bande châssis + passe-bas).

Les fréquences caractéristiques (ex. premier mode propre châssis à 68 Hz) sont
fournies par software.specs.charger_specs() et non codées en dur ici.
"""
from __future__ import annotations

import math

from software.specs import ModeleSpecs


def _valider_frequence(valeur: float, nom: str, max_exclusif: float | None = None) -> None:
    if not math.isfinite(valeur) or valeur <= 0.0:
        raise ValueError(f"{nom} doit être un réel fini strictement positif (reçu: {valeur!r})")
    if max_exclusif is not None and valeur >= max_exclusif:
        raise ValueError(
            f"{nom} doit être strictement inférieure à la fréquence de Nyquist "
            f"({max_exclusif} Hz, reçu: {valeur} Hz)"
        )


class FiltreCoupeBande:
    """Filtre biquad coupe-bande (notch) en forme directe II transposée.

    Conçu pour atténuer le premier mode propre du châssis (ex. 68 Hz issu de
    software.yaml / chassis.yaml) sans altérer les basses fréquences de pilotage.
    """

    def __init__(
        self,
        freq_centrale_hz: float,
        freq_echantillonnage_hz: float,
        facteur_q: float = 2.0,
    ) -> None:
        _valider_frequence(freq_echantillonnage_hz, "freq_echantillonnage_hz")
        nyquist_hz = freq_echantillonnage_hz / 2.0
        _valider_frequence(freq_centrale_hz, "freq_centrale_hz", max_exclusif=nyquist_hz)
        _valider_frequence(facteur_q, "facteur_q")

        self._freq_centrale_hz = float(freq_centrale_hz)
        self._freq_echantillonnage_hz = float(freq_echantillonnage_hz)
        self._facteur_q = float(facteur_q)

        omega0 = 2.0 * math.pi * self._freq_centrale_hz / self._freq_echantillonnage_hz
        cos_w0 = math.cos(omega0)
        alpha = math.sin(omega0) / (2.0 * self._facteur_q)

        a0 = 1.0 + alpha
        self._b0 = 1.0 / a0
        self._b1 = (-2.0 * cos_w0) / a0
        self._b2 = 1.0 / a0
        self._a1 = (-2.0 * cos_w0) / a0
        self._a2 = (1.0 - alpha) / a0

        self._z1 = 0.0
        self._z2 = 0.0

    @property
    def freq_centrale_hz(self) -> float:
        return self._freq_centrale_hz

    @property
    def freq_echantillonnage_hz(self) -> float:
        return self._freq_echantillonnage_hz

    @property
    def facteur_q(self) -> float:
        return self._facteur_q

    def reinitialiser(self) -> None:
        self._z1 = 0.0
        self._z2 = 0.0

    def filtrer(self, x: float) -> float:
        y = self._b0 * x + self._z1
        self._z1 = self._b1 * x - self._a1 * y + self._z2
        self._z2 = self._b2 * x - self._a2 * y
        return y


class FiltreCoupeBandeDynamique(FiltreCoupeBande):
    """Coupe-bande biquad réaccordable en vol pour suivre le régime moteur (ex. 63–80 Hz).

    Répond à la demande 0003 (chassis -> software) : un coupe-bande fixe à 68 Hz ne
    couvre pas la plage 63–80 Hz ; la fréquence centrale suit ici la télémétrie RPM
    (ou l'estimation spectrale) dans [freq_min_hz, freq_max_hz].
    """

    def __init__(
        self,
        freq_initiale_hz: float,
        freq_echantillonnage_hz: float,
        freq_min_hz: float = 55.0,
        freq_max_hz: float = 120.0,
        facteur_q: float = 3.0,
    ) -> None:
        nyquist_hz = freq_echantillonnage_hz / 2.0
        _valider_frequence(freq_min_hz, "freq_min_hz", max_exclusif=nyquist_hz)
        _valider_frequence(freq_max_hz, "freq_max_hz", max_exclusif=nyquist_hz)
        if freq_min_hz >= freq_max_hz:
            raise ValueError("freq_min_hz doit être strictement inférieure à freq_max_hz")
        self._freq_min_hz = float(freq_min_hz)
        self._freq_max_hz = float(freq_max_hz)
        _valider_frequence(freq_initiale_hz, "freq_initiale_hz")
        f_init = max(self._freq_min_hz, min(self._freq_max_hz, float(freq_initiale_hz)))
        super().__init__(f_init, freq_echantillonnage_hz, facteur_q=facteur_q)

    @property
    def freq_min_hz(self) -> float:
        return self._freq_min_hz

    @property
    def freq_max_hz(self) -> float:
        return self._freq_max_hz

    def regler_frequence(self, nouvelle_freq_hz: float) -> float:
        """Met à jour les coefficients biquad en conservant l'état interne du filtre."""
        if not math.isfinite(nouvelle_freq_hz) or nouvelle_freq_hz <= 0.0:
            raise ValueError(f"nouvelle_freq_hz invalide : {nouvelle_freq_hz!r}")
        f_bornee = max(self._freq_min_hz, min(self._freq_max_hz, float(nouvelle_freq_hz)))
        self._freq_centrale_hz = f_bornee
        omega0 = 2.0 * math.pi * f_bornee / self._freq_echantillonnage_hz
        cos_w0 = math.cos(omega0)
        alpha = math.sin(omega0) / (2.0 * self._facteur_q)
        a0 = 1.0 + alpha
        self._b0 = 1.0 / a0
        self._b1 = (-2.0 * cos_w0) / a0
        self._b2 = 1.0 / a0
        self._a1 = (-2.0 * cos_w0) / a0
        self._a2 = (1.0 - alpha) / a0
        return f_bornee


class FiltrePasseBas:
    """Filtre passe-bas du premier ordre (PT1)."""

    def __init__(self, freq_coupure_hz: float, freq_echantillonnage_hz: float) -> None:
        _valider_frequence(freq_echantillonnage_hz, "freq_echantillonnage_hz")
        nyquist_hz = freq_echantillonnage_hz / 2.0
        _valider_frequence(freq_coupure_hz, "freq_coupure_hz", max_exclusif=nyquist_hz)

        self._freq_coupure_hz = float(freq_coupure_hz)
        self._freq_echantillonnage_hz = float(freq_echantillonnage_hz)

        dt = 1.0 / self._freq_echantillonnage_hz
        rc = 1.0 / (2.0 * math.pi * self._freq_coupure_hz)
        self._alpha = dt / (rc + dt)
        self._etat = 0.0

    @property
    def freq_coupure_hz(self) -> float:
        return self._freq_coupure_hz

    @property
    def freq_echantillonnage_hz(self) -> float:
        return self._freq_echantillonnage_hz

    def reinitialiser(self) -> None:
        self._etat = 0.0

    def filtrer(self, x: float) -> float:
        self._etat += self._alpha * (x - self._etat)
        return self._etat


class FiltreGyro3Axes:
    """Chaîne de filtrage 3 axes (coupe-bande châssis + passe-bas PT1 par axe)."""

    def __init__(
        self,
        freq_echantillonnage_hz: float,
        freq_notch_hz: float,
        freq_passe_bas_hz: float = 90.0,
        facteur_q_notch: float = 2.0,
    ) -> None:
        self._coupe_bandes = tuple(
            FiltreCoupeBande(freq_notch_hz, freq_echantillonnage_hz, facteur_q=facteur_q_notch)
            for _ in range(3)
        )
        self._passe_bas = tuple(
            FiltrePasseBas(freq_passe_bas_hz, freq_echantillonnage_hz)
            for _ in range(3)
        )

    @classmethod
    def depuis_specs(
        cls,
        specs: ModeleSpecs,
        freq_echantillonnage_hz: float,
        freq_passe_bas_hz: float = 90.0,
        facteur_q_notch: float = 2.0,
    ) -> FiltreGyro3Axes:
        """Construit le filtre 3 axes à partir de specs.filtre_coupe_bande_hz."""
        return cls(
            freq_echantillonnage_hz=freq_echantillonnage_hz,
            freq_notch_hz=specs.filtre_coupe_bande_hz,
            freq_passe_bas_hz=freq_passe_bas_hz,
            facteur_q_notch=facteur_q_notch,
        )

    def reinitialiser(self) -> None:
        for f in self._coupe_bandes:
            f.reinitialiser()
        for f in self._passe_bas:
            f.reinitialiser()

    def filtrer(self, gyro_rad_s: tuple[float, float, float]) -> tuple[float, float, float]:
        gx = self._passe_bas[0].filtrer(self._coupe_bandes[0].filtrer(gyro_rad_s[0]))
        gy = self._passe_bas[1].filtrer(self._coupe_bandes[1].filtrer(gyro_rad_s[1]))
        gz = self._passe_bas[2].filtrer(self._coupe_bandes[2].filtrer(gyro_rad_s[2]))
        return (gx, gy, gz)
