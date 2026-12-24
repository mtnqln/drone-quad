"""Agents IA fautifs dédiés aux tests d'injection de pannes et de résilience.

Permettent de démontrer en simulation que la couche software/vol reste sûre
si l'IA se fige, émet des NaN/Inf, demande des consignes extrêmes ou lève une exception.
Respectent strictement le contrat TelemetrieIA -> ConsigneIA.
"""
import math

from software.contrats import ConsigneIA, TelemetrieIA


class AgentIAFige:
    """Agent fautif qui gèle son horodatage et son numéro de séquence."""

    def __init__(
        self,
        timestamp_fige_s: float | None = None,
        apres_appels: int = 0,
        poussee_norm: float = 0.35,
        source: str = "ia_fautive_figee",
    ) -> None:
        self.timestamp_fige_s = timestamp_fige_s
        self.apres_appels = int(apres_appels)
        self.poussee_norm = float(poussee_norm)
        self.source = str(source)
        self._appels = 0
        self._consigne_figee: ConsigneIA | None = None

    def calculer_consigne(self, telemetrie: TelemetrieIA) -> ConsigneIA:
        self._appels += 1
        if self._consigne_figee is not None:
            return self._consigne_figee

        ts = (
            float(self.timestamp_fige_s)
            if self.timestamp_fige_s is not None
            else telemetrie.timestamp_s
        )
        consigne = ConsigneIA(
            timestamp_s=ts,
            sequence=self._appels,
            actif=True,
            roulis_rad=0.0,
            tangage_rad=0.0,
            lacet_rad_s=0.0,
            poussee_norm=self.poussee_norm,
            source=self.source,
        )
        if self._appels > self.apres_appels:
            self._consigne_figee = consigne
        return consigne

    def __call__(self, telemetrie: TelemetrieIA) -> ConsigneIA:
        return self.calculer_consigne(telemetrie)


class AgentIANaN:
    """Agent fautif qui émet des valeurs non finies (NaN ou Inf) dans ConsigneIA."""

    def __init__(
        self,
        utiliser_inf: bool = False,
        source: str = "ia_fautive_nan",
    ) -> None:
        self.utiliser_inf = bool(utiliser_inf)
        self.source = str(source)
        self._sequence = 0

    def calculer_consigne(self, telemetrie: TelemetrieIA) -> ConsigneIA:
        self._sequence += 1
        valeur = math.inf if self.utiliser_inf else math.nan
        return ConsigneIA(
            timestamp_s=telemetrie.timestamp_s,
            sequence=self._sequence,
            actif=True,
            roulis_rad=valeur,
            tangage_rad=-valeur if self.utiliser_inf else math.nan,
            lacet_rad_s=valeur,
            poussee_norm=valeur,
            source=self.source,
        )

    def __call__(self, telemetrie: TelemetrieIA) -> ConsigneIA:
        return self.calculer_consigne(telemetrie)


class AgentIAExtreme:
    """Agent fautif qui demande des angles et une poussée hors bornes sûres."""

    def __init__(
        self,
        roulis_rad: float = math.pi,
        tangage_rad: float = -math.pi,
        lacet_rad_s: float = 50.0,
        poussee_norm: float = 2.5,
        source: str = "ia_fautive_extreme",
    ) -> None:
        self.roulis_rad = float(roulis_rad)
        self.tangage_rad = float(tangage_rad)
        self.lacet_rad_s = float(lacet_rad_s)
        self.poussee_norm = float(poussee_norm)
        self.source = str(source)
        self._sequence = 0

    def calculer_consigne(self, telemetrie: TelemetrieIA) -> ConsigneIA:
        self._sequence += 1
        return ConsigneIA(
            timestamp_s=telemetrie.timestamp_s,
            sequence=self._sequence,
            actif=True,
            roulis_rad=self.roulis_rad,
            tangage_rad=self.tangage_rad,
            lacet_rad_s=self.lacet_rad_s,
            poussee_norm=self.poussee_norm,
            source=self.source,
        )

    def __call__(self, telemetrie: TelemetrieIA) -> ConsigneIA:
        return self.calculer_consigne(telemetrie)


class AgentIACrash:
    """Agent fautif qui lève systématiquement une exception lors de son exécution."""

    def __init__(
        self,
        message: str = "Erreur fatale simulée dans l'agent IA",
        type_exception: type[Exception] = RuntimeError,
    ) -> None:
        self.message = str(message)
        self.type_exception = type_exception

    def calculer_consigne(self, telemetrie: TelemetrieIA) -> ConsigneIA:
        raise self.type_exception(self.message)

    def __call__(self, telemetrie: TelemetrieIA) -> ConsigneIA:
        return self.calculer_consigne(telemetrie)
