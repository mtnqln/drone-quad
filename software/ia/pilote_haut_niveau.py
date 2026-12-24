"""Pilotes haut niveau IA (simulation et future architecture V2) et garde-fou d'isolation.

Séparation stricte (software/AGENTS.md) :
- Entrée unique : TelemetrieIA (lecture seule).
- Sortie unique : ConsigneIA (consignes haut niveau).
- Aucun accès aux moteurs, ESC, mixeur ni à software.vol.
- En V1, aucune IA n'est active sur le contrôleur de vol (demande 0002).
"""
from collections.abc import Callable
import math
from typing import Protocol

from software.contrats import ConsigneIA, EtatSecurite, TelemetrieIA, TypePanne
from software.specs import ModeleSpecs, charger_specs


class AgentIAProtocole(Protocol):
    """Interface minimale d'un agent IA haut niveau."""

    def calculer_consigne(self, telemetrie: TelemetrieIA) -> ConsigneIA:
        ...


def _borner(valeur: float, minimum: float, maximum: float) -> float:
    return max(minimum, min(maximum, valeur))


def _telemetrie_est_valide(telemetrie: TelemetrieIA) -> bool:
    """Vérifie que toutes les grandeurs numériques de TelemetrieIA sont finies."""
    try:
        scalaires = (
            telemetrie.timestamp_s,
            telemetrie.altitude_m,
            telemetrie.vitesse_z_m_s,
            telemetrie.tension_batterie_V,
            *telemetrie.attitude_rad,
            *telemetrie.vitesses_angulaires_rad_s,
        )
        return all(math.isfinite(float(v)) for v in scalaires)
    except (TypeError, ValueError):
        return False


def _poussee_equilibre_depuis_specs(specs: ModeleSpecs | None) -> float:
    """Calcule la fraction de poussée collective d'équilibre depuis les spécifications partagées."""
    modele = specs if specs is not None else charger_specs()
    if modele.ratio_poussee_poids <= 0.0 or not math.isfinite(modele.ratio_poussee_poids):
        raise ValueError("ratio_poussee_poids invalide dans ModeleSpecs")
    return _borner(1.0 / modele.ratio_poussee_poids, 0.1, 0.8)


class PiloteStationnaireIA:
    """Agent haut niveau maintenant une altitude cible en vol stationnaire."""

    def __init__(
        self,
        altitude_cible_m: float = 1.5,
        specs: ModeleSpecs | None = None,
        poussee_equilibre_norm: float | None = None,
        kp_z: float = 0.25,
        kd_z: float = 0.15,
        poussee_min_norm: float = 0.10,
        poussee_max_norm: float = 0.75,
        source: str = "ia_stationnaire",
    ) -> None:
        if not math.isfinite(altitude_cible_m) or altitude_cible_m < 0.0:
            raise ValueError("altitude_cible_m doit être finie et >= 0")
        if not (0.0 < poussee_min_norm < poussee_max_norm < 1.0):
            raise ValueError("Les bornes de poussée doivent vérifier 0 < min < max < 1")

        self.altitude_cible_m = float(altitude_cible_m)
        self.poussee_equilibre_norm = (
            float(poussee_equilibre_norm)
            if poussee_equilibre_norm is not None
            else _poussee_equilibre_depuis_specs(specs)
        )
        self.kp_z = float(kp_z)
        self.kd_z = float(kd_z)
        self.poussee_min_norm = float(poussee_min_norm)
        self.poussee_max_norm = float(poussee_max_norm)
        self.source = str(source)
        self._sequence = 0
        self._dernier_timestamp_valide_s = 0.0

    def _consigne_inactive(self, timestamp_s: float) -> ConsigneIA:
        return ConsigneIA(
            timestamp_s=timestamp_s,
            sequence=self._sequence,
            actif=False,
            roulis_rad=0.0,
            tangage_rad=0.0,
            lacet_rad_s=0.0,
            poussee_norm=0.0,
            source=self.source,
        )

    def calculer_consigne(self, telemetrie: TelemetrieIA) -> ConsigneIA:
        """Calcule une ConsigneIA bornée à partir d'un instantané TelemetrieIA."""
        self._sequence += 1

        if not _telemetrie_est_valide(telemetrie):
            ts = (
                telemetrie.timestamp_s
                if isinstance(telemetrie.timestamp_s, (int, float))
                and math.isfinite(telemetrie.timestamp_s)
                else self._dernier_timestamp_valide_s
            )
            return self._consigne_inactive(ts)

        self._dernier_timestamp_valide_s = telemetrie.timestamp_s

        if (
            telemetrie.etat_securite != EtatSecurite.ARME
            or telemetrie.defaut_actif != TypePanne.AUCUNE
        ):
            return self._consigne_inactive(telemetrie.timestamp_s)

        erreur_z = self.altitude_cible_m - telemetrie.altitude_m
        correction = self.kp_z * erreur_z - self.kd_z * telemetrie.vitesse_z_m_s
        poussee = _borner(
            self.poussee_equilibre_norm + correction,
            self.poussee_min_norm,
            self.poussee_max_norm,
        )
        return ConsigneIA(
            timestamp_s=telemetrie.timestamp_s,
            sequence=self._sequence,
            actif=True,
            roulis_rad=0.0,
            tangage_rad=0.0,
            lacet_rad_s=0.0,
            poussee_norm=poussee,
            source=self.source,
        )

    def __call__(self, telemetrie: TelemetrieIA) -> ConsigneIA:
        return self.calculer_consigne(telemetrie)


class PiloteAtterrissageDouxIA:
    """Agent haut niveau pilotant une descente douce avec coupure proche du sol."""

    def __init__(
        self,
        vitesse_descente_cible_m_s: float = -0.4,
        seuil_coupure_sol_m: float = 0.05,
        specs: ModeleSpecs | None = None,
        poussee_equilibre_norm: float | None = None,
        kp_vz: float = 0.30,
        poussee_min_norm: float = 0.08,
        poussee_max_norm: float = 0.65,
        source: str = "ia_atterrissage_doux",
    ) -> None:
        if not math.isfinite(vitesse_descente_cible_m_s) or vitesse_descente_cible_m_s >= 0.0:
            raise ValueError(
                "vitesse_descente_cible_m_s doit être strictement négative (repère +Z vers le haut)"
            )
        if not math.isfinite(seuil_coupure_sol_m) or seuil_coupure_sol_m < 0.0:
            raise ValueError("seuil_coupure_sol_m doit être fini et >= 0")
        if not (0.0 < poussee_min_norm < poussee_max_norm < 1.0):
            raise ValueError("Les bornes de poussée doivent vérifier 0 < min < max < 1")

        self.vitesse_descente_cible_m_s = float(vitesse_descente_cible_m_s)
        self.seuil_coupure_sol_m = float(seuil_coupure_sol_m)
        self.poussee_equilibre_norm = (
            float(poussee_equilibre_norm)
            if poussee_equilibre_norm is not None
            else _poussee_equilibre_depuis_specs(specs)
        )
        self.kp_vz = float(kp_vz)
        self.poussee_min_norm = float(poussee_min_norm)
        self.poussee_max_norm = float(poussee_max_norm)
        self.source = str(source)
        self._sequence = 0
        self._dernier_timestamp_valide_s = 0.0

    def _consigne_inactive(self, timestamp_s: float) -> ConsigneIA:
        return ConsigneIA(
            timestamp_s=timestamp_s,
            sequence=self._sequence,
            actif=False,
            roulis_rad=0.0,
            tangage_rad=0.0,
            lacet_rad_s=0.0,
            poussee_norm=0.0,
            source=self.source,
        )

    def calculer_consigne(self, telemetrie: TelemetrieIA) -> ConsigneIA:
        """Génère une consigne de descente contrôlée et se désactive près du sol."""
        self._sequence += 1

        if not _telemetrie_est_valide(telemetrie):
            ts = (
                telemetrie.timestamp_s
                if isinstance(telemetrie.timestamp_s, (int, float))
                and math.isfinite(telemetrie.timestamp_s)
                else self._dernier_timestamp_valide_s
            )
            return self._consigne_inactive(ts)

        self._dernier_timestamp_valide_s = telemetrie.timestamp_s

        if (
            telemetrie.etat_securite != EtatSecurite.ARME
            or telemetrie.defaut_actif != TypePanne.AUCUNE
        ):
            return self._consigne_inactive(telemetrie.timestamp_s)

        if telemetrie.altitude_m <= self.seuil_coupure_sol_m:
            return self._consigne_inactive(telemetrie.timestamp_s)

        erreur_vz = self.vitesse_descente_cible_m_s - telemetrie.vitesse_z_m_s
        poussee = _borner(
            self.poussee_equilibre_norm + self.kp_vz * erreur_vz,
            self.poussee_min_norm,
            self.poussee_max_norm,
        )
        return ConsigneIA(
            timestamp_s=telemetrie.timestamp_s,
            sequence=self._sequence,
            actif=True,
            roulis_rad=0.0,
            tangage_rad=0.0,
            lacet_rad_s=0.0,
            poussee_norm=poussee,
            source=self.source,
        )

    def __call__(self, telemetrie: TelemetrieIA) -> ConsigneIA:
        return self.calculer_consigne(telemetrie)


def executer_ia_isolee(
    agent: AgentIAProtocole | Callable[[TelemetrieIA], ConsigneIA],
    telemetrie: TelemetrieIA,
) -> ConsigneIA | None:
    """Exécute un agent IA dans un garde-fou : capture toute exception et renvoie None.

    Garantit qu'une défaillance interne d'un module IA ne peut jamais interrompre
    la boucle de vol ou de simulation.
    """
    try:
        if hasattr(agent, "calculer_consigne") and callable(agent.calculer_consigne):
            resultat = agent.calculer_consigne(telemetrie)
        elif callable(agent):
            resultat = agent(telemetrie)
        else:
            return None
    except Exception:
        return None

    if not isinstance(resultat, ConsigneIA):
        return None
    return resultat
