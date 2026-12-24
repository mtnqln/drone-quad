"""Package software.ia — pilotes haut niveau (simulation/V2) et diagnostic hors-ligne.

En V1, aucune fonction IA n'est embarquée sur le contrôleur de vol (demande 0002).
Séparation stricte : consomme uniquement TelemetrieIA (ou journaux gyro hors-ligne)
et émet uniquement ConsigneIA, sans aucun accès à software.vol ni aux moteurs.
"""
from software.ia.agents_fautifs import (
    AgentIACrash,
    AgentIAExtreme,
    AgentIAFige,
    AgentIANaN,
)
from software.ia.diagnostic_vibrations import (
    AnalyseurVibrations,
    ResultatDiagnosticVibrations,
)
from software.ia.pilote_haut_niveau import (
    PiloteAtterrissageDouxIA,
    PiloteStationnaireIA,
    executer_ia_isolee,
)

__all__ = [
    "AgentIACrash",
    "AgentIAExtreme",
    "AgentIAFige",
    "AgentIANaN",
    "AnalyseurVibrations",
    "PiloteAtterrissageDouxIA",
    "PiloteStationnaireIA",
    "ResultatDiagnosticVibrations",
    "executer_ia_isolee",
]
