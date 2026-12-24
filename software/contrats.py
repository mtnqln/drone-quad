"""Contrats de données partagés entre software/vol, software/simulation et software/ia.

Convention de repère (repère corps FLU, main droite) :
- +X : avant (aligné sur chassis.geometrie.rayon_moteur.note : '+X = avant')
- +Y : gauche
- +Z : haut (altitude z >= 0 au-dessus du sol)
- Roulis (roll, autour de +X) : positif = côté droit vers le bas, côté gauche vers le haut
- Tangage (pitch, autour de +Y) : positif = nez vers le bas
- Lacet (yaw, autour de +Z) : positif = rotation antihoraire (CCW) vue de dessus

Numérotation moteurs Betaflight Quad-X (props-in), cohérente avec
chassis.geometrie.rayon_moteur (bras à 45/135/225/315°, +X = avant) :
- M1 (index 0) : Arrière-Droit  (225°, x < 0, y < 0), rotation CW  -> couple réaction +Z (+1)
- M2 (index 1) : Avant-Droit    (315°, x > 0, y < 0), rotation CCW -> couple réaction -Z (-1)
- M3 (index 2) : Arrière-Gauche (135°, x < 0, y > 0), rotation CCW -> couple réaction -Z (-1)
- M4 (index 3) : Avant-Gauche   ( 45°, x > 0, y > 0), rotation CW  -> couple réaction +Z (+1)
"""
from dataclasses import dataclass
from enum import Enum


class EtatSecurite(Enum):
    """Machine à états de sécurité du contrôleur de vol."""

    DESARME = "desarme"
    ARME = "arme"
    FAILSAFE_DESCENTE = "failsafe_descente"
    FAILSAFE_COUPURE = "failsafe_coupure"
    ARRET_URGENCE = "arret_urgence"


class TypePanne(Enum):
    """Types d'anomalies détectables ou injectables en simulation."""

    AUCUNE = "aucune"
    PERTE_RADIO = "perte_radio"
    RADIO_INVALIDE = "radio_invalide"
    GYRO_FIGE = "gyro_fige"
    GYRO_PIC = "gyro_pic"
    GYRO_INVALIDE = "gyro_invalide"
    ACCEL_INVALIDE = "accel_invalide"
    IA_TIMEOUT = "ia_timeout"
    IA_INVALIDE = "ia_invalide"
    SURCHARGE_POUSSEE = "surcharge_poussee"


@dataclass(frozen=True)
class MoteurGeometrie:
    """Description géométrique et signe de mixage d'un moteur Quad-X."""

    numero_bf: int
    nom: str
    angle_deg: float
    sens_helice: str  # "CW" ou "CCW"
    signe_roulis: int
    signe_tangage: int
    signe_lacet: int


MOTEURS_QUAD_X: tuple[MoteurGeometrie, ...] = (
    MoteurGeometrie(1, "M1_AR_DROIT", 225.0, "CW", -1, +1, +1),
    MoteurGeometrie(2, "M2_AV_DROIT", 315.0, "CCW", -1, -1, -1),
    MoteurGeometrie(3, "M3_AR_GAUCHE", 135.0, "CCW", +1, +1, -1),
    MoteurGeometrie(4, "M4_AV_GAUCHE", 45.0, "CW", +1, -1, +1),
)


@dataclass(frozen=True)
class TrameRadio:
    """Trame reçue du récepteur radio (ex. i-BUS sur UART)."""

    timestamp_s: float
    lien_ok: bool
    armement: bool
    mode_ia: bool
    gaz: float  # [0.0, 1.0]
    roulis_rad: float  # consigne angle roulis (rad)
    tangage_rad: float  # consigne angle tangage (rad)
    lacet_rad_s: float  # consigne vitesse lacet (rad/s)
    rssi_pct: float = 100.0


@dataclass(frozen=True)
class MesureIMU:
    """Échantillon issu de la centrale inertielle (gyroscope + accéléromètre)."""

    timestamp_s: float
    gyro_rad_s: tuple[float, float, float]  # (gx, gy, gz) en repère corps FLU
    accel_m_s2: tuple[float, float, float]  # (ax, ay, az) force spécifique en repère corps FLU
    valide: bool = True


@dataclass(frozen=True)
class ConsigneIA:
    """Consigne haut niveau émise par software/ia vers le superviseur de software/vol.

    Séparation stricte : aucun accès aux moteurs, ESC ou signaux DShot.
    """

    timestamp_s: float
    sequence: int
    actif: bool
    roulis_rad: float
    tangage_rad: float
    lacet_rad_s: float
    poussee_norm: float  # [0.0, 1.0] consigne poussée collective normalisée
    source: str = "ia"


@dataclass(frozen=True)
class TelemetrieIA:
    """Instantané lecture seule transmis par software/vol vers software/ia."""

    timestamp_s: float
    etat_securite: EtatSecurite
    attitude_rad: tuple[float, float, float]  # (roll, pitch, yaw)
    vitesses_angulaires_rad_s: tuple[float, float, float]  # (p, q, r)
    altitude_m: float
    vitesse_z_m_s: float
    tension_batterie_V: float
    defaut_actif: TypePanne = TypePanne.AUCUNE


@dataclass(frozen=True)
class CommandeMoteurs:
    """Sortie normalisée DShot [0.0, 1.0] produite exclusivement par software/vol."""

    timestamp_s: float
    moteurs: tuple[float, float, float, float]  # (M1, M2, M3, M4) dans [0.0, 1.0]
    etat_securite: EtatSecurite
    source_consigne: str  # "DESARME", "RADIO", "IA_SUPERVISEE", "FAILSAFE"
    pannes_actives: tuple[TypePanne, ...] = (TypePanne.AUCUNE,)


@dataclass(frozen=True)
class EtatDrone:
    """État physique complet du drone en simulation (repère monde ENU / corps FLU)."""

    timestamp_s: float
    position_m: tuple[float, float, float]  # (x, y, z)
    vitesse_m_s: tuple[float, float, float]  # (vx, vy, vz)
    attitude_rad: tuple[float, float, float]  # (roll, pitch, yaw)
    vitesses_angulaires_rad_s: tuple[float, float, float]  # (p, q, r)
    poussees_moteurs_N: tuple[float, float, float, float]  # (f1, f2, f3, f4)
    au_sol: bool = True
