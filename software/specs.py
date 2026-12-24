"""Lecture unique des spécifications partagées dans partage/interfaces/.

Toute valeur physique ou logicielle consommée par software/ est lue depuis
les YAML de partage/interfaces/ avec conversion explicite en unités SI et
conservation de la provenance (statut, source).
"""
from dataclasses import dataclass
from pathlib import Path
import math
import yaml

RACINE_PROJET = Path(__file__).resolve().parent.parent
GRAVITE_M_S2 = 9.81

_ORDRE_CONFIANCE = ("a_definir", "hypothese", "calcule", "exigence", "mesure")


def _statut_conservateur(*statuts: str) -> str:
    """Retourne le niveau de confiance le moins confirmé parmi des entrées combinées."""
    rang = {s: i for i, s in enumerate(_ORDRE_CONFIANCE)}
    return min(statuts, key=lambda s: rang.get(s, 0))


@dataclass(frozen=True)
class ModeleSpecs:
    """Paramètres consolidés du drone en unités SI, avec traçabilité."""

    # Géométrie (chassis.yaml)
    empattement_m: float
    rayon_moteur_m: float
    distance_moteurs_voisins_m: float
    garde_au_sol_m: float
    poussee_max_chassis_N: float
    temperature_max_embase_C: float
    premier_mode_vibration_hz: float
    motif_controleur_vol_mm: tuple[float, float]

    # Masses (chassis.yaml + electronique.yaml)
    masse_chassis_kg: float
    masse_visserie_kg: float
    masse_un_moteur_kg: float
    masse_helices_totale_kg: float
    masse_esc_totale_kg: float
    masse_batterie_kg: float
    masse_divers_kg: float
    masse_totale_kg: float

    # Propulsion & alimentation (electronique.yaml)
    poussee_max_moteur_N: float
    ratio_poussee_poids: float
    diametre_helice_m: float
    tension_nominale_V: float
    capacite_min_mAh: float
    courant_continu_esc_A: float
    protocole_esc: str
    controleur_vol: str
    bus_recepteur: str

    # Software (software.yaml)
    pile_logicielle: str
    filtre_coupe_bande_hz: float
    timeout_failsafe_radio_s: float
    timeout_superviseur_ia_s: float
    capteurs_vol: tuple[str, ...]
    ia_active_v1: bool

    # Grandeurs dérivées (calculées sur la base des masses/géométrie YAML)
    inertie_kg_m2: tuple[float, float, float]  # (Ixx, Iyy, Izz)
    bras_levier_xy_m: float  # R / sqrt(2)

    # Provenance : nom -> (statut, source)
    provenance: dict[str, tuple[str, str]]


def _charger_yaml(racine: Path, partie: str) -> dict:
    chemin = racine / "partage" / "interfaces" / f"{partie}.yaml"
    return yaml.safe_load(chemin.read_text(encoding="utf-8"))["specs"]


def _calculer_inertie_quad_x(
    rayon_moteur_m: float,
    masse_centrale_kg: float,
    masse_bout_bras_kg: float,
    masse_esc_unitaire_kg: float,
) -> tuple[float, float, float]:
    """Estime (Ixx, Iyy, Izz) d'un quad en X par décomposition géométrique.

    Modèle analytique transparent (statut 'calcule' sur entrées 'hypothese'/'calcule') :
    - Corps central (plaque + visserie + batterie + électronique centrale) assimilé
      à un cylindre plat de rayon r_c = 0.065 m et hauteur h_c = 0.045 m.
    - 4 ensembles moteur + 1/4 hélices aux extrémités des bras à distance R,
      angles 45/135/225/315° (coordonnées |x| = |y| = R / sqrt(2)).
    - 4 ESC placés à mi-bras (r_esc = 0.55 * R) sur les 4 bras.
    """
    r_c = 0.065
    h_c = 0.045
    ixx_c = masse_centrale_kg * (3.0 * r_c**2 + h_c**2) / 12.0
    izz_c = 0.5 * masse_centrale_kg * r_c**2

    bras_xy = rayon_moteur_m / math.sqrt(2.0)
    r_esc_xy = 0.55 * bras_xy
    r_esc = 0.55 * rayon_moteur_m

    ixx_bras = 4.0 * (masse_bout_bras_kg * bras_xy**2 + masse_esc_unitaire_kg * r_esc_xy**2)
    izz_bras = 4.0 * (masse_bout_bras_kg * rayon_moteur_m**2 + masse_esc_unitaire_kg * r_esc**2)

    ixx = ixx_c + ixx_bras
    iyy = ixx  # symétrie Quad-X
    izz = izz_c + izz_bras
    return (ixx, iyy, izz)


def charger_specs(racine: Path | None = None) -> ModeleSpecs:
    """Charge et valide les spécifications depuis partage/interfaces/*.yaml."""
    base = Path(racine) if racine is not None else RACINE_PROJET
    ch = _charger_yaml(base, "chassis")
    el = _charger_yaml(base, "electronique")
    sw = _charger_yaml(base, "software")

    empattement_m = float(ch["geometrie"]["empattement"]["valeur"]) * 1e-3
    rayon_moteur_m = float(ch["geometrie"]["rayon_moteur"]["valeur"]) * 1e-3
    distance_voisins_m = float(ch["geometrie"]["distance_moteurs_voisins"]["valeur"]) * 1e-3
    garde_au_sol_m = float(ch["geometrie"]["garde_au_sol"]["valeur"]) * 1e-3
    poussee_max_chassis_N = float(ch["moteur"]["poussee_max_verifiee"]["valeur"])
    temp_max_C = float(ch["moteur"]["temperature_max_embase"]["valeur"])
    premier_mode_hz = float(ch["vibrations"]["premier_mode"]["valeur"])
    motif_fc = tuple(float(v) for v in ch["carte"]["motif_controleur_vol"]["valeur"])

    masse_chassis_kg = float(ch["masse"]["chassis_imprime"]["valeur"]) * 1e-3
    masse_visserie_kg = float(ch["masse"]["visserie"]["valeur"]) * 1e-3
    masse_un_moteur_kg = float(el["moteur"]["masse"]["valeur"]) * 1e-3
    masse_helices_totale_kg = float(el["helice"]["masse_totale"]["valeur"]) * 1e-3
    masse_esc_totale_kg = float(el["esc"]["masse_totale"]["valeur"]) * 1e-3
    masse_batterie_kg = float(el["batterie"]["masse"]["valeur"]) * 1e-3
    masse_divers_kg = float(el["divers"]["masse_cablage_et_cartes"]["valeur"]) * 1e-3

    masse_totale_kg = (
        masse_chassis_kg
        + masse_visserie_kg
        + 4.0 * masse_un_moteur_kg
        + masse_helices_totale_kg
        + masse_esc_totale_kg
        + masse_batterie_kg
        + masse_divers_kg
    )

    poussee_max_moteur_N = float(el["moteur"]["poussee_max"]["valeur"]) * 1e-3 * GRAVITE_M_S2
    ratio_poussee_poids = (4.0 * poussee_max_moteur_N) / (masse_totale_kg * GRAVITE_M_S2)
    diametre_helice_m = float(el["helice"]["diametre"]["valeur"]) * 1e-3
    tension_nominale_V = float(el["batterie"]["tension_nominale"]["valeur"])
    capacite_min_mAh = float(el["batterie"]["capacite_min"]["valeur"])
    courant_continu_esc_A = float(el["esc"]["courant_continu"]["valeur"])
    protocole_esc = str(el["esc"]["protocole"]["valeur"])
    controleur_vol = str(el["calcul"]["controleur_vol"]["valeur"])
    bus_recepteur = str(el["calcul"]["bus_recepteur"]["valeur"])

    pile_logicielle = str(sw["vol"]["pile_logicielle"]["valeur"])
    filtre_notch_hz = float(sw["vol"]["filtre_coupe_bande"]["valeur"])
    timeout_failsafe_radio_s = float(sw["vol"]["timeout_failsafe_radio"]["valeur"])
    timeout_superviseur_ia_s = float(sw["ia"]["timeout_superviseur"]["valeur"])
    capteurs_vol = tuple(str(c) for c in sw["vol"]["capteurs"]["valeur"])
    ia_fonctions = sw["ia"]["fonctions"]["valeur"] or []
    ia_active_v1 = len(ia_fonctions) > 0

    masse_centrale_kg = masse_chassis_kg + masse_visserie_kg + masse_batterie_kg + masse_divers_kg
    masse_bout_bras_kg = masse_un_moteur_kg + 0.25 * masse_helices_totale_kg
    inertie = _calculer_inertie_quad_x(
        rayon_moteur_m=rayon_moteur_m,
        masse_centrale_kg=masse_centrale_kg,
        masse_bout_bras_kg=masse_bout_bras_kg,
        masse_esc_unitaire_kg=0.25 * masse_esc_totale_kg,
    )

    statut_masse = _statut_conservateur(
        ch["masse"]["chassis_imprime"]["statut"],
        ch["masse"]["visserie"]["statut"],
        el["moteur"]["masse"]["statut"],
        el["helice"]["masse_totale"]["statut"],
        el["esc"]["masse_totale"]["statut"],
        el["batterie"]["masse"]["statut"],
        el["divers"]["masse_cablage_et_cartes"]["statut"],
    )

    provenance: dict[str, tuple[str, str]] = {
        "empattement_m": (ch["geometrie"]["empattement"]["statut"], ch["geometrie"]["empattement"]["source"]),
        "rayon_moteur_m": (ch["geometrie"]["rayon_moteur"]["statut"], ch["geometrie"]["rayon_moteur"]["source"]),
        "poussee_max_chassis_N": (
            ch["moteur"]["poussee_max_verifiee"]["statut"],
            ch["moteur"]["poussee_max_verifiee"]["source"],
        ),
        "premier_mode_vibration_hz": (
            ch["vibrations"]["premier_mode"]["statut"],
            ch["vibrations"]["premier_mode"]["source"],
        ),
        "masse_totale_kg": (statut_masse, "somme chassis.yaml + electronique.yaml"),
        "poussee_max_moteur_N": (el["moteur"]["poussee_max"]["statut"], el["moteur"]["poussee_max"]["source"]),
        "tension_nominale_V": (el["batterie"]["tension_nominale"]["statut"], el["batterie"]["tension_nominale"]["source"]),
        "filtre_coupe_bande_hz": (
            sw["vol"]["filtre_coupe_bande"]["statut"],
            sw["vol"]["filtre_coupe_bande"]["source"],
        ),
        "timeout_failsafe_radio_s": (
            sw["vol"]["timeout_failsafe_radio"]["statut"],
            sw["vol"]["timeout_failsafe_radio"]["source"],
        ),
        "timeout_superviseur_ia_s": (
            sw["ia"]["timeout_superviseur"]["statut"],
            sw["ia"]["timeout_superviseur"]["source"],
        ),
        "inertie_kg_m2": ("calcule", "software/specs.py::_calculer_inertie_quad_x (entrées hypothese/calcule)"),
    }

    return ModeleSpecs(
        empattement_m=empattement_m,
        rayon_moteur_m=rayon_moteur_m,
        distance_moteurs_voisins_m=distance_voisins_m,
        garde_au_sol_m=garde_au_sol_m,
        poussee_max_chassis_N=poussee_max_chassis_N,
        temperature_max_embase_C=temp_max_C,
        premier_mode_vibration_hz=premier_mode_hz,
        motif_controleur_vol_mm=(motif_fc[0], motif_fc[1]),
        masse_chassis_kg=masse_chassis_kg,
        masse_visserie_kg=masse_visserie_kg,
        masse_un_moteur_kg=masse_un_moteur_kg,
        masse_helices_totale_kg=masse_helices_totale_kg,
        masse_esc_totale_kg=masse_esc_totale_kg,
        masse_batterie_kg=masse_batterie_kg,
        masse_divers_kg=masse_divers_kg,
        masse_totale_kg=masse_totale_kg,
        poussee_max_moteur_N=poussee_max_moteur_N,
        ratio_poussee_poids=ratio_poussee_poids,
        diametre_helice_m=diametre_helice_m,
        tension_nominale_V=tension_nominale_V,
        capacite_min_mAh=capacite_min_mAh,
        courant_continu_esc_A=courant_continu_esc_A,
        protocole_esc=protocole_esc,
        controleur_vol=controleur_vol,
        bus_recepteur=bus_recepteur,
        pile_logicielle=pile_logicielle,
        filtre_coupe_bande_hz=filtre_notch_hz,
        timeout_failsafe_radio_s=timeout_failsafe_radio_s,
        timeout_superviseur_ia_s=timeout_superviseur_ia_s,
        capteurs_vol=capteurs_vol,
        ia_active_v1=ia_active_v1,
        inertie_kg_m2=inertie,
        bras_levier_xy_m=rayon_moteur_m / math.sqrt(2.0),
        provenance=provenance,
    )
