"""Lecture unique des spécifications partagées dans partage/interfaces/.

Toute valeur physique ou logicielle consommée par software/ est lue depuis
les YAML de partage/interfaces/ avec conversion explicite en unités SI et
conservation de la provenance (statut, source).
"""
from dataclasses import dataclass
from pathlib import Path
import argparse
import math
import yaml

RACINE_PROJET = Path(__file__).resolve().parent.parent


def find_drones(racine: Path) -> tuple[str, ...]:
    """Drone names from partage/interfaces: grand-drone (the root YAML files) first,
    then each subfolder name in sorted order."""
    interfaces = racine / "partage" / "interfaces"
    return ("grand-drone", *(d.name for d in sorted(interfaces.iterdir()) if d.is_dir()))


DRONES = find_drones(RACINE_PROJET)
GRAVITE_M_S2 = 9.81

_ORDRE_CONFIANCE = ("a_definir", "hypothese", "calcule", "exigence", "mesure")


def _statut_conservateur(*statuts: str) -> str:
    """Retourne le niveau de confiance le moins confirmé parmi des entrées combinées."""
    rang = {s: i for i, s in enumerate(_ORDRE_CONFIANCE)}
    return min(statuts, key=lambda s: rang.get(s, 0))


@dataclass(frozen=True)
class LimitesBatterie:
    """Per-drone low-battery voltage and throttle ceiling assumptions (not verified on hardware)."""

    valid_min_v: float
    valid_max_v: float
    arm_min_v: float
    warn_v: float
    limit_v: float
    throttle_floor: float


@dataclass(frozen=True)
class ModeleSpecs:
    """Paramètres consolidés du drone en unités SI, avec traçabilité."""

    drone: str
    rotation_stationnaire_hz: tuple[float, float]
    frequences_rejeu_hz: tuple[float, ...]
    essai_rpm_hz: float
    fraction_descente: float
    batterie: LimitesBatterie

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
    courant_continu_esc_A: float | None
    protocole_esc: str | None
    controleur_vol: str | None
    bus_recepteur: str | None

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


class _StrictYamlLoader(yaml.SafeLoader):
    """YAML SafeLoader that rejects duplicate mapping keys instead of silently overwriting."""


def _construct_mapping_no_dups(loader: yaml.SafeLoader, node: yaml.MappingNode, deep: bool = False):
    mapping = {}
    for key_node, value_node in node.value:
        key = loader.construct_object(key_node, deep=deep)
        if key in mapping:
            raise ValueError(f"Duplicate YAML key: {key!r}")
        mapping[key] = loader.construct_object(value_node, deep=deep)
    return mapping


_StrictYamlLoader.add_constructor(
    yaml.resolver.BaseResolver.DEFAULT_MAPPING_TAG,
    _construct_mapping_no_dups,
)


def _charger_yaml_strict(texte: str, *, verifier_cles: bool = False) -> dict:
    if verifier_cles:
        for lineno, raw in enumerate(texte.splitlines(), 1):
            line = raw.split("#", 1)[0]
            if not line.strip():
                continue
            if ":" not in line:
                raise ValueError(f"Malformed profil.yaml line {lineno}: {raw!r}")
            raw_key = line.split(":", 1)[0]
            if raw_key.lstrip() != raw_key.strip():
                raise ValueError(f"Malformed YAML key (space before ':') at line {lineno}: {raw!r}")
    data = yaml.load(texte, Loader=_StrictYamlLoader)
    if not isinstance(data, dict):
        raise ValueError("Expected a YAML mapping")
    return data


def _charger_yaml(racine: Path, partie: str) -> dict:
    chemin = racine / "partage" / "interfaces" / f"{partie}.yaml"
    return _charger_yaml_strict(chemin.read_text(encoding="utf-8"))["specs"]


def _calculer_inertie_quad_x(
    rayon_moteur_m: float,
    masse_centrale_kg: float,
    masse_bout_bras_kg: float,
    masse_esc_unitaire_kg: float,
    r_c: float,
    h_c: float,
    position_esc: float,
) -> tuple[float, float, float]:
    """Estime (Ixx, Iyy, Izz) d'un quad en X par décomposition géométrique.

    Modèle analytique transparent (statut 'calcule' sur entrées 'hypothese'/'calcule') :
    - Corps central (plaque + visserie + batterie + électronique centrale) assimilé
      à un cylindre plat.
    - 4 ensembles moteur + 1/4 hélices aux extrémités des bras à distance R,
      angles 45/135/225/315° (coordonnées |x| = |y| = R / sqrt(2)).
    - Masse ESC répartie symétriquement selon le profil.
    """
    ixx_c = masse_centrale_kg * (3.0 * r_c**2 + h_c**2) / 12.0
    izz_c = 0.5 * masse_centrale_kg * r_c**2

    bras_xy = rayon_moteur_m / math.sqrt(2.0)
    r_esc_xy = position_esc * bras_xy
    r_esc = position_esc * rayon_moteur_m

    ixx_bras = 4.0 * (masse_bout_bras_kg * bras_xy**2 + masse_esc_unitaire_kg * r_esc_xy**2)
    izz_bras = 4.0 * (masse_bout_bras_kg * rayon_moteur_m**2 + masse_esc_unitaire_kg * r_esc**2)

    ixx = ixx_c + ixx_bras
    iyy = ixx  # symétrie Quad-X
    izz = izz_c + izz_bras
    return (ixx, iyy, izz)


def drone_cli() -> str:
    parser = argparse.ArgumentParser()
    parser.add_argument("drone", nargs="?", choices=DRONES, default=DRONES[0])
    return parser.parse_args().drone


def _profil(drone: str, racine: Path | None = None) -> dict:
    chemin = (
        racine / "software" / drone / "profil.yaml"
        if racine is not None
        else Path(__file__).parent / drone / "profil.yaml"
    )
    return _charger_yaml_strict(chemin.read_text(encoding="utf-8"), verifier_cles=True)


def _valider_flash_tag(drone: str, profil: dict) -> str:
    tag = profil.get("flash_tag")
    if not isinstance(tag, str) or len(tag) != 4 or not all(0x21 <= ord(c) <= 0x7E for c in tag):
        raise ValueError(
            f"Invalid or missing flash_tag for {drone}: expected 4 printable ASCII bytes, got {tag!r}"
        )
    return tag


def verifier_flash_tags(racine: Path) -> dict[str, str]:
    """Validate every drone's flash_tag and ensure no two drones share the same tag."""
    drones = find_drones(racine)
    seen: dict[str, str] = {}
    tags: dict[str, str] = {}
    for d in drones:
        tag = _valider_flash_tag(d, _profil(d, racine))
        if tag in seen:
            raise ValueError(f"Duplicate flash_tag {tag!r} shared by {seen[tag]!r} and {d!r}")
        seen[tag] = d
        tags[d] = tag
    return tags


def charger_specs(drone: str | Path = "grand-drone", racine: Path | None = None) -> ModeleSpecs:
    """Accepte aussi l'ancien appel charger_specs(Path(...))."""
    if isinstance(drone, Path):
        racine, drone = drone, DRONES[0]
    base = Path(racine) if racine is not None else RACINE_PROJET
    drones = find_drones(base) if racine is not None else DRONES
    if drone not in drones:
        raise ValueError(f"Drone inconnu : {drone}")
    verifier_flash_tags(base)
    prefixe = "" if drone == drones[0] else f"{drone}/"
    ch = _charger_yaml(base, prefixe + "chassis")
    el = _charger_yaml(base, prefixe + "electronique")
    sw = _charger_yaml(base, prefixe + "software")
    profil = _profil(drone, base)
    # Délais communs du contrôleur V1 tant que le profil ne les spécialise pas.
    commun = _charger_yaml(base, "software") if prefixe else sw
    radio = sw["vol"].get("timeout_failsafe_radio", commun["vol"]["timeout_failsafe_radio"])
    ia = sw["ia"].get("timeout_superviseur", commun["ia"]["timeout_superviseur"])

    empattement_m = float(ch["geometrie"]["empattement"]["valeur"]) * 1e-3
    rayon_moteur_m = float(ch["geometrie"]["rayon_moteur"]["valeur"]) * 1e-3
    distance = ch["geometrie"].get("distance_moteurs_voisins", {}).get("valeur")
    distance_voisins_m = empattement_m / math.sqrt(2) if distance is None else float(distance) * 1e-3
    corps = profil
    echelle = 1.0
    if profil.get("corps_a_echelle"):
        corps = _profil(drones[0], racine)
        reference = _charger_yaml(base, "chassis")["geometrie"]["empattement"]["valeur"]
        echelle = ch["geometrie"]["empattement"]["valeur"] / reference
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
    courant = el["esc"].get("courant_continu", {}).get("valeur")
    courant_continu_esc_A = None if courant is None else float(courant)
    protocole_esc = el["esc"]["protocole"]["valeur"]
    controleur_vol = el["calcul"]["controleur_vol"]["valeur"]
    bus_recepteur = el["calcul"].get("bus_recepteur", {}).get("valeur")

    pile_logicielle = sw["vol"]["pile_logicielle"]["valeur"]
    filtre = sw["vol"]["filtre_coupe_bande"]["valeur"]
    filtre_notch_hz = premier_mode_hz if filtre == "premier_mode" else float(filtre)
    rotation = ch["vibrations"]["rotation_stationnaire"]
    bas, haut = map(float, rotation["valeur"])
    if not 0 < bas < haut < 500:
        raise ValueError("Plage de rotation incompatible avec le banc à 1 kHz")
    essai = profil.get("essai_hz", (bas + haut) / 2)
    if "facteurs_essai" in profil:
        frequences = tuple(premier_mode_hz * k for k in profil["facteurs_essai"])
    else:
        plage = ch["vibrations"]["plage_premier_mode"]["valeur"]
        frequences = (plage[0], premier_mode_hz, essai, plage[1], haut)
    timeout_failsafe_radio_s = float(radio["valeur"])
    timeout_superviseur_ia_s = float(ia["valeur"])
    fraction_descente = float(profil["fraction_descente"])
    if not 0.0 < fraction_descente < 1.0:
        raise ValueError(f"Invalid fraction_descente: {fraction_descente}")
    bat = profil["batterie"]
    batterie = LimitesBatterie(
        valid_min_v=float(bat["valid_min_v"]),
        valid_max_v=float(bat["valid_max_v"]),
        arm_min_v=float(bat["arm_min_v"]),
        warn_v=float(bat["warn_v"]),
        limit_v=float(bat["limit_v"]),
        throttle_floor=float(bat["throttle_floor"]),
    )
    if not (
        0.0 < batterie.valid_min_v < batterie.limit_v < batterie.warn_v < batterie.arm_min_v < batterie.valid_max_v
        and 0.2 < batterie.throttle_floor < 1.0
    ):
        raise ValueError(f"Invalid battery limits for {drone}: {batterie}")
    capteurs_vol = tuple(str(c) for c in sw["vol"]["capteurs"]["valeur"])
    ia_fonctions = sw["ia"]["fonctions"]["valeur"] or []
    ia_active_v1 = len(ia_fonctions) > 0

    masse_centrale_kg = masse_chassis_kg + masse_visserie_kg + masse_batterie_kg + masse_divers_kg
    masse_bout_bras_kg = masse_un_moteur_kg + 0.25 * masse_helices_totale_kg
    inertie = _calculer_inertie_quad_x(
        r_c=corps["rayon_corps_m"] * echelle,
        h_c=corps["hauteur_corps_m"] * echelle,
        position_esc=profil["position_esc_sur_bras"],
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
        "rotation_stationnaire_hz": (rotation["statut"], rotation["source"]),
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
            radio["statut"],
            radio["source"],
        ),
        "timeout_superviseur_ia_s": (
            ia["statut"],
            ia["source"],
        ),
        "inertie_kg_m2": ("calcule", "software/specs.py::_calculer_inertie_quad_x (entrées hypothese/calcule)"),
    }

    return ModeleSpecs(
        drone=drone, rotation_stationnaire_hz=(bas, haut),
        frequences_rejeu_hz=frequences, essai_rpm_hz=essai,
        fraction_descente=fraction_descente,
        batterie=batterie,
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


if __name__ == "__main__":
    # Numeric arguments of the Rust bench. The first drone (root interface files)
    # keeps the historical default band; every other drone passes its own band.
    specs = charger_specs(drone_cli())
    bande = () if specs.drone == DRONES[0] else specs.rotation_stationnaire_hz
    print(specs.essai_rpm_hz, *bande)
