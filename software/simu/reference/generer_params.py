#!/usr/bin/env python3
"""Génère `software/simu/src/params_generes.rs` pour les deux drones.

Chaque valeur vient de `software/specs.py` (donc des YAML de `partage/interfaces/`)
ou des valeurs par défaut du modèle Python (`ParametresDynamique`, `ConfigCapteurs`).
Rien n'est écrit à la main. Le fichier est affiché sur la sortie standard ;
`--ecrire` le remplace. Un test Rust compare les deux et échoue si le fichier
n'est plus à jour.

Usage, depuis n'importe où :
    python3 -B software/simu/reference/generer_params.py            # affiche
    python3 -B software/simu/reference/generer_params.py --ecrire   # met à jour
"""
from __future__ import annotations

import sys
from pathlib import Path

RACINE = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(RACINE))

from software.contrats import MOTEURS_QUAD_X  # noqa: E402
from software.simulation.capteurs import ConfigCapteurs  # noqa: E402
from software.simulation.modele import ParametresDynamique  # noqa: E402
from software.specs import DRONES, GRAVITE_M_S2, charger_specs, find_drones  # noqa: E402

CIBLE = RACINE / "software" / "simu" / "src" / "params_generes.rs"


def nombre(x: float) -> str:
    """Écrit un flottant Rust qui se relit exactement (repr Python = plus court aller-retour)."""
    texte = repr(float(x))
    if texte in ("inf", "-inf", "nan"):
        raise ValueError(f"valeur non finie : {texte}")
    return texte


def liste(valeurs) -> str:
    return "[" + ", ".join(nombre(v) for v in valeurs) + "]"


def nom_constante(drone: str) -> str:
    """Rust constant name of a drone: grand-drone -> GRAND_DRONE."""
    return drone.upper().replace("-", "_")


def constante_rust(nom_const: str, drone: str, racine: Path | None = None) -> str:
    specs = charger_specs(drone) if racine is None else charger_specs(drone, racine=racine)
    dyn = ParametresDynamique.depuis_specs(specs)
    cap = ConfigCapteurs.depuis_specs(specs)
    statuts = dict(dyn.statuts_parametres)
    statuts.update(cap.statuts_parametres)
    lignes_statuts = "\n".join(
        f'        ("{cle}", "{valeur}"),' for cle, valeur in sorted(statuts.items())
    )
    bat = specs.batterie
    batterie_rust = (
        "BatteryLimits {\n"
        f"        valid_min_v: {nombre(bat.valid_min_v)},\n"
        f"        valid_max_v: {nombre(bat.valid_max_v)},\n"
        f"        arm_min_v: {nombre(bat.arm_min_v)},\n"
        f"        warn_v: {nombre(bat.warn_v)},\n"
        f"        limit_v: {nombre(bat.limit_v)},\n"
        f"        throttle_floor: {nombre(bat.throttle_floor)},\n"
        "    }"
    )
    champs = [
        ("masse_totale_kg", nombre(dyn.masse_kg)),
        ("inertie_kg_m2", liste(dyn.inertie_kg_m2)),
        ("bras_levier_xy_m", nombre(dyn.bras_levier_xy_m)),
        ("poussee_max_moteur_n", nombre(dyn.poussee_max_moteur_N)),
        ("poussee_max_chassis_n", nombre(dyn.poussee_max_chassis_N)),
        ("constante_temps_moteur_s", nombre(dyn.constante_temps_moteur_s)),
        ("ratio_couple_poussee_m", nombre(dyn.ratio_couple_poussee_m)),
        ("trainee_lineaire_n_s_m", nombre(dyn.trainee_lineaire_N_s_m)),
        ("amortissement_angulaire", nombre(dyn.amortissement_angulaire_N_m_s_rad)),
        ("premier_mode_vibration_hz", nombre(cap.frequence_vibration_hz)),
        ("amplitude_vibration_gyro_rad_s", nombre(cap.amplitude_vibration_gyro_rad_s)),
        ("amplitude_vibration_accel_m_s2", nombre(cap.amplitude_vibration_accel_m_s2)),
        ("bruit_gyro_rad_s", nombre(cap.bruit_gyro_rad_s)),
        ("bruit_accel_m_s2", nombre(cap.bruit_accel_m_s2)),
        ("ponderation_vibration_gyro", liste(cap.ponderation_axes_vibration_gyro)),
        ("ponderation_vibration_accel", liste(cap.ponderation_axes_vibration_accel)),
        ("ratio_poussee_poids", nombre(specs.ratio_poussee_poids)),
        ("filtre_coupe_bande_hz", nombre(specs.filtre_coupe_bande_hz)),
        ("tension_nominale_v", nombre(specs.tension_nominale_V)),
        ("timeout_failsafe_radio_s", nombre(specs.timeout_failsafe_radio_s)),
        ("timeout_superviseur_ia_s", nombre(specs.timeout_superviseur_ia_s)),
        ("rotation_stationnaire_hz", liste(specs.rotation_stationnaire_hz)),
        ("fraction_descente", nombre(specs.fraction_descente)),
        ("batterie", batterie_rust),
    ]
    corps = "\n".join(f"    {cle}: {val}," for cle, val in champs)
    return (
        f'pub const {nom_const}: ParamsDrone = ParamsDrone {{\n'
        f'    nom: "{drone}",\n{corps}\n'
        f"    statuts: &[\n{lignes_statuts}\n    ],\n}};\n"
    )


def generer(racine: Path | None = None) -> str:
    drones = DRONES if racine is None else find_drones(racine)
    signes = {
        "SIGNES_ROULIS": [m.signe_roulis for m in MOTEURS_QUAD_X],
        "SIGNES_TANGAGE": [m.signe_tangage for m in MOTEURS_QUAD_X],
        "SIGNES_LACET": [m.signe_lacet for m in MOTEURS_QUAD_X],
    }
    morceaux = [
        "// FICHIER GÉNÉRÉ par software/simu/reference/generer_params.py : ne pas modifier.\n"
        "// Sources : software/specs.py, partage/interfaces/*.yaml et valeurs par défaut\n"
        "// de software/simulation/modele.py et capteurs.py.\n"
        "use crate::params::ParamsDrone;\n"
        "use controle::battery::BatteryLimits;\n\n"
        f"pub const GRAVITE_M_S2: f64 = {nombre(GRAVITE_M_S2)};\n\n"
        "/// Signe de chaque moteur (M1..M4) sur le couple de roulis, de tangage et de lacet.\n"
    ]
    for cle, valeurs in signes.items():
        morceaux.append(f"pub const {cle}: [f64; 4] = {liste(valeurs)};\n")
    morceaux.append("\n")
    for drone in drones:
        morceaux.append(constante_rust(nom_constante(drone), drone, racine=racine))
        morceaux.append("\n")
    references = ", ".join(f"&{nom_constante(drone)}" for drone in drones)
    morceaux.append(f"pub const TOUS: [&ParamsDrone; {len(drones)}] = [{references}];\n")
    return "".join(morceaux)


if __name__ == "__main__":
    texte = generer()
    if "--ecrire" in sys.argv[1:]:
        CIBLE.write_text(texte, encoding="utf-8")
        print(f"écrit : {CIBLE.relative_to(RACINE)}")
    else:
        sys.stdout.write(texte)
