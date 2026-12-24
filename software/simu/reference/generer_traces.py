#!/usr/bin/env python3
"""Génère les traces de référence du simulateur Rust à partir du simulateur Python.

Le Python joue des vols de 0,1 à 1,2 s avec ses propres classes
(`DynamiqueQuadX`, `SimulateurCapteurs`, `ControleurVol`...) et note :
  - les ENTRÉES : commandes moteurs, bruit gaussien, phases de vibration ;
  - les SORTIES : état, force spécifique, mesures IMU, radio, scénarios,
    diagnostic de vibrations, consignes des agents d'aide.
Les tests Rust rejouent les mêmes entrées et comparent les sorties. Le bruit
vient donc de ces traces : on ne cherche pas à imiter le générateur de Python.

Entrées arrondies à 10 chiffres (commandes) ou 9 chiffres (bruit) AVANT d'être
utilisées par le Python : Python et Rust voient exactement les mêmes nombres.
Sorties écrites avec 15 chiffres significatifs.

Graines et paramètres : voir l'en-tête du fichier produit (lignes `#`).
Usage :  python3 -B software/simu/reference/generer_traces.py
Écrit :  software/simu/reference/traces/{grand-drone,petit-drone}.txt
"""
from __future__ import annotations

import math
import platform
import random
import sys
from dataclasses import replace
from pathlib import Path

import numpy as np

RACINE = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(RACINE))

from software.contrats import (  # noqa: E402
    CommandeMoteurs, ConsigneIA, EtatDrone, EtatSecurite, TelemetrieIA, TrameRadio, TypePanne,
)
from software.ia.agents_fautifs import AgentIAExtreme, AgentIAFige, AgentIANaN  # noqa: E402
from software.ia.diagnostic_vibrations import AnalyseurVibrations  # noqa: E402
from software.ia.pilote_haut_niveau import PiloteAtterrissageDouxIA, PiloteStationnaireIA  # noqa: E402
from software.simulation.capteurs import (  # noqa: E402
    ConfigCapteurs, InjecteurPannes, PanneProgrammee, SimulateurCapteurs,
)
from software.simulation.modele import (  # noqa: E402
    DynamiqueQuadX, ParametresDynamique, poussee_equilibre_norm,
)
from software.simulation.scenarios import executer_scenarios_physique  # noqa: E402
from software.specs import DRONES, charger_specs  # noqa: E402
from software.vol.controleur import ControleurVol  # noqa: E402

DT = 0.0025
SORTIE = Path(__file__).resolve().parent / "traces"


def g(x) -> str:
    """Sortie : 15 chiffres significatifs (bool -> 0/1)."""
    if isinstance(x, bool):
        return "1" if x else "0"
    return f"{float(x):.15g}"


def q10(x: float) -> float:
    return float(f"{x:.10g}")


class AleaTrace(random.Random):
    """Même graine que le Python habituel, mais enregistre les tirages gaussiens réduits.

    `gauss(mu, sigma)` renvoie `mu + sigma * z` avec z arrondi à 9 chiffres, et
    garde z : le Rust relit z et applique le même sigma.
    """

    def __init__(self, graine: int) -> None:
        super().__init__(graine)
        self.tirages: list[float] = []

    def gauss(self, mu: float = 0.0, sigma: float = 1.0) -> float:
        z = float(f"{super().gauss(0.0, 1.0):.9g}")
        self.tirages.append(z)
        return mu + sigma * z


def ligne_etat(e: EtatDrone, fs) -> str:
    v = [*e.position_m, *e.vitesse_m_s, *e.attitude_rad, *e.vitesses_angulaires_rad_s,
         *e.poussees_moteurs_N]
    return " ".join(g(x) for x in v) + f" {g(e.au_sol)} " + " ".join(g(x) for x in fs)


def rejouer_cas(specs, nom, *, n, ckpt, graine, etat0, commande_fn, params=None, config=None,
                pannes=(), radio_fn=None, tous_les_pas=False):
    """Joue un cas côté Python et renvoie les lignes de trace."""
    params = params or ParametresDynamique.depuis_specs(specs)
    config = config or ConfigCapteurs.depuis_specs(specs)
    injecteur = InjecteurPannes(pannes) if pannes else None
    dyn = DynamiqueQuadX(specs, parametres=params, etat_initial=etat0)
    cap = SimulateurCapteurs(specs, config=config, graine=graine, injecteur=injecteur)
    cap._rng = AleaTrace(graine)
    cap._init_phases()
    phases = [*cap._phases_gyro, *cap._phases_accel]
    e0 = dyn.etat
    out = [f"CAS {nom} {g(DT)} {n} {1 if tous_les_pas else ckpt}"]
    out.append("PARAMS " + " ".join(g(x) for x in (
        params.poussee_max_moteur_N, params.constante_temps_moteur_s, *params.facteurs_moteurs,
        *params.vent_monde_m_s, *params.couple_perturbation_N_m)))
    out.append("CAPT " + " ".join([str(graine), *(repr(p) for p in phases),
        *(g(x) for x in (config.frequence_vibration_hz, config.amplitude_vibration_gyro_rad_s,
                         config.amplitude_vibration_accel_m_s2, config.bruit_gyro_rad_s,
                         config.bruit_accel_m_s2))]))
    for p in pannes:
        out.append("FAUTE " + " ".join([p.type_panne.value, g(p.debut_s), g(p.fin_s),
                                        g(p.amplitude), str(-1 if p.axe is None else p.axe)]))
    out.append(f"INIT {g(e0.timestamp_s)} " + ligne_etat(e0, dyn.force_specifique_corps_m_s2))
    out.append(f"E -1 " + ligne_etat(e0, dyn.force_specifique_corps_m_s2))
    for k in range(n):
        t = round(k * DT, 12)
        etat = dyn.etat
        radio = None
        if radio_fn is not None:
            radio = cap.filtrer_radio(radio_fn(t))
        cap._rng.tirages.clear()
        imu = cap.mesurer_imu(etat, force_specifique_corps_m_s2=dyn.force_specifique_corps_m_s2)
        if tous_les_pas or k % ckpt == 0:
            z = cap._rng.tirages
            out.append(f"M {k} " + " ".join(g(x) for x in z) + " "
                       + " ".join(g(x) for x in (*imu.gyro_rad_s, *imu.accel_m_s2)) + f" {g(imu.valide)}")
            if radio is not None:
                out.append(f"R {k} {g(radio.lien_ok)} {g(radio.armement)} {g(radio.mode_ia)} "
                           f"{g(radio.gaz)} {g(radio.roulis_rad)} {g(radio.tangage_rad)} "
                           f"{g(radio.lacet_rad_s)} {g(radio.rssi_pct)}")
        cmd = tuple(q10(c) for c in commande_fn(k, t, radio, imu, etat))
        out.append("C " + " ".join(repr(c) for c in cmd))
        apres = dyn.pas(cmd, DT)
        if tous_les_pas or (k + 1) % ckpt == 0:
            out.append(f"E {k} " + ligne_etat(apres, dyn.force_specifique_corps_m_s2))
    out.append("FIN")
    return out


def etat_vol(specs, alt=2.0, att=(0.0, 0.0, 0.0), pos=(0.0, 0.0), vel=(0.0, 0.0, 0.0),
             om=(0.0, 0.0, 0.0), f=None):
    if f is None:
        f = poussee_equilibre_norm(specs) * min(specs.poussee_max_moteur_N, specs.poussee_max_chassis_N)
    return EtatDrone(0.0, (pos[0], pos[1], alt), vel, att, om, (f,) * 4, False)


def cas_dynamiques(specs):
    m_eq = poussee_equilibre_norm(specs)
    sortie = []

    # A : décollage depuis le sol, montée, coupure, chute, contact avec le sol.
    def cmd_a(k, t, radio, imu, etat):
        if k < 40:
            base = 0.0
        elif k < 200:
            base = 0.45 * (k - 40) / 160.0
        elif k < 240:
            base = 0.45
        else:
            base = 0.0
        d = 0.01 if 200 <= k < 240 else 0.0
        return (base - d, base - d, base + d, base + d)

    sortie += rejouer_cas(specs, "sol_decollage", n=520, ckpt=20, graine=301,
                          etat0=None, commande_fn=cmd_a)

    # B : vol libre perturbé, saturation de poussée, vent, moteur faible, couple parasite.
    alea = random.Random(2026)
    cmds = [tuple(min(1.0, max(0.0, m_eq + alea.uniform(-0.15, 0.15))) for _ in range(4))
            for _ in range(240)]
    for k in range(100, 110):
        cmds[k] = (1.0, 1.0, 1.0, 1.0)
    for k in range(150, 160):
        cmds[k] = (0.0, 0.0, 0.0, 0.0)
    params_b = ParametresDynamique.depuis_specs(
        specs, poussee_max_moteur_N=20.0, facteurs_moteurs=(0.9, 1.0, 0.95, 1.0),
        vent_monde_m_s=(1.5, -0.5, 0.2), couple_perturbation_N_m=(0.001, -0.0005, 0.0002))
    sortie += rejouer_cas(
        specs, "vol_perturbe", n=240, ckpt=20, graine=302,
        etat0=etat_vol(specs, alt=3.0, att=(0.6, -0.4, 2.5), vel=(0.5, -0.3, 0.2),
                       om=(0.5, -0.8, 0.3)),
        commande_fn=lambda k, t, r, i, e: cmds[k], params=params_b)

    # B2 : moteur sans inertie (constante de temps nulle).
    params_b2 = ParametresDynamique.depuis_specs(specs, constante_temps_moteur_s=0.0)
    sortie += rejouer_cas(
        specs, "moteur_sans_inertie", n=60, ckpt=10, graine=303,
        etat0=etat_vol(specs, alt=1.0, att=(0.1, 0.05, -3.0)),
        commande_fn=lambda k, t, r, i, e: cmds[k], params=params_b2)

    # C : boucle fermée avec le contrôleur Python, inclinaison initiale, vibration du châssis.
    ctrl = ControleurVol(specs, freq_boucle_hz=1.0 / DT)
    ctrl.estimateur.reinitialiser((0.15, -0.12, 0.0))

    def radio_c(t):
        if t < 0.02:
            return TrameRadio(t, True, True, False, 0.02, 0.0, 0.0, 0.0, 100.0)
        return TrameRadio(t, True, True, False, m_eq, 0.0, 0.0, 0.0, 100.0)

    def cmd_c(k, t, radio, imu, etat):
        return ctrl.pas(t, DT, radio, imu).moteurs

    sortie += rejouer_cas(
        specs, "boucle_python", n=300, ckpt=15, graine=201,
        etat0=etat_vol(specs, alt=2.0, att=(0.15, -0.12, 0.0)),
        commande_fn=cmd_c, radio_fn=radio_c)

    # D : toutes les pannes radio et IMU, chaque pas enregistré (la panne « figé » a une mémoire).
    f = 0.02
    pannes = (
        PanneProgrammee(TypePanne.PERTE_RADIO, 0.010, 0.010 + f),
        PanneProgrammee(TypePanne.RADIO_INVALIDE, 0.040, 0.040 + f),
        PanneProgrammee(TypePanne.GYRO_FIGE, 0.070, 0.070 + f),
        PanneProgrammee(TypePanne.GYRO_PIC, 0.100, 0.100 + f, amplitude=30.0),
        PanneProgrammee(TypePanne.GYRO_PIC, 0.130, 0.130 + f, amplitude=12.0, axe=1),
        PanneProgrammee(TypePanne.GYRO_INVALIDE, 0.160, 0.160 + f),
        PanneProgrammee(TypePanne.ACCEL_INVALIDE, 0.190, 0.190 + f),
    )
    radio_d = lambda t: TrameRadio(t, True, True, True, m_eq, 0.05, -0.02, 0.1, 100.0)
    sortie += rejouer_cas(
        specs, "pannes", n=84, ckpt=1, graine=106,
        etat0=etat_vol(specs, alt=2.0, att=(0.0, 0.0, 0.0), om=(0.1, -0.2, 0.3)),
        commande_fn=lambda k, t, r, i, e: tuple(
            min(1.0, max(0.0, m_eq + 0.02 * math.sin(0.3 * k + 1.7 * j))) for j in range(4)),
        pannes=pannes, radio_fn=radio_d, tous_les_pas=True)
    return sortie


def scenarios(specs):
    out = []
    for r in executer_scenarios_physique(specs):
        champs = []
        for cle, val in r.observe.items():
            if isinstance(val, bool):
                champs.append(f"{cle}={int(val)}")
            elif isinstance(val, (int, float)):
                champs.append(f"{cle}={g(val)}")
        out.append(f"S {r.nom} {int(r.reussi)} " + " ".join(champs))
    return out


def diagnostics(specs):
    mode = specs.premier_mode_vibration_hz
    fs, n = 400.0, 160
    bruit = np.random.default_rng(7)
    t = np.arange(n) / fs
    cas = {
        "conforme": 0.25 * np.sin(2 * np.pi * mode * t + 0.4) + 0.01 * bruit.standard_normal(n),
        "decale": 0.25 * np.sin(2 * np.pi * mode * 1.09 * t + 1.1) + 0.01 * bruit.standard_normal(n),
        "hors_tolerance": 0.25 * np.sin(2 * np.pi * mode * 1.4 * t) + 0.01 * bruit.standard_normal(n),
        "calme": 0.004 * bruit.standard_normal(n),
    }
    ana = AnalyseurVibrations(specs)
    out = []
    for nom, sig in cas.items():
        sig = [float(f"{x:.9g}") for x in sig]
        r = ana.analyser(sig, fs)
        out.append(f"V {nom} {g(fs)} {n}")
        out.append("X " + " ".join(g(x) for x in sig))
        out.append("VR " + " ".join([
            r.statut, g(r.frequence_pic_hz if r.frequence_pic_hz is not None else -1.0),
            g(r.amplitude_pic_rad_s), g(r.rapport_pic_bruit),
            g(r.filtre_coupe_bande_recommande_hz if r.filtre_coupe_bande_recommande_hz is not None else -1.0),
            g(r.mise_a_jour_filtre_requise)]))
    return out


def telemetries(specs):
    """Séquence de télémétries variées : nominale, au sol, panne, NaN, Inf."""
    base = dict(attitude_rad=(0.01, -0.02, 0.3), vitesses_angulaires_rad_s=(0.0, 0.1, -0.1),
                tension_batterie_V=specs.tension_nominale_V)
    A, D = EtatSecurite.ARME, EtatSecurite.DESARME
    liste = [
        (0.00, A, 1.0, 0.0, TypePanne.AUCUNE), (0.01, A, 1.2, 0.3, TypePanne.AUCUNE),
        (0.02, A, 2.5, -0.4, TypePanne.AUCUNE), (0.03, A, 0.04, -0.4, TypePanne.AUCUNE),
        (0.04, D, 1.0, 0.0, TypePanne.AUCUNE), (0.05, A, 1.0, 0.0, TypePanne.GYRO_PIC),
        (0.06, A, math.nan, 0.0, TypePanne.AUCUNE), (0.07, A, 1.0, math.inf, TypePanne.AUCUNE),
        (math.nan, A, 1.0, 0.0, TypePanne.AUCUNE), (0.09, A, 1.8, 0.8, TypePanne.AUCUNE),
        (0.10, A, 0.5, -0.1, TypePanne.AUCUNE), (0.11, A, 3.0, 1.5, TypePanne.AUCUNE),
    ]
    return [TelemetrieIA(t, etat, altitude_m=alt, vitesse_z_m_s=vz, defaut_actif=defaut, **base)
            for (t, etat, alt, vz, defaut) in liste]


def agents_aide(specs):
    agents = {
        "stationnaire": PiloteStationnaireIA(1.5, specs=specs),
        "atterrissage": PiloteAtterrissageDouxIA(specs=specs),
        "fige": AgentIAFige(timestamp_fige_s=0.10),
        "fige_apres_3": AgentIAFige(apres_appels=3),
        "nan": AgentIANaN(),
        "inf": AgentIANaN(utiliser_inf=True),
        "extreme": AgentIAExtreme(),
    }
    out = []
    for nom, agent in agents.items():
        for i, tel in enumerate(telemetries(specs)):
            c = agent.calculer_consigne(tel)
            out.append(f"A {nom} {i} " + " ".join(g(x) for x in (
                tel.timestamp_s, 1.0 if tel.etat_securite == EtatSecurite.ARME else 0.0,
                *tel.attitude_rad, *tel.vitesses_angulaires_rad_s, tel.altitude_m,
                tel.vitesse_z_m_s, tel.tension_batterie_V,
                0.0 if tel.defaut_actif == TypePanne.AUCUNE else 1.0))
                + " => " + " ".join([g(c.actif), str(c.sequence), g(c.timestamp_s), g(c.roulis_rad),
                                     g(c.tangage_rad), g(c.lacet_rad_s), g(c.poussee_norm)]))
    return out


def fichier(drone: str) -> str:
    specs = charger_specs(drone)
    tete = [
        f"# Traces de référence du simulateur, drone {drone}. GÉNÉRÉ par generer_traces.py : ne pas modifier.",
        f"# Python {platform.python_version()}, numpy {np.__version__}. dt = {DT} s (400 Hz).",
        "# Graines capteurs : A 301, B 302, B2 303, C 201, D 106. Commandes de B : random.Random(2026),",
        "# m_eq +/- 0,15, plein gaz aux pas 100-109, zéro aux pas 150-159. Diagnostic : numpy default_rng(7).",
        "# Entrées arrondies (commandes 10 chiffres, bruit 9), sorties à 15 chiffres.",
        "# Lignes : CAS/PARAMS/CAPT/FAUTE/INIT/FIN décrivent un cas ; C = commande d'un pas ;",
        "# E k = état après le pas k (E -1 = état initial) ; M k = bruit puis IMU mesurée au pas k ;",
        "# R k = radio après pannes ; S = scénario Python ; V/X/VR = diagnostic ; A = agent d'aide.",
        f"DRONE {drone}",
    ]
    return "\n".join(tete + cas_dynamiques(specs) + scenarios(specs) + diagnostics(specs)
                     + agents_aide(specs)) + "\n"


if __name__ == "__main__":
    SORTIE.mkdir(exist_ok=True)
    total = 0
    for d in DRONES:
        texte = fichier(d)
        (SORTIE / f"{d}.txt").write_text(texte, encoding="utf-8")
        total += len(texte.encode())
        print(f"{d}: {len(texte.encode())} octets")
    print(f"total: {total} octets")
