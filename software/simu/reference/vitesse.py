#!/usr/bin/env python3
"""Pas simulés par seconde en Python, sur le vol de `examples/vitesse.rs` (800 pas à 400 Hz)."""
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from software.contrats import CommandeMoteurs, EtatSecurite  # noqa: E402
from software.simulation.modele import poussee_equilibre_norm  # noqa: E402
from software.simulation.scenarios import _etat_stationnaire, simuler_boucle_fermee  # noqa: E402
from software.specs import charger_specs  # noqa: E402

specs = charger_specs()
eq = (poussee_equilibre_norm(specs),) * 4
durees = []
for _ in range(20):
    debut = time.perf_counter()
    simuler_boucle_fermee(
        specs, lambda r, i, e, t: CommandeMoteurs(t, eq, EtatSecurite.ARME, "RADIO"),
        duree_s=2.0, graine=102, etat_initial=_etat_stationnaire(specs))
    durees.append(time.perf_counter() - debut)
print(f"boucle ouverte, 1 fil : {800e-6 / min(durees):.4f} millions de pas/s")
