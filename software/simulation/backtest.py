"""Rejeu déterministe. Seules les commandes Rust alimentent la physique."""
from dataclasses import replace
import subprocess
import sys
from pathlib import Path

from software.contrats import ConsigneIA, CommandeMoteurs, EtatDrone, EtatSecurite, TrameRadio, TypePanne
from software.simulation.capteurs import ConfigCapteurs, InjecteurPannes, PanneProgrammee
from software.simulation.modele import poussee_equilibre_norm
from software.simulation.scenarios import simuler_boucle_fermee
from software.specs import charger_specs, drone_cli
from software.vol.controleur import ControleurVol

DT = 1 / 400
EXE = Path(__file__).resolve().parents[1] / "target/release/replay"


def run(specs, seed, hz, fault=None, recovery=False, assistance=False):
    ref = ControleurVol(specs, freq_boucle_hz=1 / DT)
    tilt = (0.15, -0.12, 0.) if seed % 2 else (-0.12, 0.15, 0.)
    ref.estimateur.reinitialiser(tilt)
    hover = poussee_equilibre_norm(specs)
    thrust = hover * min(specs.poussee_max_moteur_N, specs.poussee_max_chassis_N)
    initial = EtatDrone(0., (0., 0., 2.), (0., 0., 0.), tilt, (0., 0., 0.), (thrust,) * 4, False)
    faults = () if fault is None else (
        PanneProgrammee(fault, 0.4, 0.6 if recovery else None, amplitude=80.),
    )
    worst = worst_angle = worst_gyro = 0.
    previous_angles = tilt

    def radio(t):
        pulse = float(0.25 <= t < 0.45 and fault is None)
        return TrameRadio(t, True, True, False, 0.02 if t < 0.02 else hover,
                          pulse * 0.05, -pulse * 0.03, pulse * 0.15)

    def step(tx, imu, state, t):
        nonlocal worst_gyro, worst, worst_angle, previous_angles
        aid = None
        if assistance and t >= 0.1:
            # Consigne active, reprise pilote, péremption, NaN puis récupération.
            tx = replace(tx, mode_ia=t < 1.5)
            stamp = 0.45 if 0.45 <= t < 0.95 else t
            angle = float("nan") if 0.95 <= t < 1.1 else 0.02
            aid = ConsigneIA(stamp, round(t/DT), True, angle, 0., 0., hover)
        expected = ref.pas(t, DT, tx, imu, consigne_ia=aid)
        fields = (t, tx.timestamp_s, int(tx.lien_ok), int(tx.armement), tx.gaz,
                  tx.roulis_rad, tx.tangage_rad, tx.lacet_rad_s, tx.rssi_pct,
                  imu.timestamp_s, int(imu.valide), *imu.gyro_rad_s, *imu.accel_m_s2, int(tx.mode_ia))
        if aid is not None:
            fields += (t - aid.timestamp_s, int(aid.actif), aid.roulis_rad,
                       aid.tangage_rad, aid.lacet_rad_s, aid.poussee_norm)
        print(*fields, file=child.stdin, flush=True)
        response = child.stdout.readline().split()
        if len(response) != 12:
            raise ValueError(f"Réponse Rust incomplète à {t} s")
        mode = EtatSecurite(response[0])
        motors = tuple(map(float, response[1:5]))
        angles = tuple(map(float, response[5:8]))
        if mode != expected.etat_securite or not all(0 <= m <= 1 for m in motors):
            raise ValueError(f"État ou sortie incorrecte à {t} s ({mode}, {expected.etat_securite})")
        if assistance and t in (0.2, 0.3, 0.8, 1., 1.2, 1.6):
            source = "IA_SUPERVISEE" if t in (0.2, 1.2) else "RADIO"
            if response[8] != source:
                raise ValueError(f"Priorité pilote ou repli incorrect à {t} s")
        if response[8] != expected.source_consigne:
            raise ValueError(f"Arbitrage pilote incorrect à {t} s")
        errors = [abs(a-b) for a, b in zip(motors, expected.moteurs)]
        if not all(e <= 2e-6 for e in errors):
            raise ValueError(f"Écart de mixage à {t} s ({max(errors):.3g})")
        # Le témoin Python intègre les pics finis même après un arrêt.
        # Ici un pic persistant doit laisser l'estimateur Rust intact.
        rejected = fault == TypePanne.GYRO_PIC and t >= 0.4
        oracle = previous_angles if rejected else ref.estimateur.attitude_rad
        if not rejected and imu.valide:
            gyro = ref.telemetrie().vitesses_angulaires_rad_s
            gyro_errors = [abs(float(a)-b) for a, b in zip(response[9:], gyro)]
            worst_gyro = max(worst_gyro, *gyro_errors)
            if not all(e <= 2e-6 for e in gyro_errors):
                raise ValueError(f"Écart du filtre gyro à {t} s")
        angle_errors = [abs(a-b) for a, b in zip(angles, oracle)]
        if not all(e <= 6e-8 for e in angle_errors):
            raise ValueError(f"Écart d'attitude à {t} s")
        worst_angle = max(worst_angle, *angle_errors)
        previous_angles = angles
        worst = max(worst, *errors)
        return CommandeMoteurs(t, motors, mode, response[8], expected.pannes_actives)

    duration = 3.6 if fault == TypePanne.PERTE_RADIO and not recovery else 2.
    with subprocess.Popen([EXE, str(specs.filtre_coupe_bande_hz), *map(str, tilt)],
                          stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True) as child:
        log = simuler_boucle_fermee(
            specs, step, duration, DT, seed, InjecteurPannes(faults), initial, radio,
            config_capteurs=ConfigCapteurs(hz))
    if child.returncode:
        raise ValueError("Échec du processus Rust")
    modes = [c.etat_securite for c in log.commandes]
    if fault is None:
        if max(abs(x) for a in log.attitudes_rad[-200:] for x in a[:2]) >= 0.05:
            raise ValueError("Inclinaison résiduelle excessive")
        if set(modes) != {EtatSecurite.ARME} or any(e.au_sol for e in log.etats):
            raise ValueError("Interruption du scénario nominal")
    elif fault in (TypePanne.PERTE_RADIO, TypePanne.RADIO_INVALIDE):
        final = EtatSecurite.ARME if recovery else EtatSecurite.FAILSAFE_COUPURE
        if modes[160] != EtatSecurite.FAILSAFE_DESCENTE or modes[-1] != final:
            raise ValueError("Transition radio incorrecte")
    elif modes[-1] != EtatSecurite.ARRET_URGENCE or any(log.commandes[-1].moteurs):
        raise ValueError("Défaut inertiel non verrouillé")
    if log.poussee_max_observee_N > specs.poussee_max_chassis_N:
        raise ValueError("Limite du modèle dépassée")
    return len(modes), worst, worst_angle, worst_gyro


def main():
    specs = charger_specs(drone_cli())
    mode = specs.premier_mode_vibration_hz
    cases = [(seed, hz, None, False) for seed in (201, 202, 203) for hz in specs.frequences_rejeu_hz]
    cases.extend((210+i, mode, fault, recover) for i, (fault, recover) in enumerate([
        (TypePanne.PERTE_RADIO, False), (TypePanne.PERTE_RADIO, True),
        (TypePanne.RADIO_INVALIDE, True), (TypePanne.GYRO_FIGE, False),
        (TypePanne.GYRO_PIC, False), (TypePanne.GYRO_INVALIDE, False),
        (TypePanne.ACCEL_INVALIDE, False)]))
    cases.append((220, mode, None, False, True))
    total, peak, angle_peak, gyro_peak = 0, 0., 0., 0.
    for case in cases:
        try:
            steps, delta, angle_delta, gyro_delta = run(specs, *case)
        except (OSError, ValueError) as exc:
            sys.exit(f"Échec du rejeu {case} — {exc}")
        total += steps
        peak = max(peak, delta)
        gyro_peak = max(gyro_peak, gyro_delta)
        angle_peak = max(angle_peak, angle_delta)
    print(f"✓ {len(cases)} scénarios 6-DOF · {total} pas comparés · écart maximal de mixage {peak:.3g} · attitude {angle_peak:.3g} rad · gyro {gyro_peak:.3g} rad/s")


if __name__ == "__main__":
    main()
