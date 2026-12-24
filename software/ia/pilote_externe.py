"""Example external pilot: holds an altitude and a horizontal position.

Standard library only. It starts `simu outside DRONE` and talks to it through
stdin and stdout with the lines and frames described in `software/simu/README.md`
and `software/port/README.md`.

Usage: python3 software/ia/pilote_externe.py DRONE [path/to/simu]
"""
import binascii
import math
from pathlib import Path
import struct
import subprocess
import sys

# Ratio from software/simu/src/params_generes.rs (generated from partage/interfaces/).
# 1 / ratio_poussee_poids: throttle that compensates weight.
EQUILIBRE = {
    "grand-drone": 1.0 / 2.867383512544803,
    "petit-drone": 1.0 / 3.8022813688212924,
}


def trame(type_, sequence, contenu=b"", validite_ms=100):
    corps = struct.pack("<BBIHB", 0x10, type_, sequence, validite_ms, len(contenu)) + contenu
    return b"\xaa\x55" + corps + struct.pack("<H", binascii.crc_hqx(corps, 0xFFFF))


# Altitude gains from software/simu/src/aide.rs and software/ia/pilote_haut_niveau.py.
KP_Z = 0.25
KD_Z = 0.15
GAZ_MIN = 0.10
GAZ_MAX = 0.75
# Horizontal gains: *not verified*.
KP_XY = 0.50
KD_XY = 0.40
ANGLE_MAX = 0.20  # guard bound is 0.25 rad (software/vol/src/guard.rs)
ALTITUDE_CIBLE = 2.0  # software/simu/src/pilote.rs demo altitude
POSITION_CIBLE = (0.5, 0.2)  # example target, *not verified*


def borner(valeur, bas, haut):
    return max(bas, min(haut, valeur))


def commande(drone, x, y, z, vx, vy, vz):
    gaz = EQUILIBRE[drone] + KP_Z * (ALTITUDE_CIBLE - z) - KD_Z * vz
    ex = POSITION_CIBLE[0] - x
    ey = POSITION_CIBLE[1] - y
    pitch = borner(KP_XY * ex - KD_XY * vx, -ANGLE_MAX, ANGLE_MAX)
    roll = borner(-KP_XY * ey + KD_XY * vy, -ANGLE_MAX, ANGLE_MAX)
    return roll, pitch, 0.0, borner(gaz, GAZ_MIN, GAZ_MAX)


def main():
    if len(sys.argv) not in (2, 3):
        print(__doc__.strip(), file=sys.stderr)
        return 2
    drone = sys.argv[1]
    if drone not in EQUILIBRE:
        print(f"unknown drone: {drone}", file=sys.stderr)
        return 2
    if len(sys.argv) == 3:
        simu = Path(sys.argv[2])
    else:
        simu = Path(__file__).resolve().parents[1] / "target" / "release" / "simu"
    process = subprocess.Popen(
        [str(simu), "outside", drone],
        stdin=subprocess.PIPE,
        stdout=subprocess.PIPE,
        text=True,
        bufsize=1,
    )
    sequence = 0
    pending = bytearray()
    etats = 0
    dernier = None
    try:
        for ligne in process.stdout:
            parties = ligne.split()
            if len(parties) != 14:
                continue
            valeurs = [float(v) for v in parties[1:13]]
            if not all(math.isfinite(v) for v in valeurs):
                reponse = "\n"
            else:
                x, y, z, vx, vy, vz, _, _, _, _, _, _ = valeurs
                dernier = (x, y, z)
                etats += 1
                if not pending:
                    sequence = (sequence + 1) & 0xFFFFFFFF
                    roll, pitch, yaw, gaz = commande(drone, x, y, z, vx, vy, vz)
                    pending.extend(trame(1, sequence, struct.pack("<4f", roll, pitch, yaw, gaz)))
                envoi = pending[:8]
                del pending[:8]
                reponse = envoi.hex() + "\n"
            try:
                process.stdin.write(reponse)
                process.stdin.flush()
            except BrokenPipeError:
                break
    finally:
        if process.stdin is not None:
            try:
                process.stdin.close()
            except BrokenPipeError:
                pass
    code = process.wait()
    if dernier is not None:
        x, y, z = dernier
        print(
            f"{drone}: {etats} states, final position "
            f"({x:.3f}, {y:.3f}, {z:.3f}) m, exit {code}"
        )
    return code


if __name__ == "__main__":
    sys.exit(main())
