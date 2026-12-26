"""One source for the drone list: a drone is a folder with a chassis interface file.
partage/interfaces/chassis.yaml is grand-drone, partage/interfaces/NAME/chassis.yaml is NAME.
Standard library only."""
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
INTERFACES = ROOT / "partage" / "interfaces"


def drones(interfaces=None):
    """Sorted list of drones: those with a chassis interface file. grand-drone is at the root."""
    d = Path(interfaces) if interfaces else INTERFACES
    found = []
    if (d / "chassis.yaml").is_file():
        found.append("grand-drone")
    for sub in sorted(d.iterdir()):
        if sub.is_dir() and (sub / "chassis.yaml").is_file():
            found.append(sub.name)
    return sorted(found)


def interface(drone, interfaces=None):
    """Directory of the published interface files of a drone."""
    d = Path(interfaces) if interfaces else INTERFACES
    return d if drone == "grand-drone" else d / drone


if __name__ == "__main__":
    if "--adapters" in sys.argv:
        import glob
        import os
        os.chdir(ROOT / "chassis")
        for d in drones():
            for f in sorted(glob.glob(f"{d}/adapter*.py")):
                print(f)
    else:
        print(" ".join(drones()))
