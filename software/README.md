# Software

Depuis la racine, avec Rust, Cargo, Python 3 et PyYAML, lancer hors ligne

```sh
./software/drone test
./software/drone demo petit-drone
./software/drone backtest petit-drone
python3 -B -m software.simulation.scenarios petit-drone
```

Sans nom, la démo utilise `grand-drone`. Le rejeu Rust couvre les deux drones. La commande `test`
vérifie les deux drones. En Python, utiliser `charger_specs(drone="petit-drone")`.

Les [interfaces](../partage/interfaces/) fournissent les masses, la poussée,
les dimensions et les vibrations. Les profils [grand](grand-drone/profil.yaml)
et [petit](petit-drone/profil.yaml) précisent les hypothèses d’inertie et les
essais. Les délais radio et IA restent communs.

Le [simulateur Rust](simu/README.md) est la référence de vol des deux drones
depuis la [décision 0005](../partage/decisions/0005-reference-rust.md).
Les essais incluent le [rejeu historique](simu/tests/rejeu.rs) à 400 Hz.
Python reste utilisé pour vérifier les interfaces, la physique et les anciens modules.

Le petit est prévu pour l’intérieur sans GPS, avec un contrôleur, un gyroscope
et un accéléromètre. Aucune IA embarquée en V1. En simulation, l’IA propose
des consignes et le pilote garde la priorité. Aucun matériel validé pour le vol.

Le [port IA](port/README.md) reçoit les commandes d'une future IA, dans n'importe quel langage.

The [drivers](drivers/README.md) read the radio and the sensor, arm, and write the motor frames. Tested on PC only.
