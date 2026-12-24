# Software

Depuis la racine, avec Rust, Cargo, Python 3 et PyYAML, lancer hors ligne

```sh
./software/drone test
./software/drone demo petit-drone
./software/drone backtest petit-drone
python3 -B -m software.simulation.scenarios petit-drone
```

Sans nom, la démo et le rejeu utilisent `grand-drone`. La commande `test`
vérifie les deux drones. En Python, utiliser `charger_specs(drone="petit-drone")`.

Les [interfaces](../partage/interfaces/) fournissent les masses, la poussée,
les dimensions et les vibrations. Les profils [grand](grand-drone/profil.yaml)
et [petit](petit-drone/profil.yaml) précisent les hypothèses d’inertie et les
essais. Les délais radio et IA restent communs.

Le rejeu à 400 Hz compare à chaque pas les trois angles et les commandes
des deux contrôleurs Rust et Python sur les mêmes mesures.
Le coupe-bande vise le premier mode du châssis. Pour le petit, ce mode est
à 45 Hz. Le banc Rust séparé à 1 kHz teste le suivi du régime synthétique
dans la plage estimée de 180 à 220 Hz.

Le petit est prévu pour l’intérieur sans GPS, avec un contrôleur, un gyroscope
et un accéléromètre. Aucune IA embarquée en V1. En simulation, l’IA propose
des consignes et le pilote garde la priorité. Aucun matériel validé pour le vol.

Le [port IA](port/README.md) reçoit les commandes d'une future IA, dans n'importe quel langage.
Le [simulateur Rust](simu/README.md) fait voler ce noyau des milliers de fois et liste ses défauts connus.
