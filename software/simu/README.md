# Simulateur Rust

Il fait voler le vrai noyau de vol sur un drone virtuel, avec bruit, vibrations et pannes.
Il simule des milliers de vols en quelques secondes. Chaque vol raté se rejoue avec sa graine.

```sh
cd software
cargo run --release -p simu -- demo             # un vol par drone
cargo run --release -p simu -- scenarios        # vols types et pannes, à 400 Hz et 8 kHz
cargo run --release -p simu -- campagne 2000    # vols au hasard
```

## Defects found and fixed
The first campaign (40 000 flights) found three defects, now covered by [`tests/vols.rs`](tests/vols.rs):
lost radio, tilted flight and strong vibration. A constant gyro bias, which only shows in long flights,
is covered by [`tests/gyro_bias.rs`](tests/gyro_bias.rs). A campaign with a failed flight ends with an error.

Known limits of the tilt estimate are listed in the [kernel README](../vol/README.md).

## Ce que valent les résultats
- La physique est comparée au modèle Python sur des traces enregistrées (`reference/`). Écart maximal : 5e-13.
- Les paramètres des drones viennent des interfaces de `partage/`. Un test échoue s'ils ne sont plus à jour. Pour les régénérer : `python3 -B software/simu/reference/generer_params.py --ecrire`.
- Bruit, vibrations et dispersions sont des hypothèses sévères, pas des mesures.
- Non simulés : rafales (le vent est constant), effet de sol, batterie qui faiblit, moteur perdu.

Un vol réussi ici ne prouve pas qu'un vrai vol est sûr.
