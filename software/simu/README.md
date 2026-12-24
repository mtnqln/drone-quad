# Simulateur Rust

Il fait voler le vrai noyau de vol sur un drone virtuel, avec bruit, vibrations et pannes.
Il simule des milliers de vols en quelques secondes. Chaque vol raté se rejoue avec sa graine.

```sh
cd software
cargo run --release -p simu -- demo             # un vol par drone
cargo run --release -p simu -- scenarios        # vols types et pannes, à 400 Hz et 8 kHz
cargo run --release -p simu -- campagne 2000    # vols au hasard
```

## Défauts connus du noyau
Trouvés par la campagne du 24 décembre 2026 (40 000 vols) et gardés dans [`tests/vols.rs`](tests/vols.rs) :
- **Radio perdue :** les gaz fixes de 0,25 peuvent faire monter le petit drone. Le grand descend trop vite.
- **Vol incliné :** l'angle estimé devient faux, et le drone penche plus que demandé.
- **Vibrations fortes :** le filtre de régime suit une plage trop étroite, et les moteurs peuvent saturer.

Une campagne avec des vols ratés se termine donc en erreur, c'est normal pour l'instant.

## Ce que valent les résultats
- La physique est comparée au modèle Python sur des traces enregistrées (`reference/`). Écart maximal : 5e-13.
- Les paramètres des drones viennent des interfaces de `partage/`. Un test échoue s'ils ne sont plus à jour. Pour les régénérer : `python3 -B software/simu/reference/generer_params.py --ecrire`.
- Bruit, vibrations et dispersions sont des hypothèses sévères, pas des mesures.
- Non simulés : effet de sol, batterie qui faiblit, moteur perdu.

Un vol réussi ici ne prouve pas qu'un vrai vol est sûr.
