# Statut software

**Fait** — Simulation, rejeu Rust/Python et banc de filtrage pour les deux
drones. Le noyau Rust en f32 filtre le gyro et estime l’attitude.
Les âges sont en microsecondes et la dérive est testée sur 30 min. Les tests couvrent
les seuils, la reprise radio et le changement de drone. Lancer `./software/drone test` pour tout vérifier.

**En cours** — Carte, IMU et ESC à confirmer pour le grand (demandes 0004
et 0006). Pour le petit, le modèle suppose un corps central à l’échelle
et une carte ESC centrale. La poussée et le régime restent estimés.

**Prochaine étape** — Confirmer le matériel et les bus, mesurer les vibrations
et la charge de calcul, puis rejouer les traces. Aucun portage matériel validé.
