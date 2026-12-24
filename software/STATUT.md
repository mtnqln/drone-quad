# Statut software

**Fait** — Simulation et rejeu Rust et banc de filtrage pour les deux
drones. Le noyau Rust en f32 filtre le gyro et estime l’attitude.
Gaz de descente par profil, intégration couplée, suivi du régime élargi et retard borné.
The kernel learns the roll and pitch gyro bias from the air drag ([details](vol/README.md)).
Les âges sont en microsecondes et la dérive est testée sur 30 min. Les tests couvrent
les seuils, la reprise radio et le changement de drone. Lancer `./software/drone test` pour tout vérifier.

**En cours** — Confirmer les hypothèses du [simulateur](simu/README.md).
Carte, IMU et ESC à confirmer pour le grand (demandes 0004
et 0006). Pour le petit, le modèle suppose un corps central à l’échelle
et une carte ESC centrale. La poussée et le régime restent estimés.

**Prochaine étape** — Measure the drag used by the tilt estimate. Confirmer le matériel et les bus, mesurer les vibrations
et la charge de calcul, puis rejouer les traces. Aucun portage matériel validé.

**Port IA des deux drones** — ABI 1.0 et tests dans [port](port/README.md).
Sur 40 000 pas à 8 kHz avec perte radio, aucun écart avec le vol direct.
Aucune acceptation sur un million d’octets xorshift32 (13, 17, 5), graine 42.
En attente du choix du transport et de la gestion des sessions après redémarrage.
Prochain contrôle sur banc sans hélices, mesurer les délais de réception et les cycles.

**Drivers without a board (issue 27, part 1)** — i-BUS, ICM-42688-P, DShot and arming are in [drivers](drivers/README.md).
Both simulated drones fly through them at 400 and 8000 Hz. All settings are assumptions.
Next: board code for the STM32F405, then the bench list of that README, without propellers.
