# Statut software

**Fait** — Le contrôleur Rust pilote le modèle virtuel du grand drone. Filtrage, estimation d'attitude, PID, mixeur Quad-X, supervision radio/IMU et priorité pilote sont comparés au Python avec `./software/drone backtest`. Lecteurs passifs i‑BUS et DShot testés séparément. Suite complète via `./software/drone test`.

**En cours** — Demandes 0004 et 0006 pour la carte, l'IMU et les ESC. Demande 0007 pour les fréquences du châssis. Estimation d'attitude encore sur hôte. Aucun portage matériel validé.

**Prochaine étape** — Rejouer des traces enregistrées avec la version et les réglages du firmware de référence, puis valider le profil propre à chaque modèle. Mesurer mémoire et temps de calcul sur la cible une fois identifiée.
