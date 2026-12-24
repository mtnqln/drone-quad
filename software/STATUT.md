# Statut software

**Fait** — Noyau Rust de simulation sans allocation, PI trois axes, supervision et suivi du régime synthétique. Démonstration et tests via `./software/drone` et `./software/drone test`. Modèle Python 6-DOF et IA de simulation conservés, avec la validation des fréquences non finies de la PR 4. Décision 0003 et interface 1.0.0.

**En cours** — Demandes 0004 et 0006 pour la carte, l'IMU et les ESC. Demande 0007 pour les fréquences du châssis. Aucun portage matériel validé.

**Prochaine étape** — Raccorder le régulateur Rust au modèle 6-DOF et comparer les trajectoires et les pannes sur les mêmes scénarios avant d'étudier le portage.
