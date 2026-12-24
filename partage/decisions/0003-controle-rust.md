# 0003 - Noyau de contrôle Rust
- Date : 2026-12-24
- Statut : acceptée pour la simulation
- Parties touchées : software, électronique, châssis

**Contexte.** La demande 0002 proposait Betaflight. Le porteur du projet demande de le remplacer par une couche Rust légère et modulaire.

**Décision.** Le régulateur, le filtre et la supervision composent une bibliothèque Rust sans bibliothèque standard ni allocation. Le banc virtuel sur ordinateur fournit les entrées. Le modèle Python reste une référence indépendante.

**Conséquences.** La compatibilité avec un firmware existant ne suffit plus à qualifier une carte. Aucune cible matérielle validée. Les demandes 0006 et 0007 précisent les informations à partager. Les essais ne préjugent ni de la charge CPU sur carte ni du comportement en vol.
