# 0004 - Deux drones, grand et petit
- Date : 2026-12-24
- Statut : acceptée
- Parties touchées : chassis, electronique, software

**Contexte.** L'utilisateur veut un second drone, plus petit, pour l'intérieur. Ses composants sont différents.
**Décision.** `grand-drone` (440 mm) et `petit-drone` (260 mm, un bloc). Dans `partage/interfaces/`, les fichiers du grand drone gardent leur chemin, ceux du petit vont dans `petit-drone/`.
**Conséquences.** Les outils et tests existants continuent de marcher. `spec.py check` contrôle les deux. L'issue 6 propose la même séparation pour l'électronique et le software.
