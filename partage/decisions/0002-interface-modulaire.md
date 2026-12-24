# 0002 - Une seule attache pour tous les modules
- Date : 2026-12-24
- Statut : acceptée
- Parties touchées : chassis, electronique, software

**Contexte.** L'utilisateur veut pouvoir ajouter une caméra, une puce IA, etc. sans refaire le châssis.
**Décision.** 12 trous M3 identiques sur les deux plaques, par paires espacées de 70 mm : 4 au centre pour un étage sur entretoises, 2 sur chaque côté. Écartés : étage sur les trous du Pi (dépend de la carte) et rails imprimés (jeu et usure en PLA).
**Conséquences.** Le motif ne change plus sans version majeure. Tout module respecte les masses de `chassis.modules`. La V1 vole sans module.
