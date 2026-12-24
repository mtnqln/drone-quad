# Électronique

| Drone | Achats et câblage | Prix et quantités |
|---|---|---|
| Grand, 440 mm | [Propositions et matériel commun](grand-drone/ACHATS.md) | [CSV](grand-drone/nomenclature.csv) |
| Petit, 260 mm | [Propositions](petit-drone/ACHATS.md) | [CSV](petit-drone/nomenclature.csv) |

Chaque drone aurait son propre kit GEPRC pour partager la même cible Rust.
Voir le [statut](STATUT.md) et la [méthode](AGENTS.md).

## Carte et câblage
Valable pour les deux drones. Les fichiers d’achats y renvoient.

- Un kit par drone pour une seule cible Rust, [GEPRCF405](https://raw.githubusercontent.com/betaflight/config/master/configs/GEPR/GEPRCF405/config.h).
- Le relevé indique vis M3, écrous, silentblocs, condensateur et XT60 inclus.
- Alternative hors total, [Aikon F405 60A](https://www.drone-fpv-racer.com/stack-30x30-f405-60a-blhelis-aikon-14001.html) à 71,90 € port offert. Confirmer AIKONF4V2 ou V3.
- Relier le XT60 et le condensateur à l’ESC. Vérifier la polarité et le brochage de la liaison au contrôleur.
- Récepteur sur 5 V et masse, sortie i-BUS vers un RX non inversé à identifier.
- Premier branchement sans hélices, après contrôle au multimètre, avec limiteur de courant.
