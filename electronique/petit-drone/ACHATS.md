# Petit drone — propositions du 24 décembre 2026

| Boutique | Panier | € |
|---|---|---:|
| À choisir | 4 moteurs 2205 vers 2300 KV | inconnu |
| Drone-FPV-Racer | [1 × GEPRC TAKER F405 BLS 50A](https://www.drone-fpv-racer.com/stack-taker-f405-bls-50a-geprc-11814.html) | 79,90 |
| Drone-FPV-Racer | [20 × M3×10](https://www.drone-fpv-racer.com/vis-a-tete-ronde-m3-129-grade-10pces-4555-40220.html) avec protections et [20 × M3×8](https://www.drone-fpv-racer.com/vis-a-tete-ronde-m3-129-grade-10pces-4555-40220.html#/5535-taille-m3x8mm) sans protections | 6,80 |
| Drone-FPV-Racer | [1 × Sangle Kevlar 250 × 20 mm](https://www.drone-fpv-racer.com/strap-lipo-kevlar-250x20mm-unite-dfr-13050.html) (2,90 €) et [1 × Gaine thermo 1 m](https://www.drone-fpv-racer.com/gaine-thermoretractable-noire-1m-9787-81027.html) (1,25 €) | 4,15 |
| FPV-Fly | [16 × DALPROP T5040](https://www.fpv-fly.fr/quadcopter/helices/dalprop-5045-v2-bn.html) (4 jeux) | 8,32 |
| Breizh Modélisme | [1 × VPLP014FXT 3S 1300 mAh 30C XT60](https://breizh-modelisme.com/products/batterie-lipo-3s-11-1v-1300mah-30c-connecteur-xt60-75x34x22mm-vplp014fxt) et port relais de 3,99 € | 30,29 |
| **Sous-total** | **Hors moteurs et port FPV-Fly** | **129,46** |

Port offert chez Drone-FPV-Racer. Réutiliser le [matériel commun](../grand-drone/ACHATS.md#détail-et-matériel-commun).
Déplacer le récepteur entre drones ou ajouter un [second FS-iA6B](https://breizh-modelisme.com/products/recepteur-6-voies-flysky-fs-ia6b-afhds2a) à 23,90 € avec la batterie, hors total.

## Avant achat
Aucun 2205 M3 16 × 19 mm trouvé en stock FR/UE dans le relevé. Vérification Chrome en cours.
Confirmer diamètre ≤ 29 mm, passage du circlip dans 8,9 mm et filetage utile de 3,5 mm avec protections ou 4 mm sans.
Confirmer la référence FPV-Fly (URL 5045), le moyeu et le diamètre maximal de 127 mm.
Vérifier la poussée en 3S et le courant des quatre moteurs avec ces hélices avant de retenir la batterie (39 A continus, 78 A en pointe).

## Carte et câblage
Un kit par drone pour une seule cible Rust, [GEPRCF405](https://raw.githubusercontent.com/betaflight/config/master/configs/GEPR/GEPRCF405/config.h).
Le relevé indique vis M3, écrous, silentblocs, condensateur et XT60 inclus.
Alternative hors total, [Aikon F405 60A](https://www.drone-fpv-racer.com/stack-30x30-f405-60a-blhelis-aikon-14001.html) à 71,90 € port offert. Confirmer AIKONF4V2 ou V3.
Relier le XT60 et le condensateur à l’ESC, vérifier polarité et brochage de la liaison au contrôleur.
Récepteur sur 5 V et masse, sortie i-BUS vers un RX non inversé à identifier.
Premier branchement sans hélices, après contrôle au multimètre, avec limiteur de courant.

[Prix par ligne](nomenclature.csv) d’après les [relevés](../releves/) d’agy du 24 décembre 2026, sans nouvelle vérification.
