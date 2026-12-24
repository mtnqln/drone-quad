# Grand drone — propositions du 24 décembre 2026

| Boutique | Panier | € |
|---|---|---:|
| Drone-FPV-Racer | [1 × GEPRC TAKER F405 BLS 50A](https://www.drone-fpv-racer.com/stack-taker-f405-bls-50a-geprc-11814.html) | 79,90 |
| Drone-FPV-Racer | Câblage et sécurité ci-dessous | 49,50 |
| Amazon.fr | [4 × A2212 1000 KV](https://www.amazon.fr/dp/B07CV8WH2F) | 36,49 |
| Amazon.fr | [8 × 1045](https://www.amazon.fr/dp/B088FH9ZPB) | 15,89 |
| Amazon.fr | [1 × EMEPOVGY 3S 2200 mAh 50C XT60](https://www.amazon.fr/dp/B0FVMDGP2B?th=1) | 17,99 |
| AliExpress | [1 × FlySky FS-i6X Mode 2 + FS-iA6B](https://fr.aliexpress.com/item/1005003052731317.html) | 59,69 |
| RC Team | [1 × ToolkitRC C3 25 W](https://www.rcteam.com/products/toolkitrc-chargeur-c3-2-3s-22a-25w-ac-12400) et port relais de 4,99 € | 21,89 |
| Bricovis | Visserie et colliers | 6,29 |
| **Total connu** | **282,65 € de pièces et 4,99 € de port** | **287,64** |

Avec 3 à 5 € de taxes AliExpress estimées, prévoir **290,64 à 292,64 €** plus le port Bricovis inconnu.
Port offert chez Drone-FPV-Racer et seuil Amazon de 45 € atteint avec le panier groupé.

## Détail et matériel commun
- Rallonges, 7,60 € pour 4 m au total — [2 × Fil silicone rouge 18 AWG (m)](https://www.drone-fpv-racer.com/cable-silicone-18-awg-1-metre-4131-61837.html#/2-couleur-rouge) · [2 × Fil silicone noir 18 AWG (m)](https://www.drone-fpv-racer.com/cable-silicone-18-awg-1-metre-4131-61838.html#/9-couleur-noir).
- [1 × Assortiment de gaines thermo](https://www.drone-fpv-racer.com/assortiment-de-gaine-thermoretractable-2027-76556.html#/9-couleur-noir) (7,50 €), [2 × Gemfan 250 × 20 mm](https://www.drone-fpv-racer.com/strap-batterie-anti-derapant-250x20mm-gemfan-12175.html) (5,80 €), [1 × Flywoo Finder autonome](https://www.drone-fpv-racer.com/buzzer-finder-v10-w-led-flywoo-12221.html) (9,90 €).
- Pour les deux drones, partager la radio avec son récepteur, le chargeur et les accessoires suivants.
  [1 × Cross Smoke Stopper](https://www.drone-fpv-racer.com/cross-smoke-stopper-xt30-xt60-10622.html) (7,90 €), [1 × Testeur LiPo 1–8S avec alarme](https://www.drone-fpv-racer.com/testeur-de-lipo-18s-avec-alarme-88.html) (3,90 €), [1 × Sac LiPo 23 × 30 cm](https://www.drone-fpv-racer.com/dfr-lipo-bag-6603.html) (6,90 €).
- Hors budget commun, prévoir 4 piles AA, fer, étain, multimètre, clés BTR et câble USB de données.
- Bricovis — [21 × M3×50](https://www.bricovis.fr/produit-vis-a-tete-cylindrique-hexagonale-creuse-acier-classe-8-8-zingue-blanc-filetage-partiel-din-912-tchca8znpf/) · [21 × M3×8 inox](https://www.bricovis.fr/produit-vis-a-tete-cylindrique-hexagonale-creuse-inox-a2-filetage-total-din-912-tchca2ef/) · [21 × Nylstop M3](https://www.bricovis.fr/produit-ecrou-nylstop-acier-zingue-6-din-985-ecrnylzn/).
  [32 × Rondelles M3](https://www.bricovis.fr/produit-rondelle-acier-zingue-blanc-din-125a-ron125azn/) · [50 × Colliers 2,5 × 98 mm](https://www.bricovis.fr/produit-collier-de-serrage-nylon-noir-colserno/).

## Montage à confirmer
Mesurer le filetage avant serrage (M3×8 engagée de 3,4 mm sans rondelle) et vérifier les adaptateurs des hélices.
Attendre la [réponse du châssis](../../partage/demandes/0008-empilement-grand-drone.md).
Rallonger et isoler les trois fils de chaque moteur vers l’ESC central. Vérifier courant et échauffement en 3S avec les 1045.

## Carte et câblage
Un kit par drone pour une seule cible Rust, [GEPRCF405](https://raw.githubusercontent.com/betaflight/config/master/configs/GEPR/GEPRCF405/config.h).
Le relevé indique vis M3, écrous, silentblocs, condensateur et XT60 inclus.
Alternative hors total, [Aikon F405 60A](https://www.drone-fpv-racer.com/stack-30x30-f405-60a-blhelis-aikon-14001.html) à 71,90 € port offert. Confirmer AIKONF4V2 ou V3.
Relier le XT60 et le condensateur à l’ESC, vérifier polarité et brochage de la liaison au contrôleur.
Récepteur sur 5 V et masse, sortie i-BUS vers un RX non inversé à identifier.
Premier branchement sans hélices, après contrôle au multimètre, avec limiteur de courant.

[Prix par ligne](nomenclature.csv) d’après les [relevés](../releves/) d’agy du 24 décembre 2026, sans nouvelle vérification.
