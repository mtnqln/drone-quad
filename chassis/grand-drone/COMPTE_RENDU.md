# Compte rendu du châssis v2.1

**Le châssis est prêt pour un premier essai d'impression.** Les calculs ne montrent aucun défaut bloquant pour un vol sans chute. Rien n'a encore été imprimé ni volé. Détail des contrôles : [`VERIFICATION.md`](VERIFICATION.md).

## Ce que l'audit a corrigé
| Problème en v2.0 | Correction en v2.1 |
|---|---|
| Bras presque creux autour des boulons (46 % de matière) : le serrage pouvait les écraser | colonnes pleines, +21 g et +2 h au total |
| Lamelles trop fines autour de l'axe du moteur | matière retirée au centre |
| Entretoises touchant une soudure de l'Arduino Uno | diamètre réduit de 5.8 à 5 mm |
| Aucune fixation pour une caméra ou une puce IA | 12 trous M3 par plaque |

## Choix techniques
| Choix | Raison |
|---|---|
| Quatre bras séparés, vissés | tient sur le plateau de 225 mm ; un bras cassé se réimprime seul |
| Bras imprimé face moteur sur le lit | aucun support ; en vol, l'effort suit les couches |
| Pied intégré au bras | aucune pièce en plus, mais c'est la zone la plus chargée à l'atterrissage |
| 3 parois, 15 % de remplissage, plein aux boulons | plus léger et plus rapide que 4 parois, qui rempliraient moins bien la zone serrée |
| ESC 4 en 1 au centre, sous le contrôleur | libère les bras ; 62 x 62 x 27 mm disponibles sous l'étage |
| PLA+ | facile à imprimer, mais ramollit vers 55-60 °C |

## Ajouter un module
Tous les modules utilisent la même attache : **deux trous M3 espacés de 70 mm**, aux mêmes endroits sur les deux plaques.

| Emplacement | Trous (mm, +X = avant) | Exemple fourni | Masse max |
|---|---|---|---|
| Étage central | (±35, ±35), sur entretoises M3 de 30 mm | plateau pour Pi, Jetson Orin Nano ou contrôleur de vol | 275 g (475 g avec la batterie de 173 g) |
| Avant, arrière | (±74, ±35) | support inclinable pour Pi Camera 3 | 100 g conseillés, 150 g au plus |
| Gauche, droite | (±35, ±74) | aucun | non calculée |

- **Les masses comprennent le support.** Les 275 g valent avec une batterie de 376 g. À l'avant, elles valent pour un centre de gravité à 100 mm du centre du drone.
- **Cumul :** masse centrale + 1.64 × masse avant ≤ 275 g (ou 475 g).
- **Caméra :** la monter à l'avant de la plaque basse. L'incliner de 5° vers le bas (17° en grand angle) pour ne pas voir les hélices.
- **Batterie :** la caméra bloque l'avant, la glisser par l'arrière.
- **Nouveau module :** partir de `src/modules.py` et réutiliser `MOD_PTS`.

## Limites
- **ESC au centre :** place vérifiée par calcul, pas la chaleur. Laisser l'air circuler et contrôler la température au premier essai : le PLA+ ramollit.
- **Chute :** une chute de 0.5 m sur sol dur casse le châssis. Le calcul donne environ 5 cm absorbés sans casse. Des patins souples sont conseillés.
- **Vibrations :** le châssis résonne vers 70 Hz, comme la rotation des moteurs en stationnaire (66 à 80 Hz). Il faut un filtre qui suit leur régime (demande 0003, répondue).
- **Serrage :** 0.25 N·m au plus sur les M3x50, avec une rondelle de chaque côté ; 0.12 N·m sur les vis moteur.
- **Chaleur :** 50 °C au plus sous les moteurs.
- **Non vérifié :** adhérence, retrait, fatigue, vibrations et tenue des modules, trous de la Jetson (relevés sur plan, à mesurer).

## Avant de tout imprimer
1. Imprimer le plateau 3 (modules, 1 h 40) pour contrôler l'ajustement des vis M3.
2. Imprimer le plateau 1, monter un moteur, vérifier que les vis M3x8 ne touchent pas le bobinage.
3. Imprimer le plateau 2, peser les pièces et passer les valeurs de l'interface en `mesure`.
