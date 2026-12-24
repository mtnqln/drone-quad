# Vérification du petit drone v1.1 (2026-12-24)
Contrôles par calcul, menés par trois agents indépendants, puis refaits sur la géométrie finale. **Rien n'a été imprimé ni volé.**

## Rejoués par `./build.sh`
| Contrôle | Résultat |
|---|---|
| Assemblage : corps, protections, hélices, moteurs, vis, cartes, pile ESC + contrôleur de 62x62x27 mm, 2 batteries, modules | 60 contrôles OK, aucune interférence |
| Moteurs en 16x19 et 16x16, Ø 29 mm, vis M3x8 et M3x10 | se montent sans contact ; 10 mm² d'appui au moins sous chaque tête (14 avec un trou rond) |
| Accès du tournevis aux vis moteur | tige de 6 mm de rayon |
| Garde au sol sous la sangle de batterie | 8 mm au moins |
| Champ caméra standard et grand angle | dégagé sans incliner |
| Gcode des 3 plateaux | dans les limites, aucun îlot dans le vide, colonnes de vis pleines |

## Résistance, faite une fois sur la géométrie finale (scripts hors du repo)
Masse calculée : 705 g, dont batterie 120 g, étage 150 g et caméra 20 g. Le centre de gravité du module avant est au pivot de la caméra, à x=95 mm.

| Cas | Sécurité |
|---|---|
| 4 moteurs à 8 N | 8.6 |
| 2 moteurs en diagonale à 8 N | 8.4 |
| 2 moteurs en diagonale à 12 N | 5.6 |
| Atterrissage à 5 g sur 2 pieds, avec effort latéral | 5.3 |
| Atterrissage à 5 g sur 1 pied, avec effort latéral | 3.8 |
| Le même, étage à 250 g | 3.3 |
| Le même, étage à 150 g et avant à 80 g / 100 g | 3.2 / 3.0, limite gardée à 80 g |
| **Chute à plat sur sol dur** | **casse vers 5 cm** |

Modes propres (étage 250 g, caméra 20 g) : 45, 68, 95, 101, 101, 113, 140, 152, 193, 203, 211, 226 Hz.

## Masses
| Élément | Masse |
|---|---|
| Corps / 4 protections, hors bordure (gcode) | 128 g / 43 g, soit 171 g |
| En vol sans module, composants supposés | 540 g, poussée/poids 3.7 à 500 g par moteur |
| Avec 270 g de modules | 810 g, il faut au moins 405 g de poussée par moteur |

La masse du calcul de résistance (705 g) est 5 g sous ce bilan (710 g) : le corps y est estimé à 122 g.

**Poussée :** le Velox V2306 2550 KV donne environ 1 090 g (10.7 N) en 4S selon un revendeur. En 3S, il reste donc sous les 12 N calculés. À mesurer au banc.
**Hypothèses :** rigidité 2500 MPa, 45 MPa dans le plan, 20 MPa entre couches, sol et mur rigides, masses de composants non pesées. Les sécurités excluent les pics sur moins de 2 mm³.
**Chocs de côté :** calculés sur une variante proche (croix de 135 g), pas sur la finale.
**Non vérifié :** adhérence et vrillage, fatigue, chaleur, patins, résistance des modules, ESC sur les bras.
