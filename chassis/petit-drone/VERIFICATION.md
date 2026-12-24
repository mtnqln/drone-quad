# Vérification du petit drone v1.0 (2026-12-24)
Contrôles par calcul, menés par trois agents indépendants, puis refaits sur la géométrie finale. **Rien n'a été imprimé ni volé.**

## Rejoués par `./build.sh`
| Contrôle | Résultat |
|---|---|
| Assemblage : corps, protections, hélices, moteurs, vis, cartes, pile ESC + contrôleur de 62x62x27 mm, 2 batteries, modules | 56 contrôles OK, aucune interférence |
| Accès du tournevis aux vis moteur | tige de 6 mm de rayon |
| Garde au sol sous la sangle de batterie | 8 mm au moins |
| Champ caméra standard et grand angle | dégagé sans incliner |
| Gcode des 3 plateaux | dans les limites, aucun îlot dans le vide, colonnes de vis pleines |

## Résistance, faite une fois sur la géométrie finale (scripts hors du repo)
Masse calculée : 706 g, dont batterie 120 g, étage 150 g et caméra 20 g. Le centre de gravité du module avant est au pivot de la caméra, à x=95 mm.

| Cas | Sécurité |
|---|---|
| 4 moteurs à 8 N | 8.6 |
| 2 moteurs en diagonale à 8 N | 8.5 |
| Atterrissage à 5 g sur 2 pieds, avec effort latéral | 5.3 |
| Atterrissage à 5 g sur 1 pied, avec effort latéral | 3.7 |
| Le même, étage à 250 g | 3.2 |
| Le même, étage à 150 g et avant à 80 g / 100 g | 3.2 / 2.9, d'où la limite de 80 g |
| **Chute à plat sur sol dur** | **casse vers 5 cm** |

Modes propres (étage 250 g, caméra 20 g) : 45, 68, 95, 101, 102, 113, 140, 152, 195, 205, 213, 229 Hz.

## Masses
| Élément | Masse |
|---|---|
| Corps / 4 protections, hors bordure (gcode) | 128 g / 43 g, soit 171 g |
| En vol sans module, composants supposés | 540 g, poussée/poids 3.7 à 500 g par moteur |
| Avec 270 g de modules | 810 g, il faut au moins 405 g de poussée par moteur |

La masse du calcul de résistance (706 g) est 4 g sous ce bilan (710 g) : le corps y est estimé à 122 g.

**Hypothèses :** rigidité 2500 MPa, 45 MPa dans le plan, 20 MPa entre couches, sol et mur rigides, masses de composants non pesées. Les sécurités excluent les pics sur moins de 2 mm³.
**Chocs de côté :** calculés sur une variante proche (croix de 135 g), pas sur la finale.
**Non vérifié :** adhérence et vrillage, fatigue, chaleur, patins, résistance des modules, ESC sur les bras.
