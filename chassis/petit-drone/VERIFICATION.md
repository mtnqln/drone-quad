# Vérification du petit drone v1.0 (2026-12-24)
Contrôles par calcul, menés par trois agents indépendants, puis refaits sur la géométrie finale. **Rien n'a été imprimé ni volé.**

## Rejoués par `./build.sh`
| Contrôle | Résultat |
|---|---|
| Assemblage : corps, protections, hélices, moteurs, vis, cartes, 2 batteries, modules | 53 contrôles OK, aucune interférence |
| Accès du tournevis aux vis moteur | tige de 6 mm de rayon |
| Garde au sol sous la sangle de batterie | 8 mm au moins |
| Champ caméra standard et grand angle | dégagé sans incliner |
| Gcode des 3 plateaux | dans les limites, aucun îlot dans le vide, colonnes de vis pleines |

## Résistance, faite une fois sur la géométrie finale (scripts hors du repo)
Masse totale 686 g : batterie 120 g, étage 150 g, caméra 20 g.

| Cas | Sécurité |
|---|---|
| 4 moteurs à 8 N | 8.8 |
| 2 moteurs en diagonale à 8 N | 8.5 |
| Atterrissage à 5 g sur 2 pieds, avec effort latéral | 5.5 |
| Atterrissage à 5 g sur 1 pied, avec effort latéral | 3.8 |
| Le même, étage à 250 g / 350 g | 3.3 / 2.9 |
| Le même, étage à 150 g et caméra à 100 g | 3.1 |
| **Chute à plat sur sol dur** | **casse vers 5 cm** |

Modes propres (étage 250 g) : 45, 68, 100, 101, 104, 121, 140, 175, 194, 205, 214, 230 Hz.

**Masse en vol sans module :** environ 540 g, poussée/poids 3.7 avec 500 g par moteur (supposés).

**Hypothèses :** rigidité 2500 MPa, 45 MPa dans le plan, 20 MPa entre couches, sol et mur rigides, masses de composants non pesées. Les sécurités excluent les pics sur moins de 2 mm³.
**Chocs de côté :** calculés sur une variante proche (croix de 135 g), pas sur la finale.
**Non vérifié :** adhérence et vrillage, fatigue, chaleur, patins, résistance des modules, ESC sur les bras.
