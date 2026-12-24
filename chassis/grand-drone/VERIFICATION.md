# Vérification du châssis v2.1 (2026-12-24)
Contrôles par calcul, menés par quatre agents indépendants (géométrie, gcode, résistance, modularité). **Rien n'a été imprimé ni volé.** Les choix et limites sont résumés dans [`COMPTE_RENDU.md`](COMPTE_RENDU.md).

## Rejoués par `./build.sh`
| Contrôle | Résultat |
|---|---|
| Interférences entre pièces, modules, vis, Pi 5, Uno, 3 batteries | aucune |
| Matière autour des trous de modules | 3.0 mm au minimum |
| Distance des modules aux disques d'hélice, vus de dessus | caméra 11 mm, Jetson 23 mm |
| Pile ESC + contrôleur de 62x62x27 mm, vis M3x30, 12 fils moteurs, condensateur, XT60 | passent sans contact, 3 mm sous l'étage |
| Garde au sol sous la caméra, de -10 à 40° | 20.8 mm au minimum |
| Surplombs au-delà de 45° | seulement la voûte des trous horizontaux de 3.4 mm (modules) |
| Gcode des 3 plateaux : bornes, températures, débit, îlots | X/Y de 0 à 220.5, Z max 110, 210/60 °C, 8.2 mm³/s, aucun îlot |
| Matière autour des boulons de bras | 101 % (v2.0 : 46 %, rejetée par le même test) |

## Faits une fois, scripts hors du repo
| Contrôle | Résultat |
|---|---|
| Maillages des 4 pièces et des plateaux 1 et 2 | étanches, sans auto-intersection, volume STL/STEP à 0.05 % près |
| Batteries 106x35x25, 116x36x30, 155x48x24 mm | entrent sans toucher les bras |
| Hélices de 10 pouces (v2.0, bras inchangés en plan) | 57 mm entre disques |
| Bras à 12 N et couple moteur | 0.3 mm de flèche, sécurité 9 |
| Atterrissage dur (39 N vertical, 19.6 N latéral, 5 directions) | sécurité 4.2, base du pied |
| Atterrissage à 5 g sur 2 pieds, batterie 376 g | sécurité 6.7 (bras) |
| Module avant, 5 g, centre de gravité à x=100 mm | sécurité 4.3 à 100 g, 3 à 150 g, 2.3 à 200 g |
| Module sur l'étage, 400 g : plaques et bras seulement | sécurité 5.8 |
| Premier mode du châssis | 70 Hz (63 à 77 selon la rigidité du PLA+) |
| ESC de 100 g déplacés des bras au centre, batterie 170 g | premier mode de 70 à 72 Hz ; atterrissage à 5 g sur 2 pieds : sécurité de 9.2 à 8.9 |
| **Chute de 0.5 m, sol rigide** | **sécurité 0.33 : casse** |

| Batterie | Masse en vol | Poussée/poids | Autonomie estimée en v2.0 |
|---|---|---|---|
| 3S 2200 (173 g) | 1.12 kg | 2.9 | 9 à 11 min |
| 3S 5000 (376 g) | 1.32 kg | 2.4 | 16 à 20 min |

**Hypothèses :** rigidité 2500 MPa, 45 MPa dans le plan, 20 MPa entre couches, 800 g de poussée par moteur, masses de composants non pesées. Les sécurités excluent les pics de contrainte sur moins de 2 mm³.
**Calculés sur la v2.0 seulement :** pieds et chute (pied inchangé en v2.1).
**Non vérifié :** adhérence et retrait réels, choc transitoire, fatigue, fluage à chaud, résistance de l'étage et du support caméra, profondeur de filetage des moteurs, chaleur et encombrement réel de la pile ESC, XT60 avec la batterie de 155 mm, perçages de la Jetson (relevés sur plan NVIDIA, non cotés).
