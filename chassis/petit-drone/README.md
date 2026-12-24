# Petit drone (260 mm, intérieur)
Un corps en un bloc et quatre protections d'hélice. Choix et limites : [`COMPTE_RENDU.md`](COMPTE_RENDU.md).

![Aperçu](docs/apercu.png)

- `src/` : CAO paramétrique, modules et tests ; `cao/` : STEP et STL ; `impression/` : gcode et 3MF
- `./build.sh` régénère et teste tout, `./build.sh --publier` remplace les fichiers publiés

## Imprimer
| Fichier | Contenu | Durée | PLA+ |
|---|---|---|---|
| `petit_plateau_1.gcode` | corps | 11 h 30 | 130 g |
| `petit_plateau_2.gcode`, **à lancer 2 fois** | 2 protections | 1 h 50 | 23 g |
| `petit_plateau_3.gcode`, facultatif | étage et support caméra | 1 h 40 | 16 g |

Le nivellement doit déjà être enregistré dans l'imprimante. Retirer ensuite la bordure.

## Visserie
- Moteurs en 16x19 (2205) ou 16x16 (2306, 2207), Ø 29 mm au plus : 16 M3x10 avec protections (16 M3x8 sans), 0.12 N·m au plus
- Contrôleur 30.5 : 4 M3x20 et écrous, amortisseurs (longueur à confirmer selon la carte)
- Étage : 4 entretoises M3 femelle-femelle de 30 mm, 4 M3x20 dessous, 4 M3x8 dessus, 0.2 N·m au plus
- Caméra : 4 M3x12 et écrous, 4 M2x8 et écrous
- Pi ou Pi Zero : 4 M2.5x14, écrous, entretoises de 5 mm
- 1 sangle de 20 mm

## Montage
- Mesurer la profondeur des filetages du moteur avant de serrer : une vis trop longue touche le bobinage.
- Moteur en 16x16 : pousser les 2 vis des fentes vers le centre. En 16x19 : vers l'extérieur.
- Serrer les 4 vis en croix, puis vérifier à la main que le moteur ne glisse pas dans les fentes.
- La protection se glisse entre le moteur et le bras, arceau vers l'extérieur.
- Poser les vis des cartes et de l'étage avant la batterie : leurs têtes ou écrous sont dessous.
