# Grand drone (440 mm)
Deux plaques, quatre bras identiques avec pied intégré, six entretoises. Choix et limites : [`COMPTE_RENDU.md`](COMPTE_RENDU.md).

- `src/` : CAO paramétrique (CadQuery), modules et tests ; découpe et profil dans `../commun/`
- `cao/` : STEP et STL
- `impression/` : gcode prêts à imprimer et projets 3MF
- `VERIFICATION.md` : contrôles et limites

## Imprimer
Lancer `drone_plateau_1.gcode` puis `drone_plateau_2.gcode` : environ 15 h 30 et 189 g de PLA+ chacun. `drone_plateau_3.gcode` contient les modules facultatifs (étage et support caméra) : 1 h 40, 16 g. Le nivellement doit déjà être enregistré dans l'imprimante, le fichier le recharge sans le refaire. Retirer ensuite la bordure.

## Visserie
- 16 M3x50, écrous nylstop et 32 rondelles (bras), 0.25 N·m au plus
- 16 M3x8 (moteurs), sans rondelle, 0.12 N·m au plus
- 4 M2.5x16 et écrous, sans rondelle (Pi ou Uno au centre, sans la pile) ; tête de 4.5 mm au plus près du connecteur de l'Uno
- Pile ESC + contrôleur : 4 M3x30 au plus, écrous et silentblocs (fournis dans le kit proposé)
- 2 sangles de 20 mm, colliers pour les fils moteurs
- Étage : 4 entretoises M3 femelle-femelle de 30 mm, 8 M3x8
- Caméra : 4 M3x12 et écrous (2 pour le socle, 2 pour le pivot), 4 M2 et écrous

## Montage
- ESC 4 en 1 et contrôleur : empilés au centre de la plaque haute, têtes de vis dessous, 27 mm de haut au plus. La Pi va alors sur l'étage (l'Uno n'y a pas de trous).
- Fils moteurs : à plat sur le bras, entre les boulons, puis à côté de l'entretoise de l'étage. XT60 : par la fenêtre arrière de la plaque haute.
- Étage : poser les 4 vis du dessous avant de fermer la baie de la batterie.
- Les M3x8 entrent d'environ 3.4 mm dans le moteur : vérifier qu'elles ne touchent pas le bobinage.
- Arduino Uno avec une batterie de plus de 28 mm d'épaisseur : monter par le dessous les 2 vis opposées à l'USB.
- Équilibrer les hélices et poser la centrale inertielle sur mousse.
