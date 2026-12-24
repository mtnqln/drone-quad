# Châssis
Deux plaques, quatre bras identiques avec pied intégré, six entretoises.

- `src/` : CAO paramétrique (CadQuery), découpe et profil d'impression
- `cao/` : STEP et STL
- `impression/` : gcode prêts à imprimer et projets 3MF
- `VERIFICATION.md` : contrôles et limites

## Imprimer
Lancer `drone_plateau_1.gcode` puis `drone_plateau_2.gcode` : environ 14 h 30 et 178 g de PLA+ chacun. Le nivellement doit déjà être enregistré dans l'imprimante, le fichier le recharge sans le refaire. Retirer ensuite la bordure.

## Visserie
- 16 M3x50, écrous nylstop et rondelles (bras)
- 16 M3x8 (moteurs)
- 4 M2.5x16 et écrous (carte)
- 2 sangles de 20 mm, colliers pour les ESC

## Montage
- Les M3x8 entrent d'environ 3.4 mm dans le moteur : vérifier qu'elles ne touchent pas le bobinage.
- Arduino Uno avec une batterie de plus de 28 mm d'épaisseur : monter par le dessous les 2 vis opposées à l'USB.
- Équilibrer les hélices et poser la centrale inertielle sur mousse.
