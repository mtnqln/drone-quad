# Partie châssis
Applique d'abord les règles de `../AGENTS.md`.

- **Source de vérité :** `grand-drone/src/frame.py` et `petit-drone/src/frame.py` (dictionnaire `P`). Ne modifie jamais un STEP, STL ou gcode à la main.
- **Régénérer :** dans le dossier du drone, `./build.sh`, puis `./build.sh --publier` une fois vérifié. Il faut `chassis/requirements.txt` et PrusaSlicer 2.7.x.
- **Contraintes fixes :** Elegoo Neptune 3 Pro, 225x225x280 mm, buse 0.4, firmware d'origine, PLA+, sans support.
- **Avant de publier :** maillages étanches, aucune interférence, gcode dans les limites. Refais les contrôles de `VERIFICATION.md` touchés par le changement et actualise-le.
- **À publier dans l'interface :** dimensions, masses, fixations, enveloppes de composants, limites mécaniques et thermiques.
- **Gcode :** 20 à 30 Mo par gros plateau. Ne le commite qu'avec une nouvelle version du châssis.
- **`commun/` sert aux deux drones :** après une modification, reconstruire et tester les deux.
