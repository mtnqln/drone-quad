# Partie software
Applique d'abord les règles de `../AGENTS.md`.

- **`vol/`** : stabilisation, pilotage, sécurités. **`simulation/`** : modèle du drone et essais virtuels. **`ia/`** : fonctions embarquées ajoutées par-dessus.
- **Point de départ :** `python3 ../outils/spec.py get chassis` et `get electronique` donnent masses, géométrie, vibrations et matériel. Le code lit ces valeurs ou cite leur nom, il ne les recopie pas sans source.
- **Séparation :** le vol doit rester sûr si l'IA s'arrête ou se trompe. L'IA envoie des consignes, elle ne commande pas les moteurs.
- **Ordre des essais :** simulation, puis banc sans hélices, puis vol par un humain.
- **À publier dans l'interface :** puissance de calcul, capteurs, bus et fréquences nécessaires.
