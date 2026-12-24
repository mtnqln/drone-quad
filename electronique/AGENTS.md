# Partie électronique

Appliquer les [règles communes](../AGENTS.md). Depuis la racine, lire les contraintes du drone concerné.

| Dossier | Commande | Interface à publier |
|---|---|---|
| grand-drone | `python3 -B outils/spec.py get chassis` | [Grand](../partage/interfaces/electronique.yaml) |
| petit-drone | `python3 -B outils/spec.py get petit-drone/chassis` | [Petit](../partage/interfaces/petit-drone/electronique.yaml) |

- Tenir à jour ACHATS.md et nomenclature.csv dans chaque dossier. Compter le matériel commun uniquement dans grand-drone.
- Indiquer modèle, quantité, prix unitaire ou par lot, date et lien. Laisser le prix vide si inconnu.
- Utiliser `a_choisir` ou `propose` avant décision humaine. Seul un humain valide et achète.
- Publier masses, dimensions, tensions, courants, protocoles, bus et broches avec leur source. Mesurer à réception.
- Recalculer les totaux et lancer `python3 -B outils/spec.py check`. Le contrôle du bras ne vérifie pas l’empilement central.
