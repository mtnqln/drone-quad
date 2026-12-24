# Partie électronique
Applique d'abord les règles de `../AGENTS.md`.

- **Point de départ :** `python3 ../outils/spec.py get chassis` donne les dimensions, fixations et limites. Pas besoin d'ouvrir `chassis/`.
- **Liste d'achat :** `nomenclature.csv`. Statuts : `a_choisir`, `propose`, `valide`, `commande`, `recu`.
- **Proposer un composant :** remplir modèle, prix, lien et date du prix, d'après la fiche du fabricant si elle existe. Reporter ses dimensions, sa masse et ses caractéristiques dans l'interface, puis lancer `check`.
- **Commander :** seulement après passage à `valide` par un humain, qui fait l'achat lui-même.
- **À réception :** peser et mesurer, puis passer les valeurs en `mesure`.
- **À publier dans l'interface :** masses, dimensions, tensions, courants, protocoles, bus et broches utiles au software.
