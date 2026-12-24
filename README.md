# Drone quad

Deux quadricoptères imprimés en 3D, avec caméra ou puce IA en modules.

| | Grand drone | Petit drone |
|---|---|---|
| Usage | extérieur, modules lourds | intérieur |
| Taille, hélices | 440 mm, 10 pouces | 260 mm, 5 pouces protégées |
| Châssis | 4 bras vissés, 375 g | un seul bloc, 171 g avec protections |
| Batterie | 3S 2200 mAh ou plus | 3S 1300 mAh (à confirmer) |
| Composants | [liste proposée](electronique/grand-drone/ACHATS.md) | [à choisir](partage/demandes/0005-composants-petit-drone.md) |
| | ![Grand drone](chassis/grand-drone/docs/apercu.png) | ![Petit drone](chassis/petit-drone/docs/apercu.png) |

| Partie | État |
|---|---|
| [`chassis/`](chassis/) | grand v2.1 et petit v1.0 calculés, prêts pour un essai d'impression |
| [`electronique/`](electronique/) | achats proposés, rien de commandé |
| [`software/`](software/) | à démarrer |

## Châssis
- Choix, limites et modules : [grand drone](chassis/grand-drone/COMPTE_RENDU.md), [petit drone](chassis/petit-drone/COMPTE_RENDU.md).
- Aucun des deux n'est imprimé : les résultats viennent de calculs.
- Le petit tient en un seul bloc, imprimé en 11 h 30 environ.
- Aucun ne résiste à une chute franche. Prévoir des patins souples.

## Électronique (grand drone)
- Liste d'achat proposée, environ 400 € hors port ; rien n'est commandé.
- 4 moteurs A2212, 4 ESC 30 A, contrôleur de vol F405, radio FlySky, batterie 3S 2200 mAh.
- Commander d'abord 1 seul moteur pour mesurer ses filetages.
- Contrôleur de vol : attendre le choix de l'architecture logicielle (demande 0002).
- Détail, câblage et sécurité : [`electronique/grand-drone/ACHATS.md`](electronique/grand-drone/ACHATS.md).

Les parties échangent par [`partage/`](partage/) : dimensions, contraintes, questions et décisions. **Humains et agents commencent par [`AGENTS.md`](AGENTS.md).**

```bash
pip install -r outils/requirements.txt
python3 outils/spec.py get chassis.batterie     # lire une spec du grand drone
python3 outils/spec.py get petit-drone/chassis  # la même chose pour le petit
python3 outils/canal.py etat                    # qui travaille sur quoi en ce moment
python3 outils/spec.py demandes electronique    # voir ce qu'on attend d'une partie
python3 outils/spec.py check                    # vérifier que tout est compatible
```
