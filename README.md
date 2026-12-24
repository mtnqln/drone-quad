# Drone quad 440

Quadricoptère de 440 mm imprimé en 3D : batterie 3S d'au moins 2200 mAh, Raspberry Pi ou Arduino au centre, caméra ou puce IA en modules.

![Aperçu du châssis](chassis/docs/apercu.png)

| Partie | État |
|---|---|
| [`chassis/`](chassis/) | v2.1 conçue et simulée, prête pour un essai d'impression |
| [`electronique/`](electronique/) | achats proposés, rien de commandé |
| [`software/`](software/) | à démarrer |

## Châssis
Choix techniques, limites et ajout de modules : [`chassis/COMPTE_RENDU.md`](chassis/COMPTE_RENDU.md).

## Électronique
- Liste d'achat proposée, environ 400 € hors port ; rien n'est commandé.
- 4 moteurs A2212, 4 ESC 30 A, contrôleur de vol F405, radio FlySky, batterie 3S 2200 mAh.
- Commander d'abord 1 seul moteur pour mesurer ses filetages.
- Contrôleur de vol : attendre le choix de l'architecture logicielle (demande 0002).
- Détail, câblage et sécurité : [`electronique/ACHATS.md`](electronique/ACHATS.md).

Les parties échangent par [`partage/`](partage/) : dimensions, contraintes, questions et décisions. **Humains et agents commencent par [`AGENTS.md`](AGENTS.md).**

```bash
pip install -r outils/requirements.txt
python3 outils/spec.py get chassis.batterie     # lire une spec
python3 outils/spec.py demandes electronique    # voir ce qu'on attend d'une partie
python3 outils/spec.py check                    # vérifier que tout est compatible
```
