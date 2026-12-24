# Drone quad 440

Quadricoptère de 440 mm imprimé en 3D : batterie 3S d'au moins 2200 mAh, Raspberry Pi ou Arduino au centre.

![Aperçu du châssis](chassis/docs/apercu.png)

| Partie | État |
|---|---|
| [`chassis/`](chassis/) | v2 conçue et simulée, pas encore imprimée |
| [`electronique/`](electronique/) | [liste d'achat](electronique/ACHATS.md) proposée (environ 300 €), rien de commandé |
| [`software/`](software/) | à démarrer |

Les parties échangent par [`partage/`](partage/) : dimensions, contraintes, questions et décisions. **Humains et agents commencent par [`AGENTS.md`](AGENTS.md).**

```bash
pip install -r outils/requirements.txt
python3 outils/spec.py get chassis.batterie     # lire une spec
python3 outils/spec.py demandes electronique    # voir ce qu'on attend d'une partie
python3 outils/spec.py check                    # vérifier que tout est compatible
```
