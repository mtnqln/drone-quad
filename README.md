# Drone quad

Deux drones quadricoptères imprimés en 3D, avec un logiciel de vol en Rust.

| | Grand drone | Petit drone |
|---|---|---|
| | ![Grand drone](chassis/grand-drone/docs/apercu.png) | ![Petit drone](chassis/petit-drone/docs/apercu.png) |
| Usage | extérieur, caméra et modules lourds | intérieur, hélices protégées |
| Taille, hélices | 440 mm, 10 pouces | 260 mm, 5 pouces |
| Châssis | 4 bras vissés, 375 g | un seul bloc, 171 g avec protections |
| Pièces à acheter | [environ 292 €](electronique/grand-drone/ACHATS.md) | [environ 167 ou 197 € selon les moteurs](electronique/petit-drone/ACHATS.md) |
| Imprimer et monter | [guide](chassis/grand-drone/README.md) | [guide](chassis/petit-drone/README.md) |

Le prix du grand comprend la radio, le chargeur et les accessoires de sécurité, qui servent aux deux.

## Où en est-on
| Partie | Fait | Reste à faire |
|---|---|---|
| [Châssis](chassis/README.md) | les deux modèles, contrôlés par calcul | imprimer, peser, tester |
| [Électronique](electronique/README.md) | listes d'achat proposées | choisir les moteurs du petit, valider, acheter |
| [Software](software/README.md) | contrôle de vol testé en simulation | pilotes de la carte, essais réels |

**Rien n'est imprimé, acheté ni testé en vol.** Aucun des deux châssis ne résiste à une vraie chute.

## Essayer la simulation
Il faut Rust, Python 3 et PyYAML (`pip install -r outils/requirements.txt`, dans un `.venv` du projet).

```bash
./software/drone                    # démonstration rapide
./software/drone demo petit-drone   # la même avec le petit
./software/drone test               # tout vérifier
```

## Sécurité
Tout premier essai de moteur se fait **sans hélices**. Un humain valide chaque achat, chaque armement et chaque vol.

## En savoir plus
- Choix et limites du châssis : [grand](chassis/grand-drone/COMPTE_RENDU.md), [petit](chassis/petit-drone/COMPTE_RENDU.md)
- Dimensions, questions en cours et décisions communes : [`partage/`](partage/)
- Tâches à faire et en cours : [issues](https://github.com/mtnqln/drone-quad/issues). Pour débuter : [`good first issue`](https://github.com/mtnqln/drone-quad/issues?q=is%3Aopen+label%3A%22good+first+issue%22)
- Participer, humain ou agent : [`AGENTS.md`](AGENTS.md). Piloter plusieurs agents : [`ORCHESTRATOR.md`](ORCHESTRATOR.md)
