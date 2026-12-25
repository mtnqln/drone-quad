# Drone quad

Deux drones quadricoptères imprimés en 3D, avec un logiciel de vol en Rust.

**Rien n'a volé, aucune carte n'a jamais été branchée et les moteurs ne sont pas achetés.** La résistance mécanique n'est que calculée : rien n'est encore mesuré.

| | Grand drone | Petit drone |
|---|---|---|
| | ![Grand drone](chassis/grand-drone/docs/apercu.png) | ![Petit drone](chassis/petit-drone/docs/apercu.png) |
| Usage | extérieur, caméra et modules lourds | intérieur, hélices protégées |
| Taille, hélices | 440 mm, 10 pouces | 260 mm, 5 pouces |
| Châssis | 4 bras vissés, 375 g | un seul bloc, 171 g avec protections |
| Budget estimé | [~292 €](electronique/grand-drone/ACHATS.md) | [~167 ou 197 €](electronique/petit-drone/ACHATS.md) |
| Imprimer et monter | [impression](chassis/grand-drone/README.md) · [montage](chassis/grand-drone/ASSEMBLY.md) | [impression](chassis/petit-drone/README.md) · [montage](chassis/petit-drone/ASSEMBLY.md) |

Moteurs non achetés, prix à revérifier. Le budget du grand inclut la radio, le chargeur et les accessoires de sécurité, communs aux deux.

## Où en est-on
- **[Châssis](chassis/README.md)** : modèles prêts à imprimer (variantes moteurs, et pièce de test de 25 min pour le petit), banc de test et guides de montage prêts. Rien n'est imprimé ni pesé. Résistance calculée et revérifiée. **Grand drone : imprimez d'abord un seul bras et testez-le.**
- **[Électronique](electronique/README.md)** : listes d'achat proposées (batterie 3S, carte GEPRC F405) et [guide de câblage](electronique/WIRING.md) prêts. Rien n'est acheté (moteurs compris) et les prix restent à revérifier.
- **[Software](software/README.md)** : simulation, pilotes et firmware Rust (F405) compilent et passent les tests sur PC ; guides pour [flasher](software/boards/geprc-f405/FLASHING.md) et [tester sur banc](software/boards/geprc-f405/BENCH.md) prêts. Aucune carte n'a été branchée et l'armement est bloqué tant que les réglages ne sont pas enregistrés par USB.

## Sécurité
**Retirez toujours toutes les hélices** avant de brancher la carte, de la flasher ou de tester les moteurs. Un humain valide chaque achat, chaque flash, chaque armement et chaque vol. Avant tout vol extérieur en France, lisez les [règles de vol](partage/FLIGHT_RULES.md).

## Essayer la simulation
Prérequis : Rust, Python 3 et PyYAML (`pip install -r outils/requirements.txt`, dans un `.venv` du projet).

```bash
./software/drone                    # démonstration rapide (grand drone)
./software/drone demo petit-drone   # la même avec le petit drone
./software/drone test               # vérifier la simulation et le firmware sur PC
```

## Liens utiles
- Guides : [choisir son moteur](chassis/README.md) · [câblage](electronique/WIRING.md) · [flasher](software/boards/geprc-f405/FLASHING.md) · [banc sans hélices](software/boards/geprc-f405/BENCH.md)
- Projet : [règles de vol](partage/FLIGHT_RULES.md) · [données partagées (`partage/`)](partage/) · [bilan grand](chassis/grand-drone/COMPTE_RENDU.md) / [petit](chassis/petit-drone/COMPTE_RENDU.md)
- Tâches à faire et en cours : [issues](https://github.com/mtnqln/drone-quad/issues) (pour débuter : [`good first issue`](https://github.com/mtnqln/drone-quad/issues?q=is%3Aopen+label%3A%22good+first+issue%22))
- Contribuer (humain ou agent) : [`AGENTS.md`](AGENTS.md) · [`ORCHESTRATOR.md`](ORCHESTRATOR.md)
