# AGENTS.md - règles communes

Drone quadricoptère développé par des humains et des agents, en trois parties indépendantes qui échangent par `partage/`.

| Partie | Dossier | Rôle | Publie dans |
|---|---|---|---|
| Châssis | `chassis/` | structure, CAO, impression 3D | `partage/interfaces/chassis.yaml` |
| Électronique | `electronique/` | choix et achat des composants, câblage | `partage/interfaces/electronique.yaml` |
| Software | `software/` | pilotage, simulation, IA | `partage/interfaces/software.yaml` |

## Au début de chaque tâche
1. Identifie ta partie et lis son `AGENTS.md` et son `STATUT.md`.
2. Lis ce que les autres publient : `python3 outils/spec.py get chassis` (ou ouvre le YAML).
3. Traite les demandes qui te sont adressées : `python3 outils/spec.py demandes electronique`.

Tu n'as pas à fouiller le dossier d'une autre partie. S'il te manque une information, elle doit être publiée : fais une demande.

## Mémoire partagée (`partage/`)
- **`interfaces/`** : l'état actuel, un fichier par partie. C'est la référence pour toute valeur utile à une autre partie.
- **`demandes/`** : les questions d'une partie à une autre, un fichier par demande.
- **`decisions/`** : le pourquoi des choix qui touchent plusieurs parties. On ne réécrit pas une décision, on la remplace.

Chaque valeur a la forme `{valeur, unite, statut, source, note}` :

| Statut | Sens | Peut-on commander ou fabriquer dessus ? |
|---|---|---|
| `mesure` | mesuré sur la vraie pièce | oui |
| `calcule` | issu de la CAO ou d'une simulation | oui, avec une marge |
| `exigence` | imposé par un humain | à respecter |
| `hypothese` | supposé, non confirmé | non, à confirmer d'abord |
| `a_definir` | inconnu, `valeur: null` | non |

## Règles d'écriture
1. Tu écris dans le dossier de ta partie et dans SON fichier d'interface, jamais dans ceux des autres.
2. Tu n'inventes pas une valeur manquante. Tu laisses `a_definir`, ou `hypothese` avec sa source.
3. Une valeur utile à une autre partie change ? Mets à jour ton interface dans le même commit, avec `maj` et `version` : correctif `x.y.Z`, ajout `x.Y.0`, changement incompatible `X.0.0`.
4. Un changement incompatible demande aussi une demande à chaque partie touchée.
5. Avant chaque commit : `python3 outils/spec.py check`. La même vérification tourne sur GitHub.
6. À la fin de la tâche, mets à jour le `STATUT.md` de ta partie : fait, en cours, prochaine étape.

## Faire et traiter une demande
- Copie `partage/demandes/0000-modele.md` en `NNNN-sujet.md`, avec le numéro libre suivant.
- La partie destinataire publie la valeur dans son interface, répond sous `## Réponse` et passe le statut à `repondue`.
- La partie qui a demandé vérifie et passe à `fermee`.

## Git
- Une branche par tâche : `chassis/...`, `electronique/...`, `software/...` ou `partage/...`, puis une pull request.
- Une pull request ne touche qu'une partie, plus `partage/`.
- `AGENTS.md`, `outils/` et `.github/` sont communs : un humain valide leurs modifications.

## Réservé aux humains
- Commander ou payer : un agent propose, un humain achète.
- Armer des moteurs réels ou lancer un vol. Tout premier essai se fait sans hélices.
- Aucun mot de passe, clé ou jeton dans le repo.

## Tests, revue et coordination avant push

- Installer les outils et dépendances uniquement dans le projet, dans un environnement isolé et ignoré par Git. Aucune installation globale. Garder les caches locaux au projet.
- Écrire les tests avant les changements. Vérifier qu'ils détectent le défaut ou la fonctionnalité absente. Couvrir les cas nominaux, limites, entrées invalides, pannes et interactions entre parties.
- Rejouer les régressions et les scénarios historiques disponibles. Pour les simulations, conserver les paramètres, graines, résultats attendus et écarts observés. Distinguer les hypothèses des mesures.
- Avant chaque push, faire dix passes de revue distinctes en examinant le besoin, le périmètre, les sources, les unités, les interfaces, les cas limites, les pannes, les régressions, la reproductibilité et le diff final. Corriger les écarts et rejouer les contrôles concernés.
- Communiquer dès qu'une dépendance apparaît via les demandes et interfaces de partage/. Relire les publications des autres agents avant le push. Documenter dans la PR les commandes, résultats, tests ignorés, limites et validations humaines restantes.
