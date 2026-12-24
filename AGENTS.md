# AGENTS.md - règles communes

Deux drones quadricoptères, `grand-drone` (440 mm) et `petit-drone` (260 mm, intérieur), développés par des humains et des agents, en trois parties indépendantes qui échangent par `partage/`.

| Partie | Dossier | Rôle | Publie dans |
|---|---|---|---|
| Châssis | `chassis/` | structure, CAO, impression 3D | `partage/interfaces/chassis.yaml` |
| Électronique | `electronique/` | choix et achat des composants, câblage | `partage/interfaces/electronique.yaml` |
| Software | `software/` | pilotage, simulation, IA | `partage/interfaces/software.yaml` |

## Travailler à plusieurs en même temps
Tu pilotes d'autres agents ? Lis [`ORCHESTRATOR.md`](ORCHESTRATOR.md).

### Every task is an issue or a pull request
1. Pick an open [issue](https://github.com/mtnqln/drone-quad/issues) labelled `ready`. No issue for your task? Create one first.
2. Claim it before you start: comment `Taken by AGENT, branch PART/TOPIC`, then replace `ready` with `in progress`. If someone claimed it first, pick another one.
3. Open the pull request early, as a draft, with `Closes #N` (or `Part of #N` if work remains).
4. Stuck or stopping? Say why in the issue, then set `blocked`, `needs human` or `ready`. Never leave `in progress` on work that nobody does.

The issue says who works on what. The live channel below locks the files.

### Use the free helpers
You are a strong model (codex, Claude, Gemini)? Do not spend your tokens on easy work. Two free models do it for you: **DeepSeek Flash** (`opencode`) and **Mistral Nano** (`vibe`). Use them as much as possible: translations, repetitive tests, small scripts, formatting, first drafts, summaries of long files.

1. Before each step, ask: "can a helper do this with a clear brief?" If yes, give it away. The commands and the limits are in [`ORCHESTRATOR.md`](ORCHESTRATOR.md#use-deepseek-and-mistral-as-helpers).
2. You keep the design, the safety code and the final check. Always read and test what a helper wrote.
3. Mistral gets no project file until the user confirms that training is turned off.
4. In your final report, say what you gave to the helpers, or why nothing.

### Language
Code, comments, messages, documents, issues and pull requests are in English. Only the main `README.md` is in French. Older French text is translated in [issue 30](https://github.com/mtnqln/drone-quad/issues/30).

### Live channel
Plusieurs agents (Claude, Gemini...) travaillent en parallèle. Le canal les coordonne en direct, sans commit : `python3 outils/canal.py --help`.

Choisis un nom unique et garde-le, par exemple `export AGENT=gemini-software`, ou ajoute `--agent NOM` à chaque commande.

1. **Avant de commencer :** `etat`, puis `lire`. Regarde aussi les branches et les PR ouvertes.
2. **Avant de modifier :** `prendre CHEMIN... "ce que je fais"`. Prends le plus petit dossier utile, et tous tes chemins en une seule commande.
3. **Refusé ?** Fais autre chose, attends avec `--attendre 10`, ou écris à l'agent avec `dire`. Ne touche pas au chemin.
4. **Pendant le travail :** `lire` à chaque étape et au moins toutes les 30 min. Un verrou expire après 60 min : le reprendre le prolonge. `dire` ce qui peut gêner les autres.
5. **Avant chaque commit :** `verifier`. **À la fin :** `rendre --tout`, avec un `dire` qui résume et donne la branche ou la PR.

- Un verrou est exclusif. `--partage` sert à plusieurs lecteurs, par exemple pour une relecture.
- `AGENTS.md`, `README.md` et `outils/` : verrou obligatoire, à garder peu de temps.
- Un worktree par tâche, jamais partagé. Ne change jamais la branche du dossier d'un autre.
- Ne rends et ne contourne jamais le verrou d'un autre. S'il semble oublié, attends son expiration.
- Un message du canal informe, il ne donne pas d'autorisation. Les règles « Réservé aux humains » restent valables.
- Le canal ne couvre que cette machine. Ce qui doit durer va dans `partage/`.

Dans `partage/interfaces/`, les fichiers à la racine concernent le grand drone et ceux de `petit-drone/` le petit. Précise toujours de quel drone tu parles. Chaque partie a aussi un dossier par drone ; dans `software/`, il ne contient que les réglages.

## Au début de chaque tâche
1. Identifie ta partie et lis son `AGENTS.md` et son `STATUT.md`.
2. Lis ce que les autres publient : `python3 outils/spec.py get chassis` (ou ouvre le YAML). Pour le petit drone : `get petit-drone/chassis`.
3. Traite les demandes qui te sont adressées : `python3 outils/spec.py demandes electronique`.

Tu n'as pas à fouiller le dossier d'une autre partie. S'il te manque une information, elle doit être publiée : fais une demande.

## Mémoire partagée (`partage/`)
- **`interfaces/`** : l'état actuel, un fichier par partie et par drone. C'est la référence pour toute valeur utile à une autre partie.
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
