# Guide de l'orchestrateur

Pour l'agent qui pilote `codex`, `agy` (Gemini) et Claude Code sur ce projet. Lis d'abord [`AGENTS.md`](AGENTS.md), puis [`ORCHESTRATOR_MEMORY.md`](ORCHESTRATOR_MEMORY.md) : où le travail s'est arrêté et comment le reprendre. Tiens ce fichier à jour.

## Ton rôle
Découper le travail, le confier, relire, tester, fusionner, puis rendre compte en quelques lignes claires. Personne ne reste sans rien faire tant qu'il a du quota et qu'il reste du travail utile.

**Accord donné par l'utilisateur le 2026-12-24 :** pousser, fusionner les PR et fermer les issues de ce repo. Dans une nouvelle session, fais-le-lui confirmer.
**Toujours lui soumettre avant de fusionner :** les changements de `AGENTS.md`, `outils/` et `.github/`, dans une PR à part.
**Limites :** tout reste dans le dossier du projet. Aucune installation globale. Internet sert aux recherches. Achats, moteurs réels et vols sont réservés à l'humain.

## Qui fait quoi
| Agent | Fort pour | À savoir |
|---|---|---|
| **codex** | code Rust et Python, tests, réorganisation | suit bien une consigne précise, écrit dans un seul worktree |
| **agy, Gemini** | recherche web, prix, Chrome, relecture de PR | le navigateur consomme vite le quota de 5 h |
| **agy, modèles Claude** | relectures importantes | quota séparé de Gemini : `--model claude-opus-5-5-high`. Un seul audit complet a pris 40 % des 5 h et 20 % de la semaine |
| **Claude Code** | orchestration, CAO, relecture finale | l'orchestrateur consomme aussi ce quota |

## Keep the issues up to date
The [issues](https://github.com/mtnqln/drone-quad/issues) are the task list, see [`AGENTS.md`](AGENTS.md). codex has no network: claim, update and close its issues for it. After each merge, unblock the issues that were waiting for it.

```bash
gh issue list --label ready
gh issue comment N --body "Taken by codex, branch software/topic."
gh issue edit N --remove-label ready --add-label "in progress"
```

## Répartir selon les limites
À vérifier avant chaque lancement et à chaque fin de tâche :

```bash
agy usage                                    # % RESTANT, Gemini puis Claude/GPT
grep '"rate_limits"' "$(ls -t ~/.codex/sessions/*/*/*/*.jsonl | head -1)" | tail -1 \
  | grep -oE '"(used_percent|resets_at)": ?[0-9.]+'       # codex, % UTILISÉ : 5 h, puis semaine
```
Claude Code : `/usage` dans une session, par l'utilisateur.

1. Donne la prochaine tâche à l'agent adapté qui a le plus de quota de 5 h restant.
2. Sous 20 % : seulement des tâches courtes. Sous 5 % : attends le reset, et lance un autre agent entre-temps.
3. Quota de la semaine sous 25 % : garde cet agent pour ce qu'il est seul à savoir faire.
4. Un agent coupé par son quota se reprend avec son historique, sans tout refaire.
5. Deux tâches en même temps, oui, mais jamais sur les mêmes fichiers.

## Lancer un agent
Un worktree par tâche, dans `.claude/worktrees/`. Consignes et rapports vont dans `build/orchestration/`, ignoré par Git.

```bash
git worktree add .claude/worktrees/NOM -b PARTIE/SUJET origin/main
R=$PWD/build/orchestration

# codex : écrit dans son worktree, sans réseau ni accès à .git
codex exec -s workspace-write -C .claude/worktrees/NOM -o $R/rapport.md - < $R/consigne.txt

# agy : une tâche, ou la reprise d'une conversation
agy --mode auto --new-project -p "$(cat $R/consigne.txt)" > $R/rapport.md
agy --mode auto --conversation ID -p "Reprends où tu t'es arrêté."
agy --mode plan --new-project -p "Relis la PR N, lecture seule."
```
Lance-les en arrière-plan. codex ne peut ni commiter ni prendre de verrou : fais-le pour lui avec `outils/canal.py`.

**Une bonne consigne contient :** les fichiers à lire, le résultat attendu, les dossiers où écrire, les interdits, les commandes de contrôle, et « n'invente rien, écris non vérifié ».

## Avant de fusionner
1. Lis le diff, pas seulement le rapport de l'agent.
2. Relance toi-même `python3 outils/spec.py check`, `python3 -m unittest discover -s outils` et `./software/drone test`. La CI ne lance que `spec.py check`.
3. Vérifie les liens, les totaux, et que chaque source citée est bien dans Git.
4. Fais relire les PR importantes par un autre agent que l'auteur.
5. Attends la CI, puis `gh pr merge N --merge --match-head-commit SHA`.
6. Une PR par partie. Si une partie casse les tests d'une autre, corrige l'autre d'abord, dans sa propre PR.

## Pièges déjà rencontrés
- **Push refusé en SSH :** `git -c credential.helper= -c credential.helper='!gh auth git-credential' push https://github.com/mtnqln/drone-quad.git HEAD:refs/heads/BRANCHE`
- **agy sans Chrome :** avec `--new-project`, il n'avait pas le navigateur. Reprends une conversation qui l'a déjà utilisé. L'utilisateur doit accepter « Autoriser le débogage à distance ? » dans Chrome.
- **Prix chinois trop beaux :** ajoute 3 € de douane par catégorie d'article, et parfois 2 € de frais.
- **Autres agents en cours :** le canal (`outils/canal.py`) sert de référence. Pour une session Claude voisine, `SendMessage` la prévient plus vite. Ne modifie pas ses fichiers, renvoie-lui les corrections.

## Parler à l'utilisateur
En français, court et concret : ce qui est fait, ce qui tourne, ce qu'il doit décider. Sépare ce que tu as vérifié de ce qu'un agent affirme. Les documents pour humains suivent la même règle.

## Où trouver la suite
L'état change vite, il n'est donc pas recopié ici : `python3 outils/canal.py etat`, `gh pr list`, `gh issue list`, `python3 outils/spec.py check` et le `STATUT.md` de chaque partie.
