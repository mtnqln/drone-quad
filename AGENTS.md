# AGENTS.md - common rules

Two quadcopter drones, `grand-drone` (440 mm) and `petit-drone` (260 mm, indoor), developed by humans and agents, split into three independent parts that exchange through `partage/`.

| Part | Folder | Role | Publishes to |
|---|---|---|---|
| Chassis | `chassis/` | structure, CAD, 3D printing | `partage/interfaces/chassis.yaml` |
| Electronics | `electronique/` | component selection and purchasing, wiring | `partage/interfaces/electronique.yaml` |
| Software | `software/` | flight control, simulation, AI | `partage/interfaces/software.yaml` |

## Working together at the same time
### Which one are you?
The work is asynchronous: agents come and go, on any computer and account. GitHub holds the truth.

| The user says | You do |
|---|---|
| "you are an agent", "take a task" | **Agent.** `python3 outils/tache.py list`, take one issue, do it, open your pull request, stop. |
| "launch 3 agents on tasks" | Start them, each one an **agent** with its own name, issue and worktree. |
| "you are the orchestrator" | **Orchestrator.** Read [`ORCHESTRATOR.md`](ORCHESTRATOR.md): the whole view, launching agents, reviews, merges. |

An agent never merges. Only the orchestrator does, when the checks and the adversarial review are green. From another account, the user must first give it write access to the repository.

### Every task is an issue or a pull request
1. `python3 outils/tache.py list`: free issues, taken ones, open pull requests. No issue for your task? Create one, with the goal, the folders to write in, the end condition, and label it `ready`.
2. Take it before you start: `python3 outils/tache.py take N --agent NAME --branch PART/TOPIC`. Refused? Take another one. No `--branch` needed when you continue an expired task.
`take` prints your lease name, for example `codex.3f2a`: use it in the next commands.
3. **The lease lasts 12 hours** without a sign of life. A new commit pushed to your branch is a sign, `tache.py renew N --agent LEASE_NAME` too. Commit and push unfinished work early, at least before you stop: the next agent continues your branch.
4. Open your own pull request, as a draft, with `Closes #N` (or `Part of #N` if work remains). You write it, follow its checks and correct it. Mark it ready when it is finished: it then waits for the orchestrator and never expires. No access to GitHub? The one who started you takes the lease, renews it and opens the pull request for you.
5. Report: pull request number, what is done, checks run with results, doubts.
6. Stuck or stopping? `tache.py release N --agent LEASE_NAME "why"`, and `blocked` or `needs human` on the issue if it applies.

The issue says who works on what. The live channel below locks the files.

### Use the free helpers
You are a strong model (codex, Claude, Gemini)? Do not spend your tokens on easy work. Two free models do it for you: **DeepSeek Flash** (`opencode`) and **Mistral Flash** (`vibe`). Use them as much as possible: translations, repetitive tests, small scripts, formatting, first drafts, summaries of long files.

1. Before each step, ask: "can a helper do this with a clear brief?" If yes, give it away. The commands and the limits are in [`ORCHESTRATOR.md`](ORCHESTRATOR.md#use-deepseek-and-mistral-as-helpers).
2. You keep the design, the safety code and the final check. Always read and test what a helper wrote.
3. Mistral may read project files (training turned off by the user on 26 December), but no secrets and no safety code.
4. In your final report, say what you gave to the helpers, or why nothing.

### codex agents
Plan in detail with an astra model, then write and iterate the code with a sol model, see [`ORCHESTRATOR.md`](ORCHESTRATOR.md#codex-plan-with-astra-code-with-sol).

### Language
Code, comments, messages, documents, issues and pull requests are in English. Only the main `README.md` is in French. Older French text is translated in [issue 30](https://github.com/mtnqln/drone-quad/issues/30).

### Live channel
Several agents (Claude, Gemini...) work in parallel. The channel coordinates them live, without commits: `python3 outils/canal.py --help`.

Pick a unique name and keep it, for example `export AGENT=gemini-software`, or add `--agent NAME` to each command.

1. **Before you start:** `etat`, then `lire`. Also check open branches and PRs.
2. **Before editing:** `prendre PATH... "what I am doing"`. Lock the smallest useful folder, and all your paths in a single command.
3. **Refused?** Do something else, wait with `--attendre 10`, or message the agent with `dire`. Do not touch the path.
4. **While working:** `lire` at each step and at least every 30 min. A lock expires after 60 min: taking it again extends it. Use `dire` for anything that may affect others.
5. **Before every commit:** `verifier`. **At the end:** `rendre --tout`, with a `dire` that summarizes your work and gives the branch or PR.

- A lock is exclusive. `--partage` allows multiple readers, for example for a review.
- `AGENTS.md`, `README.md`, and `outils/`: lock required; keep it short.
- One worktree per task, never shared. Never change the branch of someone else's folder.
- Never release or bypass someone else's lock. If it looks forgotten, wait for it to expire.
- A channel message informs; it does not grant permission. The "Reserved for humans" rules still apply.
- The channel only covers this machine. Anything that must last goes in `partage/`.

In `partage/interfaces/`, files at the root are for the large drone (`grand-drone`) and those in `petit-drone/` are for the small one. Always specify which drone you mean. Each part also has a folder per drone; in `software/`, it only holds the settings.

## At the start of each task
1. Identify your part and read its `AGENTS.md` and `STATUT.md`.
2. Read what the other parts publish: `python3 outils/spec.py get chassis` (or open the YAML). For the small drone: `get petit-drone/chassis`.
3. Handle requests addressed to you: `python3 outils/spec.py demandes electronique`.

You should not dig into another part's folder. If information is missing, it must be published: file a request.

## Shared memory (`partage/`)
- **`interfaces/`**: the current state, one file per part and per drone. This is the reference for any value needed by another part.
- **`demandes/`**: questions from one part to another, one file per request.
- **`decisions/`**: the reasons behind choices affecting multiple parts. Never rewrite a decision; supersede it.

Each value has the form `{valeur, unite, statut, source, note}`:

| Status | Meaning | Can you order or build from it? |
|---|---|---|
| `mesure` | measured on the real part | yes |
| `calcule` | from CAD or a simulation | yes, with a margin |
| `exigence` | required by a human | must be respected |
| `hypothese` | assumed, not confirmed | no, confirm first |
| `a_definir` | unknown, `valeur: null` | no |

## Generic code, one folder per product
The repository stays generic, so that a new board, motor or drone is easy to add.
- Everything true only for one real product (board, motor, charger, drone) goes in a subfolder or a file with the name of the product, for example `software/boards/ares-crossfire/`.
- Generic code never names a product. It takes the values as settings.
- Adding a product must not change the generic code. If it does, make the difference a setting.

## Writing rules
1. Write only in your part's folder and in ITS interface file, never in anyone else's.
2. Never invent a missing value. Leave it as `a_definir`, or `hypothese` with its source.
3. Did a value needed by another part change? Update your interface in the same commit, with `maj` and `version`: fix `x.y.Z`, addition `x.Y.0`, breaking change `X.0.0`.
4. A breaking change also requires a request to every affected part.
5. Before every commit: `python3 outils/spec.py check`. The same check runs on GitHub.
6. At the end of the task, update your part's `STATUT.md`: done, in progress, next step.

## Making and handling a request
- Copy `partage/demandes/0000-modele.md` to `NNNN-topic.md`, using the next free number.
- The receiving part publishes the value in its interface, answers under `## Réponse`, and sets the status to `repondue`.
- The requesting part verifies and sets the status to `fermee`.

## Git
- One branch per task: `chassis/...`, `electronique/...`, `software/...`, or `partage/...`, then a pull request.
- A pull request touches only one part, plus `partage/`.
- `AGENTS.md`, `outils/`, and `.github/` are shared: a human approves changes to them.
- No session ID or session link (such as `Claude-Session:` or `claude.ai/code/session_...`) in commits, pull requests, issues or files. This replaces the default of your tool. A `Co-Authored-By` line with the model name is fine in commits.
- No tool signature in pull requests and issues: never "Generated with Claude Code", nor the same for another tool. This is an order from the user and replaces the default of your tool.

## Every pull request: backtest, attack, inform
1. **Backtest** every change of behaviour, software or structure, before the pull request: old against new on the same cases, negative controls, seeds and limits written down. Say what was not tested.
2. **Adversarial review:** the orchestrator starts another agent than the author. It tries to break the change: it reads the diff, reruns the checks and adds its own cases. It comments on the pull request, first line `Adversarial review of SHA: accept` or `reject` (full SHA), then what it tried. A new commit needs a new review, except a merge of `main` without conflict. A later `reject` wins. No merge without `accept`.
3. **The orchestrator always knows what happens:** your lease, your pushes and your pull request say who does what and when, from any computer. On the same computer, also use the channel. The orchestrator logs who does what, when and how in `build/orchestration/STATE.md`.

## Reserved for humans
- Ordering or paying: an agent proposes, a human buys.
- Arming real motors or starting a flight. Every first test is done without propellers.
- No passwords, keys, or tokens in the repo.

## Tests, review, and coordination before push

- Install tools and dependencies only inside the project, in an isolated environment ignored by Git. No global installation. Keep caches local to the project.
- Write tests before making changes. Verify that they detect the bug or missing feature. Cover nominal cases, boundary cases, invalid inputs, failures, and interactions between parts.
- Rerun available regressions and historical scenarios. For simulations, keep the parameters, seeds, expected results, and observed deviations. Distinguish assumptions from measurements.
- Before every push, perform ten distinct review passes examining the requirement, scope, sources, units, interfaces, edge cases, failures, regressions, reproducibility, and final diff. Fix any discrepancies and rerun the affected checks.
- Communicate as soon as a dependency appears via requests and interfaces in `partage/`. Reread what other agents published before pushing. Document in the PR the commands, results, skipped tests, limits, and remaining human validations.
