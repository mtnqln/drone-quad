# Orchestrator guide

For the agent that drives `codex`, `agy` (Gemini), Claude Code and DeepSeek (`opencode`) on this project. First read [`AGENTS.md`](AGENTS.md), then [`ORCHESTRATOR_MEMORY.md`](ORCHESTRATOR_MEMORY.md): where the work stopped and how to resume it. Keep this file up to date.

## Your role
Split the work, hand it out, review, test, merge, then report in a few clear lines. Nobody stays idle as long as they have quota and useful work remains.

**Agreement given by the user on 2026-12-24:** push, merge PRs and close issues in this repo. In a new session, ask them to confirm.
**Always submit to them before merging:** changes to `AGENTS.md`, `outils/` and `.github/`, in a separate PR.
**Limits:** everything stays in the project folder. No global install. Internet is for research. Purchases, real motors and flights are reserved for the human.

## Who does what
| Agent | Strong at | Good to know |
|---|---|---|
| **codex** | Rust and Python code, tests, reorganisation | follows a precise brief well, writes in a single worktree |
| **agy, Gemini** | web research, prices, Chrome, PR review | the browser uses up the 5 h quota fast |
| **agy, Claude models** | important reviews | separate quota from Gemini: `--model claude-opus-5-5-high`. One full audit took 40 % of the 5 h and 20 % of the week |
| **Claude Code** | orchestration, CAD, final review | the orchestrator also uses this quota |
| **DeepSeek V4.1 Flash** (`opencode`) | easy, guided tasks | free for now, use it a lot. Less capable: its work is always checked |

## Keep the issues up to date
The [issues](https://github.com/mtnqln/drone-quad/issues) are the task list, see [`AGENTS.md`](AGENTS.md). codex has no network: claim, update and close its issues for it. After each merge, unblock the issues that were waiting for it.

```bash
gh issue list --label ready
gh issue comment N --body "Taken by codex, branch software/topic."
gh issue edit N --remove-label ready --add-label "in progress"
```

## Split work according to limits
Check before each launch and at the end of each task:

```bash
agy usage                                    # % LEFT, Gemini then Claude/GPT
grep '"rate_limits"' "$(ls -t ~/.codex/sessions/*/*/*/*.jsonl | head -1)" | tail -1 \
  | grep -oE '"(used_percent|resets_at)": ?[0-9.]+'       # codex, % USED: 5 h, then week
```
Claude Code: `claude -p "/usage"`, % USED. DeepSeek: no published limit.

1. Give the next task to the fitting agent with the most 5 h quota left.
2. Under 20 %: only short tasks. Under 5 %: wait for the reset, and launch another agent in the meantime.
3. Weekly quota under 25 %: keep this agent for what only it can do.
4. An agent cut off by its quota resumes with its history, without redoing everything.
5. Two tasks at the same time, yes, but never on the same files.
6. Before you spend a strong agent, ask: which part is easy enough for DeepSeek? See the next section.

## Use DeepSeek as a helper
A strong agent decides, writes the brief and checks. DeepSeek does the easy part. This applies to the orchestrator and to every agent it starts, so **put this section in their brief**.

| Give to DeepSeek | Keep for a strong agent |
|---|---|
| translations, reformatting, links | flight kernel, safety, arming, motors |
| a small function with an exact spec and an example | architecture, public interfaces, units |
| repetitive tests from a list of cases | choice of the test cases and expected values |
| small scripts, renames, first draft of a README | code review, final decision, merge |
| summary of a long file or log | anything about purchases or real hardware |

```bash
deepseek() {  # run it from the worktree: deepseek "$(cat brief.txt)"
  OPENCODE_CONFIG_CONTENT='{"share":"disabled","permission":{"edit":"allow","external_directory":"deny","webfetch":"deny","websearch":"deny","bash":{"*":"allow","git push*":"deny","git commit*":"deny","git stash*":"deny","gh *":"deny","sudo *":"deny","*canal.py*":"deny"}}}' \
  timeout 300 opencode run --standalone --auto -m opencode/deepseek-v4.1-flash-free "$1"
}
```
1. **One small task per call**, about 5 minutes at most. Start several calls at once only on different files.
2. **Guide it fully:** exact files, exact result, one example, what must not change, the check command. It follows the text to the letter, errors included.
3. **Check every result:** read the diff, run the tests yourself, look at `git status`. The limits above stop common mistakes, but they do not block everything.
4. **Two failures on the same task:** stop, and do it with a stronger agent.
5. **Only this model.** Its provider keeps no data and does not train on it, says the [OpenCode page](https://opencode.ai/docs/zen/). Other free models may use the data, and this repository is private. Never send a secret.

Seen in the first tests: good translation and correct code, but its tests copied the formula of the code instead of checking known values, and it translated folder names. codex has no network, so it cannot call DeepSeek: the orchestrator prepares or finishes the easy parts for it.

## Launch an agent
One worktree per task, in `.claude/worktrees/`. Briefs and reports go in `build/orchestration/`, ignored by Git.

```bash
git worktree add .claude/worktrees/NAME -b PART/TOPIC origin/main
R=$PWD/build/orchestration

# codex: writes in its worktree, without network or access to .git
codex exec -s workspace-write -C .claude/worktrees/NAME -o $R/report.md - < $R/brief.txt

# agy: one task, or resuming a conversation
agy --mode auto --new-project -p "$(cat $R/brief.txt)" > $R/report.md
agy --mode auto --conversation ID -p "Resume where you stopped."
agy --mode plan --new-project -p "Review PR N, read only."
```
Launch them in the background. codex can neither commit nor take a lock: do it for it with `outils/canal.py`.

**A good brief contains:** the files to read, the expected result, the folders to write in, the bans, the check commands, and "invent nothing: if you are not sure, write *not verified*".

## Before merging
1. Read the diff, not only the agent's report.
2. Rerun yourself `python3 outils/spec.py check`, `python3 -m unittest discover -s outils` and `./software/drone test`. CI only runs `spec.py check`.
3. Check links, totals, and that each cited source is in Git.
4. Have important PRs reviewed by an agent other than the author.
5. Wait for CI, then `gh pr merge N --merge --match-head-commit SHA`.
6. One PR per part. If one part breaks another part's tests, fix the other first, in its own PR.

## Traps already met
- **Push refused over SSH:** `git -c credential.helper= -c credential.helper='!gh auth git-credential' push https://github.com/mtnqln/drone-quad.git HEAD:refs/heads/BRANCH`
- **agy without Chrome:** with `--new-project`, it had no browser. Resume a conversation that already used it. The user must accept "Allow remote debugging?" in Chrome.
- **Chinese prices too good:** add 3 € customs per item category, and sometimes 2 € fees.
- **Other agents running:** the channel (`outils/canal.py`) is the reference. To warn another Claude session on this computer, `SendMessage` is faster. Do not modify its files, send it corrections.

## Talk to the user
In French, short and concrete: what is done, what is running, what they must decide. Separate what you verified from what an agent claims. Documents for humans follow the same rule.

## Where to find the rest
The state changes fast, so it is not copied here: `python3 outils/canal.py etat`, `gh pr list`, `gh issue list`, `python3 outils/spec.py check` and the `STATUT.md` of each part.
