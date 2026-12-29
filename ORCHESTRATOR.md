# Orchestrator guide

For the agent in charge, whatever its model. It drives `codex`, `agy` (Gemini), Claude Code, and two helpers, DeepSeek (`opencode`) and Mistral (`vibe`). First read [`AGENTS.md`](AGENTS.md), then [`ORCHESTRATOR_MEMORY.md`](ORCHESTRATOR_MEMORY.md): where the work stopped and how to resume it. Keep this file up to date.

## Taking over the role
The user can give this role to codex, Gemini or Claude at any time: "you are the orchestrator, continue the work". Nothing may depend on the private memory of one tool.

**When you arrive:**
1. Read `AGENTS.md`, this file, `ORCHESTRATOR_MEMORY.md`, then the end of `build/orchestration/STATE.md` (local log, the newest).
2. Check what is true now: `python3 outils/tache.py list` (leases and pull requests, also from other computers), `gh pr list`, `gh issue list`, `git worktree list`, `python3 outils/canal.py etat`, and the running processes. Do not start again a task that still runs.
3. Read `canal.py lire` first. If another orchestrator is active, ask the user and wait. Otherwise say it on the channel: `python3 outils/canal.py --agent NAME dire "I am the orchestrator now"`.
4. Tell the user in 5 lines: what is merged, what runs, what waits for them. Then continue.

**While you work:** write each start, result and decision in `STATE.md`, in one line. Update `ORCHESTRATOR_MEMORY.md` after each merge. A user decision goes there the same day, never only in your own memory.

**When you leave or run out of quota:** commit and push the unfinished work on its branch, update both files, say it on the channel.

**Rights you need:** network, `gh`, `.git`, and the right to start the other tools. codex blocks this by default: the user starts it with the access they accept. A codex orchestrator has not been tested yet.

## Your role
Split the work, hand it out, review, test, merge, then report in a few clear lines. Nobody stays idle as long as they have quota and useful work remains.

**Agreement given by the user on 2026-12-24:** push, merge PRs and close issues in this repo. In a new session, ask them to confirm.
**Always submit to them before merging:** changes to `AGENTS.md`, `outils/` and `.github/`, in a separate PR.
**Limits:** everything stays in the project folder. No global install. Internet is for research. Purchases, real motors and flights are reserved for the human.

## Who does what
| Agent | Strong at | Good to know |
|---|---|---|
| **codex** | Rust and Python code, tests, reorganisation | follows a precise brief well, writes in a single worktree |
| **agy, Gemini Helium** | default for Gemini: translations, documents, simple research, price checks | about half the price of Neon |
| **agy, Gemini Neon** | harder work: Chrome, comparing sources, PR review | same quota as Helium. The browser uses up the 5 h quota fast |
| **agy, Orchestrator (Neon)** | big tasks: plans, then does the work itself. `--model gemini-pro-orchestrator-neon` | three big tasks done well on 2026-12-26. About three of them use up the 5 h quota. Check what its results are compared with |
| **agy, Claude models** | important reviews | separate quota from Gemini: `--model claude-opus-5-5-high`. One full audit took 40 % of the 5 h and 20 % of the week |
| **Claude Code** | orchestration, CAD, final review | the orchestrator also uses this quota |
| **DeepSeek V4.1 Flash** (`opencode`) | whole issues: tests, tools, guides, code outside the flight path | free for now: **always keep it busy**, 3 or 4 tasks at the same time. Its work is always checked |
| **Mistral 5 Flash** (`vibe`) | tiny tasks | free, small quota of unknown size: burn it first. A bit weaker than DeepSeek |

## Keep the issues up to date
The [issues](https://github.com/mtnqln/drone-quad/issues) are the task list. Cut every future task into issues that an unknown agent can do alone: goal, folders, steps, end condition, what blocks it. Each agent takes its own lease with `outils/tache.py`, see [`AGENTS.md`](AGENTS.md). After each merge, unblock the issues that were waiting for it.

**Each time you come back:** `python3 outils/tache.py list`. Review and merge the `READY` pull requests, and look at expired leases. To send one back, comment the reasons and run `gh pr ready N --undo`. An agent that picks up an expired lease takes the issue without `--branch`, then reads that comment. After a `release`, `take` needs `--branch`: pass the branch of the pull request.

## One issue, one agent, one pull request
The order is in the [roadmap](https://github.com/mtnqln/drone-quad/issues/82). Each issue gives the goal, the only folders to write in, the steps, the end condition and what blocks it. The label says who can take it: `agent: helper` (DeepSeek, Mistral), `agent: medium` (Gemini), `agent: strong` (codex, Claude).

1. **Choose** `ready` issues that do not share a folder, as many as the quotas allow.
2. **Launch** one agent per issue, with its own name, worktree and branch. Its first command is `python3 outils/tache.py take N --agent NAME --branch PART/TOPIC`, its last one marks its finished pull request ready (`gh pr ready N`). For an agent without GitHub access, you take the lease, renew it, open its pull request and mark it ready. On this computer, also lock its folders.
3. **Launch** with the same brief for everyone, filled in with `gh issue view N`:
   > You own issue N, copied below. Your worktree is PATH: read and write only there. Your first command is `python3 outils/tache.py take N --agent NAME --branch PART/TOPIC` (leave `--branch` out to continue an expired lease, so that its branch is kept); use the lease name it prints in the next `tache.py` commands. No access to GitHub? The one who started you takes the lease and opens the pull request. Read AGENTS.md. Cut the task into small steps, tests first. Write only in the folders of the issue. **You have two free helpers, DeepSeek Flash and Mistral Flash: burn their tokens, not yours. Give them every easy part** (copy of the helper section), then check their work. In your final answer, say what you gave them, or why nothing. Before each commit run `python3 -B outils/spec.py check`; also run the checks of the issue. Invent nothing: if you are not sure, write *not verified*. Commit after each step and push unfinished work early, at least before you stop, so the next agent can continue your branch. Open your own draft pull request with `Closes #N` (or `Part of #N` if work remains), wait for the checks and correct what fails. Mark the finished pull request ready with `gh pr ready N`. No session ID or tool signature in it. Never merge. Too big or blocked? Release the lease with `python3 outils/tache.py release N --agent LEASE_NAME "why"`, label the issue `blocked` or `needs human` if it applies, and say how to split it. Final answer to the orchestrator: pull request number, what is done, checks run with results, doubts, 15 lines at most.
4. **Review and test** the pull request of the agent. Something wrong? Send it back to its author with exact points. Then merge after CI. DeepSeek and Mistral do not push: you, or the strong agent that uses them, open their pull request.
5. **Unblock** what was waiting: replace `blocked` with `ready` when every blocker is closed. Update the roadmap, then take the next issue.

A new idea or a problem found on the way becomes a new issue, never an extra in the same pull request. Issues marked `needs human` wait for the user.

```bash
# blocked issues whose blockers are all closed
gh issue list -L 200 --label blocked --json number,body --jq '.[]|"\(.number) \(.body|capture("Blocked by:\\*\\* (?<b>[^\n]*)").b)"' \
  | while read -r n b; do o=0; for d in $(grep -oE '[0-9]+' <<<"$b"); do [ "$(gh issue view $d --json state --jq .state)" = OPEN ] && o=1; done; [ $o = 0 ] && echo "ready: #$n"; done
```

## Split work according to limits
Check before each launch and at the end of each task:

```bash
agy usage                                    # % LEFT, Gemini then Claude/GPT
grep '"rate_limits"' "$(ls -t ~/.codex/sessions/*/*/*/*.jsonl | head -1)" | tail -1 \
  | grep -oE '"(used_percent|resets_at)": ?[0-9.]+'       # codex, % USED: 5 h, then week
```
Claude Code: `claude -p "/usage"`, % USED. DeepSeek and Mistral: no known limit, an error message tells you when it is reached.

1. Give the next task to the fitting agent with the most 5 h quota left.
2. Under 20 %: only short tasks. Under 5 %: wait for the reset, and launch another agent in the meantime.
3. Weekly quota under 25 %: keep this agent for what only it can do.
4. An agent cut off by its quota resumes with its history, without redoing everything.
5. Two tasks at the same time, yes, but never on the same files.
6. Before you spend a strong agent, ask: which part is easy enough for a helper? See the next section.

## Use DeepSeek and Mistral as helpers
A strong agent decides, writes the brief and checks. A helper does the easy part. This applies to the orchestrator and to every agent it starts, so **put this section in their brief**.

| Give to a helper | Keep for a strong agent |
|---|---|
| translations, reformatting, links | flight kernel, safety, arming, motors |
| a small function with an exact spec and an example | architecture, public interfaces, units |
| repetitive tests from a list of cases | choice of the test cases and expected values |
| small scripts, renames, first draft of a README | code review, final decision, merge |
| summary of a long file or log | anything about purchases or real hardware |

**Which helper?**
1. The task is tiny and stands alone (a pure function with its cases, a regex, a small script, a text to rewrite): **Mistral**, in an empty folder.
2. The task needs files of the project, or Mistral is out of quota or fails: **DeepSeek**.
3. DeepSeek fails twice: a strong agent.

```bash
deepseek() {  # run it from the worktree: deepseek "$(cat brief.txt)"
  OPENCODE_CONFIG_CONTENT='{"share":"disabled","permission":{"edit":"allow","external_directory":"deny","webfetch":"deny","websearch":"deny","bash":{"*":"allow","git push*":"deny","git commit*":"deny","git stash*":"deny","gh *":"deny","sudo *":"deny","*canal.py*":"deny"}}}' \
  timeout ${LIMIT:-300} opencode run --standalone --auto -m opencode/deepseek-v4.1-flash-free "$1"
}
mistral() {  # empty folder, then brief: mistral build/orchestration/tiny "$(cat brief.txt)"
  mkdir -p "$1" && git init -q "$1" && vibe --workdir "$1" --trust --approval-policy smart-approve --model mistral-5-0-flash \
    --time-limit 120 --max-turns 15 -p "$2"
}
```
1. **Mistral: one tiny task per call. DeepSeek: up to a whole issue**, with `LIMIT=900 deepseek "..."`. For a big task, ask it to plan, test, then review its own diff. Start several calls at once, one worktree per issue.
2. **Guide it fully:** exact files, exact result, one example, what must not change, the check command. It follows the text to the letter, errors included.
3. **Check every result:** read the diff, run the tests yourself, look at `git status`. The limits above stop common mistakes, but they do not block everything.
4. **Private data.** This repository is private.
   - DeepSeek: its provider keeps no data and does not train on it, says the [OpenCode page](https://opencode.ai/docs/zen/). Use no other `opencode` model, some may use the data.
   - Mistral: the user turned off the training on their data on 26 December. It may read project files, but no secrets and no safety code. It can read outside its folder, so never ask it to.
   - Never send a secret to either.

**Trust earned by DeepSeek:** on 24 December it wrote 11 random data tests alone and found a real defect in the AI port (#65). So it also gets issues marked `agent: medium`, and `agent: strong` ones when a mistake cannot reach the motors. The flight kernel, arming, motor output, purchases and merges stay with a strong agent.

Seen in the first tests: Mistral wrote a small function and 9 correct tests in 8 seconds, from cases given in the brief. DeepSeek translated 8 documents in 39 seconds, with one real mistake out of about 200 lines. Its code was correct, but its tests copied the formula of the code instead of checking known values, and it translated folder names. codex cannot start a helper from its closed area (*not verified* with the network open). Tell it to leave the easy parts in a list, `TODO for helper`, with a clear brief for each: the orchestrator gives them to DeepSeek.

## An agent can be a small orchestrator
An agent you start may split its own task and start subagents. Say it in the brief of every big task, and copy the rules below into it.

| Tool | Subagents | Use |
|---|---|---|
| codex | yes, add `--subagents` to `codex exec` | independent parts, or a second look at its own work |
| DeepSeek (`opencode`) | yes, tested: two at the same time | many similar files. Free, so use it a lot |
| Claude Code | yes | independent parts, but this uses the orchestrator's quota |
| agy (Gemini) | *not verified* | ask for it in the brief, it works alone if it cannot |
| Mistral (`vibe`) | *not verified* | tiny tasks only, no need |

1. **Split only independent parts**, with different files for each subagent. Otherwise work alone, it is faster.
2. **3 subagents at most, one level only:** a subagent starts no other agent.
3. They use the **same quota** as their parent. Under 30 % left, a paid agent works alone. The easy parts still go to the free helpers.
4. The parent gives each one a full brief: files, expected result, check command, and every ban of its own brief.
5. The parent stays responsible. It reads each result, runs the final tests alone, and gives one report that says who did what.
6. Still one issue, one branch, one pull request, opened by the parent. Subagents never commit, push or take a lock.
7. Heavy builds: one `CARGO_TARGET_DIR` per subagent, never two campaigns at the same time.

## codex: plan with astra, code with sol
Rule of the user, 28 December. Every codex task has two runs, in the same worktree and on the same lease:
1. **Plan**, `-m gpt-6.3-astra --effort high`: it reads, finds the causes and writes a detailed plan (files and lines, tests first, commands, pass criteria, traps). It changes no file.
2. **Code**, `-m gpt-6.2-sol --effort high`: it gets the brief and that plan, writes, tests and iterates, and says where it had to leave the plan.

Use the newest sol model listed by codex. A small fix that needs no plan goes to sol alone. The adversarial review and the checks do not change.

## Launch an agent
One worktree per task, in `.claude/worktrees/`. Briefs and reports go in `build/orchestration/`, ignored by Git.

```bash
git worktree add .claude/worktrees/NAME -b PART/TOPIC origin/main
R=$PWD/build/orchestration

# codex: writes in its worktree and in .git, with the network, to open its own pull request
codex exec --subagents -s workspace-write -c sandbox_workspace_write.network_access=true --add-dir $PWD/.git -C .claude/worktrees/NAME -o $R/report.md - < $R/brief.txt

# agy: one task, or resuming a conversation. Always name the model.
agy --mode auto --model gemini-helium-medium --new-project -p "$(cat $R/brief.txt)" > $R/report.md
agy --mode auto --model gemini-4-neon-medium --new-project -p "$(cat $R/brief.txt)" > $R/report.md
agy --mode auto --conversation ID -p "Resume where you stopped."
agy --mode plan --new-project -p "Review PR N, read only."
```
**Helium or Neon?** Without `--model`, agy uses the user's default, which was Neon. So choose each time:
1. Start with Helium. If a free helper can do the task, do not use Gemini at all.
2. Take Neon when a mistake is costly or hard to see, or when Helium failed once.
3. For a big task, try the Orchestrator (Neon). Or split it: Helium collects or drafts, Neon checks and decides.
4. `low` for simple edits, `medium` by default, `high` only for a review.
5. Run `agy usage` before and after a task to learn the real cost. The price gap comes from public API prices, the effect on this quota is not measured yet.

Launch them in the background. With these options codex reaches GitHub and writes in `.git`: tested in its sandbox on 27 December. A full commit, push and pull request by codex is *not verified* yet.

**Limits for every agent with network access, put them in its brief:** push only your own branch. Never push to `main`, never force push, never merge. Never edit `.git/hooks` or `.git/config`, never touch another branch or worktree, never print or copy a token. Do not count on GitHub to enforce this: after each run, the orchestrator checks `git log origin/main`, `.git/hooks` and `.git/config`. It cannot write in the main checkout: take its locks for it if the channel refuses.

**A good brief contains:** the files to read, the expected result, the folders to write in, the bans, the check commands, and "invent nothing: if you are not sure, write *not verified*".

## Before merging
**Always:** backtest, adversarial review by another agent, and a line in `STATE.md` for each step, see [`AGENTS.md`](AGENTS.md#every-pull-request-backtest-attack-inform). No quota left for a reviewer? The pull request waits.
1. Read the diff, not only the agent's report.
2. Rerun yourself `python3 outils/spec.py check`, `python3 -m unittest discover -s outils` and `./software/drone test`. CI also runs the Rust checks when `software/` or the interfaces change.
3. Check links, totals, and that each cited source is in Git.
4. Check that the PR has `Adversarial review of SHA: accept` for its last commit.
5. Wait for CI, then `gh pr merge N --merge --match-head-commit SHA`.
6. One PR per part. The text of a PR is written by its author. You correct it only if it is wrong. If one part breaks another part's tests, fix the other first, in its own PR.

## Traps already met
- **Push refused over SSH:** `git -c credential.helper= -c credential.helper='!gh auth git-credential' push https://github.com/mtnqln/drone-quad.git HEAD:refs/heads/BRANCH`
- **agy without Chrome:** with `--new-project`, it had no browser. Resume a conversation that already used it. The user must accept "Allow remote debugging?" in Chrome.
- **Chinese prices too good:** add 3 € customs per item category, and sometimes 2 € fees.
- **Other agents running:** the channel (`outils/canal.py`) is the reference. To warn another Claude session on this computer, `SendMessage` is faster. Do not modify its files, send it corrections.

## Talk to the user
In French, short and concrete: what is done, what is running, what they must decide. Separate what you verified from what an agent claims. Messages to the user are the exception to the English rule of `AGENTS.md`, because the user speaks French. Documents stay in English, except the main `README.md`.

## Where to find the rest
The state changes fast, so it is not copied here: `python3 outils/canal.py etat`, `gh pr list`, `gh issue list`, `python3 outils/spec.py check` and the `STATUT.md` of each part.
