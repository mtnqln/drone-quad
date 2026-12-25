# Orchestrator memory

Where the work stopped and how to restart it. Rules and commands are in [`ORCHESTRATOR.md`](ORCHESTRATOR.md). The task list is in the [issues](https://github.com/mtnqln/drone-quad/issues).

**Last update:** 25 December 2026, 01:20. The user stopped everything for the night: no agent is running.

## When the user says "launch 3-4 agents"
That sentence is the approval to start the wave below. Do this:
1. Read this file, then check what really happened since: `gh pr list`, `gh issue list`, `git worktree list`, `python3 outils/canal.py etat`. GitHub wins over this file.
2. Check the quotas (commands in `ORCHESTRATOR.md`). Move a task to another agent if one is short.
3. Finish the open work first (next section).
4. Start the wave: one worktree, one branch and one claimed issue per agent.
5. Tell the user in 5 lines who does what. Review, test and merge each result, then update this file.

## Open work to finish first
Each agent commits (codex does not) in its own worktree. The orchestrator tests, pushes and merges.

If it exists, `build/orchestration/STATE.md` (local) is newer than this table. Each worktree has its own `build/PROGRESS.md`.

| Issue | Worktree, branch (all pushed) | Next step |
|---|---|---|
| #67 faster flight loop | `loop`, `software/loop-time-b`, PR 165 | reviewed: merge if still open and green |
| #155 check of the strength test | `stcheck`, `chassis/strength-check` | **first: it blocks the large prints.** Contains the mass fix. Finish the second method on the large drone, fix the guards counted twice and the screw contact area, then update the results table |
| #100 bad designs | `badones`, `chassis/bench-bad-designs` | rebase on main, run the 14 pairs left |
| #164 live sensor and radio over USB | `live`, `software/live-status` | early code, continue with codex |
| #68 comments of vol and port | `comments`, `software/vol-comments` | translated, objects identical: finish the tests, review, merge |

After that: #101 after #100. The last commit of #155, #100, #164 and #68 is a WIP that holds notes and scripts in `build/`: remove them before the merge.
Firmware crates for offline builds, USB included: `software/build/cargo` of the worktree `armcheck`, keep it. The caches of `flog` and `loop` lack the USB crates.
Local scripts in `build/orchestration/`: `launch.sh` (Gemini), `launchx.sh` (codex), `pr.sh` (push, wait for GitHub, merge), `union.sh` (rebase).
The worktrees `chassis-0008` and `chassis-moteurs` belong to another session: do not touch them.

## Next wave
The plan is the [roadmap](https://github.com/mtnqln/drone-quad/issues/82), it is not copied here. When the user says "launch 3-4 agents", take that many issues of the first unfinished wave and follow "One issue, one agent, one pull request" in `ORCHESTRATOR.md`.

## Waiting for the user
- Printing. Allowed now: `motor_test.gcode` (25 min) and the optional plates 3. **Large parts wait for #155.** Buy and measure one motor before the body of the small drone.
- Buy the motors, #25. Advice given: small drone Velox V2306 V3 2550 KV, large drone T-Motor AIR2216II (`electronique/releves/2026-12-25-motor-choice.md`). At full throttle the small drone draws 67 to 79 A, over the 39 A of the listed battery: stronger battery or a throttle limit.
- Approve the removal of the old Python code, #31. #23 is merged, so nothing blocks it.
- Measure the air drag once the drones are built, #43. The attitude estimate depends on it.
- Mistral Flash works in `vibe` (the user paid 10 EUR). Vibe trains on the content by default: no project file until the user says that it is turned off (Admin panel, Vibe, Privacy).
- Choose among the 10 ideas of `software/BETAFLIGHT.md`, #90.
- Choose the lowest safety factor of the frame. Advice given: 2. The published factors (1.68 and 1.98) are wrong: 3 motors out of 4 had no mass. New values, not confirmed: large 2.86 at least, small 2.41 (screws). The front module cases rose from 1.7 to 3.0 and nobody has explained why yet (#155).
- Buy a battery alarm for the balance plug: the board cannot warn the pilot in flight (#64).
- Give the other missing chassis limits: drop height, vibration margin, motor thread depth (`chassis/bench/limits.yaml`).
- Choose the link between the AI and the drone, #29. Not urgent.

## Decisions already made by the user
- When the Claude quota is nearly used, Gemini becomes the orchestrator, with the same limits (`build/orchestration/handoff.txt` and `relay.sh`, local).
- Everything stays inside the project folder, no global installation.
- Agents may push, merge and close issues in this repository. `AGENTS.md`, `outils/` and `.github/` need the user's approval first.
- The software aims to replace Betaflight: safe, fast, simple to use (decision 0006).
- The software tests run on GitHub (#32). `AGENTS.md` and the tools are in English (#72).
- 40 mm module holes on the small drone, and motor mounts in several versions, all tested by the bench (decision 0008).
- The next chassis versions go through an automatic test bench (decision 0007).
- Every strong agent gives its easy work to DeepSeek and Mistral, and says so in its report.
- DeepSeek did well: give it heavier tasks, and several at once. Agents may start subagents.
- All embedded code is low-level Rust, as fast as possible, and every gain is measured.
- Two free helpers for easy, guided tasks, also from the other agents: DeepSeek (`opencode`), use it a lot, and Mistral 5 Nano (`vibe`), burn its small quota first. Rules in `ORCHESTRATOR.md`.
- Gemini: alternate between Helium, cheaper, by default, and Neon for harder tasks.
- The AI sends requests through the port. It never drives the motors.
- Work is spread over days to save quotas: start agents only when the user asks.
- Everything is in English, except the main `README.md` and the messages to the user, which are in French.

## Lessons learned
- A campaign with 0 failures proves only what it tests. Also try long flights and constant sensor errors, on the old and the new kernel, each with its own `CARGO_TARGET_DIR`.
- CAD tools: `chassis/tools.sh` installs them in `build/cad-tools`.
- Several agents run the same tools: stop a process by PID or by worktree path, never by program name. An agent killed the bench of another one.
- After a merge, check on GitHub that the state is MERGED: a conflict stopped one, and it was announced by mistake. After a rebase, use a new branch name, never a force push.
- A strength test passed all its checks and forgot the mass of 3 motors. Compare each new calculation with a second method.
- Do not merge before every self-test has finished: #136 was merged while the bench self-test had been cut by a time limit (it passed later).
- SSH has no key loaded: fetch and push through HTTPS with the `gh` login, as `build/orchestration/pr.sh` does (local script).
- DeepSeek stopped at 20:52 on 24 December after about 10 heavy tasks: "Free usage limit reached". Try it again later, never pay and never take another `opencode` model.
- An independent review with proof tests found 6 real defects that all other tests missed (#66). Do it again after each big step.
- Read the code, not only the report. Review found three cases where the new kernel stopped the motors in flight, although all tests passed.
- agy stops when its quota runs out and loses the current step. Give it short tasks and check its files.
- Read the Claude Code quota with `claude -p "/usage"`. The user wants everything saved and stopped when 15 to 20 % is left: run a background check that ends at 80 % used.
- To translate code comments with DeepSeek: a few files per call, then `python3 -B build/orchestration/code_identique.py` proves that only comments changed (local script, not in Git).

## Keep this file useful
Update it after each merge, before a break and when a quota runs low. Replace old lines instead of adding a history: Git keeps it. 80 lines at most, no secrets, no personal data.
