# Orchestrator memory

Where the work stopped and how to restart it. Rules and commands are in [`ORCHESTRATOR.md`](ORCHESTRATOR.md). The task list is in the [issues](https://github.com/mtnqln/drone-quad/issues).

**Last update:** 24 December 2026, 22:10

## When the user says "launch 3-4 agents"
That sentence is the approval to start the wave below. Do this:
1. Read this file, then check what really happened since: `gh pr list`, `gh issue list`, `git worktree list`, `python3 outils/canal.py etat`. GitHub wins over this file.
2. Check the quotas (commands in `ORCHESTRATOR.md`). Move a task to another agent if one is short.
3. Finish the open work first (next section).
4. Start the wave: one worktree, one branch and one claimed issue per agent.
5. Tell the user in 5 lines who does what. Review, test and merge each result, then update this file.

## Open work to finish first
Each agent commits (codex does not) in its own worktree. The orchestrator tests, pushes and merges.

| Issue | Worktree, branch | Next step |
|---|---|---|
| #97 strength and landing tests | `cad`, `chassis/bench-strength` | review, run `chassis/bench/test_runner.py`, merge, then #98, #100, #101 |
| #134 mounts for several motor sizes | `moteurs`, `chassis/motor-versions` | review, run the bench on every version, again with strength once #97 is merged |

**Next firmware task:** the rest of #91, the USB text commands (`software/firmware/src/hw/text.rs` is a stub). Until then no image can arm, motor test included, because the settings cannot be confirmed. Then #92.
One firmware task at a time. Firmware crates for offline builds are in `software/build/cargo` of the worktree `flog`: keep it.
The worktrees `chassis-0008` and `chassis-moteurs` belong to another session: do not touch them.

## Next wave
The plan is the [roadmap](https://github.com/mtnqln/drone-quad/issues/82), it is not copied here. When the user says "launch 3-4 agents", take that many issues of the first unfinished wave and follow "One issue, one agent, one pull request" in `ORCHESTRATOR.md`.

## Waiting for the user
- Print the small drone. Advice given: buy the motors first, measure one, print a single mount as a test.
- Choose the small drone motors, #25. Advice given: Velox V2306. An agent must first confirm its diameter (29 mm max).
- Approve the removal of the old Python code, #31. #23 is merged, so nothing blocks it.
- Measure the air drag once the drones are built, #43. The attitude estimate depends on it.
- Mistral 5 Nano now answers "requires a plan upgrade": it cannot be used. If it comes back, no project file until the user turns training off.
- Choose among the 10 ideas of `software/BETAFLIGHT.md`, #90.
- Give the four missing chassis limits (safety factor, drop height, vibration margin, motor thread depth), `chassis/bench/limits.yaml`.
- Choose the link between the AI and the drone, #29. Not urgent.

## Decisions already made by the user
- Everything stays inside the project folder, no global installation.
- Agents may push, merge and close issues in this repository. `AGENTS.md`, `outils/` and `.github/` need the user's approval first.
- The software aims to replace Betaflight: safe, fast, simple to use (decision 0006).
- PRs of #33 and #72 may be merged once tested, although they change shared tools. The software tests now run on GitHub (#32).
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
- Do not merge before every self-test has finished: #136 was merged while the bench self-test had been cut by a time limit (it passed later).
- SSH has no key loaded: fetch and push through HTTPS with the `gh` login, as `build/orchestration/pr.sh` does (local script).
- DeepSeek stopped at 20:52 on 24 December after about 10 heavy tasks: "Free usage limit reached". Try it again later, never pay and never take another `opencode` model.
- An independent review with proof tests found 6 real defects that all other tests missed (#66). Do it again after each big step.
- Read the code, not only the report. Review found three cases where the new kernel stopped the motors in flight, although all tests passed.
- Before injecting faults, check that the tests are green. Otherwise every fault looks "detected".
- A chassis value can make the simulator files stale. Regenerate them with the two scripts in `software/simu/reference/`.
- A CAD file edited after the last build needs a new build before publishing.
- agy stops when its quota runs out and loses the current step. Give it short tasks and check its files.
- Read the Claude Code quota with `claude -p "/usage"`. The user wants everything saved and stopped when 15 to 20 % is left: run a background check that ends at 80 % used.
- To translate code comments with DeepSeek: a few files per call, then `python3 -B build/orchestration/code_identique.py` proves that only comments changed (local script, not in Git).

## Keep this file useful
Update it after each merge, before a break and when a quota runs low. Replace old lines instead of adding a history: Git keeps it. 80 lines at most, no secrets, no personal data.
