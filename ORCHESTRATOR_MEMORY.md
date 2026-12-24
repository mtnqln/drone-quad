# Orchestrator memory

Where the work stopped and how to restart it. Rules and commands are in [`ORCHESTRATOR.md`](ORCHESTRATOR.md). The task list is in the [issues](https://github.com/mtnqln/drone-quad/issues).

**Last update:** 24 December 2026, 19:05

## When the user says "launch 3-4 agents"
That sentence is the approval to start the wave below. Do this:
1. Read this file, then check what really happened since: `gh pr list`, `gh issue list`, `git worktree list`, `python3 outils/canal.py etat`. GitHub wins over this file.
2. Check the quotas (commands in `ORCHESTRATOR.md`). Move a task to another agent if one is short.
3. Finish the open work first (next section).
4. Start the wave: one worktree, one branch and one claimed issue per agent.
5. Tell the user in 5 lines who does what. Review, test and merge each result, then update this file.

## Open work to finish first
| Work | State | Next step |
|---|---|---|
| Firmware part 1, #27: i-BUS, DShot, IMU driver, arming, no board needed | a Claude Code agent works in worktree `drivers`, branch `software/drivers`, one local commit per finished module | if it stopped: `git log origin/main..software/drivers`, finish the missing modules, review, merge |

## Next wave
These tasks do not touch the same files.

| Agent | Task | Folder | Condition |
|---|---|---|---|
| codex | Firmware part 2, #27: boot, clocks, 8 kHz timer, pins, watchdog, CPU load. It compiles without the board, but only the board proves it | new crate `software/firmware/` | part 1 merged |
| Claude Code | Software tests in CI, #32, and the ESC message, #33 | `.github/`, `outils/` | the user approves both PRs |
| DeepSeek, checked by the orchestrator | Translate `software/` documents, #30, one file per call | `software/**/*.md` | no other agent in `software/` |
| agy, Claude model | Review the firmware PR, read only | none | part 1 or 2 open |

Later: French comments in the CAD code (needs a rebuild to prove identical parts), and `AGENTS.md` (#30, the user approves it).

## Waiting for the user
- Print the small drone. Advice given: buy the motors first, measure one, print a single mount as a test.
- Choose the small drone motors, #25. Advice given: Velox V2306. An agent must first confirm its diameter (29 mm max).
- Approve the removal of the old Python code, #31. #23 is merged, so nothing blocks it.
- Measure the air drag once the drones are built, #43. The attitude estimate depends on it.
- Choose the link between the AI and the drone, #29. Not urgent.

## Decisions already made by the user
- Everything stays inside the project folder, no global installation.
- Agents may push, merge and close issues in this repository. `AGENTS.md`, `outils/` and `.github/` need the user's approval first.
- All embedded code is low-level Rust, as fast as possible, and every gain is measured.
- DeepSeek V4.1 Flash (`opencode`) is unlocked: use it a lot for easy, guided tasks, also from the other agents. Rules in `ORCHESTRATOR.md`.
- The AI sends requests through the port. It never drives the motors.
- Work is spread over days to save quotas: start agents only when the user asks.
- Everything is in English, except the main `README.md` and the messages to the user, which are in French.

## Lessons learned
- A campaign with 0 failures proves only what it tests. Also try long flights and constant sensor errors, on the old and the new kernel, each with its own `CARGO_TARGET_DIR`.
- CAD tools are not installed in the project. The chassis session ran them from its own temporary folder, `~/.claude/jobs/70b6aa09/tmp` (`venv/bin` and `bin` in PATH), which may disappear. Reinstall them in `build/` if needed.
- Read the code, not only the report. Review found three cases where the new kernel stopped the motors in flight, although all tests passed.
- Before injecting faults, check that the tests are green. Otherwise every fault looks "detected".
- A chassis value can make the simulator files stale. Regenerate them with the two scripts in `software/simu/reference/`.
- A CAD file edited after the last build needs a new build before publishing.
- agy stops when its quota runs out and loses the current step. Give it short tasks and check its files.
- Read the Claude Code quota with `claude -p "/usage"`. The user wants everything saved and stopped when 15 to 20 % is left: run a background check that ends at 80 % used.

## Keep this file useful
Update it after each merge, before a break and when a quota runs low. Replace old lines instead of adding a history: Git keeps it. 80 lines at most, no secrets, no personal data.
