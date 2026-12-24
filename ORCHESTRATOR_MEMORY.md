# Orchestrator memory

Where the work stopped and how to restart it. Rules and commands are in [`ORCHESTRATOR.md`](ORCHESTRATOR.md). The task list is in the [issues](https://github.com/mtnqln/drone-quad/issues).

**Last update:** 24 December 2026, 19:25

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
| Firmware part 2, #27: clocks, 8 kHz loop, SPI, UART, DShot output off by default, watchdog | codex starts at 20:01 in worktree `firmware`, branch `software/firmware`, nothing committed. Brief: `build/orchestration/firmware-2.txt`. Its notes: `software/build/report-part2.md` in the worktree | review every register against the reference manual, check that the default build cannot drive a motor, merge |

## Next wave
These tasks do not touch the same files.

| Agent | Task | Folder | Condition |
|---|---|---|---|
| codex | Speed telemetry from the ESC (21 bits), then the kernel limit: a loop more than 2.5 ms late stops it until restart, even on the ground | `software/firmware/`, `software/vol/` | part 2 merged |
| Claude Code | Software tests in CI, #32, and the ESC message, #33 | `.github/`, `outils/` | the user approves both PRs |
| DeepSeek, checked by the orchestrator | Translate French code comments, #30, a few files per call. Prove that only comments changed | `software/`, then `chassis/` | no other agent in the folder |
| agy, Claude model | Review the firmware PR, read only | none | part 2 open |

Later: translate `AGENTS.md` (#30, the user approves it).

## Waiting for the user
- Print the small drone. Advice given: buy the motors first, measure one, print a single mount as a test.
- Choose the small drone motors, #25. Advice given: Velox V2306. An agent must first confirm its diameter (29 mm max).
- Approve the removal of the old Python code, #31. #23 is merged, so nothing blocks it.
- Measure the air drag once the drones are built, #43. The attitude estimate depends on it.
- Turn off training on the Mistral account, then say so: until then, Mistral gets no project file.
- Choose the link between the AI and the drone, #29. Not urgent.

## Decisions already made by the user
- Everything stays inside the project folder, no global installation.
- Agents may push, merge and close issues in this repository. `AGENTS.md`, `outils/` and `.github/` need the user's approval first.
- All embedded code is low-level Rust, as fast as possible, and every gain is measured.
- Two free helpers for easy, guided tasks, also from the other agents: DeepSeek (`opencode`), use it a lot, and Mistral 5 Nano (`vibe`), burn its small quota first. Rules in `ORCHESTRATOR.md`.
- Gemini: alternate between Helium, cheaper, by default, and Neon for harder tasks.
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
