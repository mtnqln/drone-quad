# Orchestrator memory

Where the work stopped and how to restart it. Rules and commands are in [`ORCHESTRATOR.md`](ORCHESTRATOR.md). The task list is in the [issues](https://github.com/mtnqln/drone-quad/issues).

**Last update:** 25 December 2026, 17:00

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

Nothing is running and no open issue is `ready` (25 December, after #180 to #188, #200, #201, #203 and #205): every open one waits for the user or for hardware. Do not invent work: ask.

Firmware crates for offline builds, USB included: `software/build/cargo` of the worktree `armcheck`, keep it. The caches of `flog` and `loop` lack the USB crates.
Local scripts in `build/orchestration/`: `launch.sh` (Gemini), `launchx.sh` (codex, model in `CODEX_ARGS`, for example `-m gpt-6.3-astra --effort high`), `launchd.sh` (DeepSeek), `lint.sh` (the checks of GitHub), `ship.sh` (rebase, all tests with the large campaigns, merge: one at a time; its last argument is the text of the pull request, not a file), `pr.sh` (push and merge only).
The worktrees `chassis-0008` and `chassis-moteurs` belong to another session: do not touch them.

## Next wave
The plan is the [roadmap](https://github.com/mtnqln/drone-quad/issues/82), it is not copied here. When the user says "launch 3-4 agents", take that many issues of the first unfinished wave and follow "One issue, one agent, one pull request" in `ORCHESTRATOR.md`.

## Waiting for the user
- The user wants to reuse parts they own (25 December). Seen on photos of the boxes only, nothing measured:
  - Ares Crossfire 280 racing quad: its 4 motors, sold as 2204 2300 KV, may fit the small drone. They try one on `motor_test.gcode`, then send photos. Its ESCs and flight board do not fit our software.
  - RadioLink AT9: the software reads S-BUS since #203. The receiver model, the line inversion and the radio loss are not verified (`software/drivers/RADIO.md`, section 6). FlySky stays on the list until then.
  - Pro-Tronik AP681 charger, 80 W: replaces the ToolkitRC C3. Nothing is ordered before the motor test.
- Printing. Allowed now: `motor_test.gcode` (25 min) and the optional plates 3. Strength is checked (#155): small drone body can be printed; large drone: print and test one arm first. Buy and measure one motor before the body of the small drone.
- Buy the motors, #25. Advice given: small drone Velox V2306 V3 2550 KV, large drone T-Motor AIR2216II (`electronique/releves/2026-12-25-motor-choice.md`). At full throttle the small drone draws 67 to 79 A, over the 39 A of the listed battery: stronger battery or a throttle limit.
- Approve the removal of the old Python code, #31. #23 is merged, so nothing blocks it.
- Measure the air drag once the drones are built, #43. The attitude estimate depends on it.
- Mistral Flash works in `vibe` (the user paid 10 EUR). Vibe trains on the content by default: no project file until the user says that it is turned off (Admin panel, Vibe, Privacy).
- Choose the lowest safety factor of the frame. Advice given: 2. Checked values: large 2.86, small 1.98 (upper deck screws). With a softer infill than assumed, one foot landing: large 1.4 to 1.8.
- Buy a battery alarm for the balance plug: the board cannot warn the pilot in flight (#64).
- Give the other missing chassis limits: drop height, vibration margin, motor thread depth (`chassis/bench/limits.yaml`).
- Choose the link between the AI and the drone, #29. Not urgent.

## Decisions already made by the user
- No camera mount now: a frame only needs the module holes to screw a camera platform later (25 December).
- When the Claude quota is nearly used, Gemini becomes the orchestrator, with the same limits (`build/orchestration/handoff.txt` and `relay.sh`, local).
- Everything stays inside the project folder, no global installation.
- Agents may push, merge and close issues in this repository. `AGENTS.md`, `outils/` and `.github/` need the user's approval first.
- The software aims to replace Betaflight: safe, fast, simple to use (decision 0006). All 10 ideas of `software/BETAFLIGHT.md` are accepted (#90); 7 are done, 3 wait for hardware: motor curve, CRSF, second board.
- The software tests run on GitHub (#32). `AGENTS.md` and the tools are in English (#72).
- 40 mm module holes on the small drone, and motor mounts in several versions, all tested by the bench (decision 0008).
- The next chassis versions go through an automatic test bench (decision 0007).
- Every strong agent gives its easy work to DeepSeek and Mistral, and says so in its report.
- DeepSeek did well: give it heavier tasks, and several at once. Agents may start subagents.
- All embedded code is low-level Rust, as fast as possible, and every gain is measured.
- Two free helpers for easy, guided tasks, also from the other agents: DeepSeek (`opencode`), use it a lot, and Mistral 5 Flash (`vibe`), burn its small quota first. Rules in `ORCHESTRATOR.md`.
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
- Read the code, not only the report, then fly random cases with the old and the new kernel side by side. On 25 December this found a serious defect in three changes that passed all tests: worse recovery after a knock (#180), motors cut after a knock the drone survives (#181), motors never stopped when landed tilted (#186).
- #205: 96,000 flights showed no new failure, and a knock in the air during a radio loss still landed much harder. Test what the author says without a number.
- Lock the results of the simulator alone, never of the flight kernel: a kernel change must be allowed to change flights.
- agy stops when its quota runs out and loses the current step. Give it short tasks and check its files.
- Read the Claude Code quota with `claude -p "/usage"`. The user wants everything saved and stopped when 15 to 20 % is left: run a background check that ends at 80 % used.
- To translate code comments with DeepSeek: a few files per call, then `python3 -B build/orchestration/code_identique.py` proves that only comments changed (local script, not in Git).

## Keep this file useful
Update it after each merge, before a break and when a quota runs low. Replace old lines instead of adding a history: Git keeps it. 80 lines at most, no secrets, no personal data.
