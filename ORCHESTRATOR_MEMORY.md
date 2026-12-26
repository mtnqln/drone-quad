# Orchestrator memory

Where the work stopped and how to restart it. Rules and commands are in [`ORCHESTRATOR.md`](ORCHESTRATOR.md). The task list is in the [issues](https://github.com/mtnqln/drone-quad/issues).

**Last update:** 26 December 2026, 04:00

## When the user says "launch 3-4 agents"
That sentence is the approval to start the wave below. Do this:
1. Read this file, then check what really happened since: `gh pr list`, `gh issue list`, `git worktree list`, `python3 outils/canal.py etat`. GitHub wins over this file.
2. Check the quotas (commands in `ORCHESTRATOR.md`). Move a task to another agent if one is short.
3. Finish the open work first (next section).
4. Start the wave: one worktree, one branch and one claimed issue per agent.
5. Tell the user in 5 lines who does what. Review, test and merge each result, then update this file.

## Open work to finish first
Nothing is running. Everything started in the night of 25 to 26 December is merged or stopped before any change: check with `gh pr list`. If it exists, `build/orchestration/STATE.md` (local) is newer than this file.

**On the morning of 26 December, with the user and the real Crossfire board** (they hold the cable and the tweezers; ask before each step):
1. The user once types `sudo usermod -aG uucp $USER`, then logs out and in.
2. Propellers off, flight battery unplugged. Read the letter of the chip revision: Y or 1 is good, B or Z: stop and think (`software/boards/ares-crossfire/virtual/README.md`).
3. In the MAIN folder, `bash` first: `backup` in this order, see [its README](software/boards/ares-crossfire/backup/README.md): `settings` in normal mode, BOOT0, `identify`, `save`, `check`, power off and on, `check` again, second copy on another disk.
4. **Stop there.** Writing our program needs a separate yes: image without motors, built from main, that passed `cargo test --release -p virtual` that day. The user types the words of the flash tool.
5. Then `show --page PORT` and steps 1 and 2 of [show](software/boards/ares-crossfire/show/README.md).

Local scripts in `build/orchestration/`: `launch.sh` (Gemini), `launchx.sh` (codex, `CODEX_ARGS="-m gpt-6.3-astra --effort high"`), `launchd.sh` (DeepSeek), `lint.sh`, `ship.sh` (rebase, all tests, merge: one at a time), `member.sh` (conflict in the module list), `ship_chain.sh` (model of a chain of merges). Cargo cache: worktree `move`.
The worktrees `chassis-0008` and `chassis-moteurs` belong to another session: do not touch them.

## Next wave
When the user says "launch 3-4 agents". The briefs `build/orchestration/nNUMBER.txt` are ready where noted. The user wants the embedded flight software first, the page after.

| Issue | Agent | Note |
|---|---|---|
| #267 late stops with wrong wiring | Claude or codex | brief ready. First danger on a real bench |
| #259 gains that win, fast descents | Gemini Neon Orchestrator | brief ready. First step: gains become settings per drone |
| #264 lost propeller, spinning descent | codex | to brief from the issue |
| #249 settings page | Gemini Neon | brief ready, after the three above |
| #263 disturbance observer | any strong one | after #259 |
| #220 one folder per motor, one page to add a product | DeepSeek, then review | small |

Later: #250 settings on the Crossfire, after the first real test. #265 AI on board, after a prototype that flies. All waves: [roadmap](https://github.com/mtnqln/drone-quad/issues/82).

## Waiting for the user
- The user wants to reuse parts they own (25 December). Seen on photos of the boxes only, nothing measured:
  - Ares Crossfire 280 racing quad: its 4 motors, sold as 2204 2300 KV, may fit the small drone. They try one on `motor_test.gcode`, then send photos. Its flight board (STM32F103) now has its own program in `software/boards/ares-crossfire/`, never run on the real board.
  - RadioLink AT9: the software reads S-BUS since #203. The receiver model, the line inversion and the radio loss are not verified (`software/drivers/RADIO.md`, section 6). FlySky stays on the list until then.
  - Pro-Tronik AP681 charger, 80 W: replaces the ToolkitRC C3. Nothing is ordered before the motor test.
- Printing. Allowed now: `motor_test.gcode` (25 min) and the optional plates 3. Strength is checked (#155): small drone body can be printed; large drone: print and test one arm first. Buy and measure one motor before the body of the small drone.
- Buy the motors, #25. Advice given: small drone Velox V2306 V3 2550 KV, large drone T-Motor AIR2216II (`electronique/releves/2026-12-25-motor-choice.md`). At full throttle the small drone draws 67 to 79 A, over the 39 A of the listed battery: stronger battery or a throttle limit.
- Mistral Flash works in `vibe` (the user paid 10 EUR). Vibe trains on the content by default: no project file until the user says that it is turned off (Admin panel, Vibe, Privacy).
- Choose the lowest safety factor of the frame. Advice given: 2. Checked values: large 2.86, small 1.98 (upper deck screws). With a softer infill than assumed, one foot landing: large 1.4 to 1.8.
- Choose the link between the AI and the drone, #29. Not urgent.
- Crossfire: measure the thrust of a motor, then confirm the descent throttle 0.12, and accept that a knock over the gyro range is ignored for 50 ms (#257).
- Let GitHub build the Crossfire program too: it needs a change in `.github/`.
- Smaller ones: battery alarm (#64), old Python code (#31), air drag (#43), missing chassis limits (`chassis/bench/limits.yaml`).

## Decisions already made by the user
- No camera mount now: a frame only needs the module holes to screw a camera platform later (25 December).
- Everything stays inside the project folder, no global installation.
- Agents may push, merge and close issues in this repository. `AGENTS.md`, `outils/` and `.github/` need the user's approval first.
- The software aims to replace Betaflight: safe, fast, simple to use (decision 0006). All 10 ideas of `software/BETAFLIGHT.md` are accepted (#90); 7 are done, 3 wait for hardware: motor curve, CRSF, second board.
- All embedded code is low-level Rust, as fast as possible, and every gain is measured.
- Gemini: alternate between Helium, cheaper, by default, and Neon for harder tasks.
- The AI sends requests through the port. It never drives the motors.
- Work is spread over days to save quotas: start agents only when the user asks.
- Everything is in English, except the main `README.md` and the messages to the user, which are in French.

## Lessons learned
- Night of 26 December: a virtual board that runs the real image found that the program could restart for ever, after all other tests had passed. Run it on every image.
- Join finished branches in a scratch worktree before merging: each passed alone, and the pair stopped on an instruction that the virtual chip did not know. A copied `target` folder can hide new code: touch the sources.
- Gemini Neon Orchestrator: three big tasks done well (#246, #254, #258) in 20 minutes to 2 hours. Its reports are flattering: read what it compares with. About three such tasks empty the 5 h quota.
- Three Claude agents at once on one board work if each has its files and small commits.
- A campaign with 0 failures proves only what it tests. Also try long flights and constant sensor errors, on the old and the new kernel, each with its own `CARGO_TARGET_DIR`.
- Several agents run the same tools: stop a process by PID or by worktree path, never by program name. An agent killed the bench of another one.
- After a merge, check on GitHub that the state is MERGED: a conflict stopped one, and it was announced by mistake. After a rebase, use a new branch name, never a force push.
- SSH has no key loaded: fetch and push through HTTPS with the `gh` login, as `build/orchestration/pr.sh` does (local script).
- An independent review with proof tests found 6 real defects that all other tests missed (#66). Do it again after each big step.
- Read the code, not only the report, then fly random cases with the old and the new kernel side by side. On 25 December this found a serious defect in three changes that passed all tests: worse recovery after a knock (#180), motors cut after a knock the drone survives (#181), motors never stopped when landed tilted (#186).
- Read the Claude Code quota with `claude -p "/usage"`. The user wants everything saved and stopped when 15 to 20 % is left: run a background check that ends at 80 % used.

## Keep this file useful
Update it after each merge, before a break and when a quota runs low. Replace old lines instead of adding a history: Git keeps it. 80 lines at most, no secrets, no personal data.
