# Orchestrator memory

Where the work stopped and how to restart it. Rules and commands are in [`ORCHESTRATOR.md`](ORCHESTRATOR.md). The task list is in the [issues](https://github.com/mtnqln/drone-quad/issues).

**Last update:** 27 December 2026, 00:25. One agent is running (#313)

## When the user says "launch 3-4 agents"
That sentence is the approval to start the wave below. Do this:
1. Read this file, then check what really happened since: `gh pr list`, `gh issue list`, `git worktree list`, `python3 outils/canal.py etat`. GitHub wins over this file.
2. Check the quotas (commands in `ORCHESTRATOR.md`). Move a task to another agent if one is short.
3. Finish the open work first (next section).
4. Start the wave: one worktree, one branch and one claimed issue per agent.
5. Tell the user in 5 lines who does what. Review, test and merge each result, then update this file.

## Open work to finish first
If it exists, `build/orchestration/STATE.md` (local) is newer than this file.
- **#313, hold the angle with a weak motor:** Gemini Neon Orchestrator, branch `software/integral-authority`, brief `n313.txt`. Then a review by codex or Claude: it touches both kernels.
- **#282, takeoff check that stops healthy motors:** three corrections tried, all refused by their own rule, kernels unchanged (#312). Do not start a fourth one before the logs show which `Crash` condition is late on the ground.
- **#278, better gains:** draft PR 286 and 295, do not merge. Better than the active kernel, and than a tuned Betaflight on the small drone, but refused by the safety rule. #313 looks for the same cause.
- **#291, the real Betaflight, measured (#314):** in our simulator a well tuned Betaflight 2026.12.2 scores 0.89 (large) and 0.90 (small), our active kernel 1.00. **Do not say that we beat Betaflight.** Weak point: one weak motor, 6.2° against 1.2°.
- **#304, backtest everything:** what is left is listed in the issue.

**When the user says "on fait la carte": the real Crossfire board** (they hold the cable and the tweezers; ask before each step):
1. The user once types `sudo usermod -aG uucp $USER`, then logs out and in.
2. Propellers off, flight battery unplugged. The chip is revision X: good (photo of 26 December). A jumper wire with two metal pins joins the BOOT0 holes.
3. In the MAIN folder, `bash` first: `backup` in this order, see [its README](software/boards/ares-crossfire/backup/README.md): `settings` in normal mode, BOOT0, `identify`, `save`, `check`, power off and on, `check` again, second copy on another disk.
4. **Stop there.** Writing our program needs a separate yes: image without motors, built from main by `./software/drone crossfire`, which must say GOOD that day (it did on 26 December). The user types the words of the flash tool.
5. Then `show --page PORT` and steps 1 and 2 of [show](software/boards/ares-crossfire/show/README.md).

Local scripts in `build/orchestration/`: `launch.sh` (Gemini), `launchx.sh` (codex, `CODEX_ARGS="-m gpt-6.3-astra --effort high"`), `launchd.sh` (DeepSeek), `lint.sh`, `ship.sh` (rebase, all tests, merge: one at a time), `env.sh` (keeps every tool and cache in the project, source it first), `member.sh` (conflict in the module list), `ship_chain.sh` (model of a chain of merges). Cargo cache: worktree `move`.
The worktrees `chassis-0008` and `chassis-moteurs` belong to another session: do not touch them.

## Next wave
When the user says "launch 3-4 agents". The briefs `build/orchestration/nNUMBER.txt` are ready where noted. The user wants the embedded flight software first, the page after.

| Issue | Agent | Note |
|---|---|---|
| #313 then #278 | Neon, codex or Claude | see above. This is the way to better flight |
| #263 disturbance observer | any strong one | after #278, against the new gains |
| #279 desktop window (egui) | any | flight and settings of the simulated board done, `./software/drone desktop --settings`. Next: the real board, after its first test |
| #273 add a drone without touching generic code | any | chassis tools done (PR 292). `outils/spec.py` needs the user's approval |

Later: #250 settings on the Crossfire, after the first real test. #265 AI on board, after a prototype that flies. All waves: [roadmap](https://github.com/mtnqln/drone-quad/issues/82).

## Waiting for the user
- The user wants to reuse parts they own (25 December). Seen on photos of the boxes only, nothing measured:
  - Ares Crossfire 280 racing quad: its 4 motors, sold as 2204 2300 KV, may fit the small drone. They try one on `motor_test.gcode`, then send photos. Its flight board (STM32F103) now has its own program in `software/boards/ares-crossfire/`, never run on the real board.
  - RadioLink AT9: the software reads S-BUS since #203. The receiver model, the line inversion and the radio loss are not verified (`software/drivers/RADIO.md`, section 6). FlySky stays on the list until then.
  - Pro-Tronik AP681 charger, 80 W: replaces the ToolkitRC C3. Nothing is ordered before the motor test.
- Printing. Allowed now: `motor_test.gcode` (25 min) and the optional plates 3. Strength is checked (#155): small drone body can be printed; large drone: print and test one arm first. Buy and measure one motor before the body of the small drone.
- Buy the motors, #25. Advice given: small drone Velox V2306 V3 2550 KV, large drone T-Motor AIR2216II (`electronique/releves/2026-12-25-motor-choice.md`). At full throttle the small drone draws 67 to 79 A, over the 39 A of the listed battery: stronger battery or a throttle limit.
- Motor test, in progress: the user printed `motor_test.gcode` and removed a Crossfire motor. The motor goes on the flat printed face. Waiting for: side photo at the wire sleeve (it may need a notch), length of an original screw, thickness of the original plastic. No screw before that. Then update `chassis/motors/ares-crossfire-280-2204-2300kv.yaml` and run the bench.
- Blade 350 QX2: its motors may serve the large drone (#297). Test before buying motors.
- Crossfire: measure the thrust of a motor, then confirm the descent throttle 0.12, and accept that a knock over the gyro range is ignored for 50 ms (#257).
- Smaller ones: link between the AI and the drone (#29), battery alarm (#64), air drag (#43), missing chassis limits (`chassis/bench/limits.yaml`).
- New gains (#278): keep the rule? Advice given: no extra crash at all, and compare only with a classic controller that passes our safety tests.
- Lost propeller (#264): may motors ever keep turning after a failure? Half the energy at impact, but up to 26 m of drift. Not in the kernel.

## Decisions already made by the user
- Lowest safety factor of the frame: 2 (decision 0009, 26 December). The bench refuses less. No camera mount: module holes only.
- The repository stays private for now. GitHub gives a limited number of test minutes: test locally, push once.
- Page: look B, the dark car dashboard, on main since #276. The web page stays until the Rust window has everything and the user agrees.
- Everything stays inside the project folder, no global installation.
- The software aims to replace Betaflight: safe, fast, simple to use (decision 0006). All 10 ideas of `software/BETAFLIGHT.md` are accepted (#90); 7 are done, 3 wait for hardware: motor curve, CRSF, second board.
- All embedded code is low-level Rust, as fast as possible, and every gain is measured.
- Gemini: Helium by default, Neon for harder tasks (its reports are flattering: recompute). Mistral Flash may read project files: no secrets, no safety code. Agents may push, merge and close issues here; `AGENTS.md`, `outils/` and `.github/` need the user first.
- The AI sends requests through the port. It never drives the motors.
- Work is spread over days to save quotas: start agents only when the user asks.
- Everything is in English, except the main `README.md` and the messages to the user, which are in French.

## Lessons learned
- Look at the page in a browser, not only at its tests: an icon that never changed and an old "Ready to fly" passed all tests. A helper had raised the 450 ms limit without saying it.
- A rebased branch that is already on GitHub cannot be pushed without force: use a new branch name.
- Before saying "better than the rival", check that the rival was tuned with the same care.
- Several agents run the same tools: stop a process by PID or by worktree path, never by program name. An agent killed the bench of another one.
- SSH has no key loaded: fetch and push through HTTPS with the `gh` login, as `build/orchestration/pr.sh` does (local script).
- Read the code, not only the report, then fly random cases with the old and the new kernel side by side. On 25 December this found a serious defect in three changes that passed all tests: worse recovery after a knock (#180), motors cut after a knock the drone survives (#181), motors never stopped when landed tilted (#186).
- Read the Claude Code quota with `claude -p "/usage"`. The user wants everything saved and stopped when 15 to 20 % is left: run a background check that ends at 80 % used.

## Keep this file useful
Update it after each merge, before a break and when a quota runs low. Replace old lines instead of adding a history: Git keeps it. 80 lines at most, no secrets, no personal data.
