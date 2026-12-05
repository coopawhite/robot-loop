# Saturday runbook: Alloy Robotics hackathon, 5 December 2026

Team lead and the only robot operator: **Alastair**. One page per phase; print it.

What is and is not tested: everything in `realarm/` has run against the **pretend controller** (the kit's
virtual R-30iA running a stand-in TOUCH program over the same web link the real arm uses) and the MuJoCo cell.
**Nothing in `realarm/` has moved the real arm.** The real link itself (register write, readback) was proven on
1 December: 7 small moves, 0.00 mm readback, MOTN-018 on an out-of-reach target.

## The rules that do not bend

* **Claude / AI never commands motion on the real robot.** `python -m realarm run --real` refuses when it runs
  under an AI agent, and refuses without a person at an interactive terminal.
* Real motion only by Alastair: **T1** (250 mm/s max), deadman + SHIFT held, override 10 % for a first run and never
  above 25 % with people near, and the typed phrase **`run on robot`** at the laptop for each run. Speech never
  approves real motion.
* Learned policies run in **shadow mode** on the real arm unless Alastair starts them with `--allow-policy-motion`.
* A full controller **backup to USB before any KAREL file or pendant program change**. The plan below changes
  neither: TOUCH stays exactly as it is.
* The laptop STOP (`scripts\saturday_stop.bat`, Ctrl+C) only sets R[10] = 0 and stops the next step. **Letting go of
  the deadman, or the e-stop, is the stop.**

## What the real arm can do on Saturday

The table is **in front of the robot**, centred near PR[21] (estimate X 495, Y 4; work area centre about 525, 4,
500 x 600 mm): the `front_pr21` layout, the default in `config/hackathon_cell.json` and in realarm
(`--layout legacy_photo` keeps the old +Y layout for comparison only).

| | TOUCH (as read back 2 Dec, the default) | TOUCH2 (`--touch-v2`, docs/TOUCH_V2.md, only once typed in and read back) |
|---|---|---|
| Moves | one straight move: R[11] = X, R[12] = Y, R[13] = height above PR[21].Z, then R[10] = 1; answers 2 (done) or 9 (refused) | the same, plus R[14] and R[15] written with every move |
| Box | X 250..850, Y -450..450 mm (read back); the whole front work area is inside it | same |
| Height | R[13] 0..150 mm | same; travel moves are cut to it (`--clamp-travel`); a 3-high tower is **simulator only** |
| Orientation | PR[21]'s, always: plan yaw ignored | R[15] = yaw added to PR[21]'s R, at most +-90 deg (realarm refuses more) |
| Vacuum | **no output**: `--vacuum manual` (default; Alastair switches RO[1] on the pendant and types `done`) or `--vacuum none` (touch only) | R[14]: 0 off, 1 grip (0.3 s seal wait), 2 let go (0.3 s blow-off); valves switch only after arrival |
| Speed | 100 mm/s in the program x the pendant override | same |

With `--touch-v2` the live pre-check reads `/MD/TOUCH2.LS` from the controller and compares it line by line with
docs/TOUCH_V2.md: any typo (for example `R[150]` where `150` was meant) refuses the run and names the line. A real
`--touch-v2` run is also refused until `controller_limits.touch.has_vacuum` and `has_wrist_angle` are set true in
`config/hackathon_cell.json` (sim lead, after the read-back matches).

At a `--vacuum manual` prompt the arm is standing still (TOUCH waits for R[10]). Alastair may let go of the
deadman (TOUCH pauses), set RO[1] on the I/O screen, resume TOUCH (deadman + SHIFT + FWD), and only then type `done`.
Anything other than `done` stops the run.

## Tonight (Friday), before packing

1. **Mark the camera clamps** (tape and a pen line on the mast and the cart) before taking them down, so they go
   back in the same place.
2. **Read PR[21] and the tool settings.** Save `http://192.168.1.10/MD/POSREG.VA` from the browser as a file, then
   `python -m realarm read-pr21 --file POSREG.VA` (offline: it only reads the file). It prints PR[21] X Y Z W P R
   and the values to put in `config/hackathon_cell.json` (`pr21_mm`, sim lead) and `realarm/settings.json`
   (`touch.pr21_wpr`). Note UTOOL 1 (the cup length) from the pendant's frame screen.
3. **Decide on TOUCH2** (R[14] cup / R[15] angle): **controller backup to USB first**, type it into a COPY named
   TOUCH2 (TOUCH stays as it is), test it in T1 at 10 % with nothing on the cup (docs/TOUCH_V2.md section 4), then
   let realarm compare the read-back. No TOUCH2 = plain TOUCH with manual vacuum.
4. `scripts\saturday_check.bat` and a `--batch 3 --reset random` rehearsal (below), then dry-run every plan you
   might run tomorrow again (every settings change invalidates the proofs, on purpose).

## T1 phase (morning: deadman held)

* `python -m realarm run <plan> --real [--batch N]`, controller in **T1**, deadman + SHIFT held for the whole run,
  override 10 % at first. One typed `run on robot` covers the whole batch; every step is still pre-checked, read
  back (2 mm auto-stop), and the STOP file / Ctrl+C end the batch between steps. Each attempt has its own log
  (`attempt_NN/log.jsonl`).
* A batch needs a dry run of the **same** batch: `python -m realarm dryrun <plan> --batch N` (or a rehearsal with
  `--batch N`, which writes the plan and its proof together).
* `--reset random` (rehearsal / plan generator): after each attempt the cubes are carried to **new random start
  places inside TOUCH's box** in the front layout, so nobody rearranges blocks between attempts. The reset moves are
  ordinary steps: same validation, simulator and pretend-controller run. Needs suction on the arm (TOUCH2, or manual
  vacuum prompts in T1).

## AUTO phase (afternoon, only in a suitable space)

AUTO lets the learning loop run long batches without anyone approving each attempt. **The organisers may need to
approve AUTO in the venue: the judge liaison asks first.** Alastair only, from his own terminal:

    python -m realarm run <plan> --real --batch N --mode auto --touch-v2

1. Everything from the T1 phase still applies (no AI agent, a terminal, validation, the dry-run proof of the whole
   batch, the live pre-check). AUTO with pick / place needs TOUCH2 (no manual vacuum prompts in AUTO); without it,
   only `--vacuum none` (touch-only) batches.
2. **Typed checklist** (each answered `yes`): area clear and barrier in place; the controller **fence circuit closed
   by a real barrier or interlock, NEVER a jumper**; e-stop tested and within reach; nobody in the zone and AUTO
   approved here; then the override in % (cap **30 %**: above it a warning and a second `yes`); then `run on robot`.
3. **Status page** http://127.0.0.1:8810 on the laptop screen: big status, **any key or the button = STOP**. The
   batch watches the page's heartbeat; close the page and the batch stops.
4. Motion comes only from the plan file (plan generator or learned policy, validated). Before each attempt the
   attempt is validated again from the live position with the current offsets. No free-form motion; an AI agent can
   never start a batch.
5. **Offsets**: the learning loop may write per-block XY offsets to `runs/realarm/offsets.json`
   (`{"red_cube": [dx, dy]}`); they are applied between attempts only inside the envelope (**|offset| <= 10 mm,
   change per update <= 3 mm**). A bigger change **pauses** the batch: Alastair types `keep` (old offsets) or `stop`.
6. **Auto-stops**: readback more than 2 mm off, any refused move, **3 failed picks in a row** (camera says not
   holding), the camera no longer seeing the marker sheet (status file `runs/realarm/vision_status.json`
   `{t, sheet_seen, holding}` older than 3 s or `sheet_seen` false), the STOP file, Ctrl+C, the page's STOP key or
   heartbeat. Soft stops (STOP, Ctrl+C, page, camera, failed picks) end with the cup as it was (a held cube stays held)
   and the arm **parked** straight up to the height cap and over PR[21]. Hard faults (readback, refusal, robot error)
   send nothing more: the arm stays where it stopped for Alastair.
7. **Camera status must be running** before the batch starts: `scripts\realcam_watch.bat` (or `python -m realcam
   record --status ...` if you're recording at the same time, since only one program can open a webcam). It writes
   that status file twice a second. Slight camera movement is fine (poses are re-measured from the sheet every look); it
   trips on a covered sheet, a camera that is moving right now, or one turned more than 8 degrees since `locate`. With no fresh status file, AUTO stops before the first step.
7. The e-stop is still the stop. Someone watches the cell the whole time.

## Timeline

| Time | What | Who | Gate |
|---|---|---|---|
| **7:30 am** | Pack (list below). Laptop: `scripts\saturday_check.bat` must end `N/N passed` and a READY rehearsal | Alastair | G0 |
| 8:15 am | Leave. Cart, controller, pendant, compressor in the van; cubes in a box (not loose) | Alastair | |
| **9:00 am** | Doors. Claim a spot near power and away from the walkway | all | |
| 9:00 to 9:45 | Set-up checklist (below) | Alastair (cart, robot), vision lead (cameras), sim lead (laptops, Antioch) | G1 |
| 9:45 am | First real moves: `touch_large` rehearsal plan, override 10 % | Alastair | G2 |
| **10:00 am** | Kick-off: the real challenge is announced. Judge liaison writes it down **word for word** | judge liaison | |
| 10:00 to 10:30 | **Challenge-change drill** (below): new spec, rehearse, decide what runs on the real arm | sim lead + AI lead | |
| 10:30 am to 1:00 pm | Build: simulator first (both robots), Antioch for confirmation runs only | everyone | |
| 1:00 pm | Lunch in shifts; the cell is never left with the controller in AUTO | | |
| 1:30 to 4:30 pm | Real-arm runs (G3 for each): T1 phase first, AUTO phase only if the organisers approve it; Antioch confirmation runs, video | Alastair + presenter | G3 |
| 4:30 pm | **Feature freeze.** Only fixes from here | all | |
| 5:45 pm | Final real-arm demo run recorded (two takes). Pitch rehearsal x 2 | presenter | |
| **6:30 pm** | **Submit** (list below) | judge liaison + presenter | G4 |
| **7:15 pm** | Presentations | presenter (+ Alastair at the pendant if live) | |
| After | `uv run antioch session list`, release sessions; delete scratch runs; controller off; pack | all | |

## Pack list (7:30)

Robot: pendant, controller power lead, robot cable, cart, plate, the 600 x 500 board, wheel chocks, floor tape.
Suction: 42 mm cup on the plunger, 20 mm backup cup + adaptor, ejector, tubing and spare fittings, compressor + hose.
Cubes: large set 60 / 75 / 90 mm (and spares), organisers' 25 / 40 / 55 mm prints, 115 mm and 70 mm pads.
Vision: two webcams, mast clamps, USB extensions, powered hub, LED panels, the marker sheet (flat, 100 % scale).
Laptop: charger, mouse, Ethernet cable, small switch, a printed copy of this page and the run sheets.
**USB stick (FAT32) for the controller backup.** Power board with RCD, 10 m lead. Gaffer tape, cable ties, Allen keys.

## Set-up checklist (9:00 to 9:45), gate G1

1. **Cart**: where the judges can see it but out of the walkway. **Wheels locked** (and chocked).
2. **Taped zone**: floor tape about 1 m outside full reach, with a gap only on the operator side.
3. **Power**: robot and compressor on separate outlets if possible; RCD board; leads taped down.
4. Controller on. **E-stop test** (press, reset). Pendant: **T1**. Read the alarm history (MENU > ALARM > HIST).
5. **Network**: laptop 192.168.1.20, controller 192.168.1.10, both on our switch only (192.168.1.x).
   `ping 192.168.1.10`. Open `http://192.168.1.10/KCL/show%20curpos` in a browser: a position appears.
6. **PR[21]**: read it on the pendant (or `python -m realarm read-pr21 --file POSREG.VA`). Compare with
   `realarm/settings.json` (`touch.pr21_wpr`), `pr21_mm` and `controller_limits.touch.pr21_z_above_plate_mm` in
   `config/hackathon_cell.json` (assumes PR[21].Z = plate top).
   If they differ, fix the file (hackathon_cell.json belongs to the sim lead: ask) **before** any dry run: the
   proof hash changes with it, so old dry runs stop counting.
7. **Tool**: UTOOL = the cup tip. The kit assumes **245 mm** (hackathon_cell.json; `config/cell.json` still says 140).
   Measure it (4-point TCP) and put the real number in hackathon_cell.json.
8. **Cameras at the cart's far corners** on their masts, both seeing the whole board. Cables tied off.
9. **Lighting check**: diffuse light, no hard shadows, no glare on the cube tops (look at the camera image, not the room).
10. **Marker sheet**: flat on the board, sheet mode: **locate** (both cameras find the sheet), then **learn**
    (the cubes' colours under this light). Re-do learn whenever the lighting changes.
11. Laptop: `scripts\saturday_check.bat` (tests + a rehearsal). Leave the pretend controller window closed.

**G1 passes when** 1 to 11 are done, the position page reads back, and PR[21] matches the files.

## Go / no-go gates

| Gate | Go when | No-go means |
|---|---|---|
| G0 home | `scripts\saturday_check.bat` clean; controller backup on the USB stick from Friday or this morning | fix tonight / sim-only day |
| G1 set-up | checklist above | no real arm until it is |
| G2 first real moves | T1, override 10 %, zone clear, e-stop tested, a READY `touch_large` rehearsal, first run **touch only** (no vacuum) and the readback stays under 2 mm | stop, read the log (`runs\realarm\...\log.jsonl`), fix, rehearse again |
| G3 each real run | the plan's rehearsal says **READY**; the dry-run proof is the same plan file with the same settings (realarm checks); Alastair has the pendant; he types `run on robot` | simulator / Antioch only for that plan |
| G4 submit (6:30 pm) | the video, the report and the code are in the submission folder by 6:15 pm | submit what is there at 6:25 pm: late is worse than incomplete |

**Stop the real arm for the day** (and demo from the simulator + the recorded run) if: two unexplained
alarms in a row, a readback mismatch you cannot explain, the pendant screen becomes unreadable, or the network drops
twice.

## The challenge-change drill (target: under 10 minutes, measured about 1 minute of machine time)

Practise it twice before kick-off. At kick-off, the judge liaison reads the challenge out; then:

1. **Spec (2 min).** Nearest ready spec: `python -m challenge list`. Or a new one from words:
   `python -m challenge new "put the blue cube on the pad, 16 environments"`. Or for the real arm's own
   rehearsal, copy `realarm\challenges\pad_large.json` and edit `task` / `colours` / `seed`
   (`touch`, `pad`, `sort`, `stack`). Or change it on the command line: `--set task=sort --set seed=7`
  .
2. **Simulate (3 min).** `python -m challenge run <id> --robot both` (both simulated robots, success rate).
3. **Real-arm plan + dry run (1 min).**
   `python -m realarm rehearse --from-challenge <id> --clamp-travel`
   (the challenge framework writes the plan; realarm validates it, runs it in the MuJoCo cell, runs it through the
   pretend controller, writes the run sheet and the proof). Or `scripts\saturday_rehearse.bat realarm\challenges\pad_large.json`.
   For a batch with automatic resets: `python -m realarm rehearse realarm\challenges\pad_large.json --batch 3 --reset random`
   (about 1.5 min on the build machine).
4. **Read the verdict (2 min).** `READY for the real arm` / `SIMULATOR ONLY` (TOUCH would refuse: usually height or
   box) / `NOT READY` (the goal is not reached in the simulator). The report lists every problem in plain words.
5. **Decide (1 min).** Alastair only: what runs on the real arm, what is simulator / Antioch only.

Measured on the build machine (4 Dec): touch 6 s, pad 5 s, sort 16 s, challenge framework pad_place with
--clamp-travel 13 s, sort_colours 29 s. Expect 2 to 3 times that on the laptop.

## Roles (up to 6)

| Role | Who | Does | Never |
|---|---|---|---|
| **Robot operator** | **Alastair only** | the cart, the pendant, T1, every real run, the go / no-go calls, reads every run sheet before typing `run on robot` | lets anyone else hold the pendant or type the phrase |
| **Sim lead** | teammate 1 | Antioch SO-101 and the LR Mate sims; `python -m challenge`; Antioch confirmation runs and the submission run; owns the hackathon config numbers | runs on Antioch for development (see "Antioch is shared") |
| **Vision** | teammate 2 | cameras at the far corners, lighting, marker sheet locate / learn, the camera layout file for `--layout-json` | moves the cart or the cameras during a real run |
| **AI / agent** | teammate 3 | the teammate page, plans from words, the rehearsal drill, reading logs and failure diagnosis | connects any agent to the real arm (realarm refuses anyway) |
| **Presenter / video** | teammate 4 | the 3-minute pitch, the demo video (phone on a tripod: the arm, the screen with the run sheet and readback), the slides | films inside the taped zone |
| **Judge liaison** | teammate 5 | writes the challenge down word for word, asks the rules questions (success threshold, can a real-arm run count, time limits), times us, submits | promises a live real-arm demo without Alastair's yes |

With fewer people: sim lead + AI / agent merge, presenter + judge liaison merge.

## Failure playbook

| Symptom | Likely cause | Do this |
|---|---|---|
| **MOTN-018** (position not reachable) on the pendant | target outside reach, or the straight line leaves it. (X 695 / Y 4 at Z 434 reachable, X 695 / Y 204 not, on 1 Dec) | Reset. Should not happen: realarm checks every 10 mm of every line first. If it does, the tool length or PR[21] in the files is wrong: re-measure, fix, dry run again |
| **MOTN-023** (wrist singularity) | J5 near 0 over a flat, low board | realarm refuses moves with \|J5\| under 8 deg. Fixes: raise the board 200 mm, move the work nearer the base, or (Alastair, on the pendant) a Wjnt move |
| TOUCH answers R[10] = 9 | outside TOUCH's own box / height limit | the laptop's copy of the limits (ESTIMATES) is off: note the target, tighten the numbers, dry run again |
| Readback mismatch, run stopped | arm moved by hand, wrong UTOOL / UFRAME, step mode on, override 0 | look at the pendant; `$SSR.$SINGLESTEP` (step mode was on on 1 Dec); re-run from the start |
| "TOUCH did not answer in time" | TOUCH not running, deadman released, step mode | T1: select TOUCH, SHIFT+FWD with the deadman; R[10] back to 0 |
| Camera lost | USB unplugged, hub power, exposure change | replug into the powered hub; re-run **locate**, then **learn**; real runs wait until both cameras see the sheet |
| Lighting changed (sun, doors) | colour learn no longer matches | re-learn; close blinds; move the LED panels |
| **Antioch session timeout** / run Errored | sessions release after 5 idle minutes; runs time out at 15 | re-run; `uv run antioch scenario logs RUN_ID`; `--set engine=standin` proves our code path while Isaac is fixed (docs/ANTIOCH_TOMORROW.md) |
| Antioch down or queue full | shared org | keep going on the local sims; Antioch only for the final confirmation |
| **Network**: no ping to 192.168.1.10 | cable, switch, laptop IP | static 192.168.1.20 / 255.255.255.0 on the Ethernet adapter; venue Wi-Fi on Wi-Fi only; turn off VPN |
| Vacuum will not hold | leak, cup on an edge, compressor off | check the regulator, twist test; the 60 mm cube is the hardest (smallest top) |
| `REFUSED [proof]` | the plan, the settings or the batch size changed since its dry run | `python -m realarm dryrun <plan> [--batch N]` (or rehearse) again |
| `REFUSED [listing]` | TOUCH2 on the controller differs from docs/TOUCH_V2.md | fix the named line on the pendant (T1), read back again |
| `REFUSED [touch_v2]` | TOUCH2 not marked as on the robot | run without `--touch-v2`, or (after the read-back matches) the sim lead sets has_vacuum / has_wrist_angle |
| AUTO stopped: camera / sheet | camera unplugged, sheet covered, vision tool closed | fix the camera, re-run locate, restart the batch (the arm is parked) |
| AUTO paused: offsets | the learning loop proposed a jump over 3 mm (or over 10 mm total) | `keep` and look at why, or `stop` |
| `REFUSED [agent]` / `[tty]` | started from an AI tool, a script or a pipe | Alastair runs it himself in his own terminal window |

## Demo script (live or video, 90 seconds)

1. (Screen) `python -m challenge surprise` or the judges' own wording: a challenge we have not seen.
2. (Screen) `python -m realarm rehearse --from-challenge <id> --clamp-travel`: simulator success rate, every move
   checked, pretend controller run, **READY** in about a minute.
3. (Screen + arm) The run sheet next to the arm. Alastair types `run on robot`; the arm in T1 does the plan; each
   step's readback scrolls up (0.0x mm).
4. (Screen) Something changes (move a cube, change the target). We do not just retry: the learning loop says what
   failed and why, applies a fix, and shows before / after on the **same** seeds with a paired test, then the new plan
   goes through the same gate.

## The 3-minute pitch: "fix with proof"

* **0:00 The gap (30 s).** Robot benchmarks report a success rate. A team changes something, the number moves, and
  nobody can say whether the fix worked or the dice did. On real hardware nobody even tries: the first test of a fix is
  the real arm.
* **0:30 What we built (45 s).** One loop for any challenge: a spec, two simulated robots (SO-101 on Antioch, our LR Mate
  locally), a fix that is explained in plain words, and a **paired before / after** on the same randomised scenes, with
  which environments it fixed and whether it broke any (McNemar test).
* **1:15 The proof reaches the real arm (45 s).** The fix does not go to the robot until it passes: every move
  checked for reach, wrist singularity, table and the robot program's own limits, a dry run on a virtual controller
  running the same link, and a proof tied to that exact plan. Then a person types the approval and the arm runs, with
  every position read back.
* **2:00 Live / video (40 s).** The demo above.
* **2:40 Close (20 s).** "Robots that fail less, with proof: not a highlight reel." Business line: the same gate for
  small manufacturers who cannot afford a crash (docs/BUSINESS.md).

Say what is measured and what is not (simulator numbers are simulator numbers; the real arm ran N moves today).

## What to submit (6:30 pm)

* The Antioch confirmation / submission run(s): run IDs, `before_success_rate`, `after_success_rate`, `verdict_text`.
* The demo video (2 takes; the better one), with the run sheet visible.
* `runs\realarm\<rehearsal>\report.md`, the run sheet and `log.jsonl` (and `log.mcap`) of the real run(s).
* `runs\challenge\index.html` (the scoreboard) and the challenge report.
* The code zip (the kit, without `.venv`, `runs\` scratch, secrets) and a one-page README of what is tested on what.
* A list of what did **not** work. Judges trust it.

## Antioch is shared with every team

The hackathon's Antioch organisation has **57 members from all the teams**. Every scenario run (its name,
parameters, results, logs and files) can be seen and downloaded by **all** of them, and org **Secrets can be read by
any session**.

* Develop on the **local sims** (`python -m challenge`, `python -m so101`, `python -m realarm rehearse`).
* Run on Antioch **only** for the confirmation run or the submission, with the neutral names our tools give.
* **Never put API keys** (OpenAI or any other) in Antioch Secrets.
* Do not paste strategy into run parameters.
* Delete scratch runs you do not want seen: the **Delete scenario run** button on each run page. Each person deletes
  only their own runs.
* Team lead: **Alastair**. Teammate **Cooper White** already has LR Mate runs visible in the project "robot-loop":
  assume other teams have seen them.

## Files

* `realarm/` (this path), `realarm/settings.json` (speed caps, readback tolerance, PR[21] orientation estimate,
  TOUCH / TOUCH2 program names), `realarm/auto.py` (AUTO mode), `realarm/listing.py` (TOUCH2 read-back check)
* `realarm/challenges/*.json` (touch, pad, sort, stack on the large cubes)
* `scripts\saturday_check.bat`, `saturday_rehearse.bat`, `saturday_dryrun.bat`, `saturday_pretend.bat`, `saturday_stop.bat`
* Real run (Alastair, his own terminal, never a script):
  `python -m realarm run <plan.json> --real [--batch N] [--vacuum manual|none] [--touch-v2] [--mode auto] [--step]`
* `python -m realarm read-pr21 --file POSREG.VA` (offline)
* `docs/TEAM_QUICKSTART.md` (teammates), `docs/HACKATHON_HARDWARE.md`, `docs/ANTIOCH_TOMORROW.md`, `docs/REAL_ROBOT.md`
