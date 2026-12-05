# Team quickstart (for teammates getting the zip tonight)

Hackathon: Alloy Robotics, Saturday 5 December 2026. Team lead and the only robot operator: **Alastair**.
Read `docs/SATURDAY_RUNBOOK.md` for the day itself; this page gets your laptop ready.

## Rule zero: never command the real arm

The FANUC LR Mate on the cart moves only when **Alastair** runs it, in T1, with the pendant in his hand, after he
types `run on robot` himself. Not you, not your script, not your AI assistant, not a voice command. You will never
need the robot's address for anything. `python -m realarm run --real` refuses under an AI agent and without a person at
a terminal; do not try to get round it. Everything below runs on **simulators** and a **pretend controller**.

## 1. Install (about 30 minutes, tonight, on good internet)

Unzip to a **short path** (Windows: `C:\hack\robot_lab`; long paths break installs).

**Windows** (Python 3.12 from python.org, "py launcher" ticked):

    cd C:\hack\robot_lab
    scripts\setup_laptop.bat

It makes `.venv`, installs `requirements-laptop.txt` (from `wheelhouse\` if the zip has one, otherwise from the
internet; `scripts\setup_laptop.bat offline` uses the wheelhouse only) and runs the doctor. Details and fixes:
`docs/LAPTOP_SETUP.md`.

**Mac / Linux** (Python 3.12):

    cd robot_lab
    python3.12 -m venv .venv
    source .venv/bin/activate
    pip install -r requirements-laptop.txt
    export MUJOCO_GL=egl        # Linux without a screen only; leave it unset on a Mac

Check it: `python tests/test_realarm.py` should end with `N/N passed` (under a minute).

## 2. Run the simulators

| What | Windows | Mac / Linux |
|---|---|---|
| LR Mate cell in the browser (drive it, plans from words) | `scripts\lab_sim.bat` then http://localhost:8800 | `python -m lab.server` |
| The teammate page (talk to the LR Mate) | http://localhost:8800/teammate | same |
| SO-101 (the organisers' robot) demo | `scripts\so101_demo.bat` | `python -m so101 demo` |
| SO-101 teammate page | `scripts\so101_serve.bat` then http://localhost:8801/teammate | `python -m so101 serve` |
| Hackathon cubes, LR Mate | `scripts\hackathon_check.bat` | `python -m lab.hackathon_eval --task pad --trials 32 --cube-set large --cup 42` |

## 3. Run the mock challenge

    python -m challenge list                                   the ready specs, most likely first
    python -m challenge run pad_place --robot both              both simulated robots, success rate
    python -m challenge surprise                                a random new challenge to practise on
    python -m challenge board                                   scoreboard: runs/challenge/index.html
    (Windows: scripts\challenge_board.bat opens it)

Then take it towards the real arm (still simulated):

    python -m realarm rehearse --from-challenge pad_place --clamp-travel
    python -m realarm rehearse realarm/challenges/pad_large.json --set task=sort --set seed=7
    (Windows: scripts\saturday_rehearse.bat realarm\challenges\pad_large.json)

    python -m realarm rehearse realarm/challenges/pad_large.json --batch 3 --reset random   (3 attempts, cubes reset)

The table is in front of the robot (layout `front_pr21`, centred near PR[21] at about X 495, Y 4); every
coordinate in a plan is the cup tip in the robot's WORLD frame, mm.

You get `runs/realarm/<time>_rehearse_<name>/report.md`: did the simulator reach the goal, would the real arm's
program accept every move, and the run sheet Alastair reads before he decides. The verdict is READY,
SIMULATOR ONLY or NOT READY. Practise changing the challenge and getting a verdict in **under 10 minutes**.

Other realarm commands that are safe for everyone: `python -m realarm check <plan.json>` (validation and run sheet),
`python -m realarm dryrun <plan.json>` (simulator + pretend controller), `python -m realarm pretend` (a pretend
controller you can drive with `python -m lab.server --robot web://127.0.0.1:<port>`).

## 4. Dashboards and pages

* http://localhost:8800 (LR Mate lab), `/teammate`, `/phone` (from a phone on the same Wi-Fi: `scripts\lab_radio.bat`)
* http://localhost:8801/teammate (SO-101)
* `runs/challenge/index.html` (challenge scoreboard), `runs/realarm/*/report.md` and `run_sheet.md`

## 5. SO-101 scenarios on Antioch (you need your OWN Antioch login)

The organisers' simulator runs in Antioch's cloud. Log in yourself; never share or paste a password, key or token,
and never ask an AI assistant to do it for you. The one-page steps are `docs/ANTIOCH_TOMORROW.md`; in short:

    install uv (docs/ANTIOCH_TOMORROW.md step 1)
    scripts\cloud_antioch_prep.bat
    cd build\antioch_project
    uv sync
    uv run antioch auth login          (a browser opens; confirm it yourself)
    uv run antioch auth whoami         (organisation: Alloy Robotics Hackathon)
    uv run antioch scenario collect --all-cases

Then, on the day and only when the sim lead says so: `uv run antioch suite run kit_smoke --no-stream`.

## Antioch is shared with every team

The org has **57 members from all teams**. Every scenario run (name, parameters, results, logs, files) is visible
and downloadable to **all** of them, and org **Secrets are readable by any session**.

* Develop on the **local sims**.
* Run on Antioch **only** for the confirmation run or the submission, using the neutral names our tools give.
* **Never put API keys** (OpenAI or any other) in Antioch Secrets.
* Do not paste strategy into run parameters.
* Delete scratch runs you do not want seen: **Delete scenario run** on each run page. Delete only your own runs.
* Team lead is **Alastair**. **Cooper White** already has LR Mate runs visible in the project "robot-loop".

## What NOT to do

* **Never command the real arm**, never hold the pendant, never type `run on robot` or answer the AUTO checklist,
  never edit `realarm/gates.py` or `realarm/auto.py` to get round a refusal. The learning loop may write
  `runs/realarm/offsets.json`; realarm bounds what it accepts (10 mm, 3 mm per update). Never connect an agent, a voice front end or a script to the robot.
* Do not go inside the taped zone while the controller is on. Do not move the cart, the cameras or the marker sheet
  once they are set up (vision lead only).
* Do not run on Antioch for development (see above). Do not put keys in Antioch Secrets or in the repo.
* Do not edit `config/hackathon_cell.json` or `realarm/settings.json` without telling the sim lead: changing them
  invalidates every dry-run proof (on purpose).
* Do not `pip install` into the Antioch project's `.venv` (uv removes it; `docs/LAPTOP_SETUP.md`).

## Who to ask

| About | Ask |
|---|---|
| The real arm, the cart, safety, anything near the robot, go / no-go | **Alastair** (team lead, robot operator) |
| Antioch, simulators, `python -m challenge`, the config files | the sim lead |
| Cameras, lighting, the marker sheet | the vision lead |
| The teammate page, plans from words, rehearsal reports, logs | the AI / agent lead |
| Rules, timing, submission | the judge liaison |
