# Robot starter pack: FANUC LR Mate 200iC/5L

For the Alloy Robotics hackathon team, Saturday 5 December 2026. Put together Thursday 3 December.

## Start here

1. **Double-click `LR_Mate_cell_simulator.html`.** It opens in your browser, with nothing to install and no internet needed. Press Build the wall.
2. **Give `PROJECT_HANDOVER.md` and `HANDOVER_FOR_YOUR_CLAUDE.md` to your own Claude or Codex** and tell it what you want to build. The first is the whole project on a page; the second is how software talks to the robot, in detail.
3. **If you write Python:** open a terminal in the `python` folder, run `python fake_robot.py --speed 5` in one window and `python example_square.py` in another (`python3` on Mac or Linux).

## The one rule

Alastair runs the real robot. Build and test against the simulator; when it works, hand it to him to try on the arm.

## What's inside

| File | What it is |
|---|---|
| `LR_Mate_cell_simulator.html` | The cell in 3D: arm, suction gripper, air lines, marker sheet, cameras, printed blocks |
| `PROJECT_HANDOVER.md` | The whole project: what has been built, what was decided, what is left |
| `HANDOVER_FOR_YOUR_CLAUDE.md` | The robot link and the simulator in detail, written for an AI assistant to read |
| `python/` | A pretend controller and a small client that speak the robot's real web protocol |
| `cell_model/` | The robot and cell as a URDF with meshes, for Antioch / Isaac Sim |
| `markers/` | The A3 marker sheet and the tool marker as images |

## Honest limits

The simulator has the robot's real sizes, reach and limits, and the real block sizes. The gripper is scaled from photos. Where the sheet and cameras sit is still a guess, and suction is a simple rule. Nothing in this pack has picked a real block yet.
