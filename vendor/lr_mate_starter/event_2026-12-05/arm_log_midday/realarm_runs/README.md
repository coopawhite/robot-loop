# Real-arm run folders, 5 Dec 12:43 to 13:18 (kit `realarm`, TOUCH2)

One folder per real run, written by the kit's run loop on the arm laptop (`C:\hack\robot_lab\runs\realarm\<stamp>_REAL_<label>\`):
`plan.json` (cup-tip world frame, mm), `run_sheet.md`, `log.jsonl` and `log.mcap` (every register write, readback, wait and error with times), `result.json`.

- `..._park_clear...`, `..._lift_and_park`: park moves before pictures.
- `..._brick_shuffle_step_0..7`: the brick shuffle (pictures in `tests/fixtures/arm/shuffle_NN/`). The first step-0 run timed out ("TOUCH did not answer in time") and was rerun. Step 7 is the 13:17 near miss (#73).

No continuous video, frame timing or polled pose exists for these runs, because the capture recorder was not running. The capture tap only records `realarm run --servo`, `practice` and `realcam find`. `runs\capture\` on the laptop is empty.
