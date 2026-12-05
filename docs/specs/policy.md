# Policy file

A policy is a JSON file in `policies/`, named `v<version>.json`. It maps what the cameras see to a correction applied before each pick. Every body loads one; there is no "no policy" mode.

```json
{
  "version": 0,
  "trained_on": [],
  "hover_mm": 50,
  "default": {"dx": 0, "dy": 0, "angle": 0, "press": 0},
  "corrections": {
    "off_white_2x4": {"dx": 3.5, "dy": -1.0, "angle": 2, "press": 0},
    "off_white_2x4@3": {"dx": -1.0, "dy": 0.5, "angle": 0, "press": 2.0}
  }
}
```

- `corrections` holds pick corrections keyed by block kind and place corrections keyed by `kind@level`. A key that is missing uses `default`.
- A pick correction moves the cup over the block. A place correction moves the target, and its `press` is how many millimetres below the seated height the cup lets go.
- `dx` and `dy` are millimetres in robot WORLD; `angle` is degrees about the vertical.
- `trained_on` lists the run files the learner read, so any version can be rebuilt.
- `v0.json` has no corrections: it trusts the cameras exactly and is the baseline every later version is compared against.

A later policy may be a small network saved beside its JSON as `v<version>.pt`. Its JSON names the file under `network` and has no corrections. The loader returns the same `correction(block)` and `place(kind, level)` either way.

- The network sees the brick's kind, where the cameras see it, the sine and cosine of its angle, and, for the place, the level. `robot_loop/domain/bandit.py` defines these inputs.
- It returns pick dx, dy and angle in the frame of the brick as seen, and place dx, dy, angle and press in the frame of the target. Each is scaled so that 1 is 10 mm, 5 degrees or 3 mm of press.
- The pick and place heads are separate MLPs with two hidden layers of 64. Their last layers start at zero, so an untrained network is version 0.
- `rl_train` trains it in the sim. Fine-tuning on real steps retrains only the last layers, from the steps' observations, corrections and rewards in the tables.

## Checks

- Loading `v0.json` and asking for any block's correction returns zero.
- A version is promoted only if its success rate on the fixed test set beats the current version's.
