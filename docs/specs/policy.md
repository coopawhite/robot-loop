# Policy file

A policy is a JSON file in `policies/`, named `v<version>.json`. It maps what the cameras see to a correction applied before each pick. Every body loads one; there is no "no policy" mode.

```json
{
  "version": 0,
  "trained_on": [],
  "hover_mm": 50,
  "seat_mm": 0,
  "default": {"dx": 0, "dy": 0, "angle": 0, "press": 0},
  "corrections": {
    "yellow_2x4": {"dx": 3.5, "dy": -1.0, "angle": 2, "press": 0},
    "yellow_2x4@3": {"dx": -1.0, "dy": 0.5, "angle": 0, "press": 2.0}
  }
}
```

- `corrections` holds pick corrections keyed by block kind and place corrections keyed by `kind@level`. A key that is missing uses `default`.
- A pick correction moves the cup over the block. A place correction moves the target, and its `press` is how many millimetres below the seated height the cup lets go. Stack steps use the correction for their level. Unstack and place steps set the block down on the plate, so they use the correction for level 0.
- `dx` and `dy` are millimetres in robot WORLD; `angle` is degrees about the vertical.
- `seat_mm` is how far below the let-go height the empty cup pushes a placed block after letting go. At 0, or when the key is missing, the plan sends no push.
- `trained_on` lists the run files the learner read, so any version can be rebuilt.

## Training

`robot_loop/domain/learn.py` trains the next version from the episodes, weighting robot attempts 1 and sim and fake attempts 0.2.

- A pick correction for a kind is the weighted mean pick correction of the attempts that placed their block.
- A place correction for `kind@level` comes from the `placed` and `not_seated` stack steps with a `stack_id` whose block the cameras saw within 15 mm of the target, with its top no more than 5 mm below seated, so the brick underneath never counts. Its `dx` and `dy` are the weighted mean of the place correction used, less where the block landed relative to the target. Its `angle` is the weighted mean of the angle used.
- When more than a fifth of those steps were `not_seated`, the `press` grows by 1 mm, up to 6 mm. Otherwise it stays as it was.
- A key needs at least three episodes to be trained. A key with fewer keeps the old correction.
- `v0.json` has no corrections: it trusts the cameras exactly and is the baseline every later version is compared against.

A later policy may be a small network saved beside its JSON as `v<version>.pt`. The loader returns the same `correction(block)` either way.

## Checks

- Loading `v0.json` and asking for any block's correction returns zero.
- A version is promoted only if its success rate on the fixed test set beats the current version's.
