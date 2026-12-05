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

A later policy may be a small network saved beside its JSON as `v<version>.pt`. The loader returns the same `correction(block)` either way.

## Checks

- Loading `v0.json` and asking for any block's correction returns zero.
- A version is promoted only if its success rate on the fixed test set beats the current version's.
