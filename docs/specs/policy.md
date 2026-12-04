# Policy file

A policy is a JSON file in `policies/`, named `v<version>.json`. It maps what the cameras see to a correction applied before each pick. Every body loads one; there is no "no policy" mode.

```json
{
  "version": 0,
  "trained_on": [],
  "hover_mm": 50,
  "default": {"dx": 0, "dy": 0, "angle": 0},
  "corrections": {
    "brick_2x3": {"dx": 3.5, "dy": -1.0, "angle": 2}
  }
}
```

- `corrections` is keyed by block kind. A kind that is missing uses `default`.
- `dx` and `dy` are millimetres in robot WORLD; `angle` is degrees about the vertical.
- `trained_on` lists the run files the learner read, so any version can be rebuilt.
- `v0.json` has no corrections: it trusts the cameras exactly and is the baseline every later version is compared against.

A later policy may be a small network saved beside its JSON as `v<version>.pt`. The loader returns the same `correction(block)` either way.

## Checks

- Loading `v0.json` and asking for any block's correction returns zero.
- A version is promoted only if its success rate on the fixed test set beats the current version's.
