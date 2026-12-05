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
  },
  "slopes": {
    "yellow_2x4": {"at": [-205.0, 310.0], "dx": [0.02, 0.02], "dy": [-0.015, 0.025]}
  }
}
```

- `corrections` holds pick corrections keyed by block kind and place corrections keyed by `kind@level`. A key that is missing uses `default`.
- A pick correction moves the cup over the block. A place correction moves the target, and its `press` is how many millimetres below the seated height the place height is. Stack steps use the correction for their level. Unstack and place steps set the block down on the plate, so they use the correction for level 0.
- `dx` and `dy` are millimetres in robot WORLD; `angle` is degrees about the vertical.
- `seat_mm` is how far below the place height the empty cup pushes a placed block after letting go. A block let go on a brick is always pushed, to 7.8 mm below the place height when `seat_mm` is 0, one stud plus 1 mm, so it clears the studs. On the plate, a `seat_mm` of 0, or a missing key, sends no push.
- `slopes` is optional and holds, per block kind, how its pick correction changes with where the block is seen: `dx += dx[0]·(x − at[0]) + dx[1]·(y − at[1])`, and the same for `dy`. A kind with no slope uses its correction everywhere, so files without `slopes` behave as before.
- A slope keyed `*` is that change shared by every kind. It applies to a kind listed in `shared`, and to a kind with no correction of its own, which then uses the correction keyed `*`. A kind with its own slope keeps that slope. `shared` lists the kinds whose correction is the residual on that slope.
- A place correction keyed `@` is the landing every level shares. A missing `kind@level` uses it, and uses `default` when `@` is absent. A level with its own correction keeps that correction. `@` carries press the same way a level does, pooled from every landing.
- `trained_on` lists the run files the learner read, so any version can be rebuilt.

## Training

`robot_loop/domain/learn.py` trains the next version from the episodes, weighting robot attempts 1 and sim and fake attempts 0.2.

- A pick correction for a kind fits `dx` and `dy` by weighted least squares over where the block was seen. An attempt whose `truth` gives the picked block's true pose teaches true minus seen, whether it worked or not. An attempt without one (the real arm) teaches only if it placed the block, with the correction it used, and only when it has no after-view or the cameras saw that brick within 25 mm of the target. On a place or stack step that brick has to be no more than 5 mm below seated, since the pick was off the plate and `block.top` is the body height. On an unstack step `block.top` is the tower, so the brick has to be lower than the tower it left, set down on the plate. A placed mark whose cameras still see the brick at the pick spot teaches nothing. With 10 or more such samples spread in x and y, the kind gets a slope about their weighted mean place; with 3 to 9, or samples on one line, it gets their mean and no slope. Its `angle` is the weighted mean of the placed attempts' angles, with the same camera check. Foundation training averages those same angles.
- `truth` gives the picked block's pose when it is a flat pose (`x`, `y`, ...), or a scene keyed by block name (`SimBody.truth`) holding exactly one block of the picked kind. A scene with twins of the picked kind gives none, because the episode doesn't say which twin was picked.
- A place correction for `kind@level` comes from the `placed`, `not_seated` and `dropped` stack steps with a `stack_id` whose block the cameras saw within 25 mm of the target, with its top no more than 5 mm below seated, so the brick underneath never counts. A drop whose brick is that close, at the right height, is a landing the 10 mm placed test missed. Its `dx` and `dy` are the weighted mean of the place correction used, less where the block landed relative to the target. Its `angle` is the weighted mean of the angle used.
- Press looks only at the steps whose brick landed within 3 mm of the target, where it meets the studs below. When more than a fifth of those steps were `not_seated`, the `press` grows by 1 mm, up to 7.8 mm, one stud plus 1 mm. Otherwise it stays as it was. A brick that landed further off rests on the studs at any press, so it never raises it.
- A key needs at least three episodes to be trained. A key with fewer keeps the old correction.
- `robot_loop/domain/foundation.py` fits one camera correction on every labelled attempt together. A kind with ten spread attempts keeps the fit it would have had on its own. A kind with three to nine keeps its own offset on the shared slope. A kind with fewer, or none, uses the shared correction. A kind already on that slope stays on it when a later foundation fit sees fewer than three of its attempts, and its offset moves to the new slope's centre. When that fit has no slope, the kind keeps the previous slope as its own. The same fit writes `@` from every landing, so a level with fewer than three landings starts from where the others missed, including the press. A later foundation fit that sees no landings keeps the previous `@`. `train --foundation` writes that policy. A later `train` without `--foundation` drops the shared keys, including `@`. A kind that was on the shared slope and is absent from that later fit keeps the slope as its own. A level that already has its own correction keeps it.
- `v0.json` has no corrections: it trusts the cameras exactly and is the baseline every later version is compared against.

A later policy may be a small network saved beside its JSON as `v<version>.pt`. Its JSON names the file under `network` and has no corrections. `local.load_policy` returns the same `correction(block)` and `place(kind, level)` either way. `local.latest_policy` gives only table policies, and `cmd/train` numbers each new table policy one past the highest version of any kind.

- The network sees the brick's kind, where the cameras see it, the sine and cosine of its angle, and, for the place, the level. `robot_loop/domain/bandit.py` defines these inputs.
- It returns pick dx, dy and angle in the frame of the brick as seen, and place dx, dy and angle in the frame of the target, scaled so that 1 is 10 mm or 5 degrees. Each correction is at most 20 mm long and 10 degrees turned, and an output that isn't finite gives no correction. It sets no press.
- The pick and place heads are separate MLPs with two hidden layers of 64. Their last layers start at zero, so an untrained network is version 0.
- `rl_train` trains it in the sim. Fine-tuning on real steps retrains only the last layers, from the steps' observations, corrections and rewards in the tables.

## Checks

- Loading `v0.json` and asking for any block's correction returns zero.
- A version is promoted only if its success rate on the fixed test set beats the current version's.

## Local task-teaching research

The two-task experiment starts each task with an empty state-action value table. The goal and observation define a discrete state, and the environment exposes its allowed actions and scalar feedback. Training updates values by one-step Q-learning and evaluation freezes them. A separate scorer verifies terminal state against the requested goal. The fixed trial protocol and fixture-specific definitions live in [the teaching study](../research/task-teaching/protocol.md). The learned tables belong to the research evidence.

### Teaching candidate lifecycle

Local Q-table candidates have format `teaching-q-v1`. Their SHA-256 covers the task, endpoint, generation, immutable parent, training seed range (half-open), source-file hashes, interpreter, learning parameters, step count and serialized table. Identical bytes reuse the same revision. Different children of the same parent may have the same generation and distinct revisions. Training continues from the parent's exclusive stop seed. All development seeds precede 20000.

`teach evaluate` reloads the named table, verifies its digest, task, format and endpoint, and compares against its recorded parent (or a fresh empty table). A separate immutable report binds both policy identities, the endpoint, scorer source hashes, actual initial setups, goal, sensors, alternating arm order, complete observations, reasons and per-condition counts on seeds 20000–20199. Both nominal and shifted results must accompany any later promotion review. Synthetic candidate evaluations apply only to the task and environment represented. They do not allocate a global version or authorize arm deployment.

The optional `docs/research/task-teaching/replay_paired.py` adapter consumes a report plus its externally recorded SHA-256 and calls #152's paired evaluator from PR #182, with one fixed look per condition. It requires that evaluator on the Python path. Its statistical decisions are scoped to each synthetic condition. Task teaching applies no automatic promotion.
