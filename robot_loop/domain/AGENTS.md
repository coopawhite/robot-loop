# robot_loop/domain/

The rules of the pick-and-place loop as plain data and pure functions. Nothing here knows which arm it drives or where data is stored.

- `model.py` holds the data: block kinds, blocks, targets, corrections, attempts (`Episode`), labels and reviews, as frozen dataclasses.
- `moves.py` plans the moves of one attempt from the cup's grip press, hold and push (`Cup`), and `judge.py` decides its outcome from what the cameras see afterwards.
- `stack.py` picks the next block for a stack or unstack run, finds the tower's surface under it and the highest top the bricks not held could make (`clear_of`), and counts the stack rate.
- `policy.py` holds the pick correction per block kind, with an optional slope over where the block is seen, and the place correction per kind and level. `learn.py` trains the next one per kind. `foundation.py` fits one camera correction for every kind and one place correction for every level, and a kind or level with too few attempts of its own uses it. `labels.py` holds the append-only label rules.
- `bandit.py` turns one stack step into a bandit episode: what the network policy sees, how its action becomes bounded corrections, and the reward. Its tests are in `tests/test_bandit.py`.
- `reset.py` picks forever mode's self-reset: which brick moves next, top first, and a random clear place on the sheet for it. Its tests are in `tests/test_reset.py`.
- `cell.py` checks the cell before a stack or unstack run's first move, and returns each problem as a plain sentence. `unsafe` gives the problems an unattended run never starts with: something on the stack spot before a stack run. Its `layout` draws a sim run's start layout: the free spots, jittered around them, or anywhere clear inside the sheet and the limit box, testing each brick's turned footprint against the areas and, by the separating axis test, against the others.
- `tool.py` turns a cup target into the flange target, from the cup's offset from the flange axis.
- `perception.py` pairs what the cameras report with the true blocks, sums up the error per kind, and turns that into each kind's `Noise`: bias, scatter and miss rate.
- `camera.py` holds a webcam's lens and pose, and `lift`, which moves a point seen on the plate to its true place at a block's height.
- `bundle.py` lays an attempt out as the files of a bundle, `log.py` turns episodes and labels into JSON lines and back, and `mcap_episode.py` encodes attempts and imported sessions as MCAP files, and assembles attempt recordings into one indexed run.
- `triage.py` groups failed attempts into clusters with their pick, landing, seat and camera errors, builds the triage model's prompt with the history of earlier rounds and suite verdicts, validates its proposal, applies a policy fix, and judges an A/B with Wilson and Newcombe intervals. Its tests are in `tests/test_triage.py`.
- `suite.py` holds the seed banks, the regression suite's cells and their `lrmate_batch` rows, the `regression-` batch tag that keeps the regression bank out of training, the cumulative table, and the promotion gate. Its tests are in `tests/test_suite.py`.
- `kit.py` turns Alastair's kit logs (run logs, capture polls and frames, robot read-outs, #37 step folders) into session messages.

## Rules

- Import only the standard library, `robot_loop.domain` and pure helpers such as `mcap`. `tests/test_architecture.py` enforces this.
- Functions take values and return values. They never read the clock, the network, files or environment variables.
- Every rule has a test in `tests/`, in `test_domain.py` or `test_stack.py`.

`sorting.py` assigns four brick destinations and checks colour, complete CAD footprint, inventory and plate height in the final scene.
