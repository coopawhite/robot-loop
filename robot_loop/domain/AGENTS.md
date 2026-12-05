# robot_loop/domain/

The rules of the pick-and-place loop as plain data and pure functions. Nothing here knows which arm it drives or where data is stored.

- `model.py` holds the data: block kinds, blocks, targets, corrections, attempts (`Episode`), labels and reviews, as frozen dataclasses.
- `moves.py` plans the moves of one attempt from the cup's grip press, hold and push (`Cup`), and `judge.py` decides its outcome from what the cameras see afterwards.
- `stack.py` picks the next block for a stack or unstack run, finds the tower's surface under it and the highest top the bricks not held could make (`clear_of`), and counts the stack rate.
- `policy.py` holds the pick correction per block kind, with an optional slope over where the block is seen, and the place correction per kind and level. `learn.py` trains the next one per kind. `foundation.py` fits one camera correction for every kind, and a kind with too few attempts of its own uses it. `labels.py` holds the append-only label rules.
- `bandit.py` turns one stack step into a bandit episode: what the network policy sees, how its action becomes bounded corrections, and the reward. Its tests are in `tests/test_bandit.py`.
- `reset.py` picks forever mode's self-reset: which brick moves next, top first, and a seeded layout on the sheet for every brick it moves that keeps them far apart (`plan`). Its tests are in `tests/test_reset.py`.
- `cell.py` checks the cell before a stack or unstack run's first move, and returns each problem as a plain sentence.
- `tool.py` turns a cup target into the flange target, from the cup's offset from the flange axis.
- `perception.py` pairs what the cameras report with the true blocks and sums up the error per kind.
- `camera.py` holds a webcam's lens and pose, and `lift`, which moves a point seen on the plate to its true place at a block's height.
- `bundle.py` lays an attempt out as the files of a bundle, `log.py` turns episodes and labels into JSON lines and back, and `mcap_episode.py` records an attempt, or a whole session, as an MCAP file.
- `triage.py` groups failed attempts into clusters with their pick, landing, seat and camera errors, builds the triage model's prompt, validates its proposal, applies a policy fix, and judges an A/B with Wilson and Newcombe intervals. Its tests are in `tests/test_triage.py`.
- `kit.py` turns Alastair's kit logs (run logs, capture polls and frames, robot read-outs, #37 step folders) into session messages.

## Rules

- Import only the standard library, `robot_loop.domain` and pure helpers such as `mcap`. `tests/test_architecture.py` enforces this.
- Functions take values and return values. They never read the clock, the network, files or environment variables.
- Every rule has a test in `tests/`, in `test_domain.py` or `test_stack.py`.
