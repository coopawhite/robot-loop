# robot_loop/domain/

The rules of the pick-and-place loop as plain data and pure functions. Nothing here knows which arm it drives or where data is stored.

- `model.py` holds the data: block kinds, blocks, targets, corrections, attempts (`Episode`), labels and reviews, as frozen dataclasses.
- `moves.py` plans the seven moves of one attempt, and `judge.py` decides its outcome from what the cameras see afterwards.
- `stack.py` picks the next block for a stack or unstack run, finds the tower's surface under it, and counts the stack rate.
- `reliability.py` counts stack rate, step success, pick and place, failures, batches and pick error for the reliability page.
- `policy.py` holds the pick correction per block kind, with an optional slope over where the block is seen, and the place correction per kind and level, `learn.py` trains the next one, and `labels.py` holds the append-only label rules.
- `camera.py` holds a webcam's lens and pose, and `lift`, which moves a point seen on the plate to its true place at a block's height.
- `bundle.py` lays an attempt out as the files of a bundle, `log.py` turns episodes and labels into JSON lines and back, and `mcap_episode.py` records an attempt, or a whole session, as an MCAP file.
- `kit.py` turns Alastair's kit logs (run logs, capture polls and frames, robot read-outs, #37 step folders) into session messages.

## Rules

- Import only the standard library, `robot_loop.domain` and pure helpers such as `mcap`. `tests/test_architecture.py` enforces this.
- Functions take values and return values. They never read the clock, the network, files or environment variables.
- Every rule has a test in `tests/`, in `test_domain.py`, `test_stack.py` or `test_reliability.py`.
