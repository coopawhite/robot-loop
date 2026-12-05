# robot_loop/domain/

The rules of the pick-and-place loop as plain data and pure functions. Nothing here knows which arm it drives or where data is stored.

- `model.py` holds the data: block kinds, blocks, targets, corrections, attempts (`Episode`), labels and reviews, as frozen dataclasses.
- `moves.py` plans the seven moves of one attempt, and `judge.py` decides its outcome from what the cameras see afterwards.
- `stack.py` picks the next block for a stack or unstack run, finds the tower's surface under it, and counts the stack rate.
- `policy.py` holds the pick correction per block kind and the place correction per kind and level, `learn.py` trains the next one, and `labels.py` holds the append-only label rules.
- `servo.py` holds the camera correction loop's rule: the next nudge of the cup at a hover, or why it stops, and the shift of the rest of the plan.
- `camera.py` holds a webcam's lens and pose, and `lift`, which moves a point seen on the plate to its true place at a block's height.
- `bundle.py`, `log.py` and `mcap_episode.py` turn an attempt into the keys and bytes that get published.

## Rules

- Import only the standard library, `robot_loop.domain` and pure helpers such as `mcap`. `tests/test_architecture.py` enforces this.
- Functions take values and return values. They never read the clock, the network, files or environment variables.
- Every rule has a test in `tests/test_domain.py`.
