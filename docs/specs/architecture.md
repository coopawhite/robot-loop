# Architecture

The code is one Python package, `robot_loop/`, laid out as ports and adapters in the same layers as the Go services in Airtasker's monorepo. The domain holds the rules, the application runs the loops, the ports say what the application needs from the outside world, adapters provide those ports, and commands wire it together.

```text
robot_loop/
  domain/        blocks, attempts, labels, the move plan, the judge, the policy and learner, bundle layouts
  application/   one attempt, a batch, a run on the arm, publishing a bundle
  ports.py       Body, Scene, TelemetrySink, EpisodeReader
  adapters/      robot/, isaac/, fake/, r2.py, local.py, bundles.py, basin.py, antioch.py
  cmd/           run_robot, run_fake, train, report, query, relabel, sync_sim, upload_bundles, replay_raw, backfill_alloy
sim/             Antioch scenarios, which are entry points like cmd/
pipeline/        the Cloudflare Worker and table schemas, in TypeScript
policies/        v0.json, v1.json, ...
```

## Imports

Each layer may import only the layers beneath it. `tests/test_architecture.py` enforces the graph and fails when a file breaks it.

| Layer | May import |
|---|---|
| `domain` | `domain`, the standard library and `mcap` |
| `ports` | `domain` |
| `application` | `application`, `domain`, `ports` and the standard library |
| `adapters` | `adapters`, `domain`, `ports` and outside libraries |
| `cmd` and `sim/` | anything |

The domain, the ports and the application import no module that touches the outside world, such as `os`, `pathlib`, `boto3`, `cv2` or `antioch`.

## The body port

```python
class Body(Protocol):
    def look(self) -> list[Block]: ...                     # blocks seen, in robot WORLD millimetres
    def move(self, x, y, height, cup, angle) -> str: ...   # "arrived", "timeout", or "rejected" with an optional ":reason"
    def snapshot(self) -> str: ...                          # path of a saved picture
    def state(self) -> dict: ...                            # tool pose, joints, holding: recorded after every move
    def images(self) -> dict[str, bytes]: ...               # the last two snapshots as before-/after- JPEGs, and any move<NN>- photos between
    def camera_setups(self) -> tuple[CameraSetup, ...]: ... # the lens and pose of each camera behind images()
```

`move` takes the same five numbers as the TOUCH program's registers R[11] to R[15]: X and Y in WORLD millimetres, height in millimetres above the plate the bricks stand on (the real arm's body turns it into height above the taught point PR[21], the cup tip touching the sheet, using `plate_z` in the calibration file), cup (0 off, 1 grip, 2 let go) and tool angle in degrees. The cup switches after the arm arrives. A `Scene` is a body whose table the code can set, which the pretend and simulated arms are.

## Checks

- `tests/test_architecture.py` passes for every file in `robot_loop/`.
- The same `robot_loop.application.attempt.attempt` runs unchanged against the pretend, simulated and real arms.
- No code addresses `192.168.1.10` except `robot_loop/adapters/robot/`, and nothing runs it except Alastair, or his own Claude at the arm laptop when he asks it to, in T1 with him at the pendant holding the deadman and the e-stop in reach.
