# robot_loop/adapters/

One module or folder per outside thing. Each adapter provides a port from `robot_loop/ports.py` and holds no domain rules.

| Adapter | Connects | Port |
|---|---|---|
| `robot/` | The real arm through `robot_client.py` (`body.py`), the webcams and camera files (`cameras.py`), the calibration file (`calibration.py`) and block vision (`vision.py`) | `Body` |
| `block_file.py` | `blocks.json`, the block facts beside the CAD models, in `vendor/lr_mate_starter/cell_model/blocks/` | none; bodies and vision call it |
| `isaac/` | The simulated arm in Isaac Sim on Antioch: `body.py` is the `Body`, `cell.py` builds the stage, `kinematics.py` solves the arm, `fast.py` runs one-step stack episodes for `rl_train` and `touch.py` holds the TOUCH program's limits and cup rule | `Scene` |
| `fake/` | Alastair's pretend controller for moves (`body.py`) plus a pretend table of blocks and suction (`world.py`), for laptop runs and tests | `Scene` |
| `r2.py` | The `robot-loop` bucket in R2 | `TelemetrySink`, and a store for `bundles.py` |
| `alloy.py` | Alloy Storage, one recording per attempt | `TelemetrySink` |
| `local.py` | A folder laid out like the bucket, JSON-lines rows, policy files and saved bundles | `TelemetrySink`, and a store for `bundles.py` |
| `bundles.py` | Attempts and labels read back from raw bundles | `EpisodeReader` |
| `basin.py` | The Iceberg tables through Basin SQL | `EpisodeReader` |
| `antioch.py` | Downloading a batch run's archive and unpacking its bundles and rows | none; `sync_sim` calls it |
| `net_policy.py` | The network policy in PyTorch, its training step, and loading `policies/v<N>.pt` | none; `local.load_policy` and `sim/rl.py` call it |

## Rules

- Import `robot_loop.domain`, `robot_loop.ports`, other adapters and the outside library. Never import `robot_loop.application` or `robot_loop.cmd`.
- If an adapter starts deciding things about blocks, moves or labels, move that logic into `robot_loop/domain/` with a test.
- `robot/` is the only code that may address `192.168.1.10`. Against the real arm only Alastair runs it, or his own Claude at the arm laptop when he asks it to, in T1 with him at the pendant holding the deadman and the e-stop in reach.
- A new adapter or port adds its row here and, if it has a command, to the root's "Running the loops".
- Test adapters against their stand-ins: `fake_robot.py` on a free port, recorded images, or a temporary folder. Tests never reach R2, Basin or Antioch.

## Network policies

A network policy lives in `policies/` as `v<N>.pt` beside a `v<N>.json` that names it under `network`. `local.load_policy(path)` returns a `NetPolicy` for such a file, which answers `correction(block)` and `place(kind, level)` like `Policy`. `local.latest_policy` gives only table policies, so the table learner never loads a network, and `cmd/train` numbers each new table policy past every version in the folder. To run a network on any body, pass its JSON path to `load_policy`.
