# robot_loop/adapters/

One module or folder per outside thing. Each adapter provides a port from `robot_loop/ports.py` and holds no domain rules.

| Adapter | Connects | Port |
|---|---|---|
| `robot/` | The real arm through `robot_client.py`, the webcams, block vision, calibration and the camera files | `Body` |
| `block_file.py` | `blocks.json`, the block facts beside the CAD models | none; bodies and vision call it |
| `isaac/` | The simulated arm in Isaac Sim on Antioch | `Scene` |
| `fake/` | The pretend controller plus a pretend table, for laptop tests | `Scene` |
| `r2.py` | The `robot-loop` bucket in R2 | `TelemetrySink`, and a store for `bundles.py` |
| `local.py` | A folder laid out like the bucket, JSON-lines rows, policy files and saved bundles | `TelemetrySink`, and a store for `bundles.py` |
| `bundles.py` | Attempts and labels read back from raw bundles | `EpisodeReader` |
| `basin.py` | The Iceberg tables through Basin SQL | `EpisodeReader` |
| `antioch.py` | Downloading a batch run's archive | none; `sync_sim` calls it |

## Rules

- Import `robot_loop.domain`, `robot_loop.ports`, other adapters and the outside library. Never import `robot_loop.application` or `robot_loop.cmd`.
- If an adapter starts deciding things about blocks, moves or labels, move that logic into `robot_loop/domain/` with a test.
- `robot/` is the only code that may address `192.168.1.10`. Against the real arm only Alastair runs it, or his own Claude at the arm laptop when he asks it to, in T1 with him at the pendant holding the deadman and the e-stop in reach, or in AUTO once Alastair has put the controller there himself with the cell cordoned off and the e-stop in his reach.
- Test adapters against their stand-ins: `fake_robot.py` on a free port, recorded images, or a temporary folder. Tests never reach R2, Basin or Antioch.
