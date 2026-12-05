# Episode log

One attempt is one episode, and one episode is one JSON line in `runs/robot/<date>.jsonl` or `runs/sim/<run-id>.jsonl`. Pictures sit beside it under `images/`.

| Field | Type | Meaning |
|---|---|---|
| `id` | string | Unique id for the attempt |
| `source` | `"robot"`, `"sim"` or `"fake"` | Which body ran it |
| `policy_version` | int | The policy file in use |
| `time` | ISO 8601 | When the attempt started |
| `block` | object | `colour`, `kind`, `x`, `y`, `angle`, `top` as the cameras reported them |
| `target` | object | `x`, `y`, `angle` where the block should end up |
| `correction` | object | `dx`, `dy`, `angle` the policy applied |
| `moves` | list | Each move sent, its answer, its `sent_at` and `done_at` times, and the `state` the arm reported after it. The real arm reports its pose only after the grip, the let-go and any move that didn't arrive, and its other moves have an empty `state`. A move from the robot client also has `phase`: `not accepted`, `running`, `completed` or `faulted`, read from R[10], the TOUCH task row and the active-alarm page |
| `outcome` | string | `placed`, `not_lifted`, `dropped`, `not_seated` or `move_failed` |
| `before_image`, `after_image` | string | Paths of the pictures |
| `truth` | object | Simulation only: the true pose of every brick on the table before the step, keyed by its name in `blocks.json`, for measuring camera error |
| `cause` | string | Why it failed, from the cause list below. Empty for `placed` |
| `labelled_by` | string | `judge`, `operator` or `triage-agent`: who set the first label |
| `batch_id` | string | The batch the attempt belongs to: `robot-<time>`, `sim-<antioch run id>` (`sim-real-` for `camera=real`, and `regression-` before either on a regression-bank seed) or `fake-<time>-v<n>-<eval or learn>` |
| `ended_at` | ISO 8601 | When the attempt finished |
| `note` | string | Free text from the operator. A reseat attempt's note starts `reseat of <id>`, naming the attempt it sets down again, and an operator's note is added after it |
| `seen` | list | The blocks the cameras saw after the moves, which the judge used |
| `cup` | object | The cup the moves were planned for, in mm: `grip_press`, `hold` (how far above the cup height a held brick's top rides) and `push`. Empty in rows written before it existed. It is in the bundle's `episode.json` and the rows files, not yet in `robot.episodes` |

`outcome` is the reward: `placed` is 1 and everything else is 0.

## Recording

Every bundle holds `episode.mcap`, the attempt's recording in the open [MCAP](https://mcap.dev) format. It opens in Foxglove and any MCAP reader. Pictures, poses and joints use open schemas; the attempt's own topics use `robot_loop` JSON schemas.

| Topic | Schema | Encoding | One message per |
|---|---|---|---|
| `/episode` | `robot_loop.Episode` | JSON | attempt, at its start |
| `/moves` | `robot_loop.Move` | JSON | move, when it ends |
| `/arm/tool_pose` | `foxglove.PoseInFrame`, in metres in the `world` frame | JSON | move, when the arm reports its tool pose |
| `/arm/joints` | `sensor_msgs/msg/JointState`, in radians | CDR (ROS 2) | move, when the arm reports its joints |
| `/seen` | `robot_loop.Seen` | JSON | attempt, at its end |
| `/label` | `robot_loop.Label` | JSON | attempt: its first label |
| `/camera/<camera>` | `foxglove.CompressedImage` | JSON | picture: before at the start, `move<NN>` when move NN ends, after at the end |
| `/camera/<camera>/calibration` | `foxglove.CameraCalibration`, scaled to the pictures' width, plus the camera's `pose` and, from a webcam, the `fps` it granted | JSON | camera, at the start |
| `/tf` | `foxglove.FrameTransforms`, in metres, parent `world` | JSON | second for the cameras (`world` to `cam_a`, `cam_b`, with OpenCV axes) from start to end; move for the tool (`world` to `tool`, the same pose as `/arm/tool_pose`) |

Each body names its cameras' lens and pose through `Body.camera_setups()`, from `calibration/cameras/`, and the pretend arm has none, so its recordings have no calibration or camera frames. Each body fills `state` through `Body.state()`: the real arm reports its tool pose from the controller, the simulated arm its tool pose, joints and whether it holds a block, and the pretend arm whether it holds a block. The file's metadata record `robot-loop` carries the attempt's mission filters as strings, the ones `metadata.json` carries to Alloy ([pipeline.md](pipeline.md)), with `block.kind` and `block.colour` flattened.

### Session recording

`robot_loop.cmd.import_kit` turns Alastair's kit folders into one continuous `session.mcap` (issue #61), from whatever the kit recorded. Times are Unix nanoseconds; the kit's wall times are Sydney local time, and a run log's start comes from its own `log.mcap` (else the latest `wall - t`).

| Topic | Schema | From |
|---|---|---|
| `/camera/<camera>` | `foxglove.CompressedImage` (JPEG) | capture-session video frames and full-size stills at their `t_wall`; #37 step pictures at their `camera_log` time |
| `/camera/<camera>/calibration` | `foxglove.CameraCalibration`, plus the camera's `pose` | `calibration/cameras/*.json`, once at the start |
| `/tf` | `foxglove.FrameTransforms`, as in an attempt's recording | the cameras once a second from start to end, and `world` to `tool` with each `/arm/tool_pose` |
| `/arm/tool_pose` | `foxglove.PoseInFrame` | run-log `readback` and `live_precheck` poses, capture `robot.jsonl` polls, read-out `curpos` |
| `/arm/joints` | `sensor_msgs/msg/JointState`, radians, CDR | read-out joint angles (the kit logs no measured joints in runs) |
| `/arm/registers` | `robot_loop.Registers`: `kind` write, readback, poll or readout, and `R<n>` / `PR<n>` values | run-log `send` and `readback`, capture polls, read-out `NUMREG` and `POSREG` |
| `/arm/io` | `robot_loop.Io` | run-log `cup_v2*` suction on and off |
| `/moves` | `robot_loop.Move`, `to` as X, Y, Z, W, P, R | each `send` or `servo_send` to the next `readback` |
| `/servo` | `robot_loop.ServoEvent` | every run-log `servo_*` line |
| `/frame_timing` | `robot_loop.FrameTiming` | each capture index row: grab time, wall time, grab count, drops and queue length |
| `/operator` | `robot_loop.OperatorNote` | a capture session's `NOTES.txt` |
| `/label` | `robot_loop.StepLabel`: the commanded brick poses, and for a shuffle record its step, plan, exit code, start pose and note | the brick shuffle's `records.jsonl`, else a #37 step folder's `positions.json` |
| `/kit/log` | `robot_loop.KitEvent` | every run-log and capture `events.jsonl` line as written |

Attachments are the inputs' JSON, JSONL, Markdown, text, CSV and `.LS` files under their folder paths, plus `robot.json`, `blocks.json`, the camera files, `commit.txt` and any `--attach` file such as the TOUCH2 listing. The metadata record `robot-loop` carries `recording: session`, the session id, start and end and the inputs. The command prints which #61 topics have no messages.

## Causes

| Cause | Typical outcome | What it points at |
|---|---|---|
| `vision_miss` | `not_lifted` | The cameras put the block somewhere it is not |
| `cup_offset` | `not_lifted` | The cup landed off centre although vision was right |
| `seal_fail` | `not_lifted` | The cup was centred but the printed surface did not seal |
| `drop_in_carry` | `dropped` | The block lifted, then fell while moving |
| `place_offset` | `not_seated` | The block landed off its target or tilted |
| `move_rejected` | `move_failed` | A move's answer starts with `rejected`: `rejected:limits` when the laptop's limit box refused it, `rejected:R10=9` when the controller refused it, and `rejected:readback R11` when the controller ignored the write to the registers it names |
| `out_of_reach` | `move_failed` | The robot raised MOTN-018 |
| `handshake_lost` | `move_failed` | The arm stood at the move's pose when R[10] timed out, but nothing shows the move ran: TOUCH2 wasn't waiting at its WAIT line, or the arm was already at that pose before the move |
| `timeout` | `move_failed` | The move's answer is `timeout`: R[10] was not 2 or 9 when the poll ended. The move's `phase` is `not accepted`, `running` or `faulted`. A timeout is not by itself MOTN-018 |
| `operator_stop` | `move_failed` | Alastair stopped the attempt |
| `unknown` | any | Nobody can tell yet |

The judge sets `outcome` from the cameras, and the operator can correct it before the attempt is published; that is the attempt's first label. Later labels are appended as label bundles and rows in `robot.labels`, never edits, and the newest per attempt is true. The triage agent can add labels but never overrides an operator's.

## Checks

- Every row written by any body parses with `robot_loop.domain.log.read` and round-trips unchanged.
- A row with an unknown `outcome` is rejected.
- Every published bundle has an `episode.mcap` with the topics above, and `/arm/joints` decodes with the standard ROS 2 decoder.

### Local colour sorting

A sorting move records `task=sort` with the ordinary single-attempt outcomes. The research runner groups four episodes by batch and records a separate cycle verdict from a fresh observation and the released fake-world state. It requests two yellow and two khaki CAD bricks. Each entire rotated footprint must lie within its designated rectangle and its top must be within 5 mm of the CAD height above the plate. A missing or unexpected brick, wrong colour zone, overhang, elevated brick or retained grip fails the cycle. The two 196 × 242 mm zones are centred at WORLD (−325, 535) and (−65, 535) mm for yellow and khaki respectively.
