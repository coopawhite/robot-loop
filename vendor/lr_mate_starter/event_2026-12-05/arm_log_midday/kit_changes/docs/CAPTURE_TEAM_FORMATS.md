# How capture/ files map onto the team's formats (robot-loop docs/specs)

Written, not run: nothing here uploads anything, and no converter has been written yet. The team's specs are `docs/specs/data.md`, `episode-log.md` and `pipeline.md` in robot-loop.

## Where it fits in data.md

`data.md` already has a row for this: **"Full-resolution video | Alastair's kit | His laptop, copied to a USB stick at the end of the day."** A capture zip (`runs\capture\packs\robot_data_*.zip`) is that hand-over. Copy it to the USB stick or a shared drive. It does not go to R2 `raw/`, because `raw/<source>/<date>/<episode_id>/` holds one bundle per attempt, and the pipeline starts on each bundle's `manifest.json` (`kind: "episode"`). A capture session covers a stretch of time, not one attempt. Our `manifest.json` has no `kind`, so it will not trigger the Worker by accident.

## Field by field

| capture/ | Team format | How to join or convert |
|---|---|---|
| `index_<cam>.csv` `t_wall` (Unix s) | episode `time` / `ended_at`, move `sent_at` / `done_at` (ISO 8601) | Take the frames whose `t_wall` lies between an episode's `time` and `ended_at`. Wall clocks are the Dell's own, so the offset is zero for runs made on the Dell. |
| `video/<cam>_NNN.mp4` + `video_frame` | `/camera/<camera>` (`foxglove.CompressedImage`) in `episode.mcap` | Decode the frames in each episode's window, resize to 640 px wide, JPEG them, and write them as CompressedImage messages with `timestamp = t_wall`. |
| `stills/<cam>/*.jpg`, `snaps/*/<shot>_cam_a.jpg` | `images/<before|after>-<camera>.jpg` (640 px); perception fixtures `tests/fixtures/arm/<shot>_cam_a.jpg` | Use the nearest still before `time` and the nearest after `ended_at` for before/after pictures. Snapshots already use issue 21's `<shot>_<camera>` names. `positions.json` truth still has to be measured with the cup and written by hand. |
| camera roles `A`, `B`, `wrist` | `cam_a`, `cam_b` (issue 21), `/camera/<camera>` | Same cameras; `settings.cam_name()` gives the mapping. |
| `robot.jsonl` `pose` [X,Y,Z,W,P,R] mm/deg, `t_wall` | `/arm/tool_pose` (`foxglove.PoseInFrame`, metres, `world`); move `state` | Divide by 1000 and convert WPR to a quaternion (FANUC fixed XYZ angles). Poll rate is 4 Hz standalone and 2 Hz in tapped runs, so this gives a trajectory between moves. Per-move readbacks stay in the run's own `log.jsonl`. |
| `robot.jsonl` `regs` R[10]..R[15] | not in the specs | Use R[10] (TOUCH handshake: 1 = moving, 2 = done) to cut moves when `log.jsonl` is missing. |
| `runs/realarm/*_real_*/log.jsonl` (in the pack) | `moves` with `sent_at` / `done_at` | `send` → `sent_at`, `readback` → `done_at` + `state`. `RunLog` `t` is relative to its own start, and its `wall` is whole seconds. The tap folder name and the `events.jsonl` `start` record line the two up to about a second. |
| `runs/practice/<session>/raw/...` (teamloop bundles, in the pack) | already the team's bundle shape | Upload these with the team's own `upload_bundles`, using Alastair's `.env`. capture/ never reads `.env`. |
| `servo_corrections.jsonl` (time.time() `t`) | not in the specs (perception or servo error data) | Join to frames by `t` ≈ `t_wall`. Each line already holds the commanded pose, the measured cup and the correction. |
| `screens/` + `screens.csv` | nothing yet | Operator's-eye view for triage. Join by `t_wall`. |
| `calib/` (`cams.json`, `poses.json`, `sheet2robot.json`, `tool.json`, cell limits) | camera models used by `robot_loop.domain.camera` | These copies are the calibration that was in force while the frames were taken. |
| `NOTES.txt` | episode `note` | Free text from the operator. |

## Suggested ingestion for Cooper's stream

Write a small reader in the team repo that does this:

1. Unzip a pack.
2. For each `capture/*/manifest.json`, load `index_*.csv` and `robot.jsonl`.
3. For each episode row in `robot.episodes`, cut the frames and poses in [`time`, `ended_at`] and write them as extra `/camera/<cam>` and `/arm/tool_pose` messages, or as a sidecar MCAP.

Keep the video itself off R2 unless the team decides otherwise. One hour is roughly 1.2 GB with mp4v, by the synthetic estimate.
