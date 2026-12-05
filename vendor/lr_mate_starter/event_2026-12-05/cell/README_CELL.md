# LR Mate 200iC/5L cell: measured description for simulation (5 Dec 2026)

Everything here was built from the Dell snapshot of 5 Dec (`dell_snapshot_20261205/`) and `robot_lab` (read only).
No robot or remote device was contacted. Units: mm and degrees in JSON, metres in URDF/USD.

## Files

| File | What it is | Use it for |
|---|---|---|
| `cell_measured.json` | Single source of truth. Every value has `tag` (MEASURED / INFERRED / ESTIMATE / GUESS) and `source` | Read poses, sizes, envelope, speeds from here; do not retype numbers |
| `validate_cameras.py` | Projects the 24 sheet markers (WORLD frame) through the camera models and compares with ArUco detections in the real 10:48 images; also robot-touched points, the arm's cup at its readback pose, the static tool markers and the USD cameras | Proof that the world-frame cameras are right. Re-run after any re-locate |
| `validation/` | `overlay_A/B.png` (detected red, projected green, sheet outline, world/base axes, PR[21], modelled cup), `toolcheck_A/B.png` (modelled cup on a real frame with the arm still), `validation_report.json` | Look at the PNGs |
| `urdf/lrmate200ic5l_cell.urdf` + `meshes/` | ROS-Industrial LR Mate 200iC/5L (BSD licence in `meshes/`) with the cup tip at 250.283 mm and fixed frames `fanuc_world`, `plate`, `sheet`, `pr21_cup_tip`, `cam_a_optical`, `cam_a_usd`, `cam_b_optical`, `cam_b_usd`, `tool_marker_48/49`, `wrist_cam_optical` | Isaac URDF importer, MuJoCo (loads directly), PyBullet |
| `usd/cell.usda` | `/World/Cell` = FANUC WORLD (m, Z up): `CamA`, `CamB` (real USD cameras, intrinsics set), `Sheet`, `Plate`, `PR21_cup_tip`, `RobotMount` (empty Xform at Z -0.33 for the robot) | Isaac Sim / Antioch scene |
| `noise_model.json` | Measured errors from today's logs and recommended randomisation ranges | Domain randomisation |
| `fk_check.json` | URDF FK at the PR[21] joints and at 29 logged moves | Kinematics sanity |
| `build_cell.py`, `analyse_logs.py` | Generators | Re-run after new measurements: `build_cell.py`, `validate_cameras.py`, `analyse_logs.py`, `build_cell.py` |

## Frames (text diagram)

```
 base_link (URDF root, robot mounting face = plate top)
   |  +0.330 m Z
 fanuc_world  (FANUC WORLD / user frame 0: origin on J1 axis at J2 height, X forward, Z up)
   |-- plate        top at Z -330 mm (INFERRED), extent X -450..100, Y -120..690 (INFERRED, one photo)
   |-- sheet        origin = A3 top-left (arrow edge, id 0 side), x along ids 0->5 = world -X,
   |                y down the sheet = world +Y, z INTO the board = world -Z; surface at Z -325
   |                world = Rot(phi=179.938) [sx, -sy] + (20.663, 291.153), z = -325 - sz
   |-- pr21_cup_tip (-189.485, 473.568, -325), cup down, yaw 39.125
   |-- cam_a_optical (OpenCV: +Z forward, +Y down) -> cam_a_usd (USD/Isaac/MuJoCo: -Z forward, +Y up)
   |-- cam_b_optical -> cam_b_usd
 joint_1..6 -> link_6 -> flange/tool0 (Z out of the face; FANUC tool 1 on this controller = the flange)
   |-- cup_tip         (0, 0, 250.283) mm       INFERRED
   |-- tool_marker_48  (-41.9, -22.5, 50.8) mm  INFERRED (+-5)
   |-- tool_marker_49  ( 24.6,  22.5, 58.3) mm  INFERRED (+-5)
   |-- wrist_cam_optical                         GUESS
```

Camera A sits at WORLD (44.7, 726.4, 458.0) mm and B at (-421.0, 720.1, 472.6) mm: both on the far side of the
sheet from the robot, about 0.79 m above it, looking down about 61 degrees. Pendant joints: J3 is the forearm angle
from horizontal, so `urdf_j3 = J3 + J2`.

## Using it in Isaac Sim / Antioch

* Stage is metres, Z up. Reference `usd/cell.usda` (`/World/Cell`). In the Antioch LR Mate build every env is lifted
  +0.33 m so the plate top is at Z 0: put `/World/Cell` under the env with a translate of (0, 0, 0.33).
* Robot: import `urdf/lrmate200ic5l_cell.urdf` (fixed base) at `RobotMount` (base_link at WORLD Z -0.33), or reference
  `robot_lab/asset/arm.usd`. **Set the cup length to 250.283 mm**: the Antioch build and `hackathon_cell.json`
  `tool.cup_offset_z` still use 245 (5.3 mm short; the real cup would hit the cubes 5 mm earlier than the sim).
* Cameras: `CamA`/`CamB` are ready (`focalLength` 15.2797, `horizontalAperture` 20.955, `verticalAperture` 11.7872,
  render 1920x1080). If you place cameras in code instead, use `cameras.X.extrinsics.usd_camera.position_world_m` and
  `quat_wxyz_world_from_cam_usd` with `camera_axes="usd"`, or `quat_wxyz_world_from_cam_opencv` with `camera_axes="ros"`.
  Copy the focal length and apertures from `intrinsics.usd` (only their ratio to the image width matters; fx = 1400 px
  at 1920 wide). Check the result against `validation/overlay_*.jpg`.
* The sheet board is plain white; for marker tests texture it with `realcam/sheet.py render_sheet()` (the board's
  top face is the sheet frame's -Z side).

## Using it in MuJoCo

```python
m = mujoco.MjModel.from_xml_path("urdf/lrmate200ic5l_cell.urdf")   # the <mujoco> tag keeps the fixed frames
```
MuJoCo's world = base_link, so FANUC WORLD Z = MuJoCo Z - 0.33. MuJoCo cameras use the USD convention:
```xml
<camera name="cam_a" pos="0.0447 0.7264 0.7880" quat="0.14871 0.02655 0.25003 0.95638" fovy="42.185"/>
<camera name="cam_b" pos="-0.4210 0.7201 0.8026" quat="0.23684 0.0606 -0.24281 -0.93876" fovy="42.185"/>
```
Render at 1920x1080 (or any 16:9). Checked: at the PR[21] joints the cup_tip body is within 0.003 mm of
(-189.485, 473.568, -325) and both camera bodies match the JSON to 1e-6.

## Using it in PyBullet

`p.loadURDF("urdf/lrmate200ic5l_cell.urdf", useFixedBase=True)` puts base_link at the origin (add 0.33 m to WORLD Z).
View matrix: `computeViewMatrix(eye, target, up)` with eye = camera position (m, +0.33 in Z), target =
`look_at_on_sheet_world_mm` / 1000 (+0.33), up = `up_vector_world`; projection `computeProjectionMatrixFOV(fov=42.185,
aspect=1.7778, nearVal=0.01, farVal=10)`.

## Validation (real images, 10:48:04)

| | A | B |
|---|---|---|
| WORLD-frame model vs detected sheet corners (96 corners) | **1.12 px RMS** (max 2.25) | **1.03 px RMS** (max 2.34) |
| poses.json locate RMS (sheet frame) | 1.12 | 1.03 |
| Robot-touched points vs detected marker centres | 2.5 px (~1.5 mm) | 2.1 px (~1.3 mm) |
| USD camera (focal/aperture, -Z forward) vs OpenCV model | 0.002 px | 0.001 px |

The composition into the robot frame adds no error (same RMS as the sheet-frame solve). Independent check: in
`toolcheck_*.png` (arm still at its read-back pose) the modelled 42 mm cup ring lands on the real cup in both
cameras, so extrinsics + sheet2robot + the 250.283 mm cup length agree. The robot base origin projects onto the J1 base.

## Measured vs guessed (short)

* MEASURED: camera extrinsics (10:48), PR[21], TOUCH2 envelope and I/O, sheet2robot (7 touches, 1.28 mm rms),
  sheet layout, readback error (<= 0.001 mm), move timings, servo and find logs, cup diameter 42 mm.
* INFERRED: plate top -330 (mounting face = WORLD -330), sheet surface -325, flange->cup 250.283 mm (from the two),
  tool marker positions (single-marker PnP), plate extent, PR[21]'s position on the sheet.
* ESTIMATE: all intrinsics (fx = fy = 1400 px, centred, no distortion), robot repeatability 0.02 mm.
* GUESS: wrist camera pose, plate thickness, suction vacuum and seal time, cup stem visual.

## Noise analysis (from today's logs; numbers in `noise_model.json`)

* **Camera latency (main finding).** A servo look 0.06-0.08 s after a FINE move sees the arm where it was *before*
  that move: "measured minus previous pose" is steady (std 1.6 / 1.0 mm), "measured minus current pose" jumps by
  each move (std 10 / 7 mm). That is why run 1's error did not shrink (12.1 -> 12.2 mm), the total correction hit
  24.3 mm > 20 mm and it stopped, and why run 2 overshot ~7.6 mm and the place servo oscillated (8.5, 7.6, 17.0,
  8.8 mm). Sim: 0-1 move stale frames; real fix: flush 4-5 frames or wait 0.3-0.5 s before a look.
* **Marker -> cup bias.** With latency removed the camera's cup (midpoint of 48/49) is a steady 7.7 mm (orange) to
  12.2 mm (green) from the commanded cup, about 8-12 mm along flange -X. Fresh static frames (find 10:53) give 11.9 mm
  along flange -X. So most of it is tool geometry (the bar is not centred on the cup, or the cup has an x/y TCP
  offset); ~4 mm varies with position (single-marker PnP: 48/49 z differ by 3-11 mm though the bar is level).
* **Cube find.** Clean scenes: A/B disagree 0.6-4.9 mm. Outliers: green 35.6 mm at 10:53 (the cup was hovering
  over that cube, so the top face was partly hidden), green 26.9 mm at 01:54 (find assumed 75 mm for a 60 mm cube;
  the blue compressor was also found as "blue cubes").
* **Locate.** 1.12 / 1.03 px. Re-solving the 10:45 images (9 and 13 markers visible) moves A's centre 9.3 mm and B's
  2.4 mm: either A was bumped or the partial solve is weak in depth.
* **Robot.** Readback 0.000-0.001 mm on 39 moves. Send -> readback time = 1.07 s + d / 37.7 mm/s (resid 1.5 s;
  override 10-25 % of 100 mm/s plus laptop round trip).
* **sheet2robot.** 1.28 mm rms, 2.21 mm max over 7 touches, scale 0.996, tilt 0.28 mm/100 mm.

Recommended randomisation (in `noise_model.json`): frame latency 0-1 moves; tool-marker axis offset x -14..-6 mm,
y +-3 mm; marker depth noise 4 mm; per-camera cube xy 1.5 mm with 0.5 outlier chance (15-40 mm) when the arm is
over the cube; fx/fy 1330-1470 px, cx/cy +-20 px, k1 +-0.1; camera position 5 mm, rotation 0.3 deg; sheet2robot
1.3 mm and 0.2 deg; speed x0.7-1.3 with 0.2-1.0 s command latency; vacuum 35-70 kPa, seal 0.1-0.4 s.

## Inconsistencies found

See `cell_measured.json` -> `inconsistencies`. In short: the snapshot's `config/hackathon_cell.json` is the old 4 Dec
file (robot_lab's is current); PR[21] is 33.7 mm off the A3 centre (it sits on the row-2 marker line); run sheets
still say "245 mm, UTOOL = cup tip"; settings.json dwell 0.4/0.3 s vs 0.1 s used; servo-shifted "send" log lines
print the planned R[11]/R[12]; the /tmp URDF and config/cell.json use a 140 mm cup; the old sim cameras had A and B
on the wrong sides; the kit's logged expected joints are for a 245 mm cup.

## Open measurements (do these next)

1. Checkerboard intrinsics for A, B and the wrist camera (biggest unknown for anything above the sheet).
2. 4-point TCP for the cup (length and x/y offset); then confirm the sheet at -325 and the plate at -330.
3. Calipers on the marker bar: 48/49 centres relative to the cup axis; put the offset in `realcam/tool.json`.
4. Camera latency: time a flash or a move against frame timestamps; add a frame flush to the servo.
5. Re-touch sheet2robot (worst residual 2.2 mm) and confirm where PR[21] was meant to be.
6. Wrist camera mount pose; plate extent and pole/cart geometry; vacuum gauge reading and seal time.
