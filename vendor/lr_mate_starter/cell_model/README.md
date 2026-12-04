# LR Mate 200iC/5L cell model for simulation

Built 3 December 2026 for the Alloy Robotics hackathon. One file holds the whole cell: robot, cart, plate, target sheet, two cameras and the suction gripper.

**Not yet loaded into Antioch or Isaac Sim** (no login yet). It has been loaded and checked with a standard URDF reader.

## What is in here

| File | What it is |
|---|---|
| `urdf/lrmate200ic5l_cell.urdf` | The whole cell. Load this one |
| `urdf/lrmate200ic5l.urdf` | The bare robot, no cell |
| `meshes/` | Robot shapes in metres. `hd/visual` holds the smooth display shapes (OBJ); the other folders are ROS-Industrial's originals, used for collision |
| `make_visuals.py` | Rebuilds the smooth display shapes |
| `cell.yaml` | Every cell measurement, each marked MEASURED, INFERRED or GUESS |
| `build_cell.py` | Rebuilds both URDF files from `cell.yaml` |
| `verify.py` | Checks the model against FANUC's published figures and the real arm's test. Run it after any change |

To change a measurement: edit `cell.yaml`, then run `python build_cell.py` (needs `pip install pyyaml trimesh numpy`).

## Loading it

- **Antioch / Isaac Sim:** import `urdf/lrmate200ic5l_cell.urdf` with the URDF importer, with **fixed base** ticked and joint drives set to **position**. Keep the `urdf` and `meshes` folders side by side; the mesh paths are relative. Save the result as USD and push it as an Antioch asset.
- **Anything else** (PyBullet, MuJoCo, RViz, the kit's own viewer): it is plain URDF with no ROS package paths.

## Frames to know

| Frame | Meaning |
|---|---|
| `fanuc_world` | The robot's own WORLD frame. Positions here match the pendant's X, Y, Z (in metres, not mm) |
| `cell_floor` | Root of the model: on the floor under the J1 axis |
| `flange`, `tool0` | Robot flange. `tool0` has Z pointing out of the flange |
| `cup_tip` | Centre of the suction cup lip. Use as the picking point |
| `cam_a_optical`, `cam_b_optical` | Camera frames: X right, Y down, Z forward (OpenCV style). Put a simulated camera here: 1920x1080, about 70 degrees horizontal field of view |

Isaac and USD cameras look along their own minus Z with Y up, so turn a USD camera 180 degrees about X relative to the `_optical` frame.

## Joint angles: one trap

URDF joints 1, 2, 4, 5 and 6 equal the pendant's J1, J2, J4, J5, J6 (in radians). **J3 is different:** FANUC measures J3 from the horizontal, so

    urdf joint_3 = pendant J3 + pendant J2

Get this wrong and the simulated arm will not match the real one.

## Checks done (`python verify.py`, all pass)

Against FANUC's LR Mate 200iC/5L data sheet and the motion-range label in the operator's manual:

- All six joint ranges (340, 230, 373, 380, 240, 720 degrees) and speeds (270, 270, 270, 450, 450, 720 degrees a second). J3 is 378 in the model against 373 published; the model follows the mechanical manual's figures.
- Reach to the J5 centre: 891.8 mm against 892. Maximum height above the base: 1146.8 against 1147. Rear reach: 741.8 against 742.
- Mass 29 kg.

Against the real arm, 1 December, taking the tool as pointing straight down with no tool offset:

- X 695 / Y 4 / Z 434 is inside reach by about 11 mm, and X 695 / Y 204 / Z 434 is outside by about 11 mm. The real robot reached the first and refused the second.

Also: plate top is at world Z -330 mm; every corner of the target sheet (guessed position) is within reach with the cup on the plate; the cameras point 69.5 degrees below horizontal, inside the planned 65 to 70.

## What is real and what is a guess

Real: robot link lengths, joint limits and speeds, robot shapes, total robot mass (29 kg), plate size, the 120 mm edge distance, cup lip diameter (42 mm), ejector mass (180 g).

Scaled from photos, good to about 10 mm: the gripper. The 42 mm cup was used as the ruler. The cup is on the wrist axis (stated by Alastair) and its lip is 245 mm from the flange face with the spring fully out. In the URDF the gripper is simple boxes and cylinders standing in for the bar, ejector, cup and marker. The bar's angled ends, the two printed legs and the round base are not drawn.

Assumed: the tool marker position. The marker is not fitted to the real gripper yet, so the model puts it on the free left-hand end of the bar. Replace it once the marker is on.

Guessed, to replace: which way the plate runs from the robot (read from one photo), cart height, sheet position, camera positions, and the tool 1 offsets.

Estimated for simulation only: how the 29 kg is shared between links, joint torque limits, joint damping. Each link's centre of mass and inertia is worked out from its shape at even density. Fine for moving the arm to positions; do not use for force or torque studies.

Robot shapes, 3 December update:

- The display shapes are now smooth-shaded, so curved covers render as curves instead of flat facets. That matters for simulated camera images.
- The upper arm is rebuilt from the finer standard LR Mate 200iC upper arm, with the long arm's extra 100 mm added just above the J2 axis. It agrees with ROS-Industrial's own 5L upper arm to 0.17 mm on average and 1.8 mm at worst.
- The same test on the forearm (standard forearm stretched by 90 mm) agreed to 0.4 mm on average, which confirms the 5L forearm shape. The existing 5L forearm was kept because its rear end is the more accurate of the two.
- Collision shapes are unchanged.
- If the simulator shows the robot wrongly, set `robot_visuals: plain` in `cell.yaml` and rebuild to go back to the original STL files.

The shapes are still outer shells: bolts, cover plates, connectors and labels are not there. No public model was found that has them and is dimensionally right. One detailed model on GitHub (sezan92/Fanuc) was tested and rejected: its parts do not match the real robot's sizes (for example a 74 mm flange against the real 40 mm) and it has no licence. FANUC's own CAD, available from FANUC on request, is the only route to full detail.

Not modelled: the plunger's 35 mm spring travel, air hoses, cables, the controller, the cable cut-out in the plate.

## Where the robot model came from

ROS-Industrial `fanuc_lrmate200ic_support` (github.com/ros-industrial/fanuc, commit d8f42bd), BSD licence, see `LICENSE-ROS-Industrial.txt`. Its joint limits follow FANUC's mechanical unit manual B-82584EN/07. Changes made here: flattened to plain URDF, mesh paths made relative, masses, inertias, torque limits and damping added, `fanuc_world` frame named.

No manufacturer logos or decals are included.
