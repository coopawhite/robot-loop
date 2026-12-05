# Pick-part CAD for simulation (brick family, robot figure, cube)

Simulation-ready rebuild of the 3D-printed parts that the FANUC LR Mate 200iC/5L picks with its 42 mm suction cup. The originals were designed in Autodesk Fusion on 3 December 2026 and exported as .3mf to a PC we can't reach. Everything here was **regenerated in CadQuery from the Fusion script source** in the claude.ai chat "Ejector vacuum pump setup". The source covers the sketches, extrudes, tapers, fillets and chamfers, and the build order follows the scripts.

Generated 5 December 2026.

## Frame convention (all parts)

- **Origin:** centre of the bottom face, so z = 0 is the table. This is the same as the Fusion components.
- **Axes:** +Z up, length along X, width along Y. On the robot parts (E1 to E3), the front is the **-Y** face, where the chest panel, eyes and mouth are.
- **Units:**
  - CAD and mesh files (STEP, STL, OBJ, collision OBJ, `*_collision.json`, `parts.json`) are in **millimetres**.
  - URDF and USD files are in **metres and kilograms**. The meshes are scaled by 0.001.
- **Orientation:** parts are in design orientation, the right way up. Some of the Fusion .3mf files were flipped for printing (D4 cap, E3 head); none are flipped here.

## Files

| Path | What it is |
|---|---|
| `build_parts.py` | Parametric generator: one script rebuilds everything. Its parameters block matches the Fusion values. |
| `verify_parts.py` | Checks and preview renders. Writes `verify_results.json`. |
| `parts.json` | For each part: dimensions, stud positions (top), socket positions (bottom), pick faces (centre, normal, cup room), rest poses, volume, mass (100 % and typical print), centre of mass, inertia tensor, suggested friction, colour and appearance. Also includes system-wide stud, socket and stacking rules and the hackathon-table colour observations. |
| `parts/<P>/<P>.step` | Exact B-rep, mm. |
| `parts/<P>/<P>.stl` / `.obj` | Watertight triangle mesh, mm, chord error 0.05 mm or less. |
| `parts/<P>/<P>_collision.json` | Collision primitives in mm: `box` (centre and size) or `convex` (hull vertices). Studs also carry a `cylinder` equivalent. |
| `parts/<P>/<P>_cNN.obj` | The same collision pieces, one convex-hull OBJ each, mm. |
| `parts/<P>/<P>.urdf` | Single link. Visual = OBJ; collision = boxes plus convex OBJ pieces; inertial = typical-print estimate. |
| `parts/<P>/<P>.usda` | Built with usd-core. Uses UsdPhysics RigidBodyAPI and MassAPI (mass, centre of mass, principal inertia), a visual mesh with UsdPreviewSurface colour, and collision meshes (CollisionAPI, `convexHull` approximation, purpose = guide) bound to a PLA physics material (friction and restitution). |
| `previews/*.png` | Top and underside view of each part, `stack_demo.png` (D5 + 2 x D2 + D4) and `robot_figure.png` (E1 + E2 + E3). |
| `verify_results.json`, `verify_log.txt`, `build_log.txt` | Results from the last run. |

**Parts built:** A_cube_60, D1_brick_2x3, D2_brick_2x4, D3_round_arch_2x6, D4_cap_2x2, D5_baseplate_6x4, D7_tall_brick_2x4, E1_robot_legs, E2_robot_body, E3_robot_head.

B_regular_pyramid and C_tower_block also have builders, but they're skipped by default at Alastair's request. To build them, run `build_parts.py B C`.

## The brick system (from the Fusion scripts)

- **Grid and height:** 32 mm stud pitch (4x toy-brick scale). A course is 38.4 mm; the baseplate is 9.6 mm thick.
- **Studs:**
  - 19.2 mm across at the root and 6.8 mm tall.
  - 12° taper, so 16.31 mm across at the top.
  - 1 mm rounding on the top edge.
- **Sockets:**
  - 0.3 mm bigger in radius (19.8 mm across at the mouth), with the same 12° taper.
  - 7.3 mm deep, which leaves 0.5 mm of air above the stud.
  - 2 mm equal-distance lead-in chamfer at the mouth.
- **Stud rule:** a stud is kept only where `hypot(x, y) - 9.6 >= 21 + 5`, so the cup keeps at least 5 mm of room. That's why the 2x4 has only its four end studs, and the cap has none.
- **Socket rule:** sockets go under every grid position, with these exceptions:
  - The arch has sockets under its feet only (4).
  - The E1 legs have sockets at the 4 end positions only.
  - The baseplate has no sockets.
- **Edges:**
  - 2 mm fillets on the vertical corners (10 mm on E3).
  - 1 mm fillet round the underside.
  - 0.8 mm chamfer round the top edge.
- **Seating:** parts sit flat on flat. Studs never bear load.
- **Self-alignment:** about 4.75 mm of capture, worked out as (9.9 + 2) - (8.155 - 1).

## Exact vs reconstructed

**Followed exactly from the script source:**
- All brick parameters above, and the D1, D2, D4, D5 and D7 bodies.
- The arch: a half-circle opening of R 64 (128 wide x 64 high), 32 mm feet, a 2 mm chamfer on the arch edges, and no underside fillet. The Fusion script collected those edges but never filleted them.
- The E1 leg gap pentagon.
- The E2 arms: x 63 to 78, y ±18, 30 mm tall, with an 8 mm shoulder chamfer.
- The E2 chest panel: 52 x 18 mm, 1.5 mm deep.
- The E3 head details: eyes are r 9 at x ±24, z 23; the mouth is 40 x 5 mm at z 7 to 12, cut 2 mm deep.
- The cube: 60 mm with all edges R 2.

**Volume check against the figures Fusion reported:**

| Part | Rebuild (cm³) | Fusion (cm³) | Difference |
|---|---|---|---|
| D2 | 304.6 | 305 | -0.12 % |
| D3 | 536.0 | 536 | 0.0 % |
| D5 | 275.9 | 276 | -0.04 % |
| D7 | 619.1 | 620 | -0.15 % |

The remaining differences come from rounding in the Fusion printout and from OCC vs Fusion fillet and chamfer blends.

**Inferred or approximate:**
- **Direction of the E2 and E3 recesses.** The Fusion `xz_cut(through=False)` cuts were taken to sink into the -Y face. The way the script built the offset plane implies this, but it couldn't be confirmed against the original file.
- **Fusion volumes for D1, D4, A and E1 to E3** were never printed in the chat, so those parts aren't volume-checked. Their geometry comes straight from the script.
- **Cube mesh.** OCC left 8 unshared seam edges at the corner blends, so the cube STL and OBJ are the convex hull of its own tessellation, which is the same surface and watertight. The cube STEP is exact.
- **Not included:** Fusion's later `D6 baseplate 9x9` (288 mm square) and the earlier, superseded parts (the pointed-doorway arch and the 160 x 80 brick).
- **Project docs.** The project docs (`fusion-parts-2026-12-03.md`, `print-set`, `pick-objects`) couldn't be opened from this session. Only the copy of `fusion-parts-2026-12-03.md` written inside the chat was used. Check it against the project versions if they changed later.

## Collision model (read before simulating stacking)

A solid box per brick would make stacked bricks interpenetrate, because studs sit 6.8 mm inside the brick above. The collision model avoids this by splitting each part into **socket-aware convex pieces**:

- **Upper body:** a box above the 7.3 mm socket layer. On E3 it's a rounded-rectangle hull.
- **Socket layer:** split into convex blocks around **square holes** of half-side 9.9 mm, one per socket. The 2 mm x 45° lead-in is kept as a chamfer on each hole-facing bottom edge.
- **Studs:** 24-sided frustum hulls with the true taper. `primitive_equivalent` gives a root-radius cylinder if you need primitives only.
- **Special shapes:**
  - Arch: 16 strips, which sag 0.31 mm into the opening.
  - E1: two crotch pieces.
  - E2: chamfered arm hulls.
- **Accuracy:**
  - Coverage of the true solid is 97 to 100 %, and excess is 0.8 % or less.
  - Ignored: the 2 mm fillets, the 0.8 mm chamfers, the stud-top rounding, the 1.5 to 2 mm face recesses, and the arch edge chamfer.
  - The square holes add slop at the diagonals. In sim, a stud is captured from about 3.75 mm off along X and Y (real part about 4.75 mm).
- **Stacking checks:**
  - D2-on-D2 collision pieces overlap by 0.0016 mm³ (touching faces only).
  - Moved 16 mm off-grid, they overlap by 1276 mm³, as they should.
- **Physics engine settings:** the fit clearance is 0.3 mm. In PhysX/Isaac, set the contact offset to about 0.2 mm and the rest offset to 0. In MuJoCo, use margin 0, and load each `collision/*.obj` as its own mesh geom. MuJoCo convex-hulls each mesh anyway.

## Mass, centre of mass and inertia

- **100 % solid:** exact B-rep volume x 1.24 g/cm³. The centre of mass and inertia come from the mesh.
- **Typical print** (used in the URDF and USD; Alastair's spec of 5 Dec):
  - **Walls:** 1.2 mm (3 perimeters x 0.4 mm nozzle), measured inward from the outline in each layer, so socket and stud walls are included.
  - **Skins:** top and bottom skins 1.0 mm thick (5 layers x 0.2 mm), measured vertically.
  - **Infill:** 10 % of the remaining interior.
  - **Material:** PLA at 1.24 g/cm³.
  - **Model:** a 0.5 mm voxel grid, partial-volume weighted and scaled to the exact volume. Checked against an analytic box, the shell fraction is within 0.2 %.
  - The centre of mass and inertia are computed **from this shell + infill model**, not from the solid.
- **Not modelled:** gap fill, seams, infill pattern and arch supports. Expect ±15 %. **Weigh the printed parts and override `mass`.**

| Part | Solid (g) | Typical print (g) |
|---|---|---|
| A cube | 267 | 52 |
| D1 | 285 | 61 |
| D2 | 378 | 79 |
| D3 | 665 | 136 |
| D4 | 185 | 41 |
| D5 | 342 | 104 |
| D7 | 768 | 137 |
| E1 | 341 | 75 |
| E2 | 411 | 85 |
| E3 | 364 | 75 |

## Friction and appearance

- **Friction:** see `parts.json -> system.friction`. These are suggestions, not measurements:

  | Contact | Static | Dynamic |
  |---|---|---|
  | PLA on PLA | 0.45 | 0.35 |
  | PLA on aluminium | 0.35 | 0.28 |
  | PLA on paper | 0.45 | 0.38 |

  Restitution is 0.1. Measure with a tilt test.
- **Colour:** camera A HSV readings from the 5 Dec table are stored under `appearance`:
  - Tan bricks: about sRGB 160, 126, 78.
  - White bricks: read warm by the camera at H19 S66 V253.
  - A3 sheet and aluminium plate are also recorded.

  These are camera-space values under workshop light, not albedo.
- **Cubes:** the green and orange cube colours are nominal and haven't been measured.

## Stacking compatibility (from `verify_parts.py`, real geometry)

- **Offsets:** parts must stay on the 32 mm grid. When the lengths have different parity (2x3 vs 2x4), the offsets are 16 + 32k mm.
- **D parts:** every D part on every studded D part seats cleanly at all on-grid offsets.
- **Known limits of the original design:**
  - **E1 legs** have sockets only at the ends. They seat only where the middle of the part below is clear (offset 0 or ±96 on a 2x4). They **can't sit on the D5 baseplate** except hanging off its ends.
  - **E2 body** has arms that reach z = 0 at x 63 to 78. They hit studs at x ±80, so E2 **can't sit on the D5 baseplate**, and a 2x4 under it can't be shifted by ±32.
  - **D4 cap and E3 head** have no studs, so nothing stacks on them.
- The full matrix of good and interfering offsets is in `verify_results.json -> compat`.

## Hackathon notes (5 Dec)

- **Bricks on the table:** D2-style 2x4 bricks in tan and white.
- **Tall bricks:** D7 tall bricks stand on end. For that pose, use `rest_poses` in `parts.json`: Ry(+90°) with a 64 mm lift, 128 mm tall, with the 60 x 75 end face up for the cup.
- **Cubes:** green and orange cubes are A_cube_60.

## Regenerate

```
/home/claude/venv312/bin/python build_parts.py        # brick family + robot + cube (~1 min)
/home/claude/venv312/bin/python verify_parts.py       # checks + previews (~3 min)
```

The scripts need these packages in the venv: cadquery, trimesh, scipy, shapely, manifold3d, matplotlib and usd-core. Install them with `uv pip install --python /home/claude/venv312/bin/python ...`. Change the parameters at the top of `build_parts.py`, such as `CLEAR`, `INFILL` or `WALLS`, and rerun both scripts.
