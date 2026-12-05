# Cup offset and wrist direction from the brick shuffle (kit vision, independent of robot-loop's look)

The arm laptop kit's own camera model was used for this (`realcam`: sheet markers, then the brick fitted at its top height, both pole cameras), on shuffle_00 to 06 and yellow_1. It does not use robot-loop's `look()`.

- **Wrist direction:** the brick's long axis is at 139.1° + R[15] (rms 1.3°). A positive R[15] turns anticlockwise seen from above, +X towards +Y, at one degree per degree.
- **Offset:** measured centre minus flange does not turn with the wrist, so the model is a constant WORLD shift b plus a cup offset c that turns with R = 39.125 + R[15]:
  - b = (-11.5, +0.9) ±0.5 mm
  - c = (-2.2, -3.6) ±0.5 mm in Rot(R)·c, |c| 4.2 mm
  - rms 1.14 mm over 7 shots; R = 39.125 - R[15] fits worse (1.97 mm)
- **Cameras:** A and B agree to 0.8-2.7 mm (mean 1.6 mm), angles within 1°.
- **Slip:** none in position. The brick turns about -0.6° on the cup each placement.
- **What b is:** either sheet2robot (touched 00:51) about 11 mm off in X today, or the cup about 11 mm off-axis with the first touch of yellow_1 that far off-centre. These pictures can't tell the two apart. Touching the cup tip on two or three sheet markers at R[15] -60 and +90 would settle it.

Overlays: `overlays/` (green = top-face fit, cyan = silhouette IoU fit). Code: `run.py`, `measure.py`, `fit.py`; numbers in `run_final.txt`.
