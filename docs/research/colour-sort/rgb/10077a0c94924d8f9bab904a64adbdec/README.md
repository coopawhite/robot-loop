# Held-out sorting in the Antioch FANUC cell

On layout 1000, the fresh Isaac baseline finished with one of four bricks in its assigned zone. The experimental fixed-bias correction finished with three of four. Both runs released the cup and failed full-cycle sorting by both the independent final world and observed-scene checks. This is one held-out layout.

Each image is an original 1920 × 1080 JPEG from the calibrated Isaac cam_a or cam_b RGB sensor. The arm was parked for capture. Goal zones are defined in FANUC WORLD coordinates and are unmarked on the plate. Both detectors in the fresh trials use simulated pose observations with injected (+8,+6) mm bias and 2 mm per-axis noise. These RGBs document the scene visually. The independent task scorer uses observed and actual poses.

## Fresh Isaac experimental correction

| Camera | Before | Final |
|---|---|---|
| cam_a | ![cam_a before](fresh-experimental-before-cam_a.jpg) | ![cam_a final](fresh-experimental-final-cam_a.jpg) |
| cam_b | ![cam_b before](fresh-experimental-before-cam_b.jpg) | ![cam_b final](fresh-experimental-final-cam_b.jpg) |

## Fresh Isaac baseline

| Camera | Before | Final |
|---|---|---|
| cam_a | ![cam_a before](fresh-v0-before-cam_a.jpg) | ![cam_a final](fresh-v0-final-cam_a.jpg) |
| cam_b | ![cam_b before](fresh-v0-before-cam_b.jpg) | ![cam_b final](fresh-v0-final-cam_b.jpg) |

## Recorded fake-world poses rendered in Isaac

The final two yellow and two khaki footprints are in their requested zones. This is a rendering of the recorded successful fake-world outcome.

| Camera | Before | Final |
|---|---|---|
| cam_a | ![cam_a before](replay-before-cam_a.jpg) | ![cam_a final](replay-final-cam_a.jpg) |
| cam_b | ![cam_b before](replay-before-cam_b.jpg) | ![cam_b final](replay-final-cam_b.jpg) |

[Antioch run](https://console.antioch.com/scenarios/10077a0c94924d8f9bab904a64adbdec?org_id=org_HnzN6KJUhcYpReO2) · [Run metadata, step telemetry, final poses and JPEG SHA-256 values](run.json)
