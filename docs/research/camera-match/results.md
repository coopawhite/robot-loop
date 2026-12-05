# Comparing the two Isaac camera views with Alloy

Both rows use the recorded calibration and the same four inferred loose-brick poses. All camera errors below use 640 × 360 reference pixels. RGB error is the mean absolute difference across the three median channel values within each protocol region.

| First run | Common tags A / B | Corner RMS A / B | Sheet outline RMS A / B | Independent fixed-sheet B |
|---|---:|---:|---:|---:|
| Original imported scene | 0 / 0 | Unavailable | Unavailable | Unavailable |
| Vendor A3 print, dark plate, brick materials and cart rail | 8 / 10 | 2.54 / 2.25 px | 3.60 / 3.00 px | 2.77 px |

| First run, A / B | Steel | Yellow | Khaki | Paper |
|---|---:|---:|---:|---:|
| Original | 83.0 / 90.0 | 39.8 / 29.5 | 81.0 / 91.5 | 5.0 / 4.5 |
| Adjusted | 26.3 / 44.7 | 15.8 / 26.8 | 13.0 / 3.3 | 3.0 / 8.0 |

The initial geometry restored all eight and ten visible sheet IDs. Average steel and brick colours moved closer to the physical reference in each camera. Camera B paper error increased. Visual inspection showed the exposed dark cup shaft and empty floor against the real wrist assembly, tiled floor, cables and compressor. The second pass therefore retains the camera poses, adjusts material colour, and adds an approximate visual tool assembly, floor tiles and compressor. The vendor file supplies the A3 artwork. The photos constrain visible features but do not supply measured 3D meshes of the ancillary equipment.

[First Antioch run](https://console.antioch.com/scenarios/0784ce7c115a467896c7ce48e62220df?org_id=org_HnzN6KJUhcYpReO2) · [original JPEGs and hashes](0784ce7c115a467896c7ce48e62220df/) · [measurements](0784ce7c115a467896c7ce48e62220df/metrics.json)
