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

## Second measured pass

Main had acquired a generated ArUco surface and revised brick colours between runs. The second run therefore includes a fresh same-revision baseline. It detected seven of eight reference tags in A and nine of ten in B. The adjusted scene reused that surface and bound the vendor print to it. It recovered all eight and ten. Paired corner RMS was 2.70 / 2.34 px and sheet outline RMS was 4.15 / 3.15 px. The independent fixed-sheet camera B RMS was 2.93 px. The physical camera projection itself has a 2.23 / 2.40 px corner residual.

| Second run, A / B | Steel RGB error | Yellow | Khaki | Paper |
|---|---:|---:|---:|---:|
| Same-revision Isaac baseline | 86.3 / 93.0 | 11.5 / 8.7 | 10.5 / 20.7 | 6.3 / 5.3 |
| Second material fit | 17.0 / 2.3 | 5.3 / 6.0 | 2.8 / 5.7 | 3.3 / 8.0 |

Camera A steel is now too dark. Camera B paper is still warmer than the recorded paper. The wrist assembly orientation, unmodelled cables, fasteners and steel reflections are visibly different. The flat-light material fit, manually inferred tool accessories and floor geometry are approximations. The comparison fits one recorded layout, with one independent test of fixed-sheet geometry. It establishes neither general photometric fidelity nor improved physics.

### Fresh sorting on held-out layout 1000

Each policy got four moves, identical injected (+8,+6) mm observation bias and 2 mm per-axis Gaussian noise, and no interventions. RGB images are saved from Isaac sensors. Independent task judgments use final observed and true brick poses. Final whole-brick containment gives v0 one of four and the experimental correction three of four. Both released the cup. Both returned `outside_zone` on both verdicts and earned zero completed cycles. Step outcomes were three `not_lifted` and one `placed` for v0, and one `not_lifted`, two `dropped` and one `placed` for the correction. The same full-cycle result was seen in the [archived earlier revision](../colour-sort/rgb/10077a0c94924d8f9bab904a64adbdec/). Repeating one layout gives no estimate of a population policy benefit.

[Second Antioch run](https://console.antioch.com/scenarios/b957a1aee0e24090ba1c4b2015118210?org_id=org_HnzN6KJUhcYpReO2) · [12 original RGBs and hashes](b957a1aee0e24090ba1c4b2015118210/) · [measurements](b957a1aee0e24090ba1c4b2015118210/metrics.json)
