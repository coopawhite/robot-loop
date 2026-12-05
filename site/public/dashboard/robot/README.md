# Robot panel assets

`model/` is copied from `vendor/lr_mate_starter/event_2026-12-05/cell/urdf/`:
`lrmate200ic5l_cell.urdf` becomes `cell.urdf`, with the seven visual STL meshes
(`base_link` and `link_1` through `link_6`). Dimensions include inferred/guessed
values annotated in the URDF. Collision meshes are not used by the viewer.

`vendor/` contains Three.js **0.160.1** from
`https://cdn.jsdelivr.net/npm/three@0.160.1/`: `build/three.module.min.js`
(saved as `three.module.js`), `examples/jsm/controls/OrbitControls.js`,
`examples/jsm/loaders/STLLoader.js`, and its MIT `LICENSE`.
The two addons' `from 'three'` imports are changed to `from './three.module.js'`.
Trailing whitespace is stripped from two blank lines in OrbitControls.
All runtime assets are served locally; no CDN or import-map policy is needed.

The viewer reads the URDF origins, axes and visual geometry. Incoming angles
are FANUC pendant degrees, J1–J6; only URDF joint 3 adds J2 before conversion
to radians. Model-derived cup coordinates are transformed into `fanuc_world`.
