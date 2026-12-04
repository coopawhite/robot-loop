#!/usr/bin/env python3
"""Make smooth-shaded display shapes for the robot (meshes/hd/visual/*.obj).

- link_2 (upper arm) is rebuilt from the finer standard LR Mate 200iC upper arm, with the
  5L's extra 100 mm inserted just above the J2 axis (see hd_fit.json for the fitted numbers).
  It lies within 1.8 mm of ROS-Industrial's own 5L upper arm everywhere (0.17 mm on average).
- Every other link keeps ROS-Industrial's shape.
- All are saved with surface normals so curved surfaces render smooth instead of faceted.
Collision shapes are untouched."""
import os, numpy as np, trimesh
HERE = os.path.dirname(os.path.abspath(__file__))
SRC = {"base_link": "lrmate200ic", "link_1": "lrmate200ic", "link_2": "hd", "link_3": "lrmate200ic",
       "link_4": "lrmate200ic5l", "link_5": "lrmate200ic", "link_6": "lrmate200ic"}
os.makedirs(os.path.join(HERE, "meshes", "hd", "visual"), exist_ok=True)
for link, folder in SRC.items():
    src = os.path.join(HERE, "meshes", folder, "visual", link + ".stl")
    m = trimesh.load(src); m.merge_vertices()
    s = trimesh.graph.smooth_shade(m, angle=np.radians(32))
    s.visual = trimesh.visual.ColorVisuals(s)          # no texture, colour comes from the URDF material
    _ = s.vertex_normals
    out = os.path.join(HERE, "meshes", "hd", "visual", link + ".obj")
    s.export(out, include_normals=True, include_color=False, include_texture=False, write_texture=False)
    print(f"{link}: {len(m.faces)} triangles -> {os.path.relpath(out, HERE)}")
