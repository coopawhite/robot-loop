#!/usr/bin/env python3
"""Build the LR Mate 200iC/5L hackathon cell as one URDF from cell.yaml.

Usage:  python build_cell.py            (reads cell.yaml, writes urdf/*.urdf)

Edit cell.yaml as real measurements come in, then run this again.
Frames: everything in cell.yaml is given in the FANUC WORLD frame
(origin on the J1 axis at J2 height, X forward at J1=0, Y left, Z up),
in millimetres. The URDF itself is in metres.
"""
import math, os, sys
import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))

# ---- robot: FANUC LR Mate 200iC/5L, values from ROS-Industrial fanuc_lrmate200ic_support ----
J2_HEIGHT = 0.330  # base_link (mounting face) up to FANUC world origin
LINKS = [  # name, mesh folder, colour, est. mass kg
    ("base_link", "lrmate200ic", "gray", 6.5),
    ("link_1", "lrmate200ic", "yellow", 7.0),
    ("link_2", "lrmate200ic5l", "yellow", 6.0),
    ("link_3", "lrmate200ic", "yellow", 4.0),
    ("link_4", "lrmate200ic5l", "yellow", 4.0),
    ("link_5", "lrmate200ic", "yellow", 1.2),
    ("link_6", "lrmate200ic", "black", 0.3),
]
JOINTS = [  # name, parent, child, xyz, axis, lower, upper, velocity, est. effort
    ("joint_1", "base_link", "link_1", (0, 0, 0.330), (0, 0, 1), -2.9671, 2.9671, 4.7124, 120),
    ("joint_2", "link_1", "link_2", (0.075, 0, 0), (0, 1, 0), -1.5708, 2.4435, 4.7124, 120),
    ("joint_3", "link_2", "link_3", (0, 0, 0.400), (0, -1, 0), -2.5831, 4.0143, 4.7124, 60),
    ("joint_4", "link_3", "link_4", (0, 0, 0.075), (-1, 0, 0), -3.3161, 3.3161, 7.8540, 20),
    ("joint_5", "link_4", "link_5", (0.410, 0, 0), (0, -1, 0), -2.0944, 2.0944, 7.8540, 20),
    ("joint_6", "link_5", "link_6", (0.080, 0, 0), (-1, 0, 0), -6.2832, 6.2832, 12.5664, 10),
]
COLOURS = {
    "yellow": "0.96 0.76 0.13 1", "gray": "0.24 0.24 0.24 1", "black": "0.15 0.15 0.15 1",
    "alu": "0.75 0.76 0.78 1", "orange": "0.93 0.42 0.10 1", "white": "0.97 0.97 0.95 1",
    "blue": "0.15 0.35 0.75 1", "dark": "0.10 0.10 0.10 1", "print": "0.20 0.20 0.22 1",
}


def f(x):
    return f"{x:.6g}"


def rpy_from_matrix(R):
    """URDF fixed-axis roll, pitch, yaw from a rotation matrix."""
    pitch = math.atan2(-R[2, 0], math.hypot(R[0, 0], R[1, 0]))
    if abs(math.cos(pitch)) < 1e-9:
        return (0.0, pitch, math.atan2(-R[0, 1], R[1, 1]))
    return (math.atan2(R[2, 1], R[2, 2]), pitch, math.atan2(R[1, 0], R[0, 0]))


def look_at_optical(eye, target):
    """Rotation whose columns are the optical axes: X right, Y down, Z forward."""
    z = np.array(target, float) - np.array(eye, float)
    z /= np.linalg.norm(z)
    up = np.array([0, 0, 1.0])
    x = np.cross(z, up)
    if np.linalg.norm(x) < 1e-6:
        x = np.array([1.0, 0, 0])
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    return np.column_stack([x, y, z])


class Urdf:
    def __init__(self, name):
        self.out = [f'<?xml version="1.0"?>', f'<robot name="{name}">']
        for k, v in COLOURS.items():
            self.out.append(f'  <material name="{k}"><color rgba="{v}"/></material>')

    def frame(self, name):
        self.out.append(f'  <link name="{name}"/>')

    def shape(self, name, geom, colour, mass=None, xyz=(0, 0, 0), rpy=(0, 0, 0), collide=True, box_for_inertia=None):
        o = f'<origin xyz="{f(xyz[0])} {f(xyz[1])} {f(xyz[2])}" rpy="{f(rpy[0])} {f(rpy[1])} {f(rpy[2])}"/>'
        s = [f'  <link name="{name}">', f'    <visual>{o}<geometry>{geom}</geometry><material name="{colour}"/></visual>']
        if collide:
            s.append(f'    <collision>{o}<geometry>{geom}</geometry></collision>')
        if mass:
            bx = box_for_inertia or (0.05, 0.05, 0.05)
            ixx = mass / 12 * (bx[1] ** 2 + bx[2] ** 2)
            iyy = mass / 12 * (bx[0] ** 2 + bx[2] ** 2)
            izz = mass / 12 * (bx[0] ** 2 + bx[1] ** 2)
            s.append(f'    <inertial>{o}<mass value="{f(mass)}"/>'
                     f'<inertia ixx="{f(ixx)}" ixy="0" ixz="0" iyy="{f(iyy)}" iyz="0" izz="{f(izz)}"/></inertial>')
        s.append('  </link>')
        self.out += s

    def box(self, name, size, colour, **kw):
        self.shape(name, f'<box size="{f(size[0])} {f(size[1])} {f(size[2])}"/>', colour, box_for_inertia=size, **kw)

    def cyl(self, name, radius, length, colour, **kw):
        self.shape(name, f'<cylinder radius="{f(radius)}" length="{f(length)}"/>', colour,
                   box_for_inertia=(2 * radius, 2 * radius, length), **kw)

    def fixed(self, parent, child, xyz=(0, 0, 0), rpy=(0, 0, 0)):
        self.out.append(f'  <joint name="{parent}-{child}" type="fixed"><origin xyz="{f(xyz[0])} {f(xyz[1])} {f(xyz[2])}" '
                        f'rpy="{f(rpy[0])} {f(rpy[1])} {f(rpy[2])}"/><parent link="{parent}"/><child link="{child}"/></joint>')

    def text(self):
        return "\n".join(self.out + ["</robot>", ""])


SMOOTH = True   # set from cell.yaml: robot_visuals


def VISUAL(name, folder):
    """Display shape for a robot link: smooth OBJ (default) or the plain ROS-Industrial STL."""
    return f"hd/visual/{name}.obj" if SMOOTH else f"{folder}/visual/{name}.stl"


def mesh_props(name, folder, mass):
    """Centre of mass and inertia of a link, from its collision shape at uniform density.

    Uses the closed mesh when it has a sensible volume, otherwise its convex hull.
    Scaled so the link has the given mass. Returns (com xyz, 3x3 inertia about the com)."""
    import trimesh
    m = trimesh.load(os.path.join(HERE, "meshes", folder, "collision", name + ".stl"))
    m.merge_vertices()
    if not (m.is_watertight and m.volume > 1e-6):
        m = m.convex_hull
    m.density = mass / m.volume
    return m.center_mass, m.moment_inertia


def add_robot(u):
    for name, folder, colour, mass in LINKS:
        c, I = mesh_props(name, folder, mass)
        u.out += [
            f'  <link name="{name}">',
            f'    <visual><geometry><mesh filename="../meshes/{VISUAL(name, folder)}"/></geometry><material name="{colour}"/></visual>',
            f'    <collision><geometry><mesh filename="../meshes/{folder}/collision/{name}.stl"/></geometry></collision>',
            f'    <inertial><origin xyz="{f(c[0])} {f(c[1])} {f(c[2])}"/><mass value="{f(mass)}"/>'
            f'<inertia ixx="{f(I[0,0])}" ixy="{f(I[0,1])}" ixz="{f(I[0,2])}" iyy="{f(I[1,1])}" iyz="{f(I[1,2])}" izz="{f(I[2,2])}"/></inertial>',
            '  </link>',
        ]
    for name, parent, child, xyz, axis, lo, hi, vel, eff in JOINTS:
        u.out += [
            f'  <joint name="{name}" type="revolute"><origin xyz="{xyz[0]} {xyz[1]} {xyz[2]}"/>'
            f'<parent link="{parent}"/><child link="{child}"/><axis xyz="{axis[0]} {axis[1]} {axis[2]}"/>'
            f'<limit effort="{eff}" lower="{lo}" upper="{hi}" velocity="{vel}"/><dynamics damping="1.0" friction="0.5"/></joint>'
        ]
    u.frame("fanuc_world")   # FANUC WORLD frame: on the J1 axis at J2 height
    u.fixed("base_link", "fanuc_world", (0, 0, J2_HEIGHT))
    u.frame("flange")
    u.fixed("link_6", "flange")
    u.frame("tool0")         # Z points out of the flange face
    u.fixed("flange", "tool0", rpy=(math.pi, -math.pi / 2, 0))


def build(cfg, with_cell=True):
    mm = 0.001
    u = Urdf("lrmate200ic5l_cell" if with_cell else "lrmate200ic5l")
    if not with_cell:
        add_robot(u)
        return u.text()

    p, cart, sh = cfg["plate"], cfg["cart"], cfg["sheet"]
    # World frame XY extents of the plate
    x0, x1 = -p["behind_axis_mm"] * mm, p["front_of_axis_mm"] * mm
    y0, y1 = -p["right_of_axis_mm"] * mm, p["left_of_axis_mm"] * mm
    t = p["thickness_mm"] * mm
    plate_top = cart["plate_top_above_floor_mm"] * mm   # above the floor

    # root: on the floor directly under the J1 axis
    u.frame("cell_floor")
    body_h = plate_top - t - cart["castor_height_mm"] * mm
    u.box("cart_body", (x1 - x0 - 0.02, y1 - y0 - 0.02, body_h), "orange", mass=60)
    u.fixed("cell_floor", "cart_body", ((x0 + x1) / 2, (y0 + y1) / 2, cart["castor_height_mm"] * mm + body_h / 2))
    u.box("plate", (x1 - x0, y1 - y0, t), "alu", mass=12)
    u.fixed("cell_floor", "plate", ((x0 + x1) / 2, (y0 + y1) / 2, plate_top - t / 2))
    if cfg["extension_board"]["fitted"]:
        e = cfg["extension_board"]
        ex0, ex1 = -e["behind_axis_mm"] * mm, e["front_of_axis_mm"] * mm
        ey0, ey1 = -e["right_of_axis_mm"] * mm, e["left_of_axis_mm"] * mm
        et = e["thickness_mm"] * mm
        u.box("extension_board", (ex1 - ex0, ey1 - ey0, et), "dark")
        u.fixed("cell_floor", "extension_board", ((ex0 + ex1) / 2, (ey0 + ey1) / 2, plate_top + et / 2))

    add_robot(u)
    u.fixed("cell_floor", "base_link", (0, 0, plate_top))

    # everything below is placed in the FANUC world frame
    table_z = -J2_HEIGHT  # plate top, in world Z
    sc = sh["centre_xy_mm"]
    sx, sy = sh["size_along_x_mm"] * mm, sh["size_along_y_mm"] * mm
    u.box("target_sheet", (sx, sy, 0.0005), "white", collide=False)
    u.fixed("fanuc_world", "target_sheet", (sc[0] * mm, sc[1] * mm, table_z + 0.0003),
            rpy=(0, 0, math.radians(sh["yaw_deg"])))

    for cam in cfg["cameras"]:
        eye = np.array([cam["xy_mm"][0] * mm, cam["xy_mm"][1] * mm, table_z + cam["height_above_plate_mm"] * mm])
        tgt = np.array([cam["aim_xy_mm"][0] * mm, cam["aim_xy_mm"][1] * mm, table_z])
        n = cam["name"]
        if cam.get("mast", True):
            h = cam["height_above_plate_mm"] * mm
            u.box(n + "_mast", (0.02, 0.02, h), "alu")
            u.fixed("fanuc_world", n + "_mast", (eye[0], eye[1], table_z + h / 2))
        R = look_at_optical(eye, tgt)
        u.box(n + "_body", (0.094, 0.030, 0.029), "dark", collide=False)   # C920 body, long side along optical X
        u.fixed("fanuc_world", n + "_body", tuple(eye), rpy_from_matrix(R))
        u.frame(n + "_optical")   # X right, Y down, Z forward (OpenCV / ROS optical convention)
        u.fixed(n + "_body", n + "_optical")
        cam["_pitch_below_horizontal_deg"] = round(math.degrees(math.asin(-R[2, 2])), 1)

    g = cfg["gripper"]
    if g["fitted"]:
        br = g["bracket"]
        u.box("grip_bracket", (br["size_mm"][0] * mm, br["size_mm"][1] * mm, br["size_mm"][2] * mm), "print", mass=br["mass_kg"])
        br_z = br.get("distance_from_flange_mm", 0) * mm   # flange face to the near face of the bracket
        u.fixed("tool0", "grip_bracket", (br["centre_offset_mm"][0] * mm, br["centre_offset_mm"][1] * mm, br_z + br["size_mm"][2] * mm / 2))
        ej = g["ejector"]
        u.box("ejector", tuple(v * mm for v in ej["size_mm"]), "blue", mass=ej["mass_kg"])
        u.fixed("grip_bracket", "ejector", tuple(v * mm for v in ej["offset_from_bracket_centre_mm"]))
        c = g["cup"]
        cx, cy = c["offset_from_flange_axis_mm"][0] * mm, c["offset_from_flange_axis_mm"][1] * mm
        tip = c["lip_distance_from_flange_mm"] * mm
        cup_h = c["bellows_height_mm"] * mm
        stem0 = br_z + br["size_mm"][2] * mm   # stem starts at the far face of the bracket
        stem = tip - cup_h - stem0
        u.cyl("cup_stem", c["stem_diameter_mm"] * mm / 2, stem, "alu", mass=0.05)
        u.fixed("tool0", "cup_stem", (cx, cy, stem0 + stem / 2))
        u.cyl("suction_cup", c["lip_diameter_mm"] * mm / 2, cup_h, "dark", mass=0.02)
        u.fixed("tool0", "suction_cup", (cx, cy, tip - cup_h / 2))
        u.frame("cup_tip")    # the picking point (TCP): centre of the cup lip, Z pointing out
        u.fixed("tool0", "cup_tip", (cx, cy, tip))
        m = g["marker_plate"]
        if m["fitted"]:
            u.cyl("marker_plate", m["diameter_mm"] * mm / 2, m["thickness_mm"] * mm, "white", mass=0.02, collide=False)
            u.fixed("tool0", "marker_plate", (m["offset_from_flange_axis_mm"][0] * mm, m["offset_from_flange_axis_mm"][1] * mm,
                                              m["face_distance_from_flange_mm"] * mm))
        w = g["wrist_camera"]
        if w["fitted"]:
            u.box("wrist_cam_body", (0.094, 0.030, 0.029), "dark", collide=False)
            u.fixed("tool0", "wrist_cam_body", tuple(v * mm for v in w["offset_from_flange_mm"]))
            u.frame("wrist_cam_optical")
            u.fixed("wrist_cam_body", "wrist_cam_optical")
    return u.text()


def main():
    global SMOOTH
    cfg = yaml.safe_load(open(os.path.join(HERE, "cell.yaml")))
    SMOOTH = cfg.get("robot_visuals", "smooth") == "smooth"
    os.makedirs(os.path.join(HERE, "urdf"), exist_ok=True)
    for fn, cell in (("lrmate200ic5l_cell.urdf", True), ("lrmate200ic5l.urdf", False)):
        open(os.path.join(HERE, "urdf", fn), "w").write(build(cfg, cell))
        print("wrote urdf/" + fn)
    for cam in cfg["cameras"]:
        print(f"  {cam['name']}: pointing {cam['_pitch_below_horizontal_deg']} deg below horizontal")


if __name__ == "__main__":
    sys.exit(main())
