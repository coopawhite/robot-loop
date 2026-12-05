"""Visual-only USD camera matching for the measured FANUC cell."""

from pathlib import Path


def material(stage, name, rgb, roughness=0.7, metallic=0.0):
    from pxr import Sdf, UsdShade

    mat = UsdShade.Material.Define(stage, "/World/AlloyMatch/Looks/" + name)
    shader = UsdShade.Shader.Define(stage, str(mat.GetPath()) + "/Surface")
    shader.CreateIdAttr("UsdPreviewSurface")
    shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(rgb)
    shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(roughness)
    shader.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(metallic)
    mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
    return mat, shader


def bind(prim, mat):
    from pxr import UsdShade

    UsdShade.MaterialBindingAPI.Apply(prim).Bind(
        mat, UsdShade.Tokens.strongerThanDescendants
    )


def quad(sim, name, vertices, mat):
    from pxr import Gf, Sdf, UsdGeom

    mesh = UsdGeom.Mesh.Define(sim.stage, "/World/AlloyMatch/" + name)
    mesh.CreatePointsAttr([Gf.Vec3f(*sim.stage_point(v)) for v in vertices])
    mesh.CreateFaceVertexCountsAttr([4])
    mesh.CreateFaceVertexIndicesAttr([0, 1, 2, 3])
    mesh.CreateSubdivisionSchemeAttr("none")
    mesh.CreateDoubleSidedAttr(True)
    UsdGeom.PrimvarsAPI(mesh).CreatePrimvar(
        "st", Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.vertex
    ).Set([(0, 0), (1, 0), (1, 1), (0, 1)])
    bind(mesh.GetPrim(), mat)
    return mesh


def appearance(body, palette):
    from pxr import Gf, Sdf, UsdGeom, UsdShade

    sim = body.sim
    texture = UsdShade.Shader.Get(sim.stage, "/World/marker_sheet/Looks/paper/picture")
    texture.GetInput("file").Set(
        Sdf.AssetPath(
            str(Path("sim/appearance/target_sheet_A3_420x297mm.png").resolve())
        )
    )
    texture.CreateInput("scale", Sdf.ValueTypeNames.Float4).Set(
        tuple(palette["paper"]) + (1.0,)
    )
    steel, _ = material(sim.stage, "Steel", tuple(palette["steel"]), 0.4, 0.35)
    quad(
        sim,
        "PlateFinish",
        [
            (x, y, -329.7)
            for x, y in ((-450, -120), (100, -120), (100, 690), (-450, 690))
        ],
        steel,
    )
    for name, prim in sim.block_prims.items():
        colour = sim.kinds[name].colour
        mat, _ = material(sim.stage, colour, tuple(palette[colour]), 0.48)
        bind(prim, mat)
    for prim in sim.stage.Traverse():
        if "groundplane" in prim.GetName().lower() and prim.IsA(UsdGeom.Imageable):
            UsdGeom.Imageable(prim).MakeInvisible()
    floor, _ = material(sim.stage, "Floor", (0.065, 0.027, 0.016))
    quad(
        sim,
        "Floor",
        [
            (x, y, -1128)
            for x, y in ((-4000, -4000), (4000, -4000), (4000, 4000), (-4000, 4000))
        ],
        floor,
    )
    railmat, _ = material(sim.stage, "Paint", (0.8, 0.16, 0.008), 0.36)
    rail = UsdGeom.Cylinder.Define(sim.stage, "/World/AlloyMatch/CartRail")
    rail.CreateAxisAttr("X")
    rail.CreateRadiusAttr(0.018)
    rail.CreateHeightAttr(0.78)
    rail.AddTranslateOp().Set(Gf.Vec3d(*sim.stage_point((-170, 698, -301))))
    bind(rail.GetPrim(), railmat)
    body.set_lighting(palette["light"])
    equipment(body)


def equipment(body):
    from pxr import Gf, UsdGeom

    from robot_loop.adapters.isaac import cell

    sim = body.sim
    parent = str(cell.find_prim(sim.stage, "tool0").GetPath()) + "/AlloyMatchTool"
    UsdGeom.Xform.Define(sim.stage, parent)
    metal, _ = material(sim.stage, "ToolAluminium", (0.36, 0.37, 0.38), 0.3, 0.5)
    blue, _ = material(sim.stage, "EjectorBlue", (0.012, 0.06, 0.32))
    black, _ = material(sim.stage, "Rubber", (0.012, 0.013, 0.015))
    red, _ = material(sim.stage, "RedHose", (0.5, 0.008, 0.009))
    yellow, _ = material(sim.stage, "YellowHose", (0.65, 0.35, 0.01))

    def box(path, centre, size, mat, turn=0):
        shape = UsdGeom.Cube.Define(sim.stage, path)
        shape.CreateSizeAttr(1)
        shape.AddTranslateOp().Set(Gf.Vec3d(*centre))
        shape.AddRotateZOp().Set(turn)
        shape.AddScaleOp().Set(Gf.Vec3f(*size))
        bind(shape.GetPrim(), mat)

    def tube(path, a, b, radius, mat):
        a, b = Gf.Vec3d(*a), Gf.Vec3d(*b)
        shape = UsdGeom.Cylinder.Define(sim.stage, path)
        shape.CreateRadiusAttr(radius)
        shape.CreateHeightAttr((b - a).GetLength())
        shape.AddTranslateOp().Set((a + b) * 0.5)
        rotation = Gf.Rotation(Gf.Vec3d(0, 0, 1), (b - a).GetNormalized())
        shape.AddOrientOp().Set(Gf.Quatf(rotation.GetQuat()))
        bind(shape.GetPrim(), mat)

    box(parent + "/Bracket", (0, 0, 0.064), (0.150, 0.026, 0.012), metal, 34)
    box(parent + "/Ejector", (0.093, 0.069, 0.082), (0.064, 0.026, 0.040), blue, 34)
    box(parent + "/ValveHead", (0.083, 0.060, 0.063), (0.052, 0.026, 0.012), metal, 34)
    tube(parent + "/Collar", (0, 0, 0.003), (0, 0, 0.028), 0.040, metal)
    tube(parent + "/Plunger", (0, 0, 0.068), (0, 0, 0.157), 0.024, black)
    tube(parent + "/Shaft", (0, 0, 0.156), (0, 0, 0.215), 0.009, metal)
    for n, mat, offset in (("Vacuum", red, 0), ("Air", yellow, 0.014)):
        tube(
            parent + "/" + n,
            (0.104, 0.07 + offset, 0.08),
            (0.15, 0.09 + offset, -0.04),
            0.004,
            mat,
        )

    grout, _ = material(sim.stage, "Grout", (0.016, 0.014, 0.013))
    quad(
        sim,
        "Grout",
        [
            (x, y, -1125)
            for x, y in ((-4000, -4000), (4000, -4000), (4000, 4000), (-4000, 4000))
        ],
        grout,
    )
    shades = [
        material(sim.stage, f"Tile{i}", c)[0]
        for i, c in enumerate(
            ((0.085, 0.035, 0.021), (0.075, 0.034, 0.020), (0.095, 0.042, 0.025))
        )
    ]
    for i in range(-5, 7):
        for j in range(-4, 8):
            x, y = i * 220, j * 220
            quad(
                sim,
                f"Tile_{i + 5}_{j + 4}",
                [
                    (x + u, y + v, -1124)
                    for u, v in ((2, 2), (218, 2), (218, 218), (2, 218))
                ],
                shades[(2 * i + j) % 3],
            )
    cyan, _ = material(sim.stage, "TankBlue", (0.035, 0.21, 0.28), 0.38)
    tank = UsdGeom.Sphere.Define(sim.stage, "/World/AlloyMatch/Compressor")
    tank.CreateRadiusAttr(1)
    tank.AddTranslateOp().Set(Gf.Vec3d(*sim.stage_point((575, 365, -945))))
    tank.AddScaleOp().Set(Gf.Vec3f(0.15, 0.26, 0.13))
    bind(tank.GetPrim(), cyan)
    box(
        "/World/AlloyMatch/Pump",
        sim.stage_point((575, 330, -750)),
        (0.13, 0.16, 0.11),
        black,
    )
    for i in range(8):
        box(
            f"/World/AlloyMatch/Fin{i}",
            sim.stage_point((575, 278 + i * 14, -715)),
            (0.14, 0.006, 0.06),
            metal,
        )
