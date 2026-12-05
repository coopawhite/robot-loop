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

    from robot_loop.adapters.robot.calibration import load

    sim = body.sim
    paper, surface = material(sim.stage, "Paper", (0.82, 0.82, 0.82))
    texture = UsdShade.Shader.Define(sim.stage, "/World/AlloyMatch/Looks/Paper/Art")
    texture.CreateIdAttr("UsdUVTexture")
    texture.CreateInput("file", Sdf.ValueTypeNames.Asset).Set(
        Sdf.AssetPath(
            str(Path("sim/appearance/target_sheet_A3_420x297mm.png").resolve())
        )
    )
    texture.CreateInput("sourceColorSpace", Sdf.ValueTypeNames.Token).Set("sRGB")
    reader = UsdShade.Shader.Define(sim.stage, "/World/AlloyMatch/Looks/Paper/ST")
    reader.CreateIdAttr("UsdPrimvarReader_float2")
    reader.CreateInput("varname", Sdf.ValueTypeNames.Token).Set("st")
    texture.CreateInput("st", Sdf.ValueTypeNames.Float2).ConnectToSource(
        reader.ConnectableAPI(), "result"
    )
    surface.GetInput("diffuseColor").ConnectToSource(texture.ConnectableAPI(), "rgb")
    cal = load("calibration/robot.json")
    quad(
        sim,
        "SheetArt",
        [
            (*cal.to_world(x, y), cal.plate_z + 0.2)
            for x, y in ((0, 0), (420, 0), (420, 297), (0, 297))
        ],
        paper,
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
    rail.AddTranslateOp().Set(Gf.Vec3d(*sim.stage_point((-170, 680, -301))))
    bind(rail.GetPrim(), railmat)
    body.set_lighting(palette["light"])
