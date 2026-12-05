"""The measured LR Mate cell on the Isaac Sim stage: URDF import, frames, and the CAD blocks."""

from pathlib import Path

URDF = "vendor/lr_mate_starter/event_2026-12-05/cell/urdf/lrmate200ic5l_cell.urdf"
CELL = "/World/cell"
SURFACES = ("plate", "sheet")  # the only cell links blocks collide with
CONTACT_OFFSET_M = 0.0002  # the parts' stud fit has 0.3 mm of clearance


def import_cell(stage, prim_path=CELL):
    """Imports the cell URDF with a fixed base and position drives, and adds it to the stage."""
    from isaacsim.asset.importer.urdf import URDFImporter, URDFImporterConfig
    from isaacsim.core.utils.stage import add_reference_to_stage

    out = Path("outputs/lrmate_usd").resolve()
    out.mkdir(parents=True, exist_ok=True)
    config = URDFImporterConfig(
        urdf_path=str(Path(URDF).resolve()),
        usd_path=str(out),
        merge_fixed_joints=False,
        fix_base=True,
        joint_drive_type="force",
        joint_target_type="position",
        override_joint_stiffness=100000.0,
        override_joint_damping=2000.0,
        robot_type="Manipulator",
    )
    usd = URDFImporter(config).import_urdf()
    root_at_fixed_joint(str(usd))
    add_reference_to_stage(usd_path=str(usd), prim_path=prim_path)
    return stage.GetPrimAtPath(prim_path)


def root_at_fixed_joint(usd_path):
    """Puts the articulation root on the importer's root_joint, which fixes base_link to the world, in the asset's own layers."""
    from pxr import Usd, UsdPhysics

    asset = Usd.Stage.Open(usd_path)
    for prim in asset.Traverse():
        for spec in prim.GetPrimStack():
            schemas = spec.GetInfo("apiSchemas")
            for field in ("explicitItems", "prependedItems", "appendedItems"):
                items = list(getattr(schemas, field))
                # The importer prepends NewtonArticulationRootAPI, which brings PhysicsArticulationRootAPI with it.
                if any("ArticulationRootAPI" in i for i in items):
                    setattr(
                        schemas,
                        field,
                        [i for i in items if "ArticulationRootAPI" not in i],
                    )
                    spec.SetInfo("apiSchemas", schemas)
                    spec.layer.Save()
    # PhysX makes the base fixed only when the root is on the fixed joint; on base_link the base floats.
    joint = next(p for p in asset.Traverse() if p.GetName() == "root_joint")
    UsdPhysics.ArticulationRootAPI.Apply(joint)
    asset.Save()


def find_prim(stage, name, under=CELL):
    from pxr import Usd

    for prim in Usd.PrimRange(stage.GetPrimAtPath(under)):
        if prim.GetName() == name:
            return prim
    return None


def world_matrix(prim):
    from pxr import UsdGeom

    return UsdGeom.XformCache().GetLocalToWorldTransform(prim)


def position_in(prim, frame):
    """Position of prim in frame's coordinates, in metres."""
    relative = world_matrix(prim) * world_matrix(frame).GetInverse()
    return list(relative.ExtractTranslation())


def disable_collisions(stage, under=CELL):
    """Turns off every collider in the cell but the plate and sheet, so the arm and cup pass through blocks."""
    from pxr import Usd, UsdPhysics

    keep = [find_prim(stage, name).GetPath() for name in SURFACES]
    for prim in Usd.PrimRange(stage.GetPrimAtPath(under)):
        if prim.HasAPI(UsdPhysics.CollisionAPI) and not any(
            prim.GetPath().HasPrefix(k) for k in keep
        ):
            UsdPhysics.CollisionAPI(prim).CreateCollisionEnabledAttr(False)


def add_block(stage, path, mesh, at):
    """A CAD part's .usda, its bottom face centred at stage position at, with tight contact offsets."""
    from pxr import Gf, PhysxSchema, Usd, UsdGeom, UsdPhysics

    prim = stage.DefinePrim(path)
    prim.GetReferences().AddReference(str(Path(mesh).resolve()))
    xf = UsdGeom.Xformable(prim)
    xf.AddTranslateOp().Set(Gf.Vec3d(*at))
    xf.AddOrientOp().Set(Gf.Quatf(1, 0, 0, 0))
    for p in Usd.PrimRange(prim):
        if p.HasAPI(UsdPhysics.CollisionAPI):
            c = PhysxSchema.PhysxCollisionAPI.Apply(p)
            c.CreateContactOffsetAttr(CONTACT_OFFSET_M)
            c.CreateRestOffsetAttr(0.0)
    return prim


def set_brick_physics(prim, mass_kg, static_friction, dynamic_friction):
    """Overrides a CAD part's mass through its MassAPI and its PLA_physics material's friction, on the stage that references it."""
    from pxr import UsdPhysics

    UsdPhysics.MassAPI(prim).GetMassAttr().Set(float(mass_kg))
    material = UsdPhysics.MaterialAPI(prim.GetChild("Looks").GetChild("PLA_physics"))
    material.GetStaticFrictionAttr().Set(float(static_friction))
    material.GetDynamicFrictionAttr().Set(float(dynamic_friction))


def tune_physics(device="", fabric=False, threads=-1) -> dict:
    """Sets the physics device (cpu or cuda), Fabric and PhysX's CPU threads before the cell is built, and returns what is in effect.

    "", False and -1 keep Isaac's own. With Fabric on, world_matrix and position_in see the stage as built, not as simulated.
    """
    import antioch
    import carb
    from isaacsim.core.simulation_manager import SimulationManager

    antioch.world()
    settings = carb.settings.get_settings()
    if threads >= 0:
        settings.set_int("/persistent/physics/numThreads", threads)
    if device:
        SimulationManager.set_device(device)
    if fabric:
        SimulationManager.enable_fabric(True)
    return {
        "device": str(SimulationManager.get_device()),
        "fabric": SimulationManager.is_fabric_enabled(),
        "threads": settings.get("/persistent/physics/numThreads"),
    }


def add_marker_sheet(stage, corners, picture, path="/World/marker_sheet"):
    """The A3 marker sheet's picture on a flat quad; corners are the sheet's (0, 0), (420, 0), (420, 297) and (0, 297) on the stage."""
    from pxr import Gf, Sdf, UsdGeom, UsdShade

    mesh = UsdGeom.Mesh.Define(stage, path)
    mesh.CreatePointsAttr([Gf.Vec3f(*map(float, c)) for c in corners])
    mesh.CreateFaceVertexCountsAttr([4])
    mesh.CreateFaceVertexIndicesAttr([0, 1, 2, 3])
    mesh.CreateDoubleSidedAttr(True)
    st = UsdGeom.PrimvarsAPI(mesh).CreatePrimvar("st", Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.vertex)
    st.Set([Gf.Vec2f(0, 0), Gf.Vec2f(1, 0), Gf.Vec2f(1, 1), Gf.Vec2f(0, 1)])

    material = UsdShade.Material.Define(stage, f"{path}/Looks/paper")
    surface = UsdShade.Shader.Define(stage, f"{path}/Looks/paper/surface")
    surface.CreateIdAttr("UsdPreviewSurface")
    surface.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(1.0)
    surface.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(0.0)
    reader = UsdShade.Shader.Define(stage, f"{path}/Looks/paper/st")
    reader.CreateIdAttr("UsdPrimvarReader_float2")
    reader.CreateInput("varname", Sdf.ValueTypeNames.Token).Set("st")
    texture = UsdShade.Shader.Define(stage, f"{path}/Looks/paper/picture")
    texture.CreateIdAttr("UsdUVTexture")
    texture.CreateInput("file", Sdf.ValueTypeNames.Asset).Set(str(Path(picture).resolve()))
    texture.CreateInput("sourceColorSpace", Sdf.ValueTypeNames.Token).Set("sRGB")
    texture.CreateInput("st", Sdf.ValueTypeNames.Float2).ConnectToSource(reader.ConnectableAPI(), "result")
    rgb = texture.CreateOutput("rgb", Sdf.ValueTypeNames.Float3)
    surface.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).ConnectToSource(rgb)
    material.CreateSurfaceOutput().ConnectToSource(surface.ConnectableAPI(), "surface")
    UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(material)
    return mesh.GetPrim()
