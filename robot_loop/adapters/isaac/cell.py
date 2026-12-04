"""The LR Mate cell on the Isaac Sim stage: URDF import, frames, a table to stand blocks on, and box blocks."""

from pathlib import Path

URDF = "cell_model/urdf/lrmate200ic5l_cell.urdf"
CELL = "/World/cell"
BASE = "Geometry/cell_floor/base_link"
PLATE_TOP_M = 0.8  # stage Z of the plate's top: base_link is 0.8 m up and the plate top is 0.33 m below fanuc_world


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
    root_at_base(str(usd))
    add_reference_to_stage(usd_path=str(usd), prim_path=prim_path)
    return stage.GetPrimAtPath(prim_path)


def root_at_base(usd_path):
    """Moves the articulation root from cell_floor, which has no rigid body, to base_link, in the asset's own layers."""
    from pxr import Usd, UsdPhysics

    asset = Usd.Stage.Open(usd_path)
    floor = next(p for p in asset.Traverse() if p.GetName() == "cell_floor")
    for spec in floor.GetPrimStack():
        schemas = spec.GetInfo("apiSchemas")
        for field in ("explicitItems", "prependedItems", "appendedItems"):
            items = list(getattr(schemas, field))
            # The importer prepends NewtonArticulationRootAPI, which brings PhysicsArticulationRootAPI with it.
            if any("ArticulationRootAPI" in i for i in items):
                setattr(
                    schemas, field, [i for i in items if "ArticulationRootAPI" not in i]
                )
        spec.SetInfo("apiSchemas", schemas)
        spec.layer.Save()
    UsdPhysics.ArticulationRootAPI.Apply(floor.GetChild("base_link"))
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
    """Turns off every collider in the cell, so the arm and cup pass through blocks and only the table holds them up."""
    from pxr import Usd, UsdPhysics

    for prim in Usd.PrimRange(stage.GetPrimAtPath(under)):
        if prim.HasAPI(UsdPhysics.CollisionAPI):
            UsdPhysics.CollisionAPI(prim).CreateCollisionEnabledAttr(False)


def add_table(stage, path="/World/table"):
    """A static box whose top is the plate's top, for blocks to rest on."""
    from pxr import Gf, UsdGeom, UsdPhysics

    box = UsdGeom.Cube.Define(stage, path)
    box.CreateSizeAttr(1.0)
    box.AddTranslateOp().Set(Gf.Vec3d(-0.175, 0.285, PLATE_TOP_M - 0.005))
    box.AddScaleOp().Set(Gf.Vec3f(0.55, 0.81, 0.01))
    box.CreateVisibilityAttr("invisible")
    UsdPhysics.CollisionAPI.Apply(box.GetPrim())
    return box


def add_block(stage, path, size_m, rgb, at):
    """A dynamic box block of size_m (x, y, z) in metres and colour rgb, standing at stage position at."""
    from pxr import Gf, Sdf, UsdGeom, UsdPhysics, UsdShade

    box = UsdGeom.Cube.Define(stage, path)
    box.CreateSizeAttr(1.0)
    box.AddTranslateOp().Set(Gf.Vec3d(*at))
    box.AddOrientOp().Set(Gf.Quatf(1, 0, 0, 0))
    box.AddScaleOp().Set(Gf.Vec3f(*size_m))
    prim = box.GetPrim()
    UsdPhysics.RigidBodyAPI.Apply(prim)
    UsdPhysics.CollisionAPI.Apply(prim)
    UsdPhysics.MassAPI.Apply(prim).CreateMassAttr(0.05)
    material = UsdShade.Material.Define(stage, f"{path}_look")
    shader = UsdShade.Shader.Define(stage, f"{path}_look/shader")
    shader.CreateIdAttr("UsdPreviewSurface")
    shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*rgb))
    shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.6)
    material.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
    UsdShade.MaterialBindingAPI.Apply(prim).Bind(material)
    return prim
