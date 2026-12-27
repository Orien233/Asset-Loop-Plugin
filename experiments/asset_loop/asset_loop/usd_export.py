"""Export the current MuJoCo vessel to a basic OpenUSD physics asset."""
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import trimesh
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade


def export(scene, model, parts, finishes, *, body_name=None, output=None):
    """Export one generated vessel. Specify body_name in multi-vessel scenes."""
    scene = Path(scene)
    tree = ET.parse(scene)
    compiler = tree.find("compiler")
    meshdir = scene.parent
    if compiler is not None:
        meshdir /= compiler.get("meshdir", compiler.get("assetdir", ""))
    files = {m.get("name", Path(m.get("file")).stem): meshdir / m.get("file")
             for m in tree.findall("asset/mesh[@file]")}
    candidates = {}
    for node in tree.findall(".//worldbody//body[@name]"):
        if body_name is not None and node.get("name") != body_name:
            continue
        bid = model.body(node.get("name")).id
        colliders = []
        for geom in node.findall("geom[@mesh]"):
            gid = model.geom(geom.get("name")).id if geom.get("name") else None
            group = model.geom_group[gid] if gid is not None else int(geom.get("group", 0))
            if group == 3 or geom.get("class", "").endswith("collision"):
                colliders.append(files[geom.get("mesh")])
        if colliders:
            candidates[bid] = colliders
    if len(candidates) != 1:
        raise ValueError("Expected one vessel with collision meshes. Specify body_name for multiple instances")
    body, colliders = next(iter(candidates.items()))
    target = Path(output) if output is not None else scene.with_name("asset.usdc")
    meshes = ((path.stem, trimesh.load(str(path), force="mesh", process=False))
              for path in colliders)
    return write_asset(target, parts, finishes, meshes, model.body_mass[body],
                       model.body_ipos[body], model.body_inertia[body], model.body_iquat[body])


def write_asset(target, parts, finishes, colliders, mass_kg, center, inertia, q):
    """Write local geometry and principal inertia with a scalar-first quaternion."""
    stage = Usd.Stage.CreateNew(str(target))
    UsdGeom.SetStageMetersPerUnit(stage, 1.)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdPhysics.SetStageKilogramsPerUnit(stage, 1.)
    root = UsdGeom.Xform.Define(stage, "/Asset").GetPrim()
    stage.SetDefaultPrim(root)
    UsdPhysics.RigidBodyAPI.Apply(root)
    mass = UsdPhysics.MassAPI.Apply(root)
    mass.CreateMassAttr(float(mass_kg))
    mass.CreateCenterOfMassAttr(Gf.Vec3f(*map(float, center)))
    mass.CreateDiagonalInertiaAttr(Gf.Vec3f(*map(float, inertia)))
    mass.CreatePrincipalAxesAttr(Gf.Quatf(float(q[0]), Gf.Vec3f(*map(float, q[1:]))))

    def mesh_at(path, mesh):
        prim = UsdGeom.Mesh.Define(stage, path)
        prim.CreatePointsAttr([Gf.Vec3f(*map(float, v)) for v in mesh.vertices])
        prim.CreateFaceVertexCountsAttr([3] * len(mesh.faces))
        prim.CreateFaceVertexIndicesAttr(mesh.faces.astype(int).ravel().tolist())
        prim.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
        return prim

    materials = []
    for part, finish in zip(("body", "handle"), finishes):
        path = f"/Asset/Looks/{part}"
        mat = UsdShade.Material.Define(stage, path)
        shader = UsdShade.Shader.Define(stage, path + "/Surface")
        shader.CreateIdAttr("UsdPreviewSurface")
        shader.CreateInput("useSpecularWorkflow", Sdf.ValueTypeNames.Int).Set(0)
        rgba = finish["rgba"]
        shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*rgba[:3]))
        shader.CreateInput("opacity", Sdf.ValueTypeNames.Float).Set(float(rgba[3]))
        shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(
            float(finish["roughness"]))
        shader.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(float(finish["metallic"]))
        mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
        materials.append(mat)
        physical = UsdPhysics.MaterialAPI.Apply(mat.GetPrim())
        physical.CreateDensityAttr(float(finish["density_kg_m3"]))
        physical.CreateStaticFrictionAttr(float(finish["friction"][0]))
        physical.CreateDynamicFrictionAttr(float(finish["friction"][0]))
    for part, mesh, mat in zip(("body", "handle"), parts, materials):
        visual = mesh_at(f"/Asset/Visual/{part}", mesh)
        UsdShade.MaterialBindingAPI.Apply(visual.GetPrim()).Bind(mat)

    count = 0
    for label, mesh in colliders:
        collision = mesh_at(f"/Asset/Collision/hull_{count:03d}", mesh)
        collision.CreatePurposeAttr(UsdGeom.Tokens.guide)
        UsdPhysics.CollisionAPI.Apply(collision.GetPrim())
        UsdPhysics.MeshCollisionAPI.Apply(collision.GetPrim()).CreateApproximationAttr(
            UsdPhysics.Tokens.convexHull)
        mat = materials[0 if "handle" not in label else 1]
        UsdShade.MaterialBindingAPI.Apply(collision.GetPrim()).Bind(mat, materialPurpose="physics")
        count += 1
    stage.GetRootLayer().Save()
    return target, count


def validate(path):
    """Check authored schemas and basic values, without claiming certification."""
    stage = Usd.Stage.Open(str(path))
    root = stage.GetDefaultPrim()
    rigid = bool(root and root.HasAPI(UsdPhysics.RigidBodyAPI))
    mass = UsdPhysics.MassAPI(root) if root and root.HasAPI(UsdPhysics.MassAPI) else None
    m = mass.GetMassAttr().Get() if mass else None
    inertia = mass.GetDiagonalInertiaAttr().Get() if mass else None
    axes = mass.GetPrincipalAxesAttr().Get() if mass else None
    valid_mass = bool(m is not None and np.isfinite(m) and m > 0 and inertia is not None
                      and np.isfinite(list(inertia)).all() and min(inertia) > 0
                      and 2 * max(inertia) <= sum(inertia) + 1e-10
                      and axes is not None and abs(axes.GetLength() - 1) < 1e-4)
    collisions = [p for p in stage.Traverse() if p.HasAPI(UsdPhysics.CollisionAPI)]
    bound = all(UsdShade.MaterialBindingAPI(p).ComputeBoundMaterial("physics")[0]
                for p in collisions)
    units = (UsdGeom.GetStageMetersPerUnit(stage) == 1. and UsdGeom.GetStageUpAxis(stage) == "Z"
             and UsdPhysics.GetStageKilogramsPerUnit(stage) == 1.)
    return dict(pass_=bool(rigid and valid_mass and collisions and bound and units),
                rigid_body=rigid, mass_inertia=valid_mass, colliders=len(collisions),
                physics_materials_bound=bound, units_and_axis=units)
