"""Task-independent checks for the current upright, handled-vessel adapter."""
from pathlib import Path
import math
import xml.etree.ElementTree as ET

import numpy as np
import trimesh


def align_parts(body, handle):
    """Use the same frame as compare.adapt for exported and tested geometry."""
    parts = (body.copy(), handle.copy())
    origin = np.r_[body.centroid[:2], min(m.bounds[0, 2] for m in parts)]
    angle = -math.atan2(handle.centroid[1] - origin[1], handle.centroid[0] - origin[0])
    transform = trimesh.transformations.rotation_matrix(angle, [0, 0, 1])
    for part in parts:
        part.apply_translation(-origin)
        part.apply_transform(transform)
    return parts


def vertical_hits(triangles, xy):
    """Distinct intersections of a vertical line with a triangle mesh."""
    a, b, c = triangles[:, 0], triangles[:, 1], triangles[:, 2]
    u, v = b[:, :2] - a[:, :2], c[:, :2] - a[:, :2]
    d = np.asarray(xy) - a[:, :2]
    det = u[:, 0] * v[:, 1] - u[:, 1] * v[:, 0]
    valid = np.abs(det) > 1e-16
    det = np.where(valid, det, 1.)
    s = (d[:, 0] * v[:, 1] - d[:, 1] * v[:, 0]) / det
    t = (u[:, 0] * d[:, 1] - u[:, 1] * d[:, 0]) / det
    valid &= (s >= -1e-10) & (t >= -1e-10) & (s + t <= 1 + 1e-10)
    z = a[:, 2] + s * (b[:, 2] - a[:, 2]) + t * (c[:, 2] - a[:, 2])
    return np.unique(np.round(z[valid], 9))


def vessel(body, handle):
    meshes = (body, handle)
    valid = all(len(m.faces) and np.isfinite(m.vertices).all() and m.is_volume
                for m in meshes)
    if not valid:
        return dict(pass_=False, reason="Invalid closed part")
    low, high = body.bounds
    height = float(high[2] - low[2])
    center = (low[:2] + high[:2]) / 2
    radius = float(np.min(high[:2] - low[:2]) / 2)
    if height <= 0 or radius <= 0:
        return dict(pass_=False, reason="Degenerate vessel")
    depths = []
    for dx in (-.12, .013, .14):
        for dy in (-.13, .017, .12):
            hits = vertical_hits(body.triangles, center + radius * np.array([dx, dy]))
            depths.append(float(high[2] - hits[-1]) if len(hits) >= 2 else 0.)
    # This is a geometry sanity check for an open cavity, with a configurable
    # adapter heuristic of 20% of height. It imposes no hook or gripper size.
    cavity = min(depths) >= .2 * height
    # Look for actual overlap of sampled handle vertices with the body solid.
    # A small sample makes this an attachment check, not a proof of union.
    vertices = np.asarray(handle.vertices)
    near = vertices[(vertices[:, 0] <= high[0] + .002) &
                    (vertices[:, 1] >= low[1]) & (vertices[:, 1] <= high[1])]
    if len(near) > 96:
        near = near[np.linspace(0, len(near) - 1, 96).astype(int)]
    attached = False
    for p in near:
        hits = vertical_hits(body.triangles, p[:2] + [1e-8, 2e-8])
        if np.count_nonzero(hits > p[2] + 1e-7) % 2:
            attached = True
            break
    return dict(pass_=bool(cavity and attached), cavity_open=bool(cavity),
                min_cavity_depth_m=min(depths), handle_attached=attached,
                reason="ok" if cavity and attached else "Inspect cavity or handle attachment")


def rigid_body(model, density, volume):
    import mujoco
    body = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "mug")
    if body < 0:
        return dict(pass_=False, reason="Missing rigid body")
    mass = float(model.body_mass[body])
    inertia = np.asarray(model.body_inertia[body], dtype=float)
    finite = bool(np.isfinite([mass, *inertia]).all())
    positive = finite and mass > 0 and bool(np.all(inertia > 0))
    triangle = positive and bool(2 * inertia.max() <= inertia.sum() + 1e-10)
    consistent = finite and math.isclose(mass, density * volume, rel_tol=1e-5, abs_tol=1e-9)
    return dict(pass_=bool(positive and triangle and consistent), mass_kg=mass,
                principal_inertia_kg_m2=inertia.tolist(), positive=bool(positive),
                inertia_triangle=bool(triangle), density_volume_consistent=bool(consistent))


def union_properties(body, handle, density):
    """Integrate the union so the overlapping handle roots count only once."""
    solid = trimesh.boolean.union([body, handle], engine="manifold", check_volume=True)
    if not isinstance(solid, trimesh.Trimesh) or not solid.is_volume or solid.body_count != 1:
        raise ValueError("Body/handle union is not a valid solid")
    solid.density = density
    props = solid.mass_properties
    if not np.isfinite(np.r_[props["mass"], props["center_mass"],
                              props["inertia"].ravel()]).all() or props["mass"] <= 0:
        raise ValueError("Invalid union mass properties")
    return float(solid.volume), props


def author_mass(scene, body, handle, density):
    volume, props = union_properties(body, handle, density)
    tree = ET.parse(scene)
    inertial = tree.find(".//body[@name='mug']/inertial")
    inertial.set("mass", str(float(props["mass"])))
    inertial.set("pos", " ".join(map(str, props["center_mass"])))
    inertia = props["inertia"].ravel()[[0, 4, 8, 1, 2, 5]]
    inertial.set("fullinertia", " ".join(map(str, inertia)))
    tree.write(scene, encoding="utf8", xml_declaration=True)
    return volume


def _hull(points, cap=32):
    points = np.unique(np.round(np.asarray(points, float), 9), axis=0)
    if len(points) < 4 or np.linalg.matrix_rank(points - points.mean(axis=0)) < 3:
        return None
    hull = trimesh.convex.convex_hull(points)
    if len(hull.vertices) > cap:
        # Retain extremes, then add the point furthest outside the current hull.
        from scipy.spatial import ConvexHull
        v = np.asarray(hull.vertices)
        keep = list(np.unique(np.r_[v.argmax(0), v.argmin(0)]))
        if np.linalg.matrix_rank(v[keep] - v[keep[0]]) < 3:
            # Seed a non-coplanar simplex when coordinate extrema coincide.
            keep = list(ConvexHull(v).simplices[0])
            a, b, c = v[keep]
            keep.append(int(np.abs((v - a) @ np.cross(b - a, c - a)).argmax()))
        while len(keep) < cap:
            eq = ConvexHull(v[keep]).equations
            gap = (v @ eq[:, :3].T + eq[:, 3]).max(axis=1)
            if gap.max() < 1e-8:
                break
            keep.append(int(gap.argmax()))
        hull = trimesh.convex.convex_hull(hull.vertices[keep])
    return hull


def _floor(body):
    low, high = body.bounds
    center = (low[:2] + high[:2]) / 2
    hits = vertical_hits(body.triangles, center + [1e-7, 2e-7])
    floor = float(hits[-1]) if len(hits) >= 2 else float(low[2] + .1 * (high[2] - low[2]))
    return center, floor


def _body_hulls(body):
    low, high = body.bounds
    height = float(high[2] - low[2])
    center, floor = _floor(body)
    vertices = np.asarray(body.vertices)
    radial = np.linalg.norm(vertices[:, :2] - center, axis=1)
    band = (vertices[:, 2] > floor + .02 * height) & (vertices[:, 2] < floor + .2 * height)
    r_in = float(radial[band].min()) if band.any() else .8 * float(radial.max())
    ring = np.linspace(0, 2 * np.pi, 24, endpoint=False)
    disk = np.c_[center[0] + .98 * r_in * np.cos(ring),
                 center[1] + .98 * r_in * np.sin(ring), np.full(24, floor)]
    hulls = [("body_floor", _hull(np.r_[vertices[vertices[:, 2] <= floor + 1e-6], disk]))]
    centers = body.triangles_center
    keep = (centers[:, 2] > floor + 1e-4) & (np.abs(body.face_normals[:, 2]) < .7)
    angle = np.mod(np.arctan2(*(centers[:, :2] - center).T[::-1]), 2 * np.pi)
    sector = np.minimum((angle / (2 * np.pi) * 12).astype(int), 11)
    level = (centers[:, 2] > (floor + high[2]) / 2).astype(int)
    for s in range(12):
        for b in range(2):
            mask = keep & (sector == s) & (level == b)
            if mask.any():
                points = body.triangles[mask].reshape(-1, 3).copy()
                points[:, 2] = np.maximum(points[:, 2], floor)
                hulls.append((f"body_wall_{s}_{b}", _hull(points)))
    return hulls


def _handle_hulls(handle, groups=9):
    centers = handle.triangles_center
    low, high = handle.bounds
    mid = (low + high) / 2
    phi = np.arctan2(centers[:, 2] - mid[2], centers[:, 0] - mid[0])
    lo, hi = phi.min(), phi.max()
    index = np.clip(((phi - lo) / max(hi - lo, 1e-9) * groups).astype(int), 0, groups - 1)
    return [(f"handle_arc_{g}", _hull(handle.triangles[index == g].reshape(-1, 3)))
            for g in range(groups) if np.any(index == g)]


def collision_hulls(body, handle):
    hulls = [(label, mesh) for label, mesh in _body_hulls(body) + _handle_hulls(handle)
             if mesh is not None and len(mesh.faces)]
    if not any(label.startswith("handle_") for label, _ in hulls):
        raise ValueError("Missing handle colliders")
    if not 1 <= len(hulls) <= 35 or any(len(mesh.vertices) > 32 for _, mesh in hulls):
        raise ValueError("Collision hull budget exceeded")
    return hulls


def collision_parts(scene, body, handle):
    """Replace whole-part collisions with a floor disk, wall sectors and handle arcs.

    Assumes an upright vessel with its handle on +X; check in the target simulator.
    """
    scene = Path(scene)
    tree = ET.parse(scene)
    root = tree.getroot()
    assets = root.find("asset")
    mug = root.find(".//body[@name='mug']")
    for geom in list(mug):
        name = geom.get("name") or ""
        if geom.tag == "geom" and (name in ("body_contact", "handle_contact")
                                   or name.startswith("collision_")):
            mug.remove(geom)
    for mesh in list(assets):
        if mesh.tag == "mesh" and (mesh.get("name") or "").startswith("collision_"):
            assets.remove(mesh)
    hulls = collision_hulls(body, handle)
    for label, hull in hulls:
        name = f"collision_{label}"
        hull.export(str(scene.parent / (name + ".obj")), include_texture=False)
        ET.SubElement(assets, "mesh", name=name, file=name + ".obj")
        ET.SubElement(mug, "geom", name=name, type="mesh", mesh=name, mass="0",
                      contype="1", conaffinity="1", group="3", rgba="0 0 0 0")
    tree.write(scene, encoding="utf8", xml_declaration=True)
    return len(hulls)


def collision_handle_opening(model, body, handle, size=128, min_fraction=.90, max_rays=800):
    """Compare the mesh XZ handle hole with +Y MuJoCo rays against collision group 3."""
    from PIL import Image, ImageDraw
    from scipy import ndimage
    low, high = handle.bounds
    margin = .05 * float(max(high[0] - low[0], high[2] - low[2]))
    x0, x1, z0, z1 = low[0] - margin, high[0] + margin, low[2] - margin, high[2] + margin
    scale = (size - 1) / max(x1 - x0, z1 - z0)
    image = Image.new("1", (int((x1 - x0) * scale) + 1, int((z1 - z0) * scale) + 1), 0)
    draw = ImageDraw.Draw(image)
    triangles = np.concatenate([body.triangles, handle.triangles])
    pixels = np.stack([(triangles[..., 0] - x0) * scale, (z1 - triangles[..., 2]) * scale], -1)
    for triangle in pixels.tolist():
        draw.polygon([tuple(p) for p in triangle], fill=1, outline=1)
    solid = np.array(image, dtype=bool)
    labels, count = ndimage.label(~solid)
    border = set(np.unique(np.r_[labels[0], labels[-1], labels[:, 0], labels[:, -1]]).tolist())
    inner = [k for k in range(1, count + 1) if k not in border]
    if not inner:
        return dict(pass_=False, reason="No enclosed handle opening in mesh silhouette")
    areas = ndimage.sum(np.ones_like(labels), labels, inner)
    hole = labels == inner[int(np.argmax(areas))]
    center = np.unravel_index(np.argmax(ndimage.distance_transform_edt(hole)), hole.shape)
    rows, cols = np.nonzero(hole)
    pick = np.linspace(0, len(rows) - 1, min(max_rays, len(rows))).astype(int)
    rows, cols = np.r_[center[0], rows[pick]], np.r_[center[1], cols[pick]]
    xs, zs = x0 + cols / scale, z1 - rows / scale
    y0 = float(min(body.bounds[0, 1], low[1])) - .05
    import mujoco
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    bid = model.body("mug").id
    offset = np.asarray(data.xpos[bid])
    rotation = np.asarray(data.xmat[bid]).reshape(3, 3)
    direction = rotation @ np.array([0., 1., 0.])
    groups = np.zeros(6, dtype=np.uint8)
    groups[3] = 1
    collision_ids = np.flatnonzero(model.geom_group == 3)
    alpha = model.geom_rgba[collision_ids, 3].copy()
    model.geom_rgba[collision_ids, 3] = 1
    clear = []
    try:
        for x, z in zip(xs, zs):
            geom = np.array([-1], dtype=np.int32)
            point = offset + rotation @ np.array([x, y0, z])
            clear.append(mujoco.mj_ray(model, data, point, direction, groups, 1, -1, geom) < 0)
    finally:
        model.geom_rgba[collision_ids, 3] = alpha
    clear = np.asarray(clear, dtype=bool)
    fraction = float(clear[1:].mean()) if len(clear) > 1 else 0.
    center_clear = bool(clear[0])
    ok = center_clear and fraction >= min_fraction
    return dict(pass_=bool(ok), mesh_hole_area_m2=float(hole.sum() / scale ** 2),
                preserved_fraction=fraction, center_clear=center_clear,
                center_xz=[float(xs[0]), float(zs[0])], rays=int(len(clear)),
                min_fraction=min_fraction,
                reason="ok" if ok else "Collision hulls block the handle opening")


def collision_cavity(model, body):
    """Check the compiled MuJoCo collision meshes along central vertical rays."""
    low, high = body.bounds
    center = (low[:2] + high[:2]) / 2
    radius = float(np.min(high[:2] - low[:2]) / 2)
    import mujoco
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    mug = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "mug")
    offset = np.asarray(data.xpos[mug])
    rotation = np.asarray(data.xmat[mug]).reshape(3, 3)
    groups = np.zeros(6, dtype=np.uint8)
    groups[3] = 1
    # MuJoCo ray queries skip fully transparent geoms. Make only the collision
    # group visible for this query and restore it before rendering.
    collision_ids = np.flatnonzero(model.geom_group == 3)
    alpha = model.geom_rgba[collision_ids, 3].copy()
    model.geom_rgba[collision_ids, 3] = 1
    distances, errors = [], []
    triangles = body.triangles
    try:
        samples = [(0.013, .017)] + [(r * np.cos(a), r * np.sin(a))
                  for r in (.35, .65) for a in np.linspace(.13, 2 * np.pi + .13, 8, endpoint=False)]
        for dx, dy in samples:
            xy = center + radius * np.array([dx, dy])
            local = np.array([*xy, high[2] + .05])
            point = offset + rotation @ local
            geom = np.array([-1], dtype=np.int32)
            distance = mujoco.mj_ray(model, data, point, rotation @ np.array([0., 0., -1.]),
                                     groups, 1, -1, geom)
            distances.append(None if distance < 0 else float(distance - .05))
            hits = vertical_hits(triangles, xy)
            errors.append(None if distance < 0 or not len(hits) else
                          abs(float(distance - (high[2] + .05 - hits[-1]))))
    finally:
        model.geom_rgba[collision_ids, 3] = alpha
    tolerance = max(.002, .02 * float(high[2] - low[2]))
    ok = all(d is not None and .2 * (high[2] - low[2]) <= d <= high[2] - low[2] + .001
             for d in distances) and all(e is not None and e <= tolerance for e in errors)
    return dict(pass_=bool(ok), sampled_depth_m=distances, surface_error_m=errors,
                tolerance_m=tolerance)
