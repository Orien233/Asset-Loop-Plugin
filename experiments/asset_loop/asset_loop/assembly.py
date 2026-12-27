"""Split a materialized mug scene into a standalone asset.xml and a test wrapper."""
import copy
import hashlib
import json
import os
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco
import numpy as np

CONTACT = ("friction", "solref", "solimp", "condim", "margin", "gap", "priority")
STAGE = ('<mujoco model="test"><worldbody><geom name="floor" solref=".006 1" type="plane" size="0 0 .1" '
         'contype="1" conaffinity="1"/><light pos="0 0 3" dir="0 0 -1" directional="true"/>'
         '</worldbody></mujoco>')


def fmt(values):
    return " ".join(f"{float(v):.10g}" for v in values)


def vec(el, key="pos"):
    return np.array([float(v) for v in el.get(key, "0 0 0").split()])


def rename(node, old, new):
    for el in node.iter():
        for key in ("name", "mesh", "material", "class", "model"):
            value = el.get(key)
            if value and value.startswith(old):
                el.set(key, new + value[len(old):])


def add_instance(root, asset_path, out_dir, prefix, pos=(0, 0, 0), free=False, name=None):
    asset_path = Path(asset_path).resolve()
    src = ET.parse(asset_path).getroot()
    rename(src, src.get("model"), prefix)
    compiler = root.find("compiler")
    meshdir = Path(out_dir).resolve()
    if compiler is not None:
        meshdir /= compiler.get("meshdir", compiler.get("assetdir", ""))
        if compiler.get("strippath", "false") == "true":
            raise ValueError("Disable strippath for relative asset paths")
    for mesh in src.iter("mesh"):
        if mesh.get("file"):
            target = os.path.relpath(asset_path.parent / mesh.get("file"), meshdir)
            mesh.set("file", Path(target).as_posix())
    for tag in ("default", "asset"):
        part, dst = src.find(tag), root.find(tag)
        if dst is None:
            dst = ET.SubElement(root, tag)
        for el in ([] if part is None else list(part)):
            dst.append(el)
    body = src.find("worldbody/body")
    body.set("name", name or prefix + "body")
    body.set("pos", fmt(pos))
    if free:
        body.insert(0, ET.Element("freejoint", name=prefix + "free"))
    root.find("worldbody").append(body)
    return body


def build_scene(asset_path, out_path, instances, stage=None):
    root = copy.deepcopy(stage) if stage is not None else ET.fromstring(STAGE)
    instances = list(instances)
    prefixes = [inst["prefix"] for inst in instances]
    if len(set(prefixes)) != len(prefixes):
        raise ValueError("Instance prefixes must be unique")
    for inst in instances:
        add_instance(root, asset_path, Path(out_path).parent, **inst)
    ET.ElementTree(root).write(out_path, encoding="utf8", xml_declaration=True)
    return Path(out_path)


def outer_grasp(handle, center, out):
    """Estimate the outer bar center, using the outermost section or a 15 mm fallback."""
    import trimesh
    # A cross section also works when a long bar has no vertices near mid-height.
    segments = trimesh.intersections.mesh_plane(handle, [0, 0, 1], center)
    if len(segments):
        from scipy.sparse import coo_matrix
        from scipy.sparse.csgraph import connected_components
        points, idx = np.unique(segments.reshape(-1, 3).round(8), axis=0, return_inverse=True)
        edges = idx.reshape(-1, 2).T
        graph = coo_matrix((np.ones(len(segments)), tuple(edges)), shape=(len(points),) * 2)
        _, labels = connected_components(graph, directed=False)
        outer = points[labels == labels[np.argmax(points @ out)]]
        if len(outer) >= 3:
            return (outer.min(axis=0) + outer.max(axis=0)) / 2
    z = handle.vertices[:, 2]
    half = .04 * float(np.ptp(z))
    distance = np.abs(z - center[2])
    band = handle.vertices[distance <= max(half, distance.min())]
    projection = band @ out
    outer = band[projection >= projection.max() - .015]
    return (outer.min(axis=0) + outer.max(axis=0)) / 2


def split_asset(scene, seed, body, handle):
    """Finalize the private scene_io template. Use add_instance for robot scenes."""
    scene = Path(scene).resolve()
    folder = scene.parent
    root = ET.parse(scene).getroot()
    mug = root.find(".//body[@name='mug']")
    digest = hashlib.sha256(ET.tostring(root.find("asset")))
    digest.update(ET.tostring(root.find("default")))
    for mesh in (body, handle):
        digest.update(np.ascontiguousarray(mesh.vertices, dtype="<f8").tobytes())
        digest.update(np.ascontiguousarray(mesh.faces, dtype="<i8").tobytes())
    p = f"mug_{int(seed)}_{digest.hexdigest()[:10]}_"
    lo, hi = np.asarray(body.bounds, dtype=float)
    hlo, hhi = np.asarray(handle.bounds, dtype=float)
    origin = np.zeros(3)
    hc = (hlo + hhi) / 2
    offset = hc[:2] - origin[:2]
    axis = int(np.argmax(np.abs(offset)))
    sign = 1.0 if offset[axis] >= 0 else -1.0
    out = np.zeros(3)
    out[axis] = sign
    grasp = outer_grasp(handle, hc, out)
    xyaxes = np.r_[out, 0., 0., 1.]
    sites = dict(bottom_center=origin, rim_center=np.r_[origin[:2], hi[2]],
                 handle_center=hc, handle_grasp_axis=grasp)

    compiler = root.find("compiler")
    meshdir = folder / (compiler.get("meshdir", "") if compiler is not None else "")
    rootdef = root.find("default/default/geom")
    contact = {k: rootdef.get(k) for k in CONTACT if rootdef is not None and rootdef.get(k)}
    contact.update(contype="1", conaffinity="1", condim="6", group="3")

    xml = ET.Element("mujoco", model=p)
    outer = ET.SubElement(xml, "default")
    ET.SubElement(ET.SubElement(outer, "default", {"class": p + "collision"}), "geom", contact)
    assets = ET.SubElement(xml, "asset")
    names = {}
    for el in list(root.find("asset")):
        if el.tag in ("mesh", "material"):
            el = copy.deepcopy(el)
            names[el.get("name")] = p + el.get("name")
            el.set("name", names[el.get("name")])
            if el.get("file"):
                rel = os.path.relpath((meshdir / el.get("file")).resolve(), folder)
                el.set("file", Path(rel).as_posix())
            assets.append(el)
    new = ET.SubElement(ET.SubElement(xml, "worldbody"), "body", name=p + "body")
    for i, el in enumerate(mug):
        if el.tag in ("joint", "freejoint"):
            continue
        el = copy.deepcopy(el)
        if el.tag in ("geom", "site", "inertial", "body"):
            el.set("pos", fmt(vec(el) - origin))
        for key in ("mesh", "material"):
            if el.get(key) in names:
                el.set(key, names[el.get(key)])
        if el.tag == "geom":
            if el.get("contype") == "0" and el.get("conaffinity") == "0":
                el.set("name", p + (el.get("name") or f"visual_{i}"))
            else:
                for key in CONTACT + ("contype", "conaffinity", "group"):
                    el.attrib.pop(key, None)
                el.set("class", p + "collision")
                el.set("name", p + (el.get("name") or f"collision_{i}"))
        elif el.get("name"):
            el.set("name", p + el.get("name"))
        new.append(el)
    for key, pos in sites.items():
        attrs = dict(name=p + key, pos=fmt(pos - origin), size=".004", group="4", rgba="0 0 0 0")
        if key == "handle_grasp_axis":
            attrs["xyaxes"] = fmt(xyaxes)
        ET.SubElement(new, "site", attrs)
    asset_path = folder / "asset.xml"
    ET.ElementTree(xml).write(asset_path, encoding="utf8", xml_declaration=True)
    mujoco.MjModel.from_xml_path(str(asset_path))

    stage = copy.deepcopy(root)
    for tag in ("default", "asset"):
        for el in stage.findall(tag):
            stage.remove(el)
    world = stage.find("worldbody")
    world.remove(world.find("body[@name='mug']"))
    floor = world.find("geom[@name='floor']")
    if floor is not None:
        floor.set("contype", "1")
        floor.set("conaffinity", "1")
        floor.set("friction", floor.get("friction", "1 .005 .0001"))
    build_scene(asset_path, scene, [dict(prefix="", pos=vec(mug) + origin, free=True, name="mug")], stage)

    span = hi - lo
    meta = dict(prefix=p, seed=int(seed), asset="asset.xml", body=p + "body",
                collision_class=p + "collision",
                sites={k: dict(name=p + k, pos=(v - origin).tolist()) for k, v in sites.items()},
                handle_grasp_axes=xyaxes.tolist(), handle_axis=out.tolist(), mass_kg=float(new.find("inertial").get("mass")),
                dimensions=dict(height_m=float(max(hi[2], hhi[2]) - lo[2]),
                                body_width_m=float(span[0]), body_depth_m=float(span[1]),
                                overall_xyz_m=(np.maximum(hi, hhi) - np.minimum(lo, hlo)).tolist(),
                                handle_reach_m=float(abs((hhi if sign > 0 else hlo)[axis]
                                                         - origin[axis]))))
    (folder / "metadata.json").write_text(json.dumps(meta, indent=2), encoding="utf8")
    return asset_path