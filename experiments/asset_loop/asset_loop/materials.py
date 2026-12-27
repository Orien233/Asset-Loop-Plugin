import xml.etree.ElementTree as ET

import numpy as np


def validate_finishes(module, seed, timestep=.002):
    finishes = [dict(module.finish(seed, part)) for part in ("body", "handle")]
    for finish in finishes:
        finish["material"] = finish.get("material", finish.get("material_family", "unknown"))
        friction = np.asarray(finish["friction"], dtype=float).reshape(-1)
        if len(friction) == 1:
            friction = np.r_[friction, .005, .0001]
        if len(friction) != 3 or not np.isfinite(friction).all() or min(friction) < 0:
            raise ValueError("Invalid friction")
        finish["friction"] = friction.tolist()
    densities = [float(f["density_kg_m3"]) for f in finishes]
    friction = [f["friction"] for f in finishes]
    if not np.isfinite(densities).all() or min(densities) <= 0:
        raise ValueError("Invalid physical material")
    if not np.isclose(*densities) or not np.allclose(*friction):
        raise ValueError("This rigid-body adapter expects one density and friction")
    for key, size in (("solref", 2), ("solimp", 5)):
        values = [np.asarray(f[key], dtype=float) for f in finishes]
        if any(v.shape != (size,) or not np.isfinite(v).all() for v in values):
            raise ValueError(f"Invalid {key}")
        if not np.allclose(*values):
            raise ValueError("This adapter expects shared contact parameters")
        if key == "solref" and (values[0][0] < 2 * max(.002, timestep) or values[0][1] <= 0):
            raise ValueError("solref needs time constant >= 2 timesteps and positive damping")
        if key == "solimp":
            dmin, dmax, width, midpoint, power = values[0]
            if not (0 < dmin <= dmax < 1 and width > 0 and 0 < midpoint < 1 and power >= 1):
                raise ValueError("Invalid impedance")
    for part, finish in zip(("body", "handle"), finishes):
        spec = float(finish["specular"])
        shine = float(finish["shininess"])
        finish.setdefault("metallic", 0.)
        finish.setdefault("roughness", 1. - shine)
        if not all(0 <= float(finish[k]) <= 1 for k in ("metallic", "roughness")):
            raise ValueError("Invalid metallic or roughness")
        rgba = np.asarray(finish["rgba"], dtype=float)
        if not (0 <= spec <= 1 and 0 <= shine <= 1 and rgba.shape == (4,)
                and np.isfinite(rgba).all() and ((rgba >= 0) & (rgba <= 1)).all()):
            raise ValueError("Invalid visual finish")
    return finishes


def materialize(module, seed, folder):
    scene = folder / "scene.xml"
    tree = ET.parse(scene)
    root = tree.getroot()
    asset = root.find("asset")
    asset.remove(asset.find("material[@name='ceramic']"))
    finishes = validate_finishes(module, seed, float(root.find("option").get("timestep")))
    for key in ("friction", "solref", "solimp"):
        root.find("default/default/geom").set(key, " ".join(map(str, finishes[0][key])))
    for part, finish in zip(("body", "handle"), finishes):
        spec, shine, rgba = finish["specular"], finish["shininess"], finish["rgba"]
        ET.SubElement(asset, "material", name=f"{part}_finish",
                      metallic=str(finish["metallic"]), roughness=str(finish["roughness"]),
                      specular=str(spec), shininess=str(shine), rgba=" ".join(map(str, rgba)))
        for geom in root.iter("geom"):
            if geom.get("mesh") == f"{part}_mesh" and geom.get("contype") == "0":
                geom.set("material", f"{part}_finish")
    tree.write(scene, encoding="utf8", xml_declaration=True)
    return finishes
