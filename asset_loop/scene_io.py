import math
from pathlib import Path

import mujoco
import numpy as np
from PIL import Image

SIZE = 512
VIEWS = {"default": (120.0, -25.0), "front": (90.0, -28.0), "back": (-90.0, -28.0), "top": (90.0, -89.9)}


def _bounds(model, data, parts):
    meshes = list(parts.values()) if isinstance(parts, dict) else list(parts)
    verts = np.concatenate([np.asarray(m.vertices, float) for m in meshes])
    if model.nbody > 1:
        verts = verts @ data.xmat[1].reshape(3, 3).T + data.xpos[1]
    lo, hi = verts.min(0), verts.max(0)
    if not np.isfinite([lo, hi]).all():
        raise ValueError("Invalid mesh bounds")
    return lo, hi


def render(model, parts, path, multiview=False):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    if multiview:
        # Keep ambient fill for dark surfaces. Never accumulate exposure changes.
        from copy import copy
        model = copy(model)
        model.vis.headlight.diffuse[:] *= .60
        model.light_diffuse[:] *= .57
        model.light_specular[:] *= .35
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    lo, hi = _bounds(model, data, parts)
    center = (lo + hi) / 2
    radius = max(float(np.linalg.norm(hi - lo)) / 2, 1e-3)
    fovy = float(model.vis.global_.fovy)
    distance = 1.1 * radius / math.sin(math.radians(fovy / 2))
    floor = 20 * radius + 1.0
    extent = max(float(model.stat.extent), 1e-6)
    model.vis.map.znear = max(distance - 1.5 * radius, 1e-3 * radius) / extent
    model.vis.map.zfar = (distance + 2 * floor) / extent
    model.vis.global_.offwidth = max(int(model.vis.global_.offwidth), SIZE)
    model.vis.global_.offheight = max(int(model.vis.global_.offheight), SIZE)
    camera = mujoco.MjvCamera()
    camera.type = mujoco.mjtCamera.mjCAMERA_FREE
    camera.lookat[:] = center
    camera.distance = distance
    keys = ("front", "back", "top") if multiview else ("default",)
    out = {}
    with mujoco.Renderer(model, SIZE, SIZE) as renderer:
        for key in keys:
            camera.azimuth, camera.elevation = VIEWS[key]
            renderer.update_scene(data, camera=camera)
            if multiview:
                renderer.scene.flags[mujoco.mjtRndFlag.mjRND_SHADOW] = 0
            target = path if key == "default" else path.with_name(f"{path.stem}_{key}{path.suffix or '.png'}")
            Image.fromarray(renderer.render()).save(target)
            out[key] = target
    return out
