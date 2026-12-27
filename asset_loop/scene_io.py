"""Standalone MJCF export and rendering for the handled-vessel adapter."""
from pathlib import Path
import math

import mujoco
import numpy as np
from PIL import Image


def numbers(values):
    return " ".join(f"{float(v):.10g}" for v in values)


def adapt(parts, record, output):
    bounds = np.array([np.min([m.bounds[0] for m in parts], axis=0),
                       np.max([m.bounds[1] for m in parts], axis=0)])
    span = bounds[1] - bounds[0]
    if not np.isfinite(bounds).all() or min(span) <= 0:
        raise ValueError("Invalid mesh bounds")
    record.update(bounds=bounds.tolist(), height_m=float(span[2]))
    folder = Path(output) / "models" / record["group"] / record["id"]
    folder.mkdir(parents=True, exist_ok=True)
    for name, mesh in zip(("body", "handle"), parts):
        mesh.export(str(folder / f"{name}.obj"), include_texture=False, include_color=False)
    target = (bounds[0] + bounds[1]) / 2
    target[2] += .012
    distance = (.59 * max(span[0], .835 * span[2] + .55 * span[1])
                / math.tan(math.radians(17.5)) + .5 * (.835 * span[1] + .55 * span[2]))
    camera = target + [0, -.835 * distance, .55 * distance]
    assets = "".join(f'<mesh name="{n}_mesh" file="{n}.obj"/>' for n in ("body", "handle"))
    geoms = "".join(
        f'<geom type="mesh" mesh="{n}_mesh" material="ceramic" contype="0" '
        'conaffinity="0" mass="0" group="1"/>'
        for n in ("body", "handle"))
    xml = f'''<mujoco model="mug">
<compiler angle="radian" inertiafromgeom="false"/>
<option gravity="0 0 -9.81" timestep=".001"/>
<default><default class="collision"><geom condim="6" contype="1" conaffinity="1"/></default></default>
<visual><global offwidth="768" offheight="768"/>
<headlight ambient=".25 .25 .25" diffuse=".15 .15 .15" specular="0 0 0"/></visual>
<asset>{assets}<material name="ceramic" rgba=".8 .79 .75 1"/></asset>
<worldbody>
<geom name="floor" solref=".006 1" type="plane" size="0 0 .1" rgba=".62 .64 .66 1" contype="1" conaffinity="1"/>
<light pos="-1 -2 3" dir="1 2 -3" directional="true" diffuse=".7 .68 .65"/>
<light pos="2 -1 2" dir="-2 1 -2" directional="true" diffuse=".35 .38 .42"/>
<light pos="0 2 3" dir="0 -2 -3" directional="true" diffuse=".4 .4 .4"/>
<camera name="hero" mode="fixed" pos="{numbers(camera)}" xyaxes="1 0 0 0 .55 .835" fovy="35"/>
<body name="mug" pos="0 0 .012"><freejoint/>
<inertial pos="0 0 0" mass="1" fullinertia="1 1 1 0 0 0"/>{geoms}
</body></worldbody></mujoco>'''
    path = folder / "scene.xml"
    path.write_text(xml, encoding="utf8")
    record["scene"] = str(path)


def render(model, path):
    data = mujoco.MjData(model)
    for _ in range(round(1. / model.opt.timestep)):
        mujoco.mj_step(model, data)
    with mujoco.Renderer(model, 768, 768) as renderer:
        renderer.update_scene(data, camera="hero")
        Image.fromarray(renderer.render()).save(path)
