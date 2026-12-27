from pathlib import Path

import mujoco
import numpy as np
from PIL import Image

from .. import assembly, mj_test, quality, scene_io
from ..materials import materialize
from .base import BackendAdapter


class MujocoBackend(BackendAdapter):
    checks = ("rigid_body", "collision_cavity", "handle_opening", "table", "table_2ms", "tilt_30")

    def evaluate(self, sample):
        row, folder, module = sample.row, sample.root, sample.generator
        seed = row["seed"]
        body, handle = sample.parts
        scene_io.adapt((body, handle), row, folder)
        scene = Path(row["scene"])
        row["scene"] = scene.relative_to(folder).as_posix()
        row["finish"] = materialize(module, seed, scene.parent)
        density = float(row["finish"][0]["density_kg_m3"])
        volume = quality.author_mass(scene, body, handle, density)
        row["union_volume_m3"] = volume
        row["overlap_volume_m3"] = float(body.volume + handle.volume - volume)
        row["collision_hulls"] = quality.collision_parts(scene, body, handle)
        row["asset"] = assembly.split_asset(scene, seed, body, handle).relative_to(folder).as_posix()
        model = mujoco.MjModel.from_xml_path(str(scene))
        row["rigid_body"] = quality.rigid_body(model, density, volume)
        row["mass_kg"] = row["rigid_body"].get("mass_kg")
        row["collision_cavity"] = quality.collision_cavity(model, body)
        row["handle_opening"] = quality.collision_handle_opening(model, body, handle)
        if row["handle_opening"].get("center_clear"):
            row["handle_clearance_center_xz_m"] = row["handle_opening"]["center_xz"]
        row["table"] = mj_test.test(model)
        regression = mujoco.MjModel.from_xml_path(str(scene))
        regression.opt.timestep = .002
        row["table_2ms"] = mj_test.test(regression)
        row["tilt_30"] = mj_test.test(regression, tilt=True)
        sample.model = model
        if sample.render:
            path = folder / "frames" / (row["id"] + ".png")
            scene_io.render(model, path)
            with Image.open(path) as image:
                row["image_std"] = float(np.asarray(image.convert("RGB"), dtype=float).std())
            row["frame"] = sample.relative(path)
