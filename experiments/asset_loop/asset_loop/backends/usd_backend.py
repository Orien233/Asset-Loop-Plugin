import numpy as np
from scipy.spatial.transform import Rotation

from .. import quality, usd_export
from ..materials import validate_finishes
from .base import BackendAdapter


class UsdBackend(BackendAdapter):
    checks = ("usd",)

    def evaluate(self, sample):
        row = sample.row
        if sample.model is not None:
            path, _ = usd_export.export(sample.root / row["scene"], sample.model,
                                        sample.parts, row["finish"])
        else:
            sample.directory.mkdir(parents=True)
            row["finish"] = validate_finishes(sample.generator, row["seed"])
            density = float(row["finish"][0]["density_kg_m3"])
            volume, props = quality.union_properties(*sample.parts, density)
            row.update(union_volume_m3=volume, mass_kg=float(props["mass"]),
                       overlap_volume_m3=sum(m.volume for m in sample.parts) - volume)
            inertia, axes = np.linalg.eigh(props["inertia"])
            # Eigenvectors are columns. A reflection is not a quaternion rotation.
            if np.linalg.det(axes) < 0:
                axes[:, -1] *= -1
            quat = np.roll(Rotation.from_matrix(axes).as_quat(), 1)
            path, row["collision_hulls"] = usd_export.write_asset(
                sample.directory / "asset.usdc", sample.parts, row["finish"],
                quality.collision_hulls(*sample.parts), props["mass"],
                props["center_mass"], inertia, quat)
        row["usd"] = usd_export.validate(path)
        row["usd"]["path"] = sample.relative(path)
