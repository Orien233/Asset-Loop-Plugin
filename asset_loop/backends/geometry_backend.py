import hashlib
import json

import numpy as np

from .. import quality, probes
from .base import BackendAdapter


class GeometryBackend(BackendAdapter):
    checks = ("geometry", "attachment", "mass_properties_valid", "probes")

    def evaluate(self, sample):
        quality.load_ir(sample)
        row = sample.row
        parts = sample.parts
        row["geometry"] = dict(pass_=True, parts=len(parts))
        if sample.joints:
            groups = {k: probes.check_part_attachment({p: parts[p] for p in members})
                      for k, members in sample.links.items()}
            attachment = dict(pass_=all(v["pass_"] for v in groups.values()),
                              volume=sum(v["volume"] for v in groups.values()), links=groups)
        else:
            attachment = probes.check_part_attachment(parts)
        row["attachment"] = attachment
        row["mass_properties_valid"] = dict(pass_=bool(np.isclose(
            sample.props["volume"], attachment["volume"], rtol=2e-4, atol=1e-12)))
        sample.directory.mkdir(parents=True)
        names = {key: f"part_{i}" for i, key in enumerate(parts)}
        digest = hashlib.sha256()
        row["meshes"] = {}
        for key, mesh in parts.items():
            path = sample.directory / (names[key] + ".obj")
            mesh.export(str(path), include_texture=False, include_color=False, digits=12)
            digest.update(path.read_bytes())
            row["meshes"][key] = sample.relative(path)
        digest.update(json.dumps([sample.sites, sample.finishes], default=lambda v: np.asarray(v).tolist()).encode())
        if sample.joints:
            digest.update(json.dumps([sample.joints, sample.links]).encode())
        prefix = f"asset_{row['seed']}_{digest.hexdigest()[:10]}_"
        bounds = np.array([m.bounds for m in parts.values()])
        span = bounds[:, 1].max(0) - bounds[:, 0].min(0)
        main = parts.get("body", next(iter(parts.values())))
        meta = sample.meta = dict(
            prefix=prefix, body=prefix + "body", part_ids=names, joints=sample.joints,
            sites={key: dict(site, name=prefix + f"site_{i}")
                   for i, (key, site) in enumerate(sample.sites.items())},
            dimensions=dict(height_m=float(span[2]), overall_xyz_m=span.tolist(),
                            body_width_m=float(main.extents[0]), body_depth_m=float(main.extents[1])),
            **{k: row[k] for k in ("seed", "metadata", "mass_kg", "mass_properties", "finishes")})
        if sample.joints:
            meta.update(links=sample.links, link_properties=sample.link_props)
        if "handle_grasp_axis" in sample.sites:
            meta["handle_grasp_axes"] = sample.sites["handle_grasp_axis"].get("xyaxes")
        path = sample.directory / "metadata.json"
        path.write_text(json.dumps(meta, default=lambda v: np.asarray(v).tolist(),
                                   allow_nan=False, indent=2), encoding="utf8")
        row["metadata_path"] = sample.relative(path)
        row["probes"] = probes.evaluate(sample)
        if sample.backend != "geometry_only" and all(row[k]["pass_"] for k in self.checks):
            sample.hulls = quality.collision_hulls(parts, sample.finishes, sample.owners)
            row["collision_hulls"] = len(sample.hulls)
