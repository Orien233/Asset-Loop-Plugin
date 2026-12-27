import json

from .. import quality
from .base import BackendAdapter


class GeometryBackend(BackendAdapter):
    checks = ("category",)

    def evaluate(self, sample):
        row = sample.row
        body, handle, meta = sample.generator.build(row["seed"])
        row["metadata"] = meta
        sample.parts = quality.align_parts(body, handle)
        row["category"] = quality.vessel(*sample.parts)
        if sample.backend == "geometry_only":
            sample.directory.mkdir(parents=True)
            row["meshes"] = {}
            for name, mesh in zip(("body", "handle"), sample.parts):
                path = sample.directory / (name + ".obj")
                mesh.export(str(path), include_texture=False, include_color=False)
                row["meshes"][name] = sample.relative(path)
            path = sample.directory / "metadata.json"
            path.write_text(json.dumps(meta, allow_nan=False, indent=2), encoding="utf8")
            row["metadata_path"] = sample.relative(path)
