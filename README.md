# Asset-Loop-Plugin

Asset-Loop-Plugin generates and validates multi-part rigid bodies and articulated assets. A coding agent analyzes reference images and iterates on a procedural generator. The CLI retrieves references, evaluates samples, and exports assets. See [SKILL.md](SKILL.md) for the agent workflow.

## Quick start

Run these commands from the repository root with Python 3.10 or later. The base package supports geometry checks. Install the `mujoco`, `isaac_usd`, or `dual` extra for the corresponding backend.

```sh
python -m pip install -e ".[dual]"
asset-loop inspect
asset-loop fetch-refs --category hammer --queries "claw hammer,wooden handle hammer" --count 8 --out runs/refs
asset-loop eval --generator examples/hammer.py --backend geometry_only --count 3 --out runs/geometry
asset-loop eval --generator examples/hammer.py --count 1 --multiview --out runs/tool
asset-loop eval --generator examples/mug.py --profile handled_vessel --count 3 --out runs/preview
asset-loop export --generator examples/hammer.py --backend dual --count 3 --out runs/library
```

You can also run `python -m asset_loop`. Use a fresh, empty output directory for each run. Reference searches retry with exponential backoff on rate limits and busy responses. Sibling output directories share `.commons_cache/`.

Each command writes one JSON object to stdout. Command errors return a nonzero exit code. Compare `passed` with `total` even if the command succeeds. Read `feedback.json` for failure summaries and `results.json` for individual samples. Export skips rendering and lists only passing assets in `manifest.json`.

Generators run in a subprocess. Use an external sandbox for untrusted code.

## Generator contract

Implement `build(seed: int) -> dict`. The same seed must produce the same asset. See the [three-material hammer](examples/hammer.py) and [handled vessel](examples/mug.py), or save this single-part example as `generator.py`.

```python
import trimesh

def build(seed):
    block = trimesh.creation.box(extents=[.08, .04, .02])
    block.apply_translation([0, 0, .01])
    finish = dict(material="wood", rgba=[.6, .4, .25, 1], metallic=0, roughness=.65,
                  specular=.3, shininess=.35, density_kg_m3=680,
                  friction=[.55, .005, .0001], solref=[.006, 1],
                  solimp=[.95, .99, .001, .5, 2])
    return dict(parts={"block": block}, finishes={"block": finish},
                sites={"top": {"pos": [0, 0, .02], "xyaxes": [1, 0, 0, 0, 1, 0]}},
                metadata={"category": "block"}, joints=[])
```

| Field | Requirement |
|---|---|
| `parts` | Map nonempty names to watertight, positive-volume `trimesh.Trimesh` objects. Use meters and Z up. The plugin preserves the origin and pose. The solid union of parts within each rigid link must be connected. |
| `finishes` | Match the keys in `parts`. Set density, PBR properties, and contact parameters per part. Use a `solref` time constant of at least 0.004 s. List sliding, torsional, and rolling friction in that order. |
| `sites` | Map names to semantic points. Supply three finite coordinates in `pos`. Optional `xyaxes` gives the orthonormal X and Y axes in order. See `sites` and `part_ids` in `metadata.json` for exported MJCF names and part IDs. |
| `metadata` | Store JSON-serializable design parameters here. Keep `joints` and `links` at the top level. |

For a single rigid body, the first part in declaration order owns any overlap. Manifold subtracts occupied volume from later parts. The plugin integrates each remaining volume at its assigned density and combines inertia tensors using the parallel-axis theorem. Fully covered parts raise an error. Mesh resolution and floating-point precision in Boolean operations limit accuracy. Legacy two-part tuples with a `finish(seed, part)` function remain supported.

## Kinematic tree

Omit `joints` or set `joints=[]` for a single rigid body. With joints, each part defaults to a separate link. To group parts that move together, define `links`, for example `{"case": ["case", "wall"], "lid": ["lid", "knob"]}`. Name each group after one of its parts and include each part exactly once. Within each link, list order determines ownership of overlaps. The plugin computes mass, center of mass, and inertia separately for each link. Avoid interpenetration between links at the zero pose.

```python
joints = [dict(name="open", parent="case", child="lid", type="hinge",
               origin=[0, 0.07, 0.08], axis=[-1, 0, 0], range=[0, 1.6],
               damping=0.05, frictionloss=0.01)]
```

- Give each joint in the top-level `joints` list a unique name. `parent` and `child` are representative part names.
- Keep the tree connected and acyclic with a single root. Give each child link exactly one parent joint.
- Express all meshes, sites, and joints in link-local frames that coincide at the zero pose, Z-up, in meters.
- Set `origin` as the anchor in the parent frame and `axis` as a unit vector. `range` must be increasing and include the modeled zero pose.
- Use radians for `hinge` and meters for `slide`.
- Optional `damping` and `frictionloss` are non-negative, default to 0, and take effect in MJCF.
- Attach a site to a part with `part`. Sites attach to the root by default.

MuJoCo fixes the root in `asset.xml` and frees it in `scene.xml` for the standard physics tests. For articulated assets, `joint_sweep` fixes the root and smoothly drives each joint to its lower limit, upper limit, and back. It checks actual endpoints, simulation warnings, numerical stability, and penetration between nonadjacent links.

OpenUSD stores each link as a separate rigid body. It uses local joint frames for arbitrary axes and converts revolute limits to degrees. The USD-only backend validates joint schemas without running the dynamic sweep.

```sh
asset-loop eval --generator examples/drawer.py --backend dual --count 1 --multiview --out runs/drawer-01
asset-loop eval --generator examples/hinged_box.py --backend dual --count 1 --multiview --out runs/box-01
```

## Backends and acceptance

| Backend | Checks and outputs |
|---|---|
| `geometry_only` | Check geometry, connectivity, mass, and inertia. Write OBJ files and metadata without a simulator. Available only for `eval`. |
| `mujoco` | Validate compiled bodies and colliders. Run a table drop, side push, and 30° tilted release at both 1 ms and 2 ms. The tilted release must remain numerically valid. Recovery to upright is reported separately. |
| `isaac_usd` | Write USDC directly. Check `UsdPhysics`, mass, principal moments of inertia, collisions, and `UsdPreviewSurface` material bindings. This backend does not run Isaac Sim. |
| `dual` (default) | Run MuJoCo checks before exporting USD. Both backends share mass properties, collision geometry, and materials. |

On headless Linux, set `MUJOCO_GL=osmesa` or `MUJOCO_GL=egl`.

CoACD decomposes concave parts. Convex parts use their convex hull directly. Each asset allows up to 32 hulls with at most 32 vertices each. These approximations can obscure small grooves. Above 32 parts, parts on the same link with identical density and contact parameters may share a collider. Visuals and mass remain separate per part. More than 32 distinct physical material groups trigger an error.

MuJoCo uses `contype=1`, `conaffinity=1`, and `condim=6`. USD uses the sliding friction coefficient for both static and dynamic friction.

## Probes and views

Choose a `--profile` for `eval` or `export`.

- `rigid_general` (default) runs the standard checks.
- `open_vessel` adds top-down cavity sampling.
- `handled_vessel` also checks for a through-hole along +Y. The center must be clear and at least 90% of sampled clearance must remain.

Cavity and hole checks target `body` and `handle`, respectively. Each falls back to the first part if its key is missing. Add built-in checks with `--probes cavity:shell,through_hole:ring,part_attachment`. This option cannot disable standard checks. Probes inspect source meshes during geometry validation, compiled colliders in MuJoCo, and the hulls supplied to the USD exporter.

Use `--task-probes path/to/task_probes.py` only for explicit downstream requirements. Both commands record `task_checks` separately. Task results leave the standard pass count and manifest membership unchanged. With task probes enabled, each manifest entry includes a boolean `task_passed`. See [the task probe contract](SKILL.md#5-task-probes-optional).

For `mujoco` and `dual`, `eval` renders one view by default. Add `--multiview` to frame the asset using its bounding sphere and render front, back, and top views. Find paths in the `views` field of `results.json`. The overview shows the first 12 assets. Revise the generator using images and feedback, then retest with held-out seeds.

## Reuse in MuJoCo scenes

Each passing `dual` sample has a directory such as `models/assets/0000/` containing the standalone asset `asset.xml`, the required OBJ files, the test scene `scene.xml`, `metadata.json`, and `asset.usdc`. Preserve OBJ relative paths when copying assets. Loading the standalone asset directly fixes the object at the local origin. The example below uses `MjSpec` in MuJoCo 3.17 to attach two free rigid bodies.

```python
from pathlib import Path
import json
import mujoco

path = Path("runs/preview/models/assets/0000/asset.xml").resolve()
meta = json.loads(path.with_name("metadata.json").read_text(encoding="utf8"))
parent = mujoco.MjSpec()  # Replace with a robot scene in practice
children = []
for i in range(2):
    child = mujoco.MjSpec.from_file(str(path))
    children.append(child)
    child.meshdir = str(path.parent)
    child.worldbody.first_body().add_freejoint()
    frame = parent.worldbody.add_frame(pos=[0, i * .2, .1])
    parent.attach(child, prefix=f"cup{i}_", frame=frame)
model = parent.compile()
data = mujoco.MjData(model)
mujoco.mj_forward(model, data)
print(data.site("cup0_" + meta["sites"]["rim_center"]["name"]).xpos)
```

- Import `assembly` from `asset_loop`. Use `assembly.build_scene` to create an XML test harness or `assembly.add_instance` to add instances to existing XML.
- This interface replaces the asset prefix with the supplied `prefix`. `MjSpec.attach` prepends the instance prefix to the asset prefix.
- Generated test scenes are saved independently. Reassemble after modifying the asset.
- Reported `scene`, `asset`, and `usd.path` values are POSIX paths relative to the directory containing `results.json`. Copy the whole run directory when relocating.
- USD export handles a single asset by default. For multiple instances, select one cup with `body_name` and give it a separate output path.

## Tests and attribution

Run `python -m unittest discover -s tests -v` and `python scripts/smoke.py`. Grasping and hanging are optional tasks and do not count toward the standard checks. Calibrate the example density and contact parameters to real materials. See [NOTICE.md](NOTICE.md) for sources and licenses.

The optional pick-and-place experiment uses the DexJoCo Panda arm model and adds finger actuators and a table in memory. Run `python scripts/panda_pick.py <panda_hand.xml> <asset.xml>`. It grips the cup rim from above, lifts, translates 50 mm horizontally, and releases. All of the following conditions must hold.

- The cup rises more than 70 mm.
- Both fingers touch the cup at each sampled point during lifting and transport.
- The object contacts the table after release.
- Horizontal error is under 20 mm.
- Height error is under 10 mm.
- Tilt is under 10°.
- No simulation warnings occur.
