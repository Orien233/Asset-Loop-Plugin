"""Worker process. Generated code requires an externally isolated environment."""
from collections import Counter
import hashlib
import importlib.util
import json
from pathlib import Path
import sys

import numpy as np

from .backends.base import Sample
from .router import route


def dump(path, data):
    path.write_text(json.dumps(data, indent=2, allow_nan=False, default=json_value), encoding="utf8")


def json_value(value):
    if isinstance(value, np.ndarray):
        return value.tolist()
    if isinstance(value, np.generic):
        return value.item()
    raise TypeError(f"Unsupported JSON value {type(value).__name__}")


def load_generator(path, name="generated_asset"):
    spec = importlib.util.spec_from_file_location(name, path)
    if spec is None or spec.loader is None:
        raise ValueError("Expected a Python generator module (.py)")
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


def passed(row, key):
    flag = "simulation_ok" if key.startswith("tilt_30") else "pass" if key.startswith("table") else "pass_"
    return bool(row.get(key, {}).get(flag))


def overview(root, rows):
    from PIL import Image, ImageDraw
    nviews = 3 if any(len(r.get("views", {})) == 3 for r in rows) else 1
    sheet = Image.new("RGB", (240 * min(len(rows), 4), nviews * 265 * ((min(len(rows), 12) + 3) // 4)), "#19212a")
    draw = ImageDraw.Draw(sheet)
    for i, row in enumerate(rows[:12]):
        for j, (label, path) in enumerate(row.get("views", {"failed": None}).items()):
            x, y = i % 4 * 240, (i // 4 * nviews + j) * 265
            if path:
                with Image.open(root / path) as im:
                    sheet.paste(im.resize((236, 236)), (x, y))
            draw.text((x + 5, y + 239), f"{row['seed']} {label}", fill="white")
    sheet.save(root / "overview.jpg", quality=92)


def run(backend, source, count, root, start, command, profile="rigid_general", probes="", multiview=False, task_probes=None):
    if (root / "feedback.json").exists():
        raise FileExistsError("Use a fresh output directory")
    stages = route(backend)
    checks = [key for stage in stages for key in stage.checks]
    digest = hashlib.sha256(source.read_bytes()).hexdigest()
    module = load_generator(source)
    if task_probes is not None:
        from . import task_checks
        check = getattr(load_generator(task_probes, "asset_task_probes"), "check", None)
        if not callable(check):
            raise TypeError("Task module must expose check(sample)")
    render = command == "eval" and backend in ("mujoco", "dual")
    if render:
        (root / "frames").mkdir()
    rows = []
    for i in range(count):
        row = dict(id=f"{i:04d}", seed=start + i, group="assets", passed=False)
        sample = Sample(module, root, backend, row, render, profile, tuple(filter(None, probes.split(","))), multiview)
        rows.append(row)
        try:
            for stage in stages:
                stage.evaluate(sample)
                if not all(passed(row, key) for key in stage.checks) or (
                        "joint_sweep" in row and not passed(row, "joint_sweep")):
                    break
            row["passed"] = all(passed(row, key) for key in checks) and (
                "joint_sweep" not in row or passed(row, "joint_sweep"))
        except Exception as exc:
            row["error"] = f"{type(exc).__name__}: {exc}"
        try:
            json.dumps(row, allow_nan=False, default=json_value)
        except (TypeError, ValueError) as exc:
            row.clear()
            row.update(id=f"{i:04d}", seed=start + i, passed=False,
                       error=f"Invalid generator output: {exc}")

        if task_probes is not None:
            if "error" in row or any(key not in row for key in checks):
                row["task_checks"] = {"skipped": dict(pass_=False, reason="Backend incomplete")}
            else:
                row["task_checks"] = task_checks.evaluate(check, sample)

    if render:
        overview(root, rows)
    dump(root / "results.json", rows)
    if any("joint_sweep" in r for r in rows):
        checks.append("joint_sweep")
    failed = [r for r in rows if not r["passed"]]
    summary = dict(backend=backend, profile=profile, probes=probes, total=count, passed=count - len(failed),
                   checks={key: sum(passed(r, key) for r in rows) for key in checks},
                   source_sha256=digest)
    failures = [dict(seed=r["seed"], error=r.get("error"),
                     **{key: r[key] for key in checks if key in r}) for r in failed[:8]]
    top = [dict(seed=r["seed"], error=r.get("error"),
                failed_checks=[k for k in checks if k in r and not passed(r, k)])
           for r in failed[:5]]
    appearance = []
    for row in rows[:12]:
        item = {k: row[k] for k in ("seed", "finishes", "collision_probes", "views", "table_2ms", "image_std")
                if k in row}
        if "tilt_30" in row:
            item["tilt_30_deg"] = row["tilt_30"].get("final_tilt_deg")
        appearance.append(item)
    feedback = dict(**summary, failures=failures, top_failures=top, appearance=appearance,
                    rendered=sum("frame" in r for r in rows),
                    tilt_30_stable=sum(bool(r.get("tilt_30", {}).get("pass")) for r in rows),
                    material_counts=Counter(str(f["material"]) for r in rows for f in r.get("finishes", {}).values()),
                    note="Tilt stability is diagnostic. Simulation validity is required.")
    if task_probes is not None:
        feedback["task_checks"] = task_checks.summarize(rows)
    dump(root / "feedback.json", feedback)
    if command == "export":
        assets = [{key: r[key] for key in ("id", "seed", "asset", "metadata_path", "mass_kg", "usd") if key in r}
                  for r in rows if r["passed"]]
        if task_probes is not None:
            for asset, row in zip(assets, (r for r in rows if r["passed"])):
                asset["task_passed"] = task_checks.all_passed(row["task_checks"])
        dump(root / "manifest.json", dict(**summary, assets=assets))
    if failed and all("error" in r for r in rows):
        raise RuntimeError(failed[0]["error"])
    return feedback


if __name__ == "__main__":
    backend, source, count, output, start, command, profile, probes, multi, *extra = sys.argv[1:]
    try:
        if extra and (len(extra) != 2 or extra[0] != "--task-probes"):
            raise ValueError("Expected --task-probes PATH")
        run(backend, Path(source), int(count), Path(output), int(start), command, profile,
            probes, bool(int(multi)), Path(extra[1]) if extra else None)
    except Exception as exc:
        dump(Path(output) / "error.json", dict(error_type=type(exc).__name__, message=str(exc)))
        sys.exit(1)
