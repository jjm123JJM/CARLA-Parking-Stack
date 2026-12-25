"""Town05 独立评估。"""
import json, argparse
from pathlib import Path
import cv2
import numpy as np
from apa.contracts import GridSpec
from apa.storage import ROOT, write_json
from apa.evaluation.surround import validate
from apa.evaluation.references import overlay_references, read


def measure(rgb, valid, uv, spec, e):
    """只检查三条实线。白线为空或不可见时不输出虚假距离。"""
    white = cv2.inRange(
        cv2.cvtColor(rgb, cv2.COLOR_BGR2HSV),
        (0, 0, e["white_min"]),
        (179, e["saturation_max"], 255),
    )
    white[~valid] = 0
    result = dict(passed=False, median_to_white_pixel_m=None, p95_to_white_pixel_m=None)
    if not white.any():
        return dict(result, reason="no_white_pixels")
    t = np.linspace(0.05, 0.95, 50)[:, None]
    xy = np.rint(
        np.vstack([uv[a] * (1 - t) + uv[b] * t for a, b in [(0, 1), (1, 2), (3, 0)]])
    ).astype(int)
    if not spec.contains(xy).all() or not valid[xy[:, 1], xy[:, 0]].all():
        return dict(result, reason="unobserved")
    dist = cv2.distanceTransform(255 - white, cv2.DIST_L2, 5)
    values = dist[xy[:, 1], xy[:, 0]] * spec.resolution_m
    p95 = float(np.percentile(values, 95))
    return dict(
        passed=p95 <= e["max_line_p95_m"],
        median_to_white_pixel_m=float(np.median(values)),
        p95_to_white_pixel_m=p95,
    )


def evaluate(run):
    summary = (
        run.parent / "validation_summary.json"
        if run.name == "latest"
        else run / "validation_summary.json"
    )
    summary.unlink(missing_ok=True)
    (run / "evaluation_slots_overlay.png").unlink(missing_ok=True)
    config = read(ROOT / "config/town05_parking.json")
    refs = read(ROOT / "config/town05_parking_slots_reference.json")
    base = validate(run, fail=False)
    cfg = read(run / "fusion_report.json")["config"]
    spec = GridSpec(**cfg["fusion"]["grid"])
    overlay_references(run, spec)
    meta = read(run / "capture.json")
    scenario = read(run / "scenario.json")
    pose = np.array(meta["ego_to_world"])
    rgb = cv2.imread(str(run / "fused.png"))
    valid = cv2.imread(str(run / "coverage.png"), 0) == 255
    roi = config["parking_roi_world_xy"]
    in_roi = True
    lines = {}
    for slot in refs["slots"]:
        if slot["id"] in ("P01", "P02"):
            for x, y, *_ in slot["corners_world_m"]:
                in_roi &= (
                    roi["x_min"] <= x <= roi["x_max"]
                    and roi["y_min"] <= y <= roi["y_max"]
                )
            uv = spec.pixels(spec.world_xy(slot["corners_world_m"], meta["reference"]))
            lines[slot["id"]] = measure(rgb, valid, uv, spec, cfg["evaluation"])
    local = cfg["fusion"]["ground"] == "local"
    checks = {
        "surround": base["passed"],
        "references_in_roi": in_roi,
        "map": meta["map"].split("/")[-1] == config["map"] == refs["map"],
        "same_config": scenario["config"] == config,
        "parked_environment_unchanged": scenario["parked_environment_unchanged"],
        "weather_restored": read(run / "weather_cleanup.json")["restored"],
        "annotation_separate_from_capture": "slots" not in meta,
        "fixed_xy_within_1cm": bool(
            np.linalg.norm(pose[:2, 3] - [config["ego_spawn"][k] for k in ("x", "y")])
            < 0.01
        ),
        "lines_aligned": len(lines) == 2 and all(x["passed"] for x in lines.values()),
    }
    if not local:
        checks["ground_plane_residual_below_2cm"] = (
            meta["ground_plane_max_sample_residual_m"] < 0.02
        )
    previous = (
        scenario.get("previous_pose") if scenario.get("settings") == cfg else None
    )
    delta = (
        None
        if previous is None
        else float(np.linalg.norm(pose[:3, 3] - np.array(previous)[:3, 3]))
    )
    if delta is not None:
        checks["repeat_position"] = delta < 0.01
    result = dict(
        result_id=base["result_id"],
        checks=checks,
        passed=all(checks.values()),
        repeat_checked=delta is not None,
        repeat_position_delta_m=delta,
        reference_line_observation=lines,
    )
    write_json(summary, result)
    return result


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "run", type=Path, nargs="?", default=ROOT / "results/town05_parking/latest"
    )
    result = evaluate(parser.parse_args().run)
    print(json.dumps(result, indent=2))
    if not result["passed"]:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
