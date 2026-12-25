"""离线配对评估。人工参考只在两种规划器运行结束后读取。"""
import json
import cv2
import numpy as np
from apa.storage import ROOT, read, write_json
from apa.contracts import GridSpec
from apa.planning.motion import footprint, goal
from apa.evaluation.slots import iou
from apa.perception.refine import refine


def margins(q, slot, v):
    return min(
        cv2.pointPolygonTest(q, tuple(pt), True) for pt in footprint(goal(slot, v), v)
    )


def stats(rows):
    return {
        k: dict(median=float(np.median(a)), p95=float(np.percentile(a, 95)))
        for k in ["center_m", "corner_rms_m", "yaw_deg"]
        if (a := [row[k] for row in rows])
    }


def quality(data, seq, refs, grid, v):
    entries = []
    for row, pose in zip(data, seq, strict=True):
        used = set()
        for ref in refs:
            q = grid.world_xy(ref["corners_world_m"], pose).astype(np.float32)
            if not grid.contains(grid.pixels(q)).all():
                continue
            candidates = [
                (iou(np.array(s["corners_m"]), q), s)
                for s in row["slots"]
                if s["track_id"] not in used
            ]
            if not candidates:
                continue
            overlap, s = max(candidates, key=lambda pair: pair[0])
            if overlap < 0.65:
                continue
            used.add(s["track_id"])
            a = np.array(s["corners_m"])
            # 对齐参考四角的起点和绕行方向，消除不同标注顺序的影响。
            order = min(
                (np.roll(x, k, axis=0) for x in [q, q[::-1]] for k in range(4)),
                key=lambda x: np.linalg.norm(a - x),
            )
            axis = (order[2:] - order[:2]).mean(0)
            yaw = np.degrees(np.arctan2(axis[1], axis[0]))
            entries.append(
                dict(
                    frame=row["frame"],
                    track=s["track_id"],
                    reference=ref["id"],
                    label=ref["occupancy_manual"],
                    center_m=float(np.linalg.norm(a.mean(0) - q.mean(0))),
                    corner_rms_m=float(
                        np.sqrt(np.mean(np.sum((a - order) ** 2, axis=1)))
                    ),
                    yaw_deg=float(abs((yaw - s["heading_deg"] + 180) % 360 - 180)),
                    margin_m=margins(q, s, v),
                )
            )
    return entries


def summarize(runs, method):
    passed = [s for s in runs if s[method]["ok"]]
    common = [s[method] for s in passed if s["analytic"]["ok"] and s["hybrid"]["ok"]]
    return dict(
        paths=len(passed),
        fit=sum(s["fit"] for s in passed),
        robust=sum(s["robust"] for s in passed),
        paired_n=len(common),
        paired_mean_length_m=float(np.mean([s["length_m"] for s in common]))
        if common
        else None,
        paired_mean_changes=float(np.mean([s["changes"] for s in common]))
        if common
        else None,
        multi_change=sum(s[method]["changes"] >= 2 for s in passed),
        elapsed_s=sum(s[method]["ms"] for s in runs) / 1000,
        p95_ms=float(np.percentile([s[method]["ms"] for s in runs], 95))
        if runs
        else None,
    )


def evaluate(out):
    def load(path):
        return json.loads(read(ROOT / path))

    data = json.loads(read(out / "runs.json"))
    v = data["vehicle"]
    frames = load("results/occupancy/map.json")["frames"]
    seq = load("results/occupancy_input/sequence.json")["frames"]
    refs = load("config/town05_parking_slots_reference.json")["slots"]
    grid = GridSpec(100, 100, 0.2)
    stages = {}
    for name, rows in [
        ("raw", frames),
        ("temporal", refine(frames, dict(data["search"], stripe_width_m=0))),
        ("refined", data["refined"]),
    ]:
        stages[name] = quality(rows, seq, refs, grid, v)
    keys = [
        {(x["frame"], x["track"], x["reference"]) for x in group}
        for group in stages.values()
    ]
    common = set.intersection(*keys)
    location = {
        name: stats(
            [x for x in group if (x["frame"], x["track"], x["reference"]) in common]
        )
        for name, group in stages.items()
    }
    runs = data["runs"]
    summary = dict(
        observations=len(common),
        location=location,
        targets=len(runs),
        fit=sum(s["fit"] for s in runs),
        robust=sum(s["robust"] for s in runs),
    )
    by_id = {(r["frame"], r["track"]): r for r in stages["refined"]}
    for method in ["analytic", "hybrid"]:
        summary[method] = summarize(runs, method)
        selected = []
        for i in sorted({s["index"] for s in runs}):
            options = [
                s for s in runs if s["index"] == i and s["robust"] and s[method]["ok"]
            ]
            if not options:
                continue
            s = min(
                options,
                key=lambda a: a[method]["length_m"]
                + data["search"]["change_cost_m"] * a[method]["changes"],
            )
            match = by_id.get((s["frame"], s["track"]))
            selected.append(
                dict(
                    frame=s["frame"],
                    track=s["track"],
                    reference=match,
                    passes_reference=bool(
                        match["label"] == "free"
                        and match["margin_m"] >= data["parking"]["margin_m"]
                    )
                    if match
                    else None,
                )
            )
        summary[method]["selected"] = selected
    write_json(out / "localization.json", stages)
    from apa.evaluation.search_plot import render
    from apa.planning.hybrid import rollout
    from apa.planning.collision import sweep

    maps = np.load(ROOT / "results/parking/history.npy")
    summary["example"] = render(out, data, grid, maps)
    for r in runs:
        if not r["robust"] or not r["hybrid"]["ok"]:
            continue
        path = rollout(
            [v["rear_axle_x_m"], 0.0, 0.0],
            r["hybrid"]["controls"],
            v,
            data["parking"]["sample_m"],
        )
        mask = sweep(path, grid, v, data["parking"], min(data["parking"]["radii_m"]))
        occupied = (maps[r["index"]] == 2).astype(np.uint8)
        hits = int(cv2.dilate(occupied, np.ones((3, 3), np.uint8))[mask].sum())
        summary.setdefault("stress", []).append(
            dict(frame=r["frame"], track=r["track"], inflated_hits=hits)
        )
    write_json(out / "summary.json", summary)
    print(json.dumps(summary, indent=2))
