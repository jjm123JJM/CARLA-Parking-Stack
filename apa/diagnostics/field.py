"""原生与起点扰动套件的离线数据集、单因素回放与成对统计。"""
import argparse
import csv
import json
from collections import Counter
import numpy as np
from apa.diagnostics.dataset import aisle_labels, index
from apa.evaluation.benchmark import clean, load, summarize
from apa.evaluation.field import inspect, ablate
from apa.evaluation.slots import ordered
from apa.evaluation.stress import map_replay
from apa.scenarios.catalog import expand
from apa.runtime.runner import VARIANTS, STEP, inputs
from apa.storage import ROOT, experiment, write_json

BENCH = ROOT / "results/benchmarks"
OUT = ROOT / "results/field"
SUITES = ("native", "offsets")


def batch(suite, mode):
    name = suite + ("-robust" if mode == "robust" else "")
    d = BENCH / name
    m = load(d / "manifest.json")
    snap = load(d / "inputs.json")
    cases = expand(suite)
    expected = {f"{k}_{i:02}": c for k, c in cases.items() for i in range(1, 4)}
    if (
        m.get("aborted")
        or m["suite"] != suite
        or m["variant"] != mode
        or m["repeat"] != 3
        or m["step_s"] != STEP
        or m.get("collection", {}).get("schema") != 1
        or m["planned"] != len(expected)
        or [e["id"] for e in m["runs"]] != list(expected)
    ):
        raise ValueError(f"缺少完整的三次采集 {name}")
    current = inputs(next(iter(cases.values())), mode, rig="roof")
    # 历史采集只核查仍用于还原传感器和车辆的配置，规划配置按会话留存。
    current = json.loads(json.dumps(current))
    if "robust" in snap["parameters"]:
        old = snap["parameters"]["robust"]
        if {
            k: v for k, v in current["parameters"]["robust"].items() if k != "orient"
        } != {k: v for k, v in old.items() if k != "orient"}:
            raise ValueError("边界参数与历史记录不同")
    if any(snap[k] != current[k] for k in ("config", "reference")) or any(
        snap["parameters"][k] != v
        for k, v in current["parameters"].items()
        if k not in ("aisle", "search", "nearfield", "robust")
    ):
        raise ValueError("回放配置与运行记录不同")
    for e in m["runs"]:
        f = d / e["id"]
        if not e["clean"] or not clean(load(f / "cleanup.json")):
            raise ValueError(f"清理失败 {f}")
        if load(f / "scenario.json") != expected[e["id"]]:
            raise ValueError(f"场景不一致 {f}")
    return d, m, snap


def review(suite, mode):
    d, m, snap = batch(suite, mode)
    labels = aisle_labels()
    cfg = load(BENCH / (suite + "-robust") / "inputs.json")["parameters"]["robust"]
    previous = OUT / d.name / "review.json"
    historical = "aisle" not in snap["parameters"]
    saved = (
        {r["session"]: r["ablation"] for r in load(previous)["rows"] if "ablation" in r}
        if historical and previous.exists()
        else {}
    )
    with experiment(OUT / d.name) as out:
        stats = index(BENCH, [(d, m, snap)], out)
        rows = []
        for i, e in enumerate(m["runs"]):
            print(d.name, e["id"], flush=True)
            r = inspect(
                d, m, snap, e, labels["slots"], 1000 + 100 * SUITES.index(suite) + i
            )
            if mode == "baseline" and not e["error"]:
                if not historical:
                    r["ablation"] = ablate(d / e["id"], snap, cfg)
                elif e["session"] in saved:
                    # 不能用今天的规划器伪造旧版消融，缺少同会话记录时留空。
                    r["ablation"] = saved[e["session"]]
            rows.append(r)
        write_json(
            out / "review.json",
            dict(
                rows=rows,
                stats=stats,
                collection=m["collection"],
                labels=labels,
                robust=cfg,
            ),
        )
        print(d.name, stats, flush=True)


def aggregate(rows):
    scores = summarize(rows, len(rows))
    pairs = [s for r in rows for s in r.get("slots", [])]
    hits = [s for s in pairs if s["observed"] != "miss"]

    def avg(key):
        return float(np.mean([s[key] for s in hits])) if hits else None

    detected = sum(r.get("detected", 0) for r in rows)
    scores.update(
        eligible=len(pairs),
        matched=len(hits),
        detected=detected,
        recall=len(hits) / len(pairs) if pairs else None,
        match_fraction=len(hits) / detected if detected else None,
        occupancy_unknown=sum(s["observed"] == "unknown" for s in pairs),
        free=sum(s["state"] == "free" for s in pairs),
        correct_free=sum(s["observed"] == s["state"] == "free" for s in pairs),
        false_free=sum(
            s["observed"] == "free" and s["state"] == "occupied" for s in pairs
        ),
        mean_iou=avg("iou"),
        mean_entry_m=avg("entry_m"),
        mean_corner_m=avg("corner_m"),
        mean_angle_deg=avg("angle_deg"),
        stages=dict(Counter(r["stage"] for r in rows)),
    )
    for key in [
        "seconds",
        "wall_s",
        "position_m",
        "heading_deg",
        "axis_deg",
        "tracking_p95_m",
        "planning_ms",
        "margin_m",
        "response_s",
        "raw_side_deg",
        "fit_entry_deg",
        "search_end_lateral_m",
        "search_end_yaw_deg",
    ]:
        a = [r[key] for r in rows if key in r]
        if a:
            scores[key] = dict(
                n=len(a), median=float(np.median(a)), max=max(a), min=min(a)
            )
    for key in ("sweep_rejected", "unknown_only", "with_obstacle"):
        scores[key] = sum(r.get(key, 0) for r in rows)
    scores["triggered"] = sum(bool(r.get("intervention_triggered")) for r in rows)
    return scores


def grouped(rows, field, keys):
    groups = {}
    for r in rows:
        for x in r.get(field, []):
            groups.setdefault(tuple(x[k] for k in keys), []).append(x)
    for key, xs in groups.items():
        yield dict(zip(keys, key)), xs


def stress_stats(rows):
    camera, lidar, nav = [], [], []
    for k, xs in grouped(rows, "camera", ["gain", "pitch_deg"]):
        a = {
            f: sum(x[f] for x in xs)
            for f in ["eligible", "hits", "detections", "iou_sum"]
        }
        camera.append(dict(**k, **a, empty=sum(x["hits"] == 0 for x in xs), n=len(xs)))
    for k, xs in grouped(rows, "lidar", ["drop"]):
        lidar.append(
            dict(
                **k,
                **{
                    f: sum(x[f] for x in xs)
                    for f in [
                        "free",
                        "occupied",
                        "free_support",
                        "occupied_support",
                        "false_free",
                    ]
                },
            )
        )
    for k, xs in grouped(rows, "localization", ["model", "level"]):
        nav.append(
            dict(
                **k,
                n=len(xs),
                overspeed=sum(x["overspeed"] for x in xs),
                outside=sum(x["budget_exceeded"] for x in xs),
                **{
                    f: float(np.median([x[f] for x in xs]))
                    for f in [
                        "rear_p95_m",
                        "position_rmse_m",
                        "relative_rmse_m",
                        "speed_peak",
                    ]
                },
            )
        )
    maps = []
    for k, xs in grouped(rows, "map_stress", ["model", "level"]):
        valid = [x["obstacle_iou"] for x in xs if x["obstacle_iou"] is not None]
        maps.append(
            dict(
                **k,
                median_iou=float(np.median(valid)) if valid else None,
                flipped=sum(x["obstacle_to_free"] for x in xs),
                occupied=sum(x["occupied"] for x in xs),
                changed_median=float(np.median([x["changed_cells"] for x in xs])),
            )
        )
    return dict(camera=camera, lidar=lidar, localization=nav, maps=maps)


def decision_stats(rows):
    """同一个会话内部对比选择编号，避免跨会话混淆跟踪编号。"""
    group = [r["ablation"] for r in rows if "ablation" in r]
    result = {}
    prior = None
    for key in ("original", "edges", "risk", "rank"):
        result[key] = dict(
            n=len(group),
            solved=sum(a[key]["selected"] is not None for a in group),
            accepted=sum(a[key]["accepted"] for a in group),
            margin=sum(a[key]["margin"] for a in group),
            changed=None
            if prior is None
            else sum(a[key]["selected"] != a[prior]["selected"] for a in group),
        )
        prior = key
    return result


def axis_errors(folder, row, labels):
    """在相同跟踪编号上比较侧线方向，区分初检斜率与拟合强制轴对齐。"""
    raw = load(folder / "slots.json")[-1]
    tele = load(folder / "telemetry.json")
    start = tele["log"][0]["frame"]
    idx = raw["sensor_frame"] - start
    if idx < 0 or tele["log"][idx]["frame"] != raw["sensor_frame"]:
        raise ValueError("初检与拍摄帧不匹配")
    sensor_yaw = tele["truth"][idx][2]
    reference = {s["id"]: ordered(s["corners"], -1.5) for s in labels["slots"]}
    headings = {s["track_id"]: s["heading_deg"] for s in raw["slots"]}
    errors = []
    for s in row["slots"]:
        if s["observed"] == "miss":
            continue
        q = reference[s["id"]]
        angle = np.degrees(np.arctan2(*(q[3] - q[0])[::-1]))
        # 方向按无向直线比较，允许相差 180 度。
        raw_angle = headings[s["track"]] + np.degrees(sensor_yaw)
        errors.append(abs((raw_angle - angle + 90) % 180 - 90))
    if errors:
        row["raw_side_deg"] = float(np.mean(errors))
        row["fit_entry_deg"] = float(
            np.mean([s["angle_deg"] for s in row["slots"] if "angle_deg" in s])
        )


def sweep_stats(decisions):
    # sweep 复核返回未知、空闲、占用三类计数。保留未知与确有占用的区别。
    blocks = [v for v in decisions.values() if isinstance(v, list)]
    return dict(
        sweep_rejected=len(blocks),
        unknown_only=sum(occ == 0 and unknown > 0 for unknown, _, occ in blocks),
        with_obstacle=sum(occ > 0 for _, _, occ in blocks),
        min_unknown_only=min((u for u, _, occ in blocks if not occ), default=None),
    )


def combine():
    from apa.evaluation.field_report import render

    rows, sessions, reviews = [], set(), {}
    labels = aisle_labels()
    versions = set()
    calibration = None
    for suite in SUITES:
        for mode in VARIANTS:
            d, m, snap = batch(suite, mode)
            current = load(d / m["runs"][0]["id"] / "samples/calibration.json")
            if calibration is not None and calibration != current:
                raise ValueError("跨批次相机标定变化")
            calibration = current
            versions.add((m["server"], m["client"]))
            review_data = load(OUT / d.name / "review.json")
            cfg = load(BENCH / (suite + "-robust") / "inputs.json")["parameters"][
                "robust"
            ]
            if (
                review_data["labels"] != labels
                or review_data["collection"] != m["collection"]
                or review_data["robust"] != cfg
            ):
                raise ValueError("离线标注或参数已更新")
            runs = review_data["rows"]
            saved = load(d / "scores.json")["runs"]
            if len(saved) != len(runs):
                raise ValueError("不完整的评分")
            for r, e, v in zip(runs, m["runs"], saved, strict=True):
                if (
                    r["session"] in sessions
                    or r["session"] != e["session"]
                    or r["id"] != v["id"]
                    or r["status"] != v["status"]
                ):
                    raise ValueError("旧会话或重复记录")
                sessions.add(r["session"])
            for i, r in enumerate(runs):
                f = d / r["id"]
                if not (f / "map.npy").exists():
                    continue
                axis_errors(f, r, labels)
                r.update(sweep_stats(load(f / "decisions.json")[0]))
                start = load(f / "summary.json")["events"][0]["frame"]
                r["map_stress"] = map_replay(
                    f, start, snap, 1000 + 100 * SUITES.index(suite) + i
                )
            reviews[d.name] = review_data["stats"]
            rows.extend(runs)
    if len(versions) != 1 or len(sessions) != 48:
        raise ValueError("场景数量或服务端版本不符")
    by_case = {}
    for r in rows:
        by_case.setdefault(r["case"], {}).setdefault(r["variant"], []).append(r)
    summary = dict(
        dataset={
            k: sum(v[k] for v in reviews.values())
            for k in ["frames", "rgb", "points", "search", "sessions"]
        },
        batches=reviews,
        stress=stress_stats(rows),
        ablation=decision_stats(rows),
        variants={
            v: aggregate([r for r in rows if r["variant"] == v]) for v in VARIANTS
        },
        cases={
            k: {v: aggregate(x) for v, x in modes.items()}
            for k, modes in by_case.items()
        },
    )
    # 重读同一张俯视图的差异是标注敏感性，不能解释为绝对真值精度。
    old = snap["reference"]["slots"]
    coords = {s["id"]: ordered(s["corners"], -1.5) for s in labels["slots"]}
    delta = np.vstack([coords[s["id"]] - ordered(s["corners"], -1.5) for s in old])
    summary["annotation_delta_m"] = np.linalg.norm(delta, axis=1).tolist()
    with experiment(OUT / "report") as out:
        write_json(out / "summary.json", summary)
        write_json(
            out / "map_stress.json",
            [dict(session=r["session"], maps=r.get("map_stress", [])) for r in rows],
        )
        write_json(out / "labels.json", labels)
        flat = [
            {k: v for k, v in r.items() if not isinstance(v, (dict, list))}
            for r in rows
        ]
        with (out / "runs.csv").open("w", encoding="utf-8-sig", newline="") as stream:
            table = csv.DictWriter(
                stream, fieldnames=list(dict.fromkeys(k for r in flat for k in r))
            )
            table.writeheader()
            table.writerows(flat)
        with (out / "index.jsonl").open("wb") as stream:
            import hashlib

            for name, stats in reviews.items():
                data = (OUT / name / "index.jsonl").read_bytes()
                if hashlib.sha256(data).hexdigest() != stats["index_sha256"]:
                    raise ValueError("样本索引不一致")
                stream.write(data)
        from apa.diagnostics.preview import preview

        preview(out, BENCH)
        render(out, summary, rows)
    print(summary["dataset"])


def main(argv=None):
    parser = argparse.ArgumentParser()
    parser.add_argument("--suite", choices=SUITES)
    parser.add_argument("--variant", choices=VARIANTS)
    parser.add_argument("--combine", action="store_true")
    args = parser.parse_args(argv)
    if args.combine:
        if args.suite or args.variant:
            parser.error("汇总时不选择单批")
        return combine()
    for suite in (args.suite,) if args.suite else SUITES:
        for mode in (args.variant,) if args.variant else VARIANTS:
            review(suite, mode)
    if not args.suite and not args.variant:
        combine()
