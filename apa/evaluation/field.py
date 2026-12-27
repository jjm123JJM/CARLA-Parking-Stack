"""闭环记录的分阶段测量。首次规划与实际终态分开，保留所有拒绝与错误。"""
from collections import Counter
import numpy as np
from apa.evaluation.slots import ordered
from apa.evaluation.benchmark import load, score
from apa.evaluation.stress import (
    matches,
    eligible,
    camera_replay,
    lidar_replay,
    localization_replay,
    terminal_sensitivity,
)
from apa.contracts import GridSpec
from apa.localization import rot, local
from apa.planning.online import choose, risk_goal
from apa.perception.refine import estimate


def geometry_metrics(refs, pairs, truth, rig, settings):
    # 统计参考目标和候选一对一匹配。两排角点顺序需先对齐。
    rows = []
    for i, r in enumerate(refs):
        row = dict(id=r["id"], state=r["state"], observed="miss")
        if i in pairs:
            s, overlap = pairs[i]
            quad = np.array(s["corners_m"]) @ rot(truth[2]) + truth[:2]
            goal = ordered(r["corners"], -1.5)
            if quad[0, 1] > quad[1, 1]:
                quad = quad[[1, 0, 3, 2]]
            a, b = [q[1] - q[0] for q in (quad, goal)]
            angle = np.degrees(np.arctan2(a[0] * b[1] - a[1] * b[0], a @ b))
            _, slack = risk_goal(s, rig)
            if slack is None:
                slack = min(
                    s["depth_m"] / 2 - rig["body_extent"][0],
                    s["width_m"] / 2 - rig["body_extent"][1],
                ) - max(s["scatter_xy_m"])
            row.update(
                observed=s["occupancy"],
                track=s["track_id"],
                iou=overlap,
                entry_m=float(np.linalg.norm((quad - goal)[:2].mean(0))),
                corner_m=float(np.mean(np.linalg.norm(quad - goal, axis=1))),
                angle_deg=abs(float(angle)),
                depth_bias_m=s["depth_m"] - float(np.linalg.norm(goal[3] - goal[0])),
                margin_delta_m=float(slack - settings["margin_m"]),
            )
        rows.append(row)
    return rows


def stage(row, reasons):
    if row["status"] == "ERROR":
        return "execution"
    if row["status"] == "PASS":
        return row["outcome"]
    if row.get("outcome") != "NO_TARGET":
        return "terminal"
    if not reasons:
        return "no_free"
    for key in ("sweep", "outside", "smooth", "search", "margin"):
        if reasons.get(key):
            return key
    return "unclassified"


def inspect(d, manifest, snap, entry, refs, seed):
    key = entry["id"]
    f = d / key
    cfg, params = snap["config"], snap["parameters"]
    rig = cfg["rig"]
    grid = GridSpec(**cfg["fusion"]["grid"])
    s = score(d, entry, snap, manifest["step_s"])
    s.update(
        suite=manifest["suite"],
        variant=manifest["variant"],
        session=entry["session"],
        case=key[:-3],
        clean=entry["clean"],
    )
    decisions = load(f / "decisions.json")[0] if (f / "decisions.json").exists() else {}
    reasons = Counter("sweep" if isinstance(v, list) else v for v in decisions.values())
    s.update(
        stage=stage(s, reasons),
        free_candidates=len(decisions),
        accepted=reasons["ok"],
        reasons=dict(reasons),
    )
    if not (f / "telemetry.json").exists():
        return s
    telemetry = load(f / "telemetry.json")
    events = load(f / "summary.json")["events"]
    logs = telemetry["log"]
    start = events[0]["frame"] - logs[0]["frame"]
    origin = np.array(telemetry["truth"][start])
    # 相对默认通道测量残余偏移，勿在每个偏移场景内重新归零。
    rel = local(origin, np.array([-1.5, -37.5, np.pi / 2]))
    s.update(
        search_end_lateral_m=float(rel[1]),
        search_end_yaw_deg=float(np.degrees(rel[2])),
        intervention_triggered=any(e["name"] in ("BLOCK", "CROSSING") for e in events),
    )
    lateral = [abs(r["lateral"]) for r in logs if "lateral" in r]
    if lateral:
        s.update(tracking_p95_m=float(np.percentile(lateral, 95)))
    refs_here = eligible(refs, origin, grid)
    slots = load(f / "candidates.json")
    pairs = matches(refs_here, slots, origin)
    s["detected"] = len(slots)
    s["slots"] = geometry_metrics(refs_here, pairs, origin, rig, params["parking"])
    scenario = load(f / "scenario.json")
    if s.get("reference"):
        ref = next(r for r in snap["reference"]["slots"] if r["id"] == s["reference"])
        s["sensitivity"] = terminal_sensitivity(telemetry, rig, ref, scenario["limits"])
    s["localization"] = localization_replay(
        telemetry, manifest["step_s"], rig, scenario["limits"], seed, start
    )
    # 使用搜位阶段最后一组真实同步帧，不能拿停车后的下一阶段图像倒推。
    files = sorted(
        (f / "samples").glob("*.npz"), key=lambda p: int(p.stem), reverse=True
    )
    for path in files:
        if int(path.stem) > events[0]["frame"]:
            continue
        with np.load(path) as data:
            if str(data["phase"]) != "SEARCH":
                continue
            s["stress_frame"] = int(path.stem)
            s["camera"] = camera_replay(
                data,
                load(path.parent / "calibration.json"),
                grid,
                rig,
                params["slots"],
                refs,
            )
            s["lidar"] = lidar_replay(data, rig, params["occupancy"], refs, seed)
            break
    if "camera" not in s:
        raise ValueError(f"无搜位关键帧 {key}")
    return s


def ablate(f, snap, robust):
    """相同 baseline 输入，只切换末段边界、风险扣减及排序，重算首个目标。"""
    p = snap["parameters"]
    grid = GridSpec(**snap["config"]["fusion"]["grid"])
    with np.load(f / "views.npz") as a:
        refined, _ = estimate(
            load(f / "slots.json"),
            list(zip(a["bgr"], a["valid"], strict=True)),
            grid,
            dict(p, robust=robust),
        )
    fixed = [{k: v for k, v in s.items() if k != "edge_risk_m"} for s in refined]
    out = {}
    for name, slots, weight in (
        ("original", load(f / "candidates.json"), 0),
        ("edges", fixed, 0),
        ("risk", refined, 0),
        ("rank", refined, robust["risk_weight"]),
    ):
        choice, reasons = choose(
            slots,
            np.load(f / "map.npy"),
            GridSpec(400, 400, 0.05),
            snap["config"]["rig"],
            dict(p["parking"], risk_weight=weight, aisle=p["aisle"], observed=slots),
            p["search"],
            p["tracking"],
        )
        if (
            name == "original"
            and {str(k): v for k, v in reasons.items()} != load(f / "decisions.json")[0]
        ):
            raise ValueError(f"回放与原始规划不一致 {f}")
        out[name] = dict(
            selected=choice[1] if choice else None,
            accepted=sum(v == "ok" for v in reasons.values()),
            margin=sum(v == "margin" for v in reasons.values()),
        )
    return out
