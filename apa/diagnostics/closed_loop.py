"""基于同一会话的离线地图与规划结果，在线验证 CARLA 跟踪控制。"""
import json
import numpy as np
from apa.storage import ROOT, experiment, read, write_json
from apa.planning.profile import profile
from apa.planning.collision import sweep
from apa.mapping.dense import dense
from apa.scenarios.catalog import record
from apa.evaluation.benchmark import terminal_checks
from apa.adapters.sequence import scan_at
from apa.evaluation.closed_loop import grade, movie, actual_sweep, curves


def main(argv=None):
    import argparse

    argparse.ArgumentParser(description=__doc__).parse_args(argv)

    def load(name):
        return json.loads(read(ROOT / name))

    d = load("results/comparison/runs.json")
    m = load("results/occupancy/map.json")
    seq = load("results/occupancy_input/sequence.json")
    if not d["session"] == seq["session"] == m["session"]:
        raise ValueError("序列不匹配")
    candidates = [
        s
        for s in d["runs"]
        if s["robust"] and s["hybrid"]["ok"] and s["hybrid"]["changes"] == 1
    ]
    if not candidates:
        raise RuntimeError("没有通过几何筛选的一次换挡路径")
    case = min(candidates, key=lambda a: a["hybrid"]["length_m"])
    i = case["index"]
    origin = seq["frames"][i]
    if origin["frame"] != case["frame"]:
        raise ValueError("目标错帧")
    v = d["vehicle"]
    p = load("config/tracking.json")
    g, c, inferred, offsets = dense(
        ROOT / "results/occupancy_input",
        seq,
        m["frames"],
        i,
        v,
        p,
        m["params"],
        scan_at,
    )
    plan = profile(case, v, p)
    path = np.vstack([s["pose"] for s in plan])

    def check(track):
        mask = sweep(track, g, v, dict(sample_m=p["step_m"], margin_m=p["margin_m"]), 3)
        if mask is None:
            raise RuntimeError("轨迹超出地图")
        return dict(
            total=int(mask.sum()),
            occupied=int((c[mask] == 2).sum()),
            unknown=int((c[mask] == 0).sum()),
            inferred=int(inferred[mask].sum()),
        )

    planned = check(path)
    if planned["occupied"] or planned["unknown"]:
        raise RuntimeError("平滑后扫掠未通过")
    from apa.adapters.parking_loop import run

    with experiment(ROOT / "results/closed_loop") as out:
        images = {}
        log = run(out, load("config/town05_parking.json"), origin, v, p, plan, images)
        write_json(out / "log.json", log)
        np.savez_compressed(out / "grid.npz", cells=c, inferred=inferred)
        write_json(
            out / "trajectory.json",
            [
                {
                    k: a.tolist() if isinstance(a, np.ndarray) else a
                    for k, a in s.items()
                }
                for s in plan
            ],
        )
        slot = next(
            s for s in d["refined"][i]["slots"] if s["track_id"] == case["track"]
        )
        report = grade(
            log,
            np.array(case["goal"]),
            v,
            origin,
            load("config/town05_parking_slots_reference.json")["slots"],
            slot,
        )
        report.update(
            session=d["session"],
            frame=case["frame"],
            track=case["track"],
            params=p,
            scans=len(offsets),
            planned=planned,
            duration_s=(log["end_frame"] - log["rows"][0]["frame"]) * p["dt"],
            lengths_m=[s["s"][-1] for s in plan],
        )
        report["actual"] = actual_sweep(log, c, g, v, p)
        report["perturbations"] = []
        if log["status"] == "complete" and not log["collisions"]:
            for offset in [-0.05, 0.05]:
                sub = out / ("left" if offset < 0 else "right")
                sub.mkdir()
                test = run(
                    sub,
                    load("config/town05_parking.json"),
                    origin,
                    v,
                    p,
                    plan,
                    offset_m=offset,
                )
                write_json(sub / "log.json", test)
                score = grade(
                    test,
                    np.array(case["goal"]),
                    v,
                    origin,
                    load("config/town05_parking_slots_reference.json")["slots"],
                    slot,
                )
                score.update(offset_m=offset, actual=actual_sweep(test, c, g, v, p))
                report["perturbations"].append(score)
        report["passed"] = bool(
            report["status"] == "complete"
            and not report["collisions"]
            and report["actual"].get("hits", 1) == 0
            and report["actual"].get("unknown", 1) == 0
            and all(
                terminal_checks(
                    record("templates", "reverse")["limits"],
                    report["speed_end"],
                    report["position_error_m"],
                    report["yaw_error_deg"],
                    report.get("min_margin_m", -1),
                ).values()
            )
        )
        write_json(out / "summary.json", report)
        print(report, flush=True)
        curves(out, log, p["dt"])
        movie(out, images, log, g, c, plan, v, p)
    if not report["passed"]:
        raise SystemExit(1)
