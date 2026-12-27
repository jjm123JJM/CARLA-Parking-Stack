"""基于同一会话的离线地图与规划结果，在线验证 CARLA 跟踪控制。"""
import json
import numpy as np
from apa.storage import ROOT, experiment, read, write_json
from apa.diagnostics.aisle import recorded_plan
from apa.planning.collision import sweep
from apa.contracts import GridSpec
from apa.planning.online import risk_goal
from apa.evaluation.benchmark import terminal_checks
from apa.runtime.runner import inputs
from apa.evaluation.closed_loop import grade, movie, actual_sweep, curves


def main(argv=None):
    import argparse

    argparse.ArgumentParser(description=__doc__).parse_args(argv)

    def load(name):
        return json.loads(read(ROOT / name))

    # 使用主线静止任务实际下发的轨迹，固定地图并用仿真位姿隔离控制误差。
    batch = "results/benchmarks/nearfield-production-robust/"
    folder = batch + "stationary_01/"
    scenario = load(folder + "scenario.json")
    snap = load(batch + "inputs.json")
    if inputs(scenario, "robust") != snap:
        raise ValueError("请先重采当前近场批次")
    scene = scenario["scene"]
    origin = scene["ego_spawn"]
    frame = load(folder + "summary.json")["events"][0]["frame"]
    slot, plan = recorded_plan(ROOT / folder, frame)
    v = snap["config"]["rig"]
    p = snap["parameters"]["tracking"]
    substeps = snap["parameters"]["localization"]["physics_substeps"]
    goal = risk_goal(slot, v)[0]
    g = GridSpec(400, 400, p["cell_m"])
    c = np.load(ROOT / folder / "map.npy")
    with np.load(ROOT / folder / "evidence.npz") as layers:
        inferred = layers["inferred"]
    path = np.vstack([s["pose"] for s in plan])
    refs = [
        dict(id=r["id"], corners_world_m=r["corners"])
        for r in snap["reference"]["slots"]
    ]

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
        log = run(out, scene, origin, v, p, plan, images, substeps=substeps)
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
        report = grade(
            log,
            goal,
            v,
            origin,
            refs,
            slot,
        )
        report.update(
            session=next(
                e["session"]
                for e in load(batch + "manifest.json")["runs"]
                if e["id"] == "stationary_01"
            ),
            frame=frame,
            track=slot["track_id"],
            params=p,
            substeps=substeps,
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
                    scene,
                    origin,
                    v,
                    p,
                    plan,
                    offset_m=offset,
                    substeps=substeps,
                )
                write_json(sub / "log.json", test)
                score = grade(
                    test,
                    goal,
                    v,
                    origin,
                    refs,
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
                    scenario["limits"],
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
