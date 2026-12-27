"""执行器阶跃、重复泊入和余量核算。仅离线评估可用车身真值。"""
import argparse
import cv2
import numpy as np
from apa.storage import ROOT, write_json, experiment
from apa.evaluation.benchmark import load, score_run
from apa.localization import rear_pose
from apa.planning.motion import footprint
from apa.planning.online import risk_goal
from apa.runtime.runner import inputs, connect, run_single
from apa.scenarios.catalog import expand

RESULTS = ROOT / "results"


def decompose(folder, snap):
    t = load(folder / "telemetry.json")
    log = t["log"]
    truth = np.asarray(t["truth"])
    summary = load(folder / "summary.json")
    first = summary["events"][0]["frame"] - log[0]["frame"]
    v = snap["config"]["rig"]
    metrics = {}
    p = snap["parameters"]["tracking"]
    # 控制在上一帧位姿上计算。单独统计执行全程和挡内连续跟踪，避免混入搜位。
    active = log[first:]
    applied = np.array([r["control"].get("steer", 0.0) for r in active])
    rates = np.abs(np.diff(applied)) / p["dt"]
    if rates.size:
        metrics["steer_peak_per_s"] = float(rates.max())
        metrics["rate_violations"] = int(np.sum(rates > p["steer_rate_s"] + 1e-9))
    pairs = [
        (i, b["requested_steer"] - a["requested_steer"])
        for i, (a, b) in enumerate(zip(active, active[1:]))
        if "requested_steer" in a and "requested_steer" in b
    ]
    if pairs:
        i, delta = max(pairs, key=lambda z: abs(z[1]))
        before, after = active[i - 1], active[i]
        metrics["largest_request_change"] = dict(
            frame=active[i + 1]["frame"],
            rate_per_s=abs(delta) / p["dt"],
            sent_rate_per_s=float(rates[i]),
            gnss=after["localization"]["gnss"],
            estimate_step_m=float(
                np.linalg.norm(np.subtract(after["pose"][:2], before["pose"][:2]))
            ),
            truth_step_m=float(
                np.linalg.norm(truth[first + i, :2] - truth[first + i - 1, :2])
            ),
        )
    metrics["near_obstacle_frames"] = sum(
        r.get("inhibit") == "NEAR_OBSTACLE" for r in log
    )

    for phase in ("FORWARD", "REVERSE"):
        rows = [r for r in log if r["phase"] == phase and "remaining" in r]
        if rows:
            metrics[phase] = dict(
                peak_mps=max(r["truth_speed_mps"] for r in rows),
                lateral_p95_m=float(
                    np.percentile([abs(r["lateral"]) for r in rows], 95)
                ),
            )
    if t["slot"] is None:
        return metrics
    slot = t["slot"]

    def gap(pose):
        return min(
            cv2.pointPolygonTest(
                np.array(slot["corners_m"], np.float32), tuple(pt), True
            )
            for pt in footprint(pose, v)
        )

    # 在同一个检测框中替换位姿。两个增量相加严格等于总余量损失，不能据此推断因果。
    goal, _ = risk_goal(slot, v)
    estimated = rear_pose(np.array(log[-1]["pose"]), np.array(log[first]["pose"]), v)
    actual = rear_pose(truth[-1], truth[first], v)
    planned, est, real = map(gap, (goal, estimated, actual))
    if not np.isclose(real, summary["margin_detected_m"], atol=1e-6):
        raise ValueError("余量坐标系不一致")
    metrics.update(
        planned_m=planned,
        estimated_m=est,
        actual_m=real,
        tracking_loss_m=planned - est,
        relative_pose_loss_m=est - real,
    )
    return metrics


def repeat():
    c = expand("nearfield")["stationary"]
    for n, mode in [
        ("repeat2", "nominal"),
        ("repeat3", "nominal"),
        ("outage", "outage"),
    ]:
        result = run_single(
            connect(c),
            RESULTS / "trials" / ("tracking-" + n),
            "nearfield",
            "stationary",
            c,
            inputs(c, "robust", localization=mode),
            "robust",
        )
        if result["status"] == "ERROR":
            raise RuntimeError(result)


def report():
    data = {}

    def add(d, snap, row, entry):
        if score_run(d, entry, snap, snap["parameters"]["tracking"]["dt"]) != row:
            raise ValueError(f"评分与遥测不符 {d}")
        if row["status"] == "ERROR":
            raise ValueError(row)
        if snap != inputs(
            load(d / "scenario.json"),
            "robust",
            localization=snap["parameters"]["localization"]["profile"],
        ):
            raise ValueError(f"采集参数与当前主线不一致，请重新运行 {d}")
        from apa.diagnostics.aisle import replay

        if not replay(d, snap)["reproduced"]:
            raise ValueError(f"规划未能复现 {d}")
        data[d.relative_to(RESULTS).as_posix()] = dict(score=row, **decompose(d, snap))

    for name in ["nearfield", "obstruction", "coverage", "visibility"]:
        batch = RESULTS / "benchmarks" / (name + "-production-robust")
        entries = load(batch / "manifest.json")["runs"]
        for row, entry in zip(
            load(batch / "scores.json")["runs"], entries, strict=True
        ):
            add(batch / row["id"], load(batch / "inputs.json"), row, entry)
    for name in ("tracking-repeat2", "tracking-repeat3", "tracking-outage"):
        d = RESULTS / "trials" / name
        add(d, load(d / "inputs.json"), load(d / "score.json"), load(d / "run.json"))
    with experiment(RESULTS / "diagnostics/tracking") as out:
        write_json(out / "metrics.json", data)
    for key, r in data.items():
        print(key, r["score"]["status"], r.get("actual_m"), r.get("FORWARD"))


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    group = parser.add_mutually_exclusive_group()
    group.add_argument("--repeat", action="store_true")
    group.add_argument("--actuator", action="store_true")
    args = parser.parse_args(argv)
    if args.actuator:
        return actuator()
    if args.repeat:
        repeat()
    report()


def actuator():
    # 使用独立空闲地图做固定输入试验，勿在闭环中引入真值反馈。
    import carla
    from apa.adapters.session import session

    with experiment(RESULTS / "diagnostics/actuator") as d:
        trials = []
        for gear, throttle in [(0, 0.28), (1, 0.28), (1, 0.18), (1, 0.25), (-1, 0.24)]:
            f = d / str(len(trials))
            f.mkdir()
            with session(
                f, expand("nearfield")["stationary"]["scene"], 0.05, substeps=16
            ) as st:
                w = st.world
                v = w.spawn_actor(
                    w.get_blueprint_library().find("vehicle.tesla.model3"),
                    carla.Transform(
                        carla.Location(-1.5, -30, 0.8), carla.Rotation(yaw=90)
                    ),
                )
                st.actors.append(v)
                rows = []
                for i in range(-65, 65):
                    th = throttle if 0 <= i < 38 else 0.0
                    steer = 0.5 if 10 <= i < 22 else 0.0
                    v.apply_control(
                        carla.VehicleControl(
                            throttle=th,
                            brake=0.75 if not th else 0.0,
                            steer=steer,
                            reverse=gear < 0,
                            manual_gear_shift=gear != 0,
                            gear=gear,
                        )
                    )
                    w.tick()
                    if i >= 0:
                        rows.append(
                            dict(
                                step=i,
                                throttle=th,
                                steer=steer,
                                left_deg=v.get_wheel_steer_angle(
                                    carla.VehicleWheelLocation.FL_Wheel
                                ),
                                gear=v.get_control().gear,
                                speed=v.get_velocity().length(),
                            )
                        )
                print(
                    gear,
                    throttle,
                    [(r["gear"], round(r["speed"], 2)) for r in rows[::5]],
                )
                trials.append(rows)
        write_json(d / "response.json", trials)
