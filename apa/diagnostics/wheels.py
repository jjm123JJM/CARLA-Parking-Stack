"""固定指令的轮转角、物理角速度与车身位移对照。"""
import argparse
import numpy as np
from apa.adapters.session import session
from apa.scenarios.catalog import expand
from apa.storage import ROOT, experiment, write_json
from apa.runtime.runner import STEP
from apa.odometry import wheel_speed


def collect(folder, scene, steps, reverse, steer, throttle):
    import carla

    with session(folder, scene, STEP, substeps=steps) as st:
        w = st.world
        v = w.spawn_actor(
            w.get_blueprint_library().find("vehicle.tesla.model3"),
            carla.Transform(carla.Location(-1.5, -30, 0.8), carla.Rotation(yaw=90)),
        )
        st.actors.append(v)
        hits = []
        sensor = w.spawn_actor(
            w.get_blueprint_library().find("sensor.other.collision"),
            carla.Transform(),
            attach_to=v,
        )
        st.actors.append(sensor)
        sensor.listen(lambda e: hits.append(e.frame))
        st.listening.append(sensor)
        loc = carla.VehicleWheelLocation
        radius = np.array([b.radius for b in v.get_physics_control().wheels[2:]]) / 100
        rows = []
        for i in range(-65, 108):
            phase = "drive" if i < 72 else "coast" if i < 92 else "brake"
            v.apply_control(
                carla.VehicleControl(
                    throttle=throttle if 0 <= i < 72 else 0.0,
                    brake=0.75 if i < 0 or i >= 92 else 0.0,
                    steer=steer,
                    reverse=reverse,
                )
            )
            frame = w.tick()
            if i < -1:
                continue
            pitch = np.array(
                [v.get_wheel_pitch_angle(j) for j in (loc.BL_Wheel, loc.BR_Wheel)]
            )
            pose = v.get_transform()
            if i >= 0:
                # 真值仅用于离线标定与评价，控制序列不依赖该值。
                speed = (pose.location - old.location).dot(
                    pose.get_forward_vector()
                ) / STEP
                rear = v.get_telemetry_data().wheels[2:]
                rows.append(
                    dict(
                        frame=frame,
                        phase=phase,
                        body=speed,
                        pitch=wheel_speed(prev, pitch, radius, STEP).tolist(),
                        omega=(radius * [b.omega for b in rear]).tolist(),
                        slip=[b.long_slip for b in rear],
                    )
                )
            old, prev = pose, pitch
        if hits:
            raise RuntimeError("标定轨迹碰撞")
        return dict(
            steps=steps,
            reverse=reverse,
            steer=steer,
            throttle=throttle,
            radius=radius.tolist(),
            rows=rows,
        )


def fit(trials):
    def samples(t):
        return np.array(
            [[r["body"], np.mean(r["pitch"]), np.mean(r["omega"])] for r in t["rows"]]
        )

    # 只使用直线倒挡驱动样本，转弯、制动与滑行不参与拟合。
    def stable(a):
        z = -a[:, 1]
        return (z >= 0.56) & (z <= 1.2) & (abs(np.diff(a[:, 0], prepend=0)) < 0.007)

    train = np.vstack(
        [
            samples(t)[:72]
            for t in trials
            if t["steps"] == 16 and t["reverse"] and not t["steer"]
        ]
    )
    train = train[stable(train)]
    coef = np.polyfit(-train[:, 1], train[:, 0] - train[:, 1], 2)
    rows = []
    for t in trials:
        a = samples(t)
        r = {k: t[k] for k in ("steps", "reverse", "steer", "throttle")}
        for phase in ("drive", "coast", "brake"):
            q = a[[x["phase"] == phase for x in t["rows"]]]
            r[phase] = dict(
                pitch_mae=float(np.mean(abs(q[:, 1] - q[:, 0]))),
                omega_mae=float(np.mean(abs(q[:, 2] - q[:, 0]))),
            )
        if t["steer"] and t["steps"] == 16:
            test = a[:72][stable(a[:72])]
            if len(test):
                err = test[:, 1] - test[:, 0]
                r["held_out"] = dict(
                    n=len(test),
                    before=float(np.mean(abs(err))),
                    after=float(np.mean(abs(err + np.polyval(coef, -test[:, 1])))),
                )
        rows.append(r)
    return dict(coefficients=coef.tolist(), train=len(train), runs=rows)


def replay(folder):
    """冻结 IMU、轮转、定位观测和驾驶指令，仅改变运动轮速是否校正。"""
    from types import SimpleNamespace as NS
    from apa.odometry import Odometry
    import json

    snap = json.loads((folder / "inputs.json").read_text(encoding="utf8"))
    data = json.loads((folder / "telemetry.json").read_text(encoding="utf8"))
    if snap.get("schema") != 1 or snap["config"]["rig"]["step_s"] != STEP:
        raise ValueError("历史数据只保留已有结论，轮速重放需要当前格式的闭环采集")
    cfg = snap["parameters"]["localization"]
    truth = np.asarray(data["truth"])
    delta = np.diff(truth[:, :2], axis=0, prepend=truth[:1, :2]) / STEP
    speed = np.sum(delta * np.c_[np.cos(truth[:, 2]), np.sin(truth[:, 2])], axis=1)
    result = {}
    for use in [False, True]:
        nav = Odometry(
            lambda r, t: (None if r["xy"] is None else np.array(r["xy"]), r["gnss"]),
            snap["config"]["rig"],
            cfg,
        )
        poses = []
        for row in data["log"]:
            r = row["localization"]
            imu = NS(
                timestamp=r["stamp_s"],
                compass=r["yaw_rad"] + np.pi / 2,
                gyroscope=NS(z=r["gyro_rad_s"]),
                accelerometer=NS(x=r["ax_mps2"], y=r["ay_mps2"]),
            )
            pose, _ = nav.update(
                r,
                imu,
                (*r["wheels_mps"], r["steer_rad"]),
                row["control"],
                use_rolling=use,
            )
            poses.append([*pose, nav.x[3], nav.sigma])
        a = np.array(poses)
        result["fusion" if use else "without_rolling"] = dict(
            position_p95_m=float(
                np.percentile(np.linalg.norm(a[:, :2] - truth[:, :2], axis=1), 95)
            ),
            speed_mae=float(np.mean(abs(a[:, 3] - speed))),
            peak_sigma=float(max(a[:, 4])),
        )
    d = [r["localization"] for r in data["log"]]
    mask = np.array([r["wheel_used"] and r["wheel_source"] == "calibrated" for r in d])
    if mask.any():
        result["calibrated"] = dict(
            n=int(mask.sum()),
            raw_mae=float(
                np.mean(
                    abs(
                        np.array([np.mean(r["wheels_mps"]) for r in d])[mask]
                        - speed[mask]
                    )
                )
            ),
            corrected_mae=float(
                np.mean(
                    abs(
                        np.array([r["wheel_observation"] for r in d], float)[mask]
                        - speed[mask]
                    )
                )
            ),
        )
    return result


def closed_loop():
    """复用在线内核和评分器，隔离专项数据，避免覆盖此前定位对照。"""
    from apa.runtime.runner import inputs, connect, run_single

    for suite, key in (("nearfield", "stationary"), ("coverage", "partial")):
        case = expand(suite)[key]
        profiles = (
            ("nominal", "outage", "multipath")
            if key == "stationary"
            else ("nominal", "outage")
        )
        for profile in profiles:
            snap = inputs(case, "robust", localization=profile)
            result = run_single(
                connect(case),
                ROOT / "results/trials" / f"wheel-{key}-{profile}",
                suite,
                key,
                case,
                snap,
                "robust",
            )
            if result["status"] == "ERROR":
                raise RuntimeError(result)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument("--replay", type=str, nargs="+")
    modes.add_argument("--closed-loop", action="store_true")
    args = parser.parse_args(argv)
    if args.closed_loop:
        return closed_loop()
    if args.replay:
        results = {name: replay(ROOT / name) for name in args.replay}
        print(results)
        out = ROOT / "results/diagnostics"
        out.mkdir(parents=True, exist_ok=True)
        write_json(out / "wheel_replay.json", results)
        return
    scene = expand("coverage")["partial"]["scene"]
    with experiment(ROOT / "results/diagnostics/wheels") as folder:
        trials = []
        for steps in [5, 10, 16]:
            conditions = [
                (False, 0.0, 0.26),
                (True, 0.0, 0.18),
                (True, 0.5, 0.18),
                (True, -0.5, 0.21),
            ]
            if steps == 16:
                conditions.extend(
                    (True, 0.0, a) for a in [0.12, 0.15, 0.16, 0.2, 0.22, 0.24, 0.28]
                )
            for rev, steer, throttle in conditions:
                path = folder / str(len(trials))
                path.mkdir()
                trials.append(collect(path, scene, steps, rev, steer, throttle))
        write_json(folder / "measurements.json", trials)
        write_json(folder / "summary.json", fit(trials))
