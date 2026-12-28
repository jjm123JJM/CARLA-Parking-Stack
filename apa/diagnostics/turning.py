"""在空闲仿真中测量低速满舵后轴轨迹，记录原始测量以便复核。"""
import carla, json
import numpy as np
from apa.adapters.session import session
from apa.resources import CONFIG
from apa.storage import ROOT, experiment, read, write_json
from apa.geometry import wheelbase_m


def trial(folder, scene, v, reverse, steer):
    with session(folder, scene, 0.05) as st:
        w = st.world
        a = scene["ego_spawn"]
        car = w.spawn_actor(
            w.get_blueprint_library().find(v["vehicle"]),
            carla.Transform(
                carla.Location(a["x"], a["y"], a["z"]), carla.Rotation(yaw=a["yaw_deg"])
            ),
        )
        st.actors.append(car)
        sensor = w.spawn_actor(
            w.get_blueprint_library().find("sensor.other.collision"),
            carla.Transform(),
            attach_to=car,
        )
        st.actors.append(sensor)
        hits = []
        sensor.listen(lambda e: hits.append(e.frame))
        st.listening.append(sensor)
        for _ in range(60):
            car.apply_control(
                carla.VehicleControl(brake=1, reverse=reverse, steer=steer)
            )
            w.tick()
        if hits or car.get_velocity().length() > 0.05:
            raise RuntimeError("起始条件无效")
        wheels = car.get_physics_control().wheels
        samples = []
        for _ in range(160):
            speed = car.get_velocity().length()
            car.apply_control(
                carla.VehicleControl(
                    steer=steer,
                    reverse=reverse,
                    throttle=float(np.clip(0.16 + 0.35 * (1 - speed), 0, 0.4)),
                    brake=float(np.clip(0.4 * (speed - 1), 0, 0.4)),
                )
            )
            w.tick()
            t = car.get_transform()
            xy = t.transform(carla.Location(x=v["rear_axle_x_m"]))
            samples.append([xy.x, xy.y, t.rotation.yaw, speed])
            if hits or speed > 2.5:
                raise RuntimeError("转向试验超出边界")
            if np.linalg.norm(np.subtract(samples[-1][:2], samples[0][:2])) >= 1.15:
                break
        for _ in range(12):
            car.apply_control(carla.VehicleControl(brake=1, reverse=reverse))
            w.tick()
        if hits:
            raise RuntimeError("发生碰撞")
        points = np.array(samples)
        ds = np.linalg.norm(np.diff(points[:, :2], axis=0), axis=1)
        angle = np.diff(np.unwrap(np.radians(points[:, 2])))
        # 剔除启动段，基于弧长与航向变化估计等效转角。
        use = ds.cumsum() > 0.35
        if ds.sum() < 1.1 or abs(angle[use].sum()) < 0.02:
            raise RuntimeError("有效轨迹不足")
        radius = float(ds[use].sum() / abs(angle[use].sum()))
        return dict(
            reverse=reverse,
            steer=steer,
            radius_m=radius,
            effective_deg=float(np.degrees(np.arctan(wheelbase_m(v) / radius))),
            wheel_limits_deg=[x.max_steer_angle for x in wheels],
            samples=samples,
        )


def main(argv=None):
    import argparse

    argparse.ArgumentParser(description=__doc__).parse_args(argv)
    scene = json.loads(read(CONFIG / "town05_parking.json"))
    v = json.loads(read(CONFIG / "vehicles/model3.json"))
    with experiment(ROOT / "results/turning") as folder:
        trials = []
        for rev in [False, True]:
            for sign in [1, -1]:
                sub = folder / str(len(trials))
                sub.mkdir()
                result = trial(sub, scene, v, rev, sign)
                trials.append(result)
                print(
                    rev,
                    sign,
                    result["radius_m"],
                    result["effective_deg"],
                    result["wheel_limits_deg"],
                )
        write_json(folder / "measurements.json", dict(vehicle=v, trials=trials))
