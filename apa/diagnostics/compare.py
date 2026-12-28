"""固定相同地图和目标，比较解析模板与 Hybrid A*，再独立核对参考。"""
import json, time
import cv2
import numpy as np
from apa.resources import CONFIG
from apa.storage import ROOT, read, experiment, write_json
from apa.contracts import GridSpec
from apa.perception.refine import refine
from apa.planning.hybrid import rollout, search, wrap, cost
from apa.planning.motion import footprint, goal, maneuver
from apa.planning.collision import sweep
from apa.geometry import wheelbase_m


def compare(target, cells, g, v, p, cfg):
    start = np.array([v["rear_axle_x_m"], 0.0, 0.0])
    r = min(p["radii_m"])

    def valid(commands):
        track = rollout(start, commands, v, p["sample_m"])
        if (
            np.linalg.norm(track[-1, :2] - target[:2]) > 1e-5
            or abs(wrap(track[-1, 2] - target[2])) > 1e-5
        ):
            return False
        if any(abs(np.tan(a) / wheelbase_m(v)) > 1 / r + 1e-7 for _, a in commands):
            return False
        mask = sweep(track, g, v, p, r)
        return mask is not None and (cells[mask] == 1).all()

    def report(cmd, t, n):
        out = dict(ms=(time.perf_counter() - t) * 1000, expanded=n, ok=bool(cmd))
        if cmd:
            out.update(
                length_m=cost(cmd, 0),
                changes=sum(int(a[0] * b[0] < 0) for a, b in zip(cmd, cmd[1:])),
                controls=cmd,
            )
        return out

    t = time.perf_counter()
    options = []
    for rad in p["radii_m"]:
        result = maneuver(target, rad, v, p["sample_m"])
        if result is None:
            continue
        cmd = [(s["signed_m"], float(np.radians(s["steer_deg"]))) for s in result[1]]
        if valid(cmd):
            options.append(cmd)
    a = report(min(options, key=lambda c: cost(c, 0), default=None), t, 0)
    t = time.perf_counter()
    cmd, n = search(start, target, cells, g, v, p, cfg)
    if cmd and not valid(cmd):
        raise ValueError("路径未通过统一复核")
    return dict(goal=target.tolist(), analytic=a, hybrid=report(cmd, t, n))


def fit(s, v, p):
    q = np.array(s["corners_m"], np.float32)
    margin = min(
        cv2.pointPolygonTest(q, tuple(x), True) for x in footprint(goal(s, v), v)
    )
    return dict(
        clearance_m=margin,
        fit=margin >= p["margin_m"],
        robust=bool(margin >= p["margin_m"] + max(s["scatter_xy_m"])),
    )


def cases(g):
    blank = np.ones((g.height, g.width), np.uint8)
    x, y = g.mesh()
    for name, target, obstacle in [
        ("perpendicular", [-2, -6.5, np.pi / 2], x > 20),
        ("angled", [-1, -5, np.pi / 3], x > 20),
        ("parallel", [-3, 3, 0], x > 20),
        ("blocked_approach", [-2, -6.5, np.pi / 2], (x > 4.2) & (abs(y) < 1.5)),
        ("blocked_goal", [-2, -6.5, np.pi / 2], (abs(x + 2) < 1) & (y < -5)),
    ]:
        cells = blank.copy()
        cells[obstacle] = 2
        yield name, np.array(target, dtype=float), cells


def main(argv=None):
    import argparse

    argparse.ArgumentParser(description=__doc__).parse_args(argv)

    def load(path, base=ROOT):
        return json.loads(read(base / path))

    src = load("results/occupancy/map.json")
    seq = load("results/occupancy_input/sequence.json")
    parking = load("results/parking/decisions.json")
    maps = np.load(ROOT / "results/parking/history.npy")
    v = load("vehicles/model3.json", CONFIG)
    p = load("parking.json", CONFIG)
    cfg = load("search.json", CONFIG)
    if not src["session"] == seq["session"] == parking["session"]:
        raise ValueError("回放会话不符")
    g = GridSpec(maps.shape[2], maps.shape[1], src["params"]["grid_m"])
    if g != GridSpec(100, 100, 0.2):
        raise ValueError("当前对比场景要求 20 m 地图和 0.2 m 分辨率")
    rows = list(refine(src["frames"], cfg))
    runs = []
    for i, (row, old, cells, pose) in enumerate(
        zip(rows, parking["frames"], maps, seq["frames"], strict=True)
    ):
        if not row["frame"] == old["frame"] == pose["frame"]:
            raise ValueError("回放错帧")
        for s in row["slots"]:
            if s["occupancy"] != "free":
                continue
            # 所有空闲候选都测到达目标的能力，车位几何门槛独立标记，不能凭路径成功放行。
            runs.append(
                dict(
                    index=i,
                    frame=row["frame"],
                    track=s["track_id"],
                    **fit(s, v, p),
                    **compare(goal(s, v), cells, g, v, p, cfg),
                )
            )
        if i % 20 == 0:
            print(i, len(runs), flush=True)
    synthetic = [
        dict(name=name, **compare(target, cells, g, v, p, cfg))
        for name, target, cells in cases(g)
    ]
    with experiment(ROOT / "results/comparison") as out:
        write_json(
            out / "runs.json",
            dict(
                session=src["session"],
                vehicle=v,
                parking=p,
                search=cfg,
                runs=runs,
                synthetic=synthetic,
                refined=rows,
            ),
        )

        from apa.evaluation.compare import evaluate

        evaluate(out)
