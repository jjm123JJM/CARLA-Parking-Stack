"""同会话静止启动地图消融，保持车位和目标请求不变。"""
import argparse
import numpy as np
import cv2
from apa.diagnostics.feasibility import solve
from apa.evaluation.benchmark import load
from apa.mapping.live import Map
from apa.mapping.evidence import complete
from apa.planning.target import select
from apa.storage import ROOT, experiment, write_json


def compare(f, snap, out):
    p = snap["parameters"]
    obs = load(f / "candidates.json")
    slots = select(obs, load(f / "selection.json")["request"])
    result = {}
    panels = []
    for name, file, remove in [
        ("roof", "roof", 0),
        ("no_prior", "evidence", 3),
        ("no_bridge", "evidence", 4),
        ("fusion", "evidence", 0),
    ]:
        m = Map(np.zeros(3), p["tracking"]["ground_gap_m"])
        with np.load(f / (file + ".npz")) as z:
            m.base = z["raw"]
            m.support = z["support"]
        complete(m, snap["config"]["rig"], p["nearfield"])
        if remove:
            mask = m.source == remove
            m.base[mask] = 0
            m.source[mask] = 0
        cells = m.cells(0)
        if name == "fusion" and not np.array_equal(cells, np.load(f / "map.npy")):
            raise ValueError("重建地图不一致")
        r = solve(snap, obs, slots, cells, (0, 0, 0))
        if name == "fusion" and r["solved"]:
            # 只增加障碍，模拟近侧突然观测到物体。保留原始地图不变。
            blocked = cells.copy()
            x, y = m.grid.mesh()
            patch = (abs(x) < 0.12) & (y > 1.1) & (y < 1.22)
            blocked[patch] = 2
            r["injected_obstacle_rejected"] = not solve(
                snap, obs, slots, blocked, (0, 0, 0)
            )["solved"]
        r["unknown"] = int((cells == 0).sum())
        r["source_counts"] = np.bincount(m.source.ravel(), minlength=5).tolist()
        result[name] = r
        colors = np.array(
            [
                [49, 35, 25],
                [190, 205, 202],
                [68, 79, 243],
                [209, 134, 42],
                [103, 184, 94],
                [170, 144, 181],
            ],
            np.uint8,
        )
        source = m.source.copy()
        source[(cells == 1) & (source == 0)] = 5
        img = colors[source]
        img = cv2.copyMakeBorder(
            img, 40, 0, 0, 0, cv2.BORDER_CONSTANT, value=(49, 35, 25)
        )
        cv2.putText(
            img,
            name,
            (14, 27),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.72,
            (255, 255, 255),
            1,
            cv2.LINE_AA,
        )
        panels.append(img)
    if not cv2.imwrite(str(out / (f.name + ".png")), np.hstack(panels)):
        raise IOError(f.name)
    return result


def main(argv=None):
    argparse.ArgumentParser().parse_args(argv)
    d = ROOT / "results/benchmarks/nearfield-robust"
    snap = load(d / "inputs.json")
    with experiment(ROOT / "results/diagnostics/nearfield") as out:
        rows = {}
        for e in load(d / "manifest.json")["runs"]:
            row = compare(d / e["id"], snap, out)
            rows[e["id"]] = dict(session=e["session"], maps=row)
            print(
                e["id"],
                [
                    (k, r["solved"], r.get("start"), r.get("end"))
                    for k, r in row.items()
                ],
            )
        write_json(out / "ablation.json", rows)
