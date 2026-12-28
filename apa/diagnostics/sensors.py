"""独立解析几何靶标，验证声束近似与回波时间。"""
import argparse, json
from collections import Counter
import numpy as np
from apa.resources import CONFIG
from apa.storage import ROOT, experiment, read, write_json
from apa.ultrasonic import Array


def scene(cfg, kind, d):
    # 每根射线只保留最近交点。探头离地 50 cm，竖直靶标沿中心方向布置。
    n = cfg["columns"]
    az, el = np.meshgrid(
        np.deg2rad(((np.arange(n) + 0.5) / n - 0.5) * cfg["horizontal_deg"]),
        np.deg2rad(np.linspace(-0.5, 0.5, cfg["rows"]) * cfg["vertical_deg"]),
    )
    x, y, z = np.array(
        [np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)]
    ).reshape(3, -1)
    t = np.where(z < 0, 0.5 / np.maximum(-z, 1e-9), np.inf)
    inc = -z
    if kind == "pole":
        # 半径 5 cm，d 是圆柱表面到探头的最短距离。
        a = x * x + y * y
        b = x * (d + 0.05)
        disc = b * b - a * ((d + 0.05) ** 2 - 0.05**2)
        hit = np.where(disc >= 0, (b - np.sqrt(np.maximum(disc, 0))) / a, np.inf)
        normal = np.sqrt(np.maximum(disc, 0)) / 0.05
    else:
        angle = np.deg2rad(35 if kind == "tilted" else 0)
        normal = x * np.cos(angle) + y * np.sin(angle)
        hit = d * np.cos(angle) / np.maximum(normal, 1e-9)
        if kind == "curb":
            hit = np.where(hit * z <= -0.35, hit, np.inf)
        elif kind == "ground":
            hit[:] = np.inf
    inc = np.where(hit < t, normal, inc)
    t = np.minimum(hit, t)
    ok = t <= cfg["max_m"]
    return np.stack([x, y, z], axis=1)[ok] * t[ok, None], inc[ok]


def audit(path):
    """按落盘的到达时间重放元数据，验证消费因果和同帧配对。"""
    from apa.runtime.transport import Bus, Message

    cfg = json.loads(read(path.parent.parent / "inputs.json"))["parameters"]
    bus = Bus(cfg["transport"])
    trace = json.loads(read(path))
    rows = trace["frames"]
    samples = {}
    pairs = 0
    for row in rows:
        for m in row["messages"]:
            k = m["topic"]
            t = m["sample"]
            a = m["arrival"]
            frame = m["frame"]
            channel = bus.cfg["channels"][k.split("/")[0]]
            if (
                not t
                <= m.get("receive_s", t)
                <= a
                <= row["time"]
                <= t + channel["ttl_s"]
                or frame > row["frame"]
            ):
                raise ValueError(f"{path} 时序异常 {k} {frame}")
            samples.setdefault(k, []).append(t)
            bus.waiting[k].append(
                Message(k, m["seq"], frame, t, a, t + channel["ttl_s"], frame)
            )
        bus.advance(row["time"])
        pairs += int(bus.paired(historical=True) is not None)
    if bus.stats["received"] != trace["stats"]["received"]:
        raise ValueError("重放消息数不一致")
    return dict(
        run=path.parent.name,
        batch=path.parent.parent.name,
        frames=len(rows),
        pairs=pairs,
        received=bus.stats["received"],
        uss_count=sum(k.startswith("uss/") for k in samples),
        mean_period_s={
            k: float(np.mean(np.diff(ts))) if len(ts) > 1 else None
            for k, ts in samples.items()
        },
    )


def main(args=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--audit", nargs="+", default=[], help="已完成的批测目录名")
    runs = []
    for name in parser.parse_args(args).audit:
        from pathlib import Path

        if Path(name).name != name or name in (".", "..", ""):
            parser.error("需要批测目录名")
        files = sorted((ROOT / "results/benchmarks" / name).glob("*/transport.json"))
        if not files:
            parser.error("未找到时序记录 " + name)
        runs.extend(audit(path) for path in files)
    if runs:
        print("重放场景数", len(runs), "已交付消息数", sum(r["received"] for r in runs))
    p = json.loads(read(CONFIG / "ultrasonic.json"))
    model = Array(p, 0.05)
    rows = []
    for kind, d in [
        ("ground", 0),
        *(("wall", d) for d in (0.02, 0.1, 0.2, 0.5, 1, 2, 3, 4, 5)),
        ("tilted", 2),
        ("pole", 2),
        ("curb", 1),
        ("curb", 3),
    ]:
        cloud = scene(p, kind, d)
        echoes = [model.measure("F3", i * 0.2, *cloud) for i in range(100)]
        ds = [e.distance_m for e in echoes if e.distance_m is not None]
        row = dict(
            target=kind,
            axis_m=d,
            status=dict(Counter(e.status for e in echoes)),
            mean_m=float(np.mean(ds)) if ds else None,
            std_m=float(np.std(ds)) if ds else None,
        )
        rows.append(row)
        print(row)
    with experiment(ROOT / "results/diagnostics/sensors") as out:
        write_json(out / "report.json", dict(config=p, rows=rows, transport=runs))
