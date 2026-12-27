"""仅离线使用停车车辆轮廓，锁定感知目标以隔离地图与起点的影响。"""
import argparse
from itertools import product
import cv2
import numpy as np
from apa.contracts import GridSpec
from apa.evaluation.benchmark import load
from apa.localization import rot
from apa.planning.online import choose, risk_goal
from apa.planning.target import select
from apa.planning.collision import sweep
from apa.planning.metrics import profile
from apa.scenarios.catalog import record
from apa.storage import ROOT, experiment, write_json

GRID = GridSpec(400, 400, 0.05)
BENCH = ROOT / "results/benchmarks"


def reference(boxes, origin):
    # 仅表达已标注车辆。未标注区按开阔平面处理，不能据此放行实车。
    a = np.ones((GRID.height, GRID.width), np.uint8)
    for corners in boxes.values():
        q = (np.asarray(corners)[:, :2] - origin[:2]) @ rot(-origin[2])
        cv2.fillConvexPoly(a, cv2.convexHull(GRID.pixels(q).astype(np.int32)), 2)
    return a


def maps(folder):
    tele = load(folder / "telemetry.json")
    first = (
        load(folder / "summary.json")["events"][0]["frame"] - tele["log"][0]["frame"]
    )
    origin = np.asarray(tele["truth"][first])
    boxes = {**record("maps", "town05_parked"), **load(folder / "parked_actors.json")}
    ref = reference(boxes, origin)
    inflated = cv2.dilate(ref, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5)))
    return dict(sensed=np.load(folder / "map.npy"), reference=ref, inflated=inflated)


def coverage(cells, ref):
    x, y = GRID.mesh()
    # 只评价与两排停车和通道有关的固定米制区域，分母为区域内格数。
    roi = (abs(x) < 6) & (abs(y) < 8)
    free = roi & (ref == 1)
    observed = roi & (cells == 2)
    distance = cv2.distanceTransform((ref != 2).astype(np.uint8), cv2.DIST_L2, 5)
    return dict(
        roi_cells=int(roi.sum()),
        unknown_fraction=float(np.mean(cells[roi] == 0)),
        missing_ground_fraction=float(np.mean(cells[free] == 0)),
        free_inside_box=int(np.sum(roi & (ref == 2) & (cells == 1))),
        return_outside_box_p95_m=float(
            np.percentile(distance[observed], 95) * GRID.resolution_m
        )
        if observed.any()
        else None,
    )


def pose_grid():
    # 平面截面和航向截面共享中心行，重复输入只求解一次。
    return sorted(
        set(product((-1.0, 0.0, 1.5, 4.0), (-1.4, -0.4, 0.0, 0.4, 1.4), (0,)))
        | set(product((-1.0, 0.0, 1.5, 4.0), (0.0,), (-20, -5, 5, 20)))
    )


def solve(snap, observed, slots, cells, offset):
    v = snap["config"]["rig"]
    p = snap["parameters"]
    opts = dict(
        p["parking"],
        risk_weight=p.get("robust", {}).get("risk_weight", 0),
        aisle=p["aisle"],
        observed=observed,
    )
    dx, dy, yaw = offset
    start = np.array([v["rear_axle_x_m"] + dx, dy, np.radians(yaw)])
    with profile() as stats:
        result, reasons = choose(
            slots, cells, GRID, v, opts, p["search"], p["tracking"], start
        )
    r = dict(
        offset=offset,
        stats=stats,
        reasons={str(k): v for k, v in reasons.items()},
        solved=result is not None,
    )
    if result:
        r.update(
            length_m=float(sum(seg["s"][-1] for seg in result[2])),
            gears=[seg["direction"] for seg in result[2]],
            target=result[1],
        )
    if len(slots) == 1:
        for name, q in (("start", start), ("end", risk_goal(slots[0], v)[0])):
            mask = sweep(
                q[None, :],
                GRID,
                v,
                dict(
                    sample_m=p["tracking"]["step_m"], margin_m=p["tracking"]["margin_m"]
                ),
                min(opts["radii_m"]),
            )
            r[name] = (
                np.bincount(cells[mask], minlength=3).tolist()
                if mask is not None
                else None
            )
    return r


def analyze(suite, key, scan=False):
    d = BENCH / (suite + "-robust")
    snap = load(d / "inputs.json")
    # 早期不同邻车配置仅借用传感器输入。统一使用本次求解配置，检查车辆一致。
    current = load(BENCH / "activation-robust" / "inputs.json")
    if snap["config"]["rig"] != current["config"]["rig"]:
        raise ValueError("车辆参数不一致")
    snap = current
    f = d / (key + "_01")
    obs = load(f / "candidates.json")
    slots = select(obs, load(f / "selection.json")["request"])
    layers = maps(f)
    summary = dict(
        case=key,
        session=next(
            e["session"] for e in load(d / "manifest.json")["runs"] if e["id"] == f.name
        ),
        detected=len(obs),
        free=sum(s["occupancy"] == "free" for s in obs),
        selected_states=[s["occupancy"] for s in slots],
        coverage=coverage(layers["sensed"], layers["reference"]),
        rows=[],
    )
    if (f / "evidence.npz").exists():
        with np.load(f / "evidence.npz") as z:
            layers["direct"] = z["raw"]
            if "support" in z:
                seen = z["support"] > 0
                summary["evidence"] = dict(
                    ground_cells=int(seen[0].sum()),
                    obstacle_cells=int(seen[1].sum()),
                    conflict_cells=int(np.all(seen, axis=0).sum()),
                    median_ground_frames=float(np.median(z["support"][0][seen[0]])),
                    median_ground_age_ticks=float(
                        np.median(z["age_ticks"][0][seen[0]])
                    ),
                )
    for label, cells in layers.items():
        for offset in pose_grid() if scan else [(0.0, 0.0, 0)]:
            row = solve(snap, obs, slots, cells, offset)
            summary["rows"].append(dict(layer=label, **row))
        print(
            key,
            label,
            sum(r["solved"] for r in summary["rows"] if r["layer"] == label),
            flush=True,
        )
    summary["online"] = dict(
        status=load(f / "summary.json").get("status", "PARKED"),
        planning_s=load(f / "planning.json")[0],
    )
    if (f / "mapping.json").exists():
        summary["online"].update(load(f / "mapping.json"))
    return summary


def render(data, out):
    # 本地报告只嵌入数值与固定场景名，悬停显示搜索与优化开销。
    html = """<!DOCTYPE html><meta charset=utf-8><title>APA 局部泊车可行域</title>
    <style>body{max-width:1120px;margin:42px auto;background:#f6f8fb;color:#173348;font:16px/1.6 system-ui}table{border-spacing:4px}td,th{padding:7px 13px;background:white;text-align:center}td.ok{background:#bce9db}td.no{background:#ffdfcf}section{display:inline-block;vertical-align:top;margin-right:24px}h2{margin:24px 0 4px}</style>
    <h1>Town05 · 局部泊车可行域</h1><p>冻结目标和感知结果。绿色为求得轨迹，数字为换向次数。橙色为未求得。悬停查看耗时。参考图仅包含已知车辆轮廓，未表示全部物体。</p>
    <h2>后轴起点扰动 · history</h2><p>列为纵向偏移（米）。上表改变横向偏移（米），下表改变航向（度），另一变量固定为零。</p>"""
    labels = {
        "sensed": "感知地图",
        "reference": "车辆轮廓参考",
        "inflated": "参考外扩 10 cm",
        "direct": "去掉地面插值",
    }
    history = next(case for case in data if case["case"] == "history")
    for key in ("sensed", "reference", "inflated"):
        html += f"<section><b>{labels[key]}</b>"
        for dim, values in [(1, [-1.4, -0.4, 0, 0.4, 1.4]), (2, [-20, -5, 0, 5, 20])]:
            html += (
                "<table><tr><th>偏移</th><th>−1</th><th>0</th><th>1.5</th><th>4</th></tr>"
            )
            for a in values:
                html += f"<tr><th>{a}</th>"
                for x in (-1, 0, 1.5, 4):
                    q = [x, 0, 0]
                    q[dim] = a
                    r = next(
                        r
                        for r in history["rows"]
                        if r["layer"] == key and list(r["offset"]) == q
                    )
                    t = r["stats"]
                    title = "扩展 {} · 搜索 {:.0f} ms · 优化 {:.0f} ms".format(
                        t["expanded"], 1000 * t["search_s"], 1000 * t["solve_s"]
                    )
                    html += f'<td class="{"ok" if r["solved"] else "no"}" title="{title}">{len(r["gears"])-1 if r["solved"] else "×"}</td>'
                html += "</tr>"
            html += "</table>"
        html += "</section>"
    html += (
        "<h2>原始起点 · 同目标地图替换</h2><table><tr><th>场景</th><th>目标状态</th><th>未知占比</th>"
        + "".join(f"<th>{n}</th>" for n in labels.values())
        + "</tr>"
    )
    for case in data:
        html += "<tr><th>{}</th><td>{}</td><td>{:.1%}</td>".format(
            case["case"],
            ",".join(case["selected_states"]),
            case["coverage"]["unknown_fraction"],
        )
        for label in labels:
            r = next(
                (
                    r
                    for r in case["rows"]
                    if r["layer"] == label and not any(r["offset"])
                ),
                None,
            )
            html += (
                "<td>"
                + ("—" if r is None else "有解" if r["solved"] else "未求得")
                + "</td>"
            )
        html += "</tr>"
    (out / "index.html").write_text(
        html + "</table><p>所有结果为离线计算。未知占比按车体坐标前后各 6 m、左右各 8 m 统计。横向和航向截面共用中心行。</p>",
        encoding="utf8",
    )


def main(argv=None):
    argparse.ArgumentParser().parse_args(argv)
    data = [
        analyze("activation", k, k == "history")
        for k in ("stationary", "tilted", "history")
    ]
    for suite, keys in [
        ("aisle", ("adjacent",)),
        ("motion", ("adjust", "narrow")),
        ("approach", ("short", "medium", "tight")),
        ("coverage", ("partial",)),
    ]:
        for k in keys:
            if (BENCH / (suite + "-robust") / (k + "_01") / "map.npy").exists():
                data.append(analyze(suite, k))
    with experiment(ROOT / "results/diagnostics/feasibility") as out:
        write_json(out / "study.json", data)
        render(data, out)
