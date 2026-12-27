"""固定同一批传感器输入与候选，检查融合和局部规划对各模态的依赖。"""
import argparse, json
import cv2
import numpy as np
from apa.contracts import GridSpec
from apa.mapping.live import Map
from apa.mapping.fusion import fuse, classify
from apa.planning.online import choose
from apa.storage import ROOT, experiment, read, write_json
from apa.ultrasonic import Echo
from apa.runtime.selection import options
from apa.runtime.runner import batch_name, DEFAULT_RIG


def stress_risk(m, targets, rig, parking, params, choice):
    # 只扰动风险层。车位终态包含的中心小块无法绕行，用来隔离单格门限。
    from apa.planning.motion import footprint

    x, y = m.grid.mesh()
    center = footprint(choice[4], rig).mean(axis=0)
    patch = (abs(x - center[0]) < 0.10) & (abs(y - center[1]) < 0.10)
    result = {}
    for name, area, level in (
        ("local", patch, 0.95),
        ("distributed", m.base == 1, 0.45),
    ):
        risk = m.risk.copy()
        risk[area] = level
        for enabled in (False, True):
            opts = dict(parking, map_risk=risk)
            if not enabled:
                opts["risk_limit" if name == "local" else "exposure_limit"] = 1.0
            candidate, why = choose(
                targets, m.base, m.grid, rig, opts, params["search"], params["tracking"]
            )
            result[name + ("_on" if enabled else "_off")] = dict(
                cells=int(area.sum()),
                level=level,
                solved=candidate is not None,
                reasons=why,
            )
    return result


def replay(folder, snap, out):
    def load(name):
        return json.loads(read(folder / (name + ".json")))

    params = snap["parameters"]
    rig = snap["config"]["rig"]
    rows = load("slots")
    poses = {
        r["frame"]: np.array(r["pose"])
        for r in load("telemetry")["log"]
        if r["phase"] == "SEARCH"
    }
    origin = np.array(load("activation")["origin"])
    with np.load(folder / "views.npz") as data:
        views = list(zip(data["bgr"], data["valid"], strict=True))
    grid = GridSpec(**snap["config"]["fusion"]["grid"])
    history = [poses[r["sensor_frame"]] for r in rows[-len(views) :]]
    echoes = {}
    ttl = params["transport"]["channels"]["uss"]["ttl_s"]
    for row in load("transport")["frames"]:
        if row["frame"] not in poses:
            break
        now = row["time"]
        for a in row["messages"]:
            if a["topic"].startswith("uss/"):
                echoes[a["topic"]] = (
                    Echo(**{k: a[k] for k in Echo.__annotations__}),
                    poses[a["frame"]],
                )
    fresh = [(e, p) for e, p in echoes.values() if now - e.transmit_s <= ttl]
    selection = load("selection")["candidates"]
    result = {}
    with np.load(folder / "evidence.npz") as ev:
        raw, support = ev["raw"], ev["support"]
        saved = ev["risk"]
    for mode in ("full", "no_uss", "no_vision", "no_lidar", "no_risk"):
        m = Map(origin)
        if mode != "no_lidar":
            m.base[:] = raw
            m.support[:] = support
        pics = [] if mode == "no_vision" else views
        fuse(
            m,
            pics,
            history if pics else [],
            grid,
            [] if mode == "no_uss" else fresh,
            rig,
            params,
        )
        slots = load("candidates")
        for s in slots:
            s["occupancy"] = s["lidar_state"] if mode != "no_lidar" else "unknown"
        classify(slots, m, params["occupancy"])
        targets = [s for s in slots if s["track_id"] in selection]
        parking = options(params, m.risk)
        parking.update(observed=slots, aisle=params["aisle"])
        if mode == "no_risk":
            # 对照仍按相同的初值预算比较路径，消除软风险和两道风险门限。
            parking.update(
                map_weight=0.0, risk_margin_m=0.0, risk_limit=1.0, exposure_limit=1.0
            )
        choice, why = choose(
            targets, m.base, m.grid, rig, parking, params["search"], params["tracking"]
        )
        info = dict(
            states=[s["occupancy"] for s in targets],
            solved=choice is not None,
            reason=why,
            changed_risk_cells=int((abs(saved - m.risk) > 1e-6).sum()),
            changed_cells=int((np.load(folder / "map.npy") != m.base).sum()),
        )
        if choice is not None:
            info.update(
                exposure=float(saved[choice[-1]].mean()),
                length_m=float(sum(z["s"][-1] for z in choice[2])),
            )
        result[mode] = info
        if mode == "full":
            if info["changed_cells"] or info["changed_risk_cells"]:
                raise ValueError(f"{folder.name} 离线重建与采集地图不一致")
            render(out / f"{folder.name}.png", m, views[-1][0], targets, choice)
            if choice is not None:
                result["stress"] = stress_risk(m, targets, rig, parking, params, choice)
    return result


def render(path, m, view, targets, choice):
    colors = np.array(
        [
            [43, 42, 41],
            [189, 201, 194],
            [63, 67, 211],
            [188, 122, 57],
            [197, 161, 102],
            [155, 196, 153],
        ],
        np.uint8,
    )
    rgb = colors[m.source]
    rgb[m.layers["occluded"] & (m.source == 0)] = [93, 64, 75]
    raw = colors[m.measured]
    risk = cv2.applyColorMap(np.uint8(m.risk * 255), cv2.COLORMAP_INFERNO)
    echo = cv2.applyColorMap(np.uint8(m.layers["echo_arc"] * 255), cv2.COLORMAP_VIRIDIS)
    if choice is not None:
        for segment in choice[2]:
            cv2.polylines(
                rgb, [m.grid.pixels(segment["pose"][:, :2])], False, (247, 100, 11), 2
            )
    panels = []
    for name, img in zip(
        ["Surround BEV", "Forward LiDAR", "USS echo arcs", "Fused space", "Risk"],
        [cv2.resize(view, (400, 400)), raw, echo, rgb, risk],
    ):
        for s in targets:
            cv2.polylines(img, [m.grid.pixels(s["corners_m"])], True, (255, 240, 50), 2)
        panel = cv2.copyMakeBorder(
            img, 42, 0, 0, 2, cv2.BORDER_CONSTANT, value=(37, 30, 23)
        )
        cv2.putText(
            panel,
            name,
            (12, 28),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.68,
            (251, 251, 251),
            1,
            cv2.LINE_AA,
        )
        panels.append(panel)
    if not cv2.imwrite(str(path), np.hstack(panels)):
        raise IOError(path)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--suites",
        nargs="+",
        choices=("nearfield", "coverage", "visibility"),
        default=["nearfield", "coverage"],
    )
    args = parser.parse_args(argv)
    with experiment(ROOT / "results/diagnostics/fusion") as out:
        report = {}
        for suite in args.suites:
            root = (
                ROOT
                / "results/benchmarks"
                / (batch_name(suite, DEFAULT_RIG) + "-robust")
            )
            snap = json.loads(read(root / "inputs.json"))
            for run in json.loads(read(root / "manifest.json"))["runs"]:
                name = run["id"]
                report[name] = replay(root / name, snap, out)
                print(name, report[name]["full"])
        write_json(out / "report.json", report)
