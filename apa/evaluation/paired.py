"""对比同一套件的两批闭环日志，另用基线图像隔离边界估计的影响。"""
from html import escape
import numpy as np
from apa.contracts import GridSpec
from apa.evaluation.benchmark import load, score, summarize
from apa.evaluation.slots import iou

from apa.localization import rot
from apa.perception.refine import estimate, at_origin
from apa.mapping.fusion import classify
from apa.mapping.live import Map
from apa.planning.online import risk_goal


def replay(folder, inputs, cfg):
    if not (folder / "views.npz").exists() or not (folder / "slots.json").exists():
        raise ValueError(f"没有可配对的图像和车位观测 {folder}")
    opt = inputs["parameters"]["search"]
    grid = GridSpec(**inputs["config"]["fusion"]["grid"])
    rows = load(folder / "slots.json")
    # 固定同一张观测图，隔离边界算法。没有融合数据的历史批次走原有口径。
    params = inputs["parameters"]
    model = None
    if "fusion" in params:
        model = Map(np.array(load(folder / "activation.json")["origin"]))
        model.base = np.load(folder / "map.npy")
        with np.load(folder / "evidence.npz") as evidence:
            model.source = evidence["source"]
        if "pose" not in rows[-1]:
            poses = {
                r["frame"]: r["pose"] for r in load(folder / "telemetry.json")["log"]
            }
            for r in rows:
                r["pose"] = poses[r["sensor_frame"]]

    def detect(images, enhanced):
        options = dict(search=opt)
        if model is not None:
            options["fusion"] = params["fusion"]
        if enhanced:
            options["robust"] = cfg
        slots, _ = estimate(rows, images, grid, options)
        if model is not None:
            at_origin(slots, rows, model.origin)
            classify(slots, model, params["occupancy"])
        elif "pose" in rows[-1]:
            at_origin(slots, rows, np.array(load(folder / "activation.json")["origin"]))
        return slots

    old = detect([], False)
    with np.load(folder / "views.npz") as a:
        views = list(zip(a["bgr"], a["valid"], strict=True))
    new = detect(views, True)
    # 只在离线副本上扰动远端标线。按帧循环左移、原位、右移，空出的像素标成无效。
    noisy = []
    steps = max(1, round(0.08 / grid.resolution_m))
    _, y = grid.mesh()
    region = abs(y) > 6
    for i, (img, valid) in enumerate(views):
        dx = steps * ((i % 3) - 1)
        canvas = img.copy()
        mask = valid.copy()
        canvas[region] = np.roll(img, dx, axis=1)[region]
        mask[region] = np.roll(valid, dx, axis=1)[region]
        mask[:, :steps] = mask[:, -steps:] = False
        noisy.append((canvas, mask))
    perturbed = detect(noisy, True)
    # 真值只用于事后匹配。NO_TARGET 同样有搜位结束帧，不能排除失败案例。
    t = load(folder / "telemetry.json")
    idx = load(folder / "summary.json")["events"][0]["frame"] - t["log"][0]["frame"]
    origin = np.array(t["truth"][idx])

    def world(s):
        return np.array(s["corners_m"]) @ rot(origin[2]) + origin[:2]

    result = []
    used = set()
    parked = (
        set(load(folder / "parked_actors.json"))
        if (folder / "parked_actors.json").exists()
        else set()
    )
    for ref in inputs.get("evaluation_slots", inputs["reference"]["slots"]):
        if ref["state"] != "free" or ref["id"] in parked:
            continue
        q = np.asarray(ref["corners"])
        pairs = [
            (iou(world(s), q), i)
            for i, s in enumerate(old)
            if s["occupancy"] == "free" and i not in used
        ]
        if not pairs:
            continue
        overlap, i = max(pairs)
        if overlap < 0.65:
            continue
        used.add(i)
        a, b = old[i], new[i]
        result.append(
            dict(
                reference=ref["id"],
                baseline_depth=a["depth_m"],
                baseline_iou=overlap,
                reference_depth=float(np.linalg.norm(q[2] - q[1])),
                frames=b.get("edge_frames", 0),
            )
        )
        if b["occupancy"] == "free":
            _, slack = risk_goal(b, inputs["config"]["rig"])
            result[-1].update(
                robust_depth=b["depth_m"],
                robust_iou=iou(world(b), q),
                edge_risk_m=b["edge_risk_m"],
                net_margin_m=slack,
            )
            stress = perturbed[i]
            result[-1]["jitter_m"] = steps * grid.resolution_m
            if stress["occupancy"] == "free":
                _, remaining = risk_goal(stress, inputs["config"]["rig"])
                # 保持抖动后的几何完全相同，固定缓冲作为消融对照。
                fixed = dict(stress, edge_risk_m=[max(stress["scatter_xy_m"])] * 3)
                _, control = risk_goal(fixed, inputs["config"]["rig"])
                result[-1].update(
                    jitter_margin_m=remaining,
                    jitter_risk_m=stress["edge_risk_m"],
                    jitter_fixed_margin_m=control,
                )
                result[-1]["jitter_status"] = (
                    "eligible"
                    if remaining >= inputs["parameters"]["parking"]["margin_m"]
                    else "margin"
                )
            else:
                result[-1]["jitter_status"] = "unknown"
    return result


def compare(base, robust):
    a, b = [load(d / "manifest.json") for d in (base, robust)]
    for key in ("suite", "server", "client", "version", "step_s", "planned", "repeat"):
        if a[key] != b[key]:
            raise ValueError(key)
    if a.get("variant", "baseline") != "baseline" or b.get("variant") != "robust":
        raise ValueError("variant")
    ca, cb = [load(d / "inputs.json") for d in (base, robust)]
    cfg = cb["parameters"].get("robust")
    if (
        not cfg
        or dict(
            cb, parameters={k: v for k, v in cb["parameters"].items() if k != "robust"}
        )
        != ca
    ):
        raise ValueError("两组公共配置或参考标注不一致")
    pairs = []
    for ea, eb in zip(a["runs"], b["runs"], strict=True):
        key = ea["id"]
        left = score(base, ea, ca, a["step_s"])
        right = score(robust, eb, cb, b["step_s"])
        if key != eb["id"] or load(base / key / "scenario.json") != load(
            robust / key / "scenario.json"
        ):
            raise ValueError("场景不一致")
        elapsed = robust / key / "refinement_s.json"
        if elapsed.exists():
            right["refinement_ms"] = load(elapsed) * 1000
        matches = replay(base / key, ca, cfg) if not ea["error"] else []
        pairs.append(dict(id=key, baseline=left, robust=right, matches=matches))
    if len(pairs) != a["planned"]:
        raise ValueError("批次不完整")
    summary = {
        k: summarize([p[k] for p in pairs], a["planned"])
        for k in ("baseline", "robust")
    }
    matches = [m for p in pairs for m in p["matches"]]
    valid = [m for m in matches if "robust_iou" in m]
    # 固定同一匹配集合，另报未能细化的数量，避免把拒绝样本从分母中隐藏。
    metrics = dict(matched=len(matches), refined=len(valid))
    if not matches:
        metrics["warning"] = "没有可配对空位，不能比较边界精度"
    for method in ("baseline", "robust"):
        if valid:
            metrics[method] = dict(
                mean_iou=float(np.mean([m[method + "_iou"] for m in valid])),
                depth_mae_m=float(
                    np.mean(
                        [
                            abs(m[method + "_depth"] - m["reference_depth"])
                            for m in valid
                        ]
                    )
                ),
            )
    margin = ca["parameters"]["parking"]["margin_m"]
    eligible = [m for m in valid if m["net_margin_m"] >= margin]
    metrics.update(
        eligible=len(eligible),
        jitter_fixed_eligible=sum(
            bool(m.get("jitter_fixed_margin_m", -1) >= margin) for m in eligible
        ),
        jitter_rejected=sum(m["jitter_status"] != "eligible" for m in eligible),
    )
    return dict(summary=summary, pairs=pairs, perception=metrics)


def html(data, suite):
    def fmt(x):
        return (
            "—" if x is None else f"{x:.3f}" if isinstance(x, float) else escape(str(x))
        )

    def line(items):
        return "<tr>" + "".join("<td>" + fmt(v) + "</td>" for v in items) + "</tr>"

    rows = details = ""
    for p in data["pairs"]:
        for k, title in [("baseline", "基线"), ("robust", "优化")]:
            r = p[k]
            rows += line(
                [
                    p["id"],
                    title,
                    r["status"],
                    *[
                        r.get(m)
                        for m in (
                            "outcome",
                            "reference",
                            "seconds",
                            "path_m",
                            "position_m",
                            "margin_m",
                            "response_s",
                            "planning_ms",
                            "refinement_ms",
                            "collisions",
                        )
                    ],
                ]
            )
        for m in p["matches"]:
            details += line(
                [
                    p["id"],
                    m["reference"],
                    *[
                        m.get(k)
                        for k in (
                            "reference_depth",
                            "baseline_depth",
                            "robust_depth",
                            "baseline_iou",
                            "robust_iou",
                            "frames",
                            "net_margin_m",
                            "jitter_fixed_margin_m",
                            "jitter_margin_m",
                            "jitter_status",
                        )
                    ],
                ]
            )

    def total(k):
        s = data["summary"][k]
        return (
            "　".join(
                f'{n} {s[t]["passed"]}/{s[t]["total"]}'
                for n, t in [("通过", "all_cases"), ("泊车", "parking"), ("阻挡", "hold")]
            )
            + f'　异常 {s["errors"]}'
        )

    metrics = data["perception"]
    note = f'匹配 {metrics["matched"]} 次，其中 {metrics["refined"]} 次细化有效。'
    if metrics["refined"]:
        before, after = metrics["baseline"], metrics["robust"]
        note += f'平均 IoU {before["mean_iou"]:.4f} → {after["mean_iou"]:.4f}，深度平均绝对误差 {100*before["depth_mae_m"]:.2f} → {100*after["depth_mae_m"]:.2f} cm。'
        note += f'原本通过几何门槛的 {metrics["eligible"]} 次中，加入抖动并沿用初检缓冲时仍通过 {metrics["jitter_fixed_eligible"]} 次，新缓冲拒绝 {metrics["jitter_rejected"]} 次。'
    return f"""<!doctype html><html lang="zh-CN"><meta charset="utf-8"><title>APA · 配对评测</title>
    <style>body{{margin:4vw;color:#19324a;background:#f1f5f8;font:15px system-ui}}table{{width:100%;border-collapse:collapse;background:white;font-variant-numeric:tabular-nums;white-space:nowrap}}td,th{{padding:10px;text-align:right}}tr:nth-child(even){{background:#e0efee}}th{{background:#19324a;color:white}}a{{color:#08635c}}div{{overflow:auto}}p{{line-height:1.8}}</style>
    <p>{escape(data["perception"].get("warning",""))}</p>
    <h1>自动泊车对比 · {suite}</h1>
    <p><a href="../{suite}/report.html">基线录像与报告</a>　{total("baseline")}<br>
    <a href="../{suite}-robust/report.html">优化录像与报告</a>　{total("robust")}</p>
    <h2>独立闭环运行</h2><div><table><tr><th>场景<th>算法<th>判定<th>终态<th>车位<th>仿真 s<th>行程 m<th>后轴误差 m<th>标线余量 m<th>响应 s<th>最慢规划 ms<th>额外细化 ms<th>碰撞</tr>{rows}</table></div>
    <h2>相同基线图像回放</h2><p>{note}</p><div><table><tr><th>场景<th>车位<th>参考深度 m<th>原深度 m<th>新深度 m<th>原 IoU<th>新 IoU<th>有效帧<th>风险扣减后余量 m<th>抖动·初检缓冲 m<th>抖动·新缓冲 m<th>抖动筛选</tr>{details}</table></div>
    <p>离线抖动将 |y| 大于 6 m 的图像按帧循环平移 −2、0、+2 格，保留初检与跟踪，margin 表示余量不足。仅统计基线检测为空闲且与独立标注 IoU ≥ 0.65 的匹配对。回放固定初检、关联和占用结果。标注容差约 10 cm。净余量为目标车身相对感知边界的估计值，不代表障碍物净距。— 表示缺失或不适用。两批使用相同场景参数，仿真帧可能不同。</p></html>"""
