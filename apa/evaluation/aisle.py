"""独立量测实际车身、临停邻车和停车标线。"""
import numpy as np
import cv2
from apa.localization import rear_pose
from apa.planning.motion import footprint
from apa.evaluation.benchmark import load


def measures(truth, vehicle, labels, boxes, target):
    path = np.stack([rear_pose(p, np.zeros(3), vehicle) for p in truth])
    bodies = footprint(path, vehicle).astype(np.float32)
    intrusions = {}
    for ref in labels:
        if ref["id"] == target:
            continue
        q = np.asarray(ref["corners"], np.float32)
        area = max(cv2.intersectConvexConvex(b, q)[0] for b in bodies)
        if area > 1.0e-5:
            intrusions[ref["id"]] = float(area)
    # 凸多边形不相交时，最小距离必在一方顶点与另一方边之间。
    gap = float("inf")
    for verts in boxes.values():
        q = cv2.convexHull(np.asarray(verts, np.float32)).reshape(-1, 2)
        for b in bodies:
            if cv2.intersectConvexConvex(b, q)[0] > 0:
                gap = 0.0
                break
            gap = min(
                gap,
                *[
                    -cv2.pointPolygonTest(u, tuple(pt), True)
                    for u, w in ((b, q), (q, b))
                    for pt in w
                ],
            )
    return dict(
        max_other_m2=max(intrusions.values(), default=0.0),
        entered=",".join(sorted(intrusions)),
        min_gap_m=gap if boxes else None,
    )


def valid_sequence(events):
    # 重规划可能从刚才中断的同一挡继续，不能把重新起步误判为换挡。
    last = None
    for e in events:
        name = e["name"]
        if name == "REPLAN":
            last = None
        elif name in ("FORWARD", "REVERSE"):
            if name == last:
                return False
            last = name
    return last == "REVERSE"


def assess(d, case, row, inputs, dt):
    from apa.evaluation.benchmark import reference_speed

    t = load(d / "telemetry.json")
    summary = load(d / "summary.json")
    first = summary["events"][0]["frame"] - t["log"][0]["frame"]
    boxes = load(d / "parked_actors.json")
    if set(boxes) != set(case["scene"]["parked"]):
        raise ValueError("邻车布设与任务不符")
    # 仅离线回放旧记录时沿用随会话冻结的通道边界。新会话只保存一份参考。
    labels = inputs.get("evaluation_slots", inputs["reference"]["slots"])
    wanted = case["layout"]["target"]
    row.update(requested=wanted, mode=case["request"]["mode"])
    if case["reject_occupied"]:
        from apa.evaluation.slots import iou
        from apa.localization import rot

        origin = np.asarray(t["truth"][first])
        ref = next(s for s in labels if s["id"] == wanted)
        chosen = load(d / "selection.json")["candidates"]
        detected = [s for s in load(d / "candidates.json") if s["track_id"] in chosen]
        occupied = (
            (ref["state"] == "occupied" or wanted in boxes)
            and len(detected) == 1
            and detected[0]["occupancy"] == "occupied"
            and iou(
                np.array(detected[0]["corners_m"]) @ rot(origin[2]) + origin[:2],
                np.array(ref["corners"]),
            )
            >= 0.65
        )
        row["occupied_verified"] = occupied
        # 拒绝负例不计作泊入。须匹配到真实占用的车位，漏检不算通过。
        row["expect"] = "reject"
        ok = (
            occupied
            and row["outcome"] == "NO_TARGET"
            and row["collisions"] == 0
            and row["shifts"] == 0
            and np.max(reference_speed(t, dt)) < case["limits"]["stop_mps"]
            and not any(r["control"].get("throttle", 0) for r in t["log"])
            and row["speed_end"] < case["limits"]["stop_mps"]
            and row["seconds"] <= case["limits"]["seconds"]
            and len(summary["events"]) == 1
        )
        row.update(
            status="PASS" if ok else "FAIL", reason="" if ok else "occupied goal"
        )
        return
    partial = case["request"]["mode"] == "user" and row["outcome"] not in {
        "PARKED",
        "BLOCKED",
    }
    if partial and "PLAN" not in [e["name"] for e in summary["events"]]:
        if row["plans"]:
            row["reason"] = row["outcome"]
        return
    if not partial and row["outcome"] not in {"PARKED", "BLOCKED"}:
        if row["outcome"] == "NO_TARGET":
            row["reason"] = (
                "候选占用或证据不足" if load(d / "selection.json")["candidates"] else "指定区域无唯一匹配"
            )
        return
    from apa.scenarios.catalog import record

    native = record("maps", "town05_parked")
    if set(native) != {r["id"] for r in labels if r["state"] == "occupied"}:
        raise ValueError("缺少原生静态车辆轮廓")
    boxes = {**native, **boxes}
    if partial:
        from apa.evaluation.benchmark import geometry

        slot = load(d / "plans.json")[str(summary["events"][0]["frame"])]["slot"]
        origin = np.asarray(t["truth"][first])
        row["reference"] = geometry(
            slot, origin, origin, inputs["config"]["rig"], labels
        ).get("reference")

    row.update(
        measures(
            np.asarray(t["truth"][first:]),
            inputs["config"]["rig"],
            labels,
            boxes,
            row.get("reference", wanted),
        )
    )
    directions = [
        x["name"] for x in summary["events"] if x["name"] in ("FORWARD", "REVERSE")
    ]
    speeds = reference_speed(t, dt)
    stops = [
        speeds[i - 1]
        for i, r in enumerate(t["log"])
        if i > 0 and r["phase"] == "SHIFT" and t["log"][i - 1]["phase"] != "SHIFT"
    ]
    row["shift_entry_mps"] = max(stops, default=None)
    selection = load(d / "selection.json")
    tracks = [
        int(e["name"].split("_")[1])
        for e in summary["events"]
        if e["name"].startswith("TARGET_")
    ]
    # 持续阻挡仍核查换挡与已行驶部分的车身轨迹，停稳保持无需满足泊入终态。
    holding = row["outcome"] == "BLOCKED" or partial
    checks = dict(
        locked=bool(tracks)
        and len(tracks)
        == (len(load(d / "plans.json")) if partial else row["replans"] + 1)
        and len(set(tracks)) == 1
        and tracks[0] in selection["candidates"]
        and (holding or tracks[0] == t["slot"]["track_id"]),
        shift=(
            (
                partial
                and len(directions)
                <= len(stops)
                <= len(directions)
                + 1
                + sum(e["name"] == "SHIFT_ABORT" for e in summary["events"])
            )
            or len(stops)
            == len(directions)
            + sum(
                1
                for e in summary["events"]
                if e["name"] == "SHIFT_ABORT"
                and t["log"][e["frame"] - t["log"][0]["frame"]]["phase"] == "SHIFT"
            )
        )
        and max(stops, default=0 if partial else 1) < case["limits"]["stop_mps"],
        clearance=row["min_gap_m"] >= case["limits"]["margin_m"],
        line=row["max_other_m2"] <= 1e-5,
    )
    if not holding:
        checks.update(
            target=(wanted == "auto" or row.get("reference") == wanted)
            and row.get("reference") not in boxes,
            sequence=valid_sequence(summary["events"]),
        )
    for key, ok in checks.items():
        if not ok:
            row.update(status="FAIL", reason=(row["reason"] + ", " + key).strip(", "))
