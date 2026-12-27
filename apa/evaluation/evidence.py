"""对原始执行记录交叉核验，不使用任务摘要替代独立几何测量。"""
import cv2
import numpy as np
from apa.localization import rear_pose
from apa.planning.motion import footprint
from apa.planning.online import risk_goal

GEARS = ("FORWARD", "REVERSE")


def motion_valid(log, truth, dt, limit):
    stamps = []
    for i, r in enumerate(log):
        loc = r["localization"]
        stamps.append(loc["stamp_s"])
        if not (0 <= r["speed"] <= 2.5 and 0 <= loc["corner_sigma_m"] < np.inf):
            return False
        c = r["control"]
        if not (
            0 <= c.get("throttle", 0) <= 1
            and 0 <= c.get("brake", 1) <= 1
            and abs(c.get("steer", 0)) <= 1
        ):
            return False
        if r["phase"] not in GEARS:
            continue
        reverse = r["phase"] == "REVERSE"
        if c.get("reverse") is not reverse or not i:
            return False
        # 车体纵轴上的独立位移应与档向一致，停稳阈值内允许微小回滚。
        x, y, a = truth[i - 1]
        forward = (truth[i][0] - x) * np.cos(a) + (truth[i][1] - y) * np.sin(a)
        if forward * (-1 if reverse else 1) < -limit * dt:
            return False
    return bool(
        np.isfinite(stamps).all()
        and np.allclose(np.diff(stamps), dt, rtol=0, atol=1e-6)
    )


def consistent(d, load, s, t, rig, dt, limit):
    events = s["events"]
    names = [e["name"] for e in events]
    log = t["log"]
    if not motion_valid(log, t["truth"], dt, limit):
        return False
    targets = [e for e in events if e["name"].startswith("TARGET_")]
    if names.count("PLAN") != int(bool(targets)) or names[-1] != s.get(
        "status", names[-1]
    ):
        return False
    if not targets:
        return not (d / "plans.json").exists() and not any(
            r["phase"] in GEARS for r in log
        )
    plans = load(d / "plans.json")
    frames = [e["frame"] for e in targets]
    if (
        len(plans) != len(frames)
        or set(plans) != set(map(str, frames))
        or frames[0] != events[names.index("PLAN")]["frame"]
        or len({e["name"] for e in targets}) != 1
    ):
        return False
    first = log[0]["frame"]
    for i, e in enumerate(targets):
        f = e["frame"]
        plan = plans[str(f)]
        slot = plan["slot"]
        if (
            e["name"] != "TARGET_" + str(slot["track_id"])
            or slot != plans[str(frames[0])]["slot"]
        ):
            return False
        parts = load(d / f"trajectory_{f}.json")
        if not parts or len(parts) != len(plan["path"]):
            return False
        end = frames[i + 1] if i + 1 < len(frames) else log[-1]["frame"] + 1
        moves = [a for a in events if f <= a["frame"] < end and a["name"] in GEARS]
        if len(moves) > len(parts) or any(
            len(path) != len(part["s"]) or len(path) < 2 or not np.isfinite(path).all()
            for path, part in zip(plan["path"], parts)
        ):
            return False
        for part, a in zip(parts, moves):
            if part["direction"] != (-1 if a["name"] == "REVERSE" else 1):
                return False
        # 事件在发指令前记录，实际运动从下一帧开始。允许刚换挡即被打断。
        starts = {(a["frame"] + 1, a["name"]) for a in moves}
        for k in range(f - first + 1, end - first):
            phase = log[k]["phase"]
            if (
                phase in GEARS
                and phase != log[k - 1]["phase"]
                and (first + k, phase) not in starts
            ):
                return False
    if names[-1] != "PARKED":
        return True
    if len(moves) != len(parts) or t["slot"] != slot or s["track"] != slot["track_id"]:
        return False
    truth = np.asarray(t["truth"])
    rear = rear_pose(truth[-1], truth[frames[0] - first], rig)
    goal, _ = risk_goal(slot, rig)
    polygon = np.asarray(slot["corners_m"], np.float32)
    margin = min(
        cv2.pointPolygonTest(polygon, tuple(p), True) for p in footprint(rear, rig)
    )
    expected = [
        np.linalg.norm(rear[:2] - goal[:2]),
        abs(np.degrees(rear[2] - goal[2])),
        margin,
    ]
    return bool(
        np.allclose(
            expected,
            [s["position_m"], s["heading_deg"], s["margin_detected_m"]],
            rtol=0,
            atol=1e-6,
        )
    )
