"""只读取批次快照。仿真真值、人工车位均不回传被测算法。"""
import csv, json, re
import numpy as np
import cv2
from apa.storage import read, write_json
from apa.evaluation.slots import iou
from apa.localization import rot, rear_pose
from apa.planning.motion import footprint


def geometry(slot, origin, end, vehicle, refs):
    # 规划坐标始终固定在首次 PLAN 帧，包括重规划。
    detected = np.array(slot["corners_m"]) @ rot(origin[2]) + origin[:2]
    overlap, idx = max(
        (iou(detected, np.array(ref["corners"])), i) for i, ref in enumerate(refs)
    )
    if overlap < 0.65:
        return dict(iou=overlap)
    ref = refs[idx]
    q = np.array(ref["corners"])
    rear = rear_pose(end, np.zeros(3), vehicle)
    box = footprint(rear, vehicle)
    delta = box.mean(0) - q.mean(0)
    axis = q[2] - q[1]
    axis = axis / np.linalg.norm(axis)
    return dict(
        iou=overlap,
        reference=ref["id"],
        free=ref["state"] == "free",
        longitudinal_m=abs(delta @ axis),
        lateral_m=abs(delta @ [-axis[1], axis[0]]),
        axis_deg=abs(
            (np.degrees(end[2] - np.arctan2(axis[1], axis[0])) + 90) % 180 - 90
        ),
        margin_m=min(
            cv2.pointPolygonTest(q.astype(np.float32), tuple(x), True) for x in box
        ),
    )


def terminal_checks(limits, speed, position, heading, margin):
    """静态专项与在线泊车共用终点阈值，额外任务条件由各自评测器提供。"""
    return dict(
        stopped=speed < limits["stop_mps"],
        position=0 <= position < limits["position_m"],
        heading=0 <= heading < limits["heading_deg"],
        margin=margin >= limits["margin_m"],
    )


def reference_speed(t, dt):
    # 末帧速度与区间位移同时检查，防止轮锁或估计器提前报停。
    if dt <= 0 or not np.isfinite(dt):
        raise ValueError("无效采样周期")
    truth = np.asarray(t["truth"], float)
    motion = (
        np.linalg.norm(np.diff(truth[:, :2], axis=0, prepend=truth[:1, :2]), axis=1)
        / dt
    )
    measured = np.array([r["truth_speed_mps"] for r in t["log"]])
    if np.any(measured < 0) or not np.isfinite(measured).all():
        raise ValueError("无效参考速度")
    return np.maximum(motion, measured)


def recovery_valid(events, log, speed, policy, dt, stop_limit):
    # 用独立速度、障碍计数和抑制原因逐帧复算，不信任运行时累计值。
    first = log[0]["frame"]
    brake = stop = None
    pause = None
    delay = 0
    counts = [0, 0]
    required = round(policy["clear_s"] / dt)
    for e in events:
        frame = e["frame"] - first
        if e["name"] == "PAUSE":
            if pause is not None:
                return False
            pause = frame
        elif e["name"] == "RESUME":
            if pause is None or stop is None or frame <= pause:
                return False
            delay += frame - pause
            pause = None
        elif e["name"] == "BRAKE":
            if brake is not None:
                return False
            brake = frame
            pause_started_brake = pause is not None
        elif e["name"] == "STOP":
            if brake is None or stop is not None or frame <= brake:
                return False
            stop = frame
        elif e["name"] == "REPLAN":
            index = int(pause_started_brake) if brake is not None else 0
            counts[index] += 1
            if (
                stop is None
                or frame - stop < required
                or counts[index] > policy["max_replans"]
                or pause is not None
                or frame - brake - delay > round(policy["hold_s"] / dt)
                or log[stop]["truth_speed_mps"] >= stop_limit
                or np.any(speed[stop + 1 : frame + 1] >= stop_limit)
            ):
                return False
            for i in range(frame - required + 1, frame + 1):
                row = log[i]
                if (
                    row.get("phase") != "HOLD"
                    or row.get("watch_hits") != 0
                    or row.get("watch_unknown", 0) != 0
                    or row.get("inhibit", "missing") is not None
                    or speed[i] >= policy["hold_stop_mps"]
                ):
                    return False
            brake = stop = None
            delay = 0
        elif brake is not None and e["name"] in ("PARKED", "FORWARD", "REVERSE"):
            return False
    return brake is None or (stop is not None and events[-1]["name"] == "BLOCKED")


def evaluate(case, s, t, inputs, dt):
    limits = case["limits"]
    expect = case["expect"]
    truth = np.asarray(t["truth"], float)
    log = t["log"]
    start = log[0]["frame"]
    speed = reference_speed(t, dt)
    if (
        truth.shape != (len(log), 3)
        or not np.isfinite(truth).all()
        or not np.isfinite(speed).all()
        or any(r["frame"] != start + i for i, r in enumerate(log))
    ):
        raise ValueError("遥测帧不连续或数据无效")
    events = s["events"]
    names = [e["name"] for e in events]
    times = [e["frame"] - start for e in events]
    if times != sorted(times) or not 0 <= times[0] <= times[-1] < len(log):
        raise ValueError("事件时间错误")

    def at(name):
        return times[names.index(name)]

    required = {
        "park": "PLAN REVERSE PARKED",
        "stop_replan_park": "PLAN FORWARD CROSSING BRAKE STOP REPLAN REVERSE PARKED",
        "hold": "PLAN FORWARD BLOCK BRAKE STOP BLOCKED",
    }[expect].split()
    # 依次配对，避免把穿越之前的驾驶员暂停误计为对行人的响应。
    matched = {}
    cursor = -1
    for name in required:
        cursor = next(
            (t for n, t in zip(names, times) if n == name and t > cursor), None
        )
        if cursor is None:
            break
        matched[name] = cursor
    order = len(matched) == len(required) and names.count("PLAN") == 1
    duration = (len(log) - 1) * dt
    path = np.linalg.norm(np.diff(truth[:, :2], axis=0), axis=1)
    estimates = np.array([r["pose"] for r in log])
    metrics = dict(
        outcome=s.get("status", names[-1]),
        seconds=duration,
        path_m=float(path.sum()),
        collisions=len(s["collisions"]),
        speed_end=float(speed[-1]),
        replans=names.count("REPLAN"),
    )
    if estimates.shape != truth.shape or not np.isfinite(estimates).all():
        raise ValueError("无效估计位姿")
    metrics["localization_p95_m"] = float(
        np.percentile(np.linalg.norm(estimates[:, :2] - truth[:, :2], axis=1), 95)
    )
    if "localization" in log[0]:
        traces = [r["localization"] for r in log]
        angle = estimates[:, 2] - truth[:, 2]
        metrics.update(
            yaw_p95_deg=float(
                np.percentile(
                    np.abs(np.degrees(np.arctan2(np.sin(angle), np.cos(angle)))), 95
                )
            ),
            corner_sigma_peak_m=max(r["corner_sigma_m"] for r in traces),
            gnss_missing=sum(r["gnss"] == "missing" for r in traces),
            gnss_rejected=sum(r["gnss"] == "rejected" for r in traces),
            wheel_updates=sum(r["wheel_used"] for r in traces),
            rolling_updates=sum(
                r["wheel_used"] and r.get("wheel_source") in ("calibrated", "coast")
                for r in traces
            ),
        )
    gears = [n == "REVERSE" for n in names if n in ("FORWARD", "REVERSE")]
    metrics["shifts"] = sum(a != b for a, b in zip(gears, gears[1:]))
    checks = dict(
        sequence=order,
        collision_free=not s["collisions"],
        time=duration <= limits["seconds"],
        stopped=speed[-1] < limits["stop_mps"],
    )
    interactive = case.get("request", {}).get("mode") == "user"
    interrupted = interactive and names[-1] not in ("PARKED", "BLOCKED")
    if interactive:
        # 显式暂停和环境等待单独报告，后者仍占用任务预算。
        paused = sum(bool(r.get("paused")) for r in log) * dt
        wait = sum(r["phase"] == "HOLD" and not r.get("paused") for r in log) * dt
        metrics.update(
            pause_s=paused, environment_wait_s=wait, active_s=duration - paused - wait
        )
        manual = sum(r["phase"] in ("ARMING", "MANUAL") for r in log) * dt
        metrics["manual_s"] = manual
        metrics["active_s"] -= manual
        checks["time"] = (
            duration - paused - manual <= limits["seconds"]
            and manual <= inputs["parameters"]["driver"]["manual_s"] + 1e-9
        )
        if names[-1] == "ERROR":
            checks.pop("stopped")
        if interrupted:
            checks["sequence"] = names[-1] == s.get("status") and "PARKED" not in names
    if "PLAN" in names:
        steering = np.array([r["control"].get("steer", 0.0) for r in log[at("PLAN") :]])
        checks["steering"] = bool(
            np.all(np.abs(steering) <= 1)
            and np.all(
                np.abs(np.diff(steering))
                <= inputs["parameters"]["tracking"]["steer_rate_s"] * dt + 1e-9
            )
        )
    if "REPLAN" in names or ("BRAKE" in names and expect != "hold" and not interrupted):
        prefix = (
            events[: len(names) - names[::-1].index("REPLAN")]
            if interrupted
            else events
        )
        checks["recovery"] = recovery_valid(
            prefix, log, speed, inputs["parameters"]["tracking"], dt, limits["stop_mps"]
        )
    if order and expect != "park" and not interrupted:
        trigger = matched[required[2]]
        b = matched["BRAKE"]
        stop = matched["STOP"]
        until = matched["REPLAN"] if expect != "hold" else len(log)
        metrics.update(
            brake_s=(stop - b) * dt,
            response_s=(stop - trigger) * dt,
            stop_distance_m=float(path[trigger:stop].sum()),
            hold_s=(until - stop - 1) * dt,
        )
        # 12 个 50 ms 步相乘比 0.6 大一个浮点间隔，只消除这一个表示误差。
        checks.update(
            response=not any(
                e["name"] == "PAUSE" and trigger <= e["frame"] - start <= b
                for e in events
            )
            and speed[trigger] > limits["stop_mps"]
            and metrics["response_s"] <= np.nextafter(limits["max_stop_s"], np.inf),
            stationary=max(
                log[stop]["truth_speed_mps"],
                np.max(speed[stop + 1 : until], initial=0.0),
            )
            < limits["stop_mps"],
        )
    if not interrupted and expect == "hold":
        checks["blocked"] = (
            names[-1] == "BLOCKED"
            and not {"PARKED", "REPLAN", "REVERSE"}.intersection(names)
            and metrics.get("hold_s", 0) >= limits["min_hold_s"]
            and (
                log[-1].get("inhibit") == "NEAR_OBSTACLE"
                or (log[-1].get("inhibit") is None and log[-1].get("watch_hits", 0) > 0)
            )
        )
    elif not interrupted:
        checks["parked"] = names[-1] == "PARKED"
        if checks["parked"]:
            metrics.update(
                {
                    k: s[k]
                    for k in (
                        "position_m",
                        "heading_deg",
                        "margin_detected_m",
                    )
                }
            )
            metrics.update(
                geometry(
                    t["slot"],
                    truth[at("PLAN")],
                    truth[-1],
                    inputs["config"]["rig"],
                    inputs["reference"]["slots"],
                )
            )
            checks.update(
                **terminal_checks(
                    limits,
                    speed[-1],
                    s["position_m"],
                    s["heading_deg"],
                    metrics.get("margin_m", -1),
                ),
                matched=metrics.get("free", False),
                detected_margin=s["margin_detected_m"] >= limits["margin_m"],
                axis=metrics.get("axis_deg", 180) < limits["heading_deg"],
            )
    failures = [k for k, v in checks.items() if not v]
    return dict(
        **metrics, status="FAIL" if failures else "PASS", reason=", ".join(failures)
    )


def load(p):
    return json.loads(read(p))


def clean(cleanup):
    return {
        "actors_absent",
        "settings_restored",
        "weather_restored",
    } <= cleanup.keys() and all(x is True for x in cleanup.values())


def score(folder, entry, inputs, dt):
    key = entry["id"]
    if not re.fullmatch("[a-z][a-z0-9_]*_[0-9]{2}", key):
        raise ValueError(key)
    return score_run(folder / key, entry, inputs, dt)


def score_run(d, entry, inputs, dt):
    key = entry["id"]
    row = dict(id=key, wall_s=entry["wall_s"], status="ERROR", expect="unknown")
    try:
        case = load(d / "scenario.json")
        row.update(expect=case["expect"], map=case["scene"]["map"])
        if not clean(load(d / "cleanup.json")):
            raise ValueError("清理失败")
        if case.get("reject_occupied"):
            row["expect"] = "reject"
        if (d / "collision.json").exists():
            row["collisions"] = len(load(d / "collision.json"))
        emergency = bool(entry["error"])
        if emergency:
            if (d / "emergency.json").exists():
                evidence = load(d / "emergency.json")
                samples = evidence["samples"]
                row["collisions"] = len(evidence["collisions"])
                p = inputs["parameters"]
                stable = round(
                    p.get("driver", {}).get("stable_s", p["tracking"]["settle_s"]) / dt
                )
                prefix = load(d / "telemetry.json")["log"]
                confirmed = (
                    bool(prefix)
                    and bool(samples)
                    and 1 <= samples[0]["frame"] - prefix[-1]["frame"] <= 2
                    and all(0 <= x["speed_mps"] < np.inf for x in samples)
                    and len(samples) >= stable
                    and all(
                        0 <= x["speed_mps"] < p["tracking"]["stop_mps"]
                        for x in samples[-stable:]
                    )
                    and all(
                        b["frame"] == a["frame"] + 1
                        for a, b in zip(samples, samples[1:])
                    )
                )
                row.update(
                    task="FAILED",
                    outcome="ERROR",
                    safety="STOPPED"
                    if confirmed and evidence["confirmed"] and not row.get("collisions")
                    else "UNCONFIRMED",
                )
                if samples:
                    row["brake_observation_s"] = len(samples) * dt
                    row["speed_end"] = samples[-1]["speed_mps"]
            if not (
                row.get("safety")
                and (d / "summary.json").exists()
                and case.get("request", {}).get("mode") == "user"
            ):
                return dict(row, reason=entry["error"])
            emergency_safety = row["safety"]
            emergency_speed = row.get("speed_end")

        interactive = case.get("request", {}).get("mode") == "user"
        if interactive:
            from apa.evaluation.driver import assess as driver_assess
        plan = load(d / "planning.json") if (d / "planning.json").exists() else []
        if not plan and (not interactive or (d / "plans.json").exists()):
            raise ValueError("缺少规划记录")
        row.update(planning_ms=max(plan, default=0) * 1000, plans=len(plan))
        from apa.evaluation.evidence import consistent

        summary, tele = load(d / "summary.json"), load(d / "telemetry.json")
        row.update(evaluate(case, summary, tele, inputs, dt))
        # 新记录须逐帧提供遮挡检查；旧记录只复核当时保存的命中计数。
        valid = consistent(
            d,
            load,
            summary,
            tele,
            inputs["config"]["rig"],
            dt,
            case["limits"]["stop_mps"],
        )
        if entry.get("visibility_required") or any(
            "watch_unknown" in r for r in tele["log"]
        ):
            valid &= all(
                type(r.get("watch_unknown")) is int and r["watch_unknown"] >= 0
                for r in tele["log"]
                if "watch_hits" in r
            )
        if row["outcome"] in {
            "REPLAN_LIMIT",
            "NO_FEASIBLE_PATH",
            "LOCALIZATION_UNRELIABLE",
            "SENSOR_TIMEOUT",
            "SENSOR_FAULT",
            "NEAR_OBSTACLE",
        }:
            row["reason"] = row["outcome"]
            if row["outcome"] == "NO_FEASIBLE_PATH" and plan:
                reasons = load(d / "decisions.json")[-1]
                if reasons:
                    row["reason"] += " / " + ", ".join(sorted(set(reasons.values())))
        if "layout" in case:
            from apa.evaluation.aisle import assess

            assess(d, case, row, inputs, dt)
        if interactive:
            driver_assess(d, row, case, inputs, dt)
        if not valid:
            row.update(status="FAIL", evidence_valid=False, reason="执行记录不一致")
            if interactive:
                row.update(task="FAILED", safety="UNCONFIRMED")
            if emergency:
                emergency_safety = "UNCONFIRMED"
        if emergency:
            # 异常时主遥测仅覆盖故障前缀，停车结论只采用独立制动序列。
            row.update(
                status="ERROR",
                task="FAILED",
                reason=entry["error"],
                safety=emergency_safety,
                speed_end=emergency_speed,
            )
    except Exception as exc:
        row.update(status="ERROR", reason=str(exc), evidence_valid=False)
        if entry.get("error"):
            row["safety"] = "UNCONFIRMED"
    return row


def summarize(rows, planned):
    def count(group):
        return dict(passed=sum(r["status"] == "PASS" for r in group), total=len(group))

    return dict(
        planned=planned,
        executed=len(rows),
        errors=sum(r["status"] == "ERROR" for r in rows),
        collision_runs=sum(bool(r.get("collisions")) for r in rows),
        collision_observed=sum("collisions" in r for r in rows),
        all_cases=count(rows),
        parking=count([r for r in rows if r["expect"] in ("park", "stop_replan_park")]),
        hold=count([r for r in rows if r["expect"] == "hold"]),
        **(
            {"reject": count([r for r in rows if r["expect"] == "reject"])}
            if any(r["expect"] == "reject" for r in rows)
            else {}
        ),
    )


def validate_runs(manifest):
    ids = [e["id"] for e in manifest["runs"]]
    repeat = manifest["repeat"]
    expected = {
        f"{key}_{i:02d}" for key in {k[:-3] for k in ids} for i in range(1, repeat + 1)
    }
    if (
        not ids
        or any(not re.fullmatch("[a-z][a-z0-9_]*_[0-9]{2}", k) for k in ids)
        or len(ids) != manifest["planned"]
        or len(set(ids)) != len(ids)
        or set(ids) != expected
        or manifest.get("aborted")
        or any(e.get("clean") is not True for e in manifest["runs"])
    ):
        raise ValueError("批次编号重复、缺失或清理未完成")


def report(folder):
    manifest = load(folder / "manifest.json")
    validate_runs(manifest)
    inputs = load(folder / "inputs.json")
    if inputs.get("schema") != 1:
        raise ValueError("需要当前格式的批次，不能覆盖历史评分")
    rows = [score(folder, e, inputs, manifest["step_s"]) for e in manifest["runs"]]
    if any(r["status"] == "ERROR" or r.get("evidence_valid") is False for r in rows):
        raise ValueError(
            [
                r.get("reason")
                for r in rows
                if r["status"] == "ERROR" or r.get("evidence_valid") is False
            ]
        )
    stats = summarize(rows, manifest["planned"])
    stats["by_case"] = {
        key: summarize([r for r in rows if r["id"][:-3] == key], manifest["repeat"])
        for key in sorted({r["id"][:-3] for r in rows})
    }
    print(stats, flush=True)
    write_json(folder / "scores.json", dict(version=1, summary=stats, runs=rows))
    with (folder / "scores.csv").open("w", encoding="utf-8-sig", newline="") as f:
        w = csv.DictWriter(
            f, fieldnames=list(dict.fromkeys(k for r in rows for k in r))
        )
        w.writeheader()
        w.writerows(rows)
    from apa.evaluation.dashboard import render

    render(folder, manifest, stats, rows, inputs["reference"]["tolerance_m"])
    if any("requested" in r for r in rows):
        from apa.evaluation.aisle_view import render as maneuvers

        maneuvers(folder, rows, inputs)
