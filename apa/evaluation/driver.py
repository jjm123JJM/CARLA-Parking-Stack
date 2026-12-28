"""按执行后的独立速度、控制归属和事件核验驾驶员意图。"""
import numpy as np
from apa.evaluation.benchmark import load, reference_speed
from apa.runtime.driver import allowed, rejection, transition


def timeline(trace, log):
    state = None
    frame = log[0]["frame"]
    for i, e in enumerate(trace):
        if not frame <= e["frame"] <= log[-1]["frame"]:
            return False
        frame = e["frame"]
        if "action" in e:
            if e["state"] != state or not allowed(state, e["action"]):
                return False
        else:
            if i < len(trace) - 1:
                if not transition(state, e["state"]):
                    return False
                expected = {
                    "ARMING": "SAFETY",
                    "STOPPING": "SAFETY",
                    "MANUAL": "DRIVER",
                }.get(e["state"], "AUTO")
                if e["owner"] != expected:
                    return False
            state = e["state"]
    return frame == log[-1]["frame"] and trace[-1].get("owner") == "NONE"


def controls(log, speed, limit):
    # 独立检查逐帧归属、换向前实际车速及人工输入的因果关系。
    for k, r in enumerate(log):
        phase = r["phase"]
        owner = {"MANUAL": "DRIVER", "STOPPING": "SAFETY", "ARMING": "SAFETY"}.get(
            phase, "AUTO"
        )
        if r.get("owner") != owner:
            return False
        c = r["control"]
        if not (
            0 <= c.get("throttle", 0) <= 1
            and 0 <= c.get("brake", 1) <= 1
            and abs(c.get("steer", 0)) <= 1
        ):
            return False
        if k:
            prev = log[k - 1]
            shift = phase == "SHIFT" and prev["phase"] != "SHIFT"
            if (
                shift
                or c.get("reverse", False) != prev["control"].get("reverse", False)
            ) and speed[k - 1] >= limit:
                return False
        if phase == "MANUAL":
            drive, steer = r["manual_input"]
            if drive not in (-1, 0, 1) or steer not in (-1, 0, 1):
                return False
            if c["throttle"] and (not drive or c["reverse"] != (drive < 0)):
                return False
            if not drive and c["brake"] != 1:
                return False
    return True


def assess(d, row, case, snap, dt):
    trace = load(d / "driver.json")
    summary = load(d / "summary.json")
    tele = load(d / "telemetry.json")
    log = tele["log"]
    events = summary["events"]
    names = [e["name"] for e in events]
    outcome = names[-1]
    actions = [e for e in trace if "action" in e]
    limit = case["limits"]
    speeds = reference_speed(tele, dt)
    first = log[0]["frame"]
    cfg = snap["parameters"]["driver"]
    stable = round(cfg["stable_s"] / dt)
    targets = [int(n[7:]) for n in names if n.startswith("TARGET_")]
    checks = dict(
        trace=timeline(trace, log)
        and trace[-1]["state"] == outcome
        and all(x["frame"] == first + i for i, x in enumerate(log)),
        stopped=len(log) >= stable and max(speeds[-stable:]) < limit["stop_mps"],
        collision_free=not summary["collisions"],
    )
    if outcome == "ERROR":
        checks["stopped"] = row.get("safety") == "STOPPED"
        checks["prefix"] = row["status"] == "PASS"
    from apa.evaluation.evidence import GEARS

    states = [
        (e["frame"], e["state"])
        for e in trace
        if "action" not in e and e["state"] in GEARS
    ]
    moves = [(e["frame"], e["name"]) for e in events if e["name"] in GEARS]
    checks["controls"] = controls(log, speeds, limit["stop_mps"]) and states == moves
    if (d / "preview.json").exists():
        preview = load(d / "preview.json")
        candidates = load(d / "candidates.json")
        checks["trace"] &= len(preview) == len(candidates) and all(
            str(c["track_id"]) in preview
            and (
                preview[str(c["track_id"])] == c["occupancy"]
                if c["occupancy"] != "free"
                else preview[str(c["track_id"])] not in ("occupied", "unknown")
            )
            for c in candidates
        )
    checks["target_events"] = bool(targets) == ("PLAN" in names)
    checks["commands"] = [
        (a["frame"], a["action"]) for a in actions if a["action"] in ("PAUSE", "RESUME")
    ] == [(e["frame"], e["name"]) for e in events if e["name"] in ("PAUSE", "RESUME")]
    # 在仿真真值上离线核验定位连续性，真值不进入车辆控制。
    err = np.linalg.norm(
        np.array([x["pose"][:2] for x in log]) - np.array(tele["truth"])[:, :2], axis=1
    )
    row["position_peak_m"] = float(err.max())
    # 估计误差预算独立于车身净距。
    checks["position"] = err.max() <= limit.get("localization_m", 0.08)
    checks["health"] = all(
        r["localization"]["corner_sigma_m"]
        <= snap["parameters"]["localization"]["limit_sigma_m"]
        or r["phase"] in ("STOPPING", "SEARCH")
        or r.get("inhibit") == "LOCALIZATION_UNRELIABLE"
        for r in log
    )
    paused = False
    changes = {
        e["frame"]: e["name"] for e in events if e["name"] in ("PAUSE", "RESUME")
    }
    for r in log:
        change = changes.get(r["frame"] - 1)
        if change:
            paused = change == "PAUSE"
        if r.get("paused") and r["phase"] not in ("BRAKE", "HOLD"):
            checks["commands"] = False
        if r["phase"] in ("BRAKE", "HOLD") and r.get("paused") != paused:
            checks["commands"] = False
    if "UNAVAILABLE" in [e["state"] for e in trace] and outcome != "SAFE_STOP":
        preview = load(d / "preview.json")
        checks["rejected"] = (
            outcome == rejection(preview) and not targets and not row["plans"]
        )
        row["rejections"] = preview
    if targets and "PLAN" in names:
        preview = load(d / "preview.json")
        picks = [e for e in actions if e["action"] in ("SELECT", "CONFIRM")]
        checks["confirm"] = (
            len(picks) >= 2
            and [e["action"] for e in picks[-2:]] == ["SELECT", "CONFIRM"]
            and all(e["track"] == targets[0] for e in picks[-2:])
            and preview.get(str(targets[0])) == "ok"
            and len(set(targets)) == 1
            and all(e["frame"] == events[names.index("PLAN")]["frame"] for e in picks)
            and sum(e["action"] == "CONFIRM" for e in picks) == 1
            and all(preview.get(str(e["track"])) == "ok" for e in picks)
            and load(d / "selection.json")["request"]["track"] == targets[0]
        )
    requests = [e for e in events if e["name"].endswith("_REQUEST")]
    checks["request_count"] = len(requests) <= 1
    if not requests:
        checks["auto"] = (
            all(r["owner"] == "AUTO" for r in log)
            and outcome not in ("SAFE_STOP", "TAKEN_OVER", "CANCELLED")
            and not any(
                a["action"] in ("STOP", "CLOSE", "TAKEOVER", "CANCEL", "END")
                for a in actions
            )
        )
    if requests:
        request = requests[0]
        i = request["frame"] - first
        cause = request["name"][:-8]
        checks["intent"] = (
            any(
                e["action"]
                in {
                    "SAFE_STOP": ("STOP", "CLOSE"),
                    "CANCELLED": ("CANCEL",),
                    "TAKEOVER": ("TAKEOVER",),
                }.get(cause, ())
                and e["frame"] == request["frame"]
                for e in actions
            )
            or cause in ("PAUSE_TIMEOUT", "SELECTION_TIMEOUT")
            or (
                cause in ("SENSOR_TIMEOUT", "SENSOR_FAULT", "LOCALIZATION_UNRELIABLE")
                and log[i].get("inhibit") == cause
            )
        )
        checks["termination"] = (
            outcome == cause
            or (
                outcome == "SAFE_STOP"
                and any(
                    e["action"] in ("STOP", "CLOSE") and e["frame"] >= request["frame"]
                    for e in actions
                )
            )
            or (
                cause == "TAKEOVER"
                and outcome
                in (
                    "TAKEN_OVER",
                    "MANUAL_TIMEOUT",
                    "CANCELLED",
                    "NEAR_OBSTACLE",
                    "SENSOR_TIMEOUT",
                    "SENSOR_FAULT",
                    "LOCALIZATION_UNRELIABLE",
                )
            )
        )
        checks["before_request"] = all(r["owner"] == "AUTO" for r in log[: i + 1])
        checks["released"] = all(
            r["owner"] in ("SAFETY", "DRIVER")
            and (
                r["phase"] == "MANUAL"
                if r["owner"] == "DRIVER"
                else r["control"]["brake"] == 1 and r["control"]["throttle"] == 0
            )
            for r in log[i + 1 :]
        )
        if "MANUAL_BRAKE" in names:
            end = events[names.index("MANUAL_BRAKE")]["frame"] - first
            row["manual_stop_s"] = next(
                (
                    (k - end) * dt
                    for k in range(end + 1, len(log))
                    if speeds[k] < limit["stop_mps"]
                ),
                len(log) * dt,
            )
            checks["manual_braked"] = row["manual_stop_s"] <= np.nextafter(
                limit["max_stop_s"], np.inf
            )
        checks["terminal"] = all(r["owner"] == "SAFETY" for r in log[-stable:])
        manual = [k for k, r in enumerate(log) if r["owner"] == "DRIVER"]
        checks["handover"] = (
            not manual and "MANUAL" not in names and outcome != "TAKEN_OVER"
        ) or (
            bool(manual)
            and "ARMING" in names
            and "MANUAL" in names
            and "MANUAL_BRAKE" in names
            and log[manual[0] - 1].get("held") is False
            and log[manual[0] - 1]["phase"] == "ARMING"
            and events[names.index("MANUAL")]["frame"] == first + manual[0] - 1
            and events[names.index("MANUAL_BRAKE")]["frame"] == first + manual[-1]
            and cause == "TAKEOVER"
            and manual[0] - i > stable
            and max(speeds[manual[0] - stable : manual[0]]) < limit["stop_mps"]
            and manual == list(range(manual[0], manual[-1] + 1))
        )
        stop = next(
            (k for k in range(i + 1, len(log)) if speeds[k] < limit["stop_mps"]),
            len(log),
        )
        row.update(
            response_s=(stop - i) * dt,
            request_speed_mps=float(speeds[i]),
            manual_frames=len(manual),
            manual_peak_mps=float(max(speeds[manual], default=0.0)),
            manual_throttle_frames=sum(
                log[k]["control"]["throttle"] > 0 for k in manual
            ),
        )
        checks["braked"] = row["response_s"] <= np.nextafter(
            limit["max_stop_s"], np.inf
        )
        if outcome == "TAKEN_OVER":
            checks["manual"] = (
                cause == "TAKEOVER"
                and "MANUAL" in names
                and "MANUAL_BRAKE" in names
                and any(
                    e["action"] == "END"
                    and e["frame"] == events[names.index("MANUAL_BRAKE")]["frame"]
                    for e in actions
                )
            )
    if "PAUSE" in names and outcome == "PARKED":
        checks["resumed"] = names.count("PAUSE") == names.count("RESUME") and all(
            any(a["frame"] == e["frame"] and a["action"] == "RESUME" for a in actions)
            for e in events
            if e["name"] == "RESUME"
        )
    if "PAUSE" in names:
        for pos, event in enumerate(events):
            if event["name"] != "PAUSE":
                continue
            i = event["frame"] - first
            stopped = next(
                (k for k in range(i + 1, len(log)) if speeds[k] < limit["stop_mps"]),
                len(log),
            )
            row["pause_stop_s"] = max(row.get("pause_stop_s", 0.0), (stopped - i) * dt)
            checks["pause_stop"] = row["pause_stop_s"] <= np.nextafter(
                limit["max_stop_s"], np.inf
            )
            if outcome == "PARKED":
                resume = next(
                    (
                        e["frame"] - first
                        for e in events[pos + 1 :]
                        if e["name"] == "RESUME"
                    ),
                    None,
                )
                replanned = next(
                    (
                        e["frame"] - first
                        for e in events[pos + 1 :]
                        if e["name"] == "REPLAN"
                    ),
                    None,
                )
                checks["held"] = (
                    checks.get("held", True)
                    and resume is not None
                    and replanned is not None
                    and stopped <= resume <= replanned
                    and all(
                        x["control"].get("brake", 1.0) > 0
                        and not x["control"].get("throttle", 0)
                        for x in log[i + 1 : replanned + 1]
                    )
                )
    row["safety"] = (
        "STOPPED" if checks["stopped"] and checks["collision_free"] else "UNCONFIRMED"
    )
    normal = {"SAFE_STOP", "CANCELLED", "TAKEN_OVER"}
    refused = checks.get("rejected", False)
    if row["status"] == "PASS":
        if outcome in normal:
            row["status"] = "STOPPED"
        elif refused:
            row["status"] = "REJECTED"
        elif outcome not in ("PARKED", "BLOCKED"):
            row.update(status="FAIL", reason=outcome)
    failures = [k for k, v in checks.items() if not v]
    if failures:
        row.update(
            status="FAIL",
            reason=", ".join(filter(None, [row.get("reason"), *failures])),
        )
    row["driver_checks"] = {k: bool(v) for k, v in checks.items()}
    row["task"] = "FAILED" if row["status"] == "FAIL" else outcome


EXPECTED = {
    "cancel": "CANCELLED",
    "shift_takeover": "TAKEN_OVER",
    "takeover": "TAKEN_OVER",
    "stop": "SAFE_STOP",
    "pause": "PARKED",
    "blocked_resume": "PARKED",
    "panel": "PARKED",
    "choice": "PARKED",
    "unavailable": "ALL_OCCUPIED",
    "reverse_pause": "PARKED",
    "reverse_takeover": "TAKEN_OVER",
    "repeat": "PARKED",
    "early_pause": "PARKED",
    "fault": "SENSOR_TIMEOUT",
    "nav_loss": "ERROR",
}


def check_trial(d, name, row):
    if row.get("evidence_valid") is False or not row.get("driver_checks"):
        return False
    expected = EXPECTED[name]
    if name == "nav_loss":
        return (
            row["status"] == "ERROR"
            and "定位超时" in row.get("reason", "")
            and row.get("safety") == "STOPPED"
            and all(row["driver_checks"].values())
            and all(load(d / "cleanup.json").values())
            and load(d / "transport.json")["stats"].get("lost", 0) > 0
        )
    status = {
        "PARKED": "PASS",
        "ALL_OCCUPIED": "REJECTED",
        "SENSOR_TIMEOUT": "FAIL",
    }.get(expected, "STOPPED")
    if (
        row.get("outcome") != expected
        or row["status"] != status
        or row.get("safety") != "STOPPED"
        or not all(row["driver_checks"].values())
    ):
        return False
    log = load(d / "telemetry.json")["log"]
    actions = [e for e in load(d / "driver.json") if "action" in e]
    if name == "choice":
        picks = [e["track"] for e in actions if e["action"] == "SELECT"]
        return len(set(picks)) >= 2 and row["reference"] is not None
    if name == "fault":
        return (
            row["reason"] == expected
            and load(d / "transport.json")["stats"].get("lost", 0) > 0
        )
    if name == "unavailable":
        return all(x == "occupied" for x in row["rejections"].values())
    if expected == "TAKEN_OVER":
        moving = row["manual_throttle_frames"] > 0 and row["manual_peak_mps"] > 0.03
        if name == "shift_takeover":
            return (
                moving
                and any(
                    a["state"] == "SHIFT" and a["action"] == "PAUSE" for a in actions
                )
                and any(
                    a["state"] == "PAUSED" and a["action"] == "TAKEOVER"
                    for a in actions
                )
            )
        if name == "reverse_takeover":
            return (
                moving
                and sum(r.get("held", False) for r in log) >= 6
                and {
                    r["control"]["reverse"]
                    for r in log
                    if r["phase"] == "MANUAL" and r["control"]["throttle"]
                }
                == {True, False}
            )
        return moving
    if expected == "PARKED":
        resume = [e for e in actions if e["action"] == "RESUME"]
        if name in ("blocked_resume", "repeat"):
            if not all(
                log[e["frame"] - log[0]["frame"]].get("watch_hits", 0) > 0
                for e in resume
            ):
                return False
        if name == "early_pause":
            names = [e["name"] for e in load(d / "summary.json")["events"]]
            if (
                names.count("CROSSING") != 1
                or names.count("REPLAN") != 2
                or not names.index("REPLAN") < names.index("CROSSING")
            ):
                return False
        if name == "reverse_pause" and not any(
            e["state"] == "REVERSE" and e["action"] == "PAUSE" for e in actions
        ):
            return False
        return (
            row["replans"] == (2 if name == "early_pause" else 1)
            and len(resume) == (2 if name == "repeat" else 1)
            and row["driver_checks"].get("resumed", False)
        )
    return True
