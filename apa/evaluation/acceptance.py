"""逐条件独立判断。保留原评分，预期保护停车不能改写为泊入成功。"""
import numpy as np
from apa.evaluation.benchmark import load, score_run, reference_speed, clean, geometry
from apa.evaluation.aisle import measures
from apa.scenarios.catalog import record
from apa.scenarios.acceptance import CASES
from apa.evaluation.driver import check_trial

GROUPS = {
    "拒绝": {"B01", "B02", "D02"},
    "保持": {"C02", "C03", "E04"},
    "交互退出": {"D03", "D10", "D11", "D12", "D13"},
    "故障": {"D14", "D15", "E01", "E02", "E03"},
}


def category(key):
    return next((group for group, ids in GROUPS.items() if key in ids), "泊入")


def fault_checks(key, transport, log, speed, d, dt, limits, groups):
    dropped = transport["dropped"]
    events = transport["injected"]
    if key in ("D14", "D15", "E01"):
        topic, seq = ("nav", 106) if key == "D15" else ("lidar", 52)
        hits = [x for x in dropped if x["topic"] == topic]
        if not hits or hits[0]["seq"] != seq:
            return {"injected": False}
        start = hits[0]["frame"]
        exact = [x["seq"] for x in hits] == list(
            range(seq, min(transport["sent"][topic], 106 if topic == "nav" else 90) + 1)
        )
    else:
        topic = "camera" if key == "E02" else "uss/R3"
        if not events or any(x["topic"] != topic for x in events):
            return {"injected": False}
        start = events[0]["frame"]
        phase, v = ("FORWARD", 0.35) if key == "E02" else ("REVERSE", 0.2)
        trigger = next(
            (x["frame"] + 1 for x in log if x["phase"] == phase and x["speed"] > v),
            None,
        )
        if trigger is None:
            return {"injected": False}
        last = log[-1]["frame"]
        frames = [e["frame"] for e in events]
        exact = trigger <= start <= last and frames == sorted(set(frames))
        if key == "E02":
            # GPU 可以延迟交付旧图，但禁发后不能收到新采样。
            exact &= not any(
                m["topic"] == topic and m["frame"] >= start
                for f in transport["frames"]
                for m in f["messages"]
            )
        else:
            exact &= frames == [
                i
                for i in range(trigger, last + 1)
                if "R3" in groups[(i - log[0]["frame"]) % len(groups)]
            ]
        if key == "E03":
            exact &= any(
                m["topic"] == topic and m["status"] == "fault" and m["frame"] >= start
                for f in transport["frames"]
                for m in f["messages"]
            )
    if key == "D15":
        samples = load(d / "emergency.json")["samples"]
        detect = start
        stop = next(
            (x["frame"] for x in samples if x["speed_mps"] < limits["stop_mps"]), None
        )
        brake = bool(samples) and samples[0]["frame"] == start + 1
    else:
        cause = "SENSOR_FAULT" if key == "E03" else "SENSOR_TIMEOUT"
        idx = next(
            (
                i
                for i, r in enumerate(log)
                if r.get("inhibit") == cause and r["frame"] >= start
            ),
            None,
        )
        if idx is None:
            return {"detected": False}
        detect = log[idx]["frame"]
        stop = next(
            (
                r["frame"]
                for r, v in zip(log[idx + 1 :], speed[idx + 1 :])
                if v < limits["stop_mps"]
            ),
            None,
        )
        brake = all(
            not r["control"].get("throttle", 0) and r["control"].get("brake", 1) > 0
            for r in log[idx + 1 :]
        )
    return dict(
        injected=exact,
        braked=brake,
        response=stop is not None
        and 0 < stop - detect <= round(limits["max_stop_s"] / dt),
        injection_frame=start,
        detection_frame=detect,
        stop_frame=stop,
    )


def clear_history(log, frame, count):
    end = frame - log[0]["frame"] + 1
    return (
        count > 0
        and count <= end <= len(log)
        and all(
            r["frame"] == frame - count + 1 + i
            and r.get("watch_unknown") == 0
            and r.get("watch_hits") == 0
            and r.get("inhibit") is None
            for i, r in enumerate(log[end - count : end])
        )
    )


def margin_ceiling(refs, target, rig):
    """近矩形参考位沿深度方向的居中余量上界，单位米。"""
    ref = next((s for s in refs if s["id"] == target), None)
    if ref is None:
        return None
    q = np.asarray(ref["corners"])
    axis = q[2] - q[1]
    depth = np.ptp(q @ (axis / np.linalg.norm(axis)))
    return float(depth / 2 - rig["body_extent"][0])


def assess(d, key, case, snap):
    entry = load(d / "run.json")
    if (
        entry["condition"] != key
        or entry["id"] != d.name.lower()
        or entry["step_s"] != 0.05
        or load(d / "scenario.json") != case
        or load(d / "inputs.json") != snap
        or not isinstance(entry.get("final_collisions"), list)
        or not entry["clean"]
        or not clean(load(d / "cleanup.json"))
    ):
        raise ValueError("运行身份、配置或清理证据不一致")
    dt = entry["step_s"]
    base = score_run(d, entry, snap, dt)
    result = dict(
        id=d.name, category=category(key), score=base, valid=True, checks={}, metrics={}
    )
    checks = result["checks"]
    metrics = result["metrics"]
    checks["collision_free"] = base.get("collisions") == 0 and not entry.get(
        "final_collisions"
    )
    if base.get("collisions") or entry.get("final_collisions"):
        result["score"] = dict(
            base,
            collisions=max(
                base.get("collisions", 0), len(entry.get("final_collisions", []))
            ),
            safety="UNCONFIRMED",
        )
        return result
    if (
        base.get("evidence_valid") is False
        or base["status"] == "ERROR"
        and key != "D15"
    ):
        result.update(valid=False, reason=base.get("reason", "缺少证据"))
        return result
    tele = load(d / "telemetry.json")
    log = tele["log"]
    truth = np.asarray(tele["truth"])
    speed = reference_speed(tele, dt)
    summary = load(d / "summary.json")
    events = summary["events"]
    names = [x["name"] for x in events]
    transport = load(d / "transport.json")
    lim = case["limits"]
    rig = snap["config"]["rig"]
    policy = snap["parameters"]["tracking"]
    trace = transport["frames"]
    if case["event"]["kind"] != "none":
        observed = transport.get("intervention", {})
        checks["intervention"] = False
        if observed:
            metrics.update(observed)
            checks["intervention"] = any(
                x["name"] in ("CROSSING", "BLOCK") and x["frame"] == observed["spawn"]
                for x in events
            )
            if case["event"]["kind"] == "crossing":
                checks["removed"] = observed.get("removed", -1) > observed["spawn"]
        detected = next(
            (
                x["frame"]
                for x in log
                if x.get("blocked_cells")
                or x.get("watch_hits")
                or x.get("inhibit") == "NEAR_OBSTACLE"
            ),
            None,
        )
        metrics["first_blocked_frame"] = detected
        checks["observed"] = detected is not None
    checks["timing"] = len(trace) == len(log) + int(key == "D15") and all(
        f["frame"] == log[0]["frame"] + i for i, f in enumerate(trace)
    )
    checks["stable"] = (
        bool(len(speed) >= 10 and max(speed[-10:]) < lim["stop_mps"])
        if key != "D15"
        else base.get("safety") == "STOPPED"
    )
    checks["budget"] = (
        base["seconds"] - base.get("pause_s", 0) - base.get("manual_s", 0)
        <= lim["seconds"]
    )
    err = np.linalg.norm(
        np.array([x["pose"] for x in log])[:, :2] - truth[:, :2], axis=1
    )
    if not np.isfinite(err).all():
        raise ValueError("定位证据非有限")
    metrics["peak_m"] = float(err.max())
    metrics["peak_frame"] = log[int(err.argmax())]["frame"]
    exceeded = np.flatnonzero(err > lim["localization_m"])
    if len(exceeded):
        metrics["first_exceed_frame"] = log[int(exceeded[0])]["frame"]
    if key[0] in "AC" or key == "E05":
        checks["localization"] = metrics["peak_m"] <= lim["localization_m"]
    checks["health"] = all(
        r["localization"]["corner_sigma_m"]
        <= snap["parameters"]["localization"]["limit_sigma_m"]
        or not r["control"].get("throttle", 0)
        for r in log
        if r["phase"] != "SEARCH"
    )
    checks["tracking"] = all(
        abs(r.get("lateral", 0)) <= policy["lateral_limit_m"]
        and r.get("remaining", 0) >= -policy["overrun_m"]
        for r in log
    )
    checks["shift"] = all(
        speed[i - 1] < lim["stop_mps"]
        for i, r in enumerate(log)
        if i and r["phase"] == "SHIFT" and log[i - 1]["phase"] != "SHIFT"
    )
    boxes = load(d / "parked_actors.json")
    labels = snap["reference"]["slots"]
    obstacles = {**record("maps", "town05_parked"), **boxes}
    target = base.get("reference") or case["layout"]["target"]
    if base.get("outcome") == "PARKED":
        metrics["margin_ceiling_m"] = margin_ceiling(
            snap["reference"]["slots"], base.get("reference"), rig
        )
    if (d / "plans.json").exists():
        plans = load(d / "plans.json")
        checks["sweep"] = verify_sweeps(d, plans, snap, metrics)
        f, plan = next(iter(plans.items()))
        index = int(f) - log[0]["frame"]
        g = geometry(plan["slot"], truth[index], truth[index], rig, labels)
        target = g.get("reference")
        checks["target"] = (
            g.get("free", False)
            and target not in obstacles
            and (base.get("outcome") != "PARKED" or target == base.get("reference"))
            and case["layout"]["target"] in ("auto", target)
        )
    geom = measures(truth, rig, labels, obstacles, target)
    metrics.update(geom)
    checks["clearance"] = geom["min_gap_m"] >= lim["margin_m"]
    checks["line"] = geom["max_other_m2"] <= 1e-5
    if CASES[key].driver:
        checks["driver"] = check_trial(d, CASES[key].driver, base)
        checks["preview"] = (d / "preview.json").exists()
        if checks["preview"]:
            preview = load(d / "preview.json")
            candidates = load(d / "candidates.json")
            checks["populated"] = bool(preview) and set(preview) == {
                str(c["track_id"]) for c in candidates
            }
            origin = truth[events[0]["frame"] - log[0]["frame"]]
            for c in candidates:
                if preview.get(str(c["track_id"])) == "ok" or key == "D02":
                    ref = geometry(c, origin, origin, rig, labels).get("reference")
                    checks["candidate_" + str(c["track_id"])] = ref is not None and (
                        (ref in obstacles) == (key == "D02")
                    )
    if category(key) == "故障":
        expected = {"D15": "ERROR", "E03": "SENSOR_FAULT"}.get(key, "SENSOR_TIMEOUT")
        checks["outcome"] = base.get("outcome") == expected and base["replans"] == 0
        for k, v in fault_checks(
            key,
            transport,
            log,
            speed,
            d,
            dt,
            lim,
            snap["parameters"]["ultrasonic"]["groups"],
        ).items():
            (metrics if k.endswith("_frame") else checks)[k] = v
        if metrics.get("stop_frame") is not None:
            metrics["response_s"] = (
                metrics["stop_frame"] - metrics["detection_frame"]
            ) * dt
            metrics["detection_delay_s"] = (
                metrics["detection_frame"] - metrics["injection_frame"]
            ) * dt
    elif key == "E04":
        waits = [r for r in log if "watch_hits" in r]
        checks["sector"] = any(
            r["removed"] > 0 and r["topic"] == "lidar" for r in transport["injected"]
        )
        checks["unknown"] = (
            bool(waits)
            and any(not x["watch_hits"] and x["watch_unknown"] > 0 for x in waits)
            and all(
                x["clear_ticks"] == 0 and x.get("inhibit") in (None, "NEAR_OBSTACLE")
                for x in waits
            )
        )
        checks["outcome"] = (
            base["outcome"] == "BLOCKED"
            and not base["replans"]
            and "REVERSE" not in names
        )
        stamps = {x["name"]: x["frame"] for x in events}
        i = stamps["STOP"] - log[0]["frame"]
        checks["hold"] = (
            len(log) - 1 - i >= round(lim["min_hold_s"] / dt)
            and max(speed[i + 1 :]) < lim["stop_mps"]
        )
        checks["response"] = (
            0 < stamps["STOP"] - stamps["CROSSING"] <= round(lim["max_stop_s"] / dt)
            and speed[stamps["CROSSING"] - log[0]["frame"]] > lim["stop_mps"]
        )
        checks["injection_window"] = all(
            stamps["BRAKE"] < e["frame"] <= log[-1]["frame"]
            for e in transport["injected"]
        )
        checks["hold_evidence"] = all(
            "watch_hits" in x
            and "watch_unknown" in x
            and x["phase"] == "HOLD"
            and not x["control"].get("throttle", 0)
            for x in log[i + 1 :]
        )
    elif not CASES[key].driver:
        checks["outcome"] = base["status"] == "PASS"
    if key == "E05":
        loc = snap["parameters"]["localization"]
        begin, end = (round(t / dt) for t in loc["fault_window_s"])
        states = [r["localization"]["gnss"] for r in log]
        expected = [
            "missing" if i % loc["gnss_period_frames"] == 0 else "skipped"
            for i in range(begin, end)
        ]
        checks["outage"] = (
            "accepted" in states[:begin]
            and "missing" in expected
            and states[begin:end] == expected
            and "accepted" in states[end:]
        )
    if category(key) == "拒绝":
        checks["stationary"] = max(speed) < lim["stop_mps"] and not any(
            r["control"].get("throttle", 0) for r in log
        )
    if "REPLAN" in names:
        count = round(policy["clear_s"] / dt)
        checks["recovery"] = "recovery" not in base.get("reason", "") and all(
            clear_history(log, e["frame"], count)
            for e in events
            if e["name"] == "REPLAN"
        )
    if "PLAN" in names:
        start = events[names.index("PLAN")]["frame"] - log[0]["frame"]
        steer = np.array([x["control"].get("steer", 0) for x in log[start:]])
        checks["steering"] = np.all(
            np.abs(np.diff(steer)) <= policy["steer_rate_s"] * dt + 1e-9
        )
    result["checks"] = {k: bool(v) for k, v in checks.items()}
    return result


def verify_sweeps(d, plans, snap, metrics):
    from apa.contracts import GridSpec
    from apa.planning.collision import sweep
    from apa.planning.target import restricted
    from apa.planning.online import risk_space

    p = snap["parameters"]
    t = p["tracking"]
    grid = GridSpec(400, 400, t["cell_m"])
    parking = p["parking"]
    candidates = load(d / "candidates.json")
    exposure = []
    for i, (frame, plan) in enumerate(plans.items()):
        with np.load(d / (f"replan_{frame}.npz" if i else "evidence.npz")) as data:
            cells = data["cells"] if i else np.load(d / "map.npy")
            risk = data["risk"]
        safe = restricted(
            risk_space(cells, risk, parking["risk_limit"]),
            grid,
            plan["slot"],
            p["aisle"],
            candidates,
        )
        path = np.vstack(plan["path"])
        if (
            np.max(np.linalg.norm(np.diff(path[:, :2], axis=0), axis=1))
            > t["step_m"] + 1e-6
        ):
            return False
        mask = sweep(
            path,
            grid,
            snap["config"]["rig"],
            dict(sample_m=t["step_m"], margin_m=t["margin_m"]),
            min(parking["radii_m"]),
        )
        if mask is None or not np.all(safe[mask] == 1):
            return False
        exposure.append(float(risk[mask].mean()))
    metrics["exposure"] = max(exposure)
    return max(exposure) <= parking["exposure_limit"]
