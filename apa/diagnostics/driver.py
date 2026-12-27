"""复用在线任务内核，通过驾驶员接口注入动作。"""
import argparse
from apa.runtime.driver import Input
from apa.runtime.runner import inputs, connect, run_single
from apa.scenarios.catalog import expand
from apa.storage import ROOT, experiment, write_json


class Script:
    def __init__(self, mode):
        self.mode = mode
        self.sent = False
        self.since = None
        self.previous = None
        self.switched = False
        self.pauses = 0

    def poll(self, v):
        if v.state != self.previous:
            self.previous = v.state
            self.since = v.frame
        age = v.frame - self.since
        if v.state == "SELECT":
            if self.mode == "cancel":
                return Input("CANCEL")
            return Input("SELECT", next(k for k, _, s in v.slots if s == "ok"))
        if v.state == "CONFIRM":
            if self.mode == "choice" and not self.switched:
                self.switched = True
                return Input(
                    "SELECT",
                    next(
                        (k for k, _, s in v.slots if s == "ok" and k != v.selected),
                        v.selected,
                    ),
                )
            return Input("CONFIRM", v.selected)
        if (
            self.mode == "early_pause"
            and not self.sent
            and v.state == "FORWARD"
            and age >= 6
        ):
            self.sent = True
            return Input("PAUSE")
        if self.mode == "shift_takeover":
            if v.state == "SHIFT" and age >= 4:
                return Input("PAUSE")
            if v.state == "PAUSED":
                return Input("TAKEOVER")
        if self.mode == "repeat" and v.state == "HOLD" and self.pauses < 2 and age >= 2:
            self.pauses += 1
            return Input("PAUSE")
        if (
            self.mode == "reverse_pause"
            and v.state == "REVERSE"
            and v.speed > 0.35
            and not self.sent
        ):
            self.sent = True
            return Input("PAUSE")
        if self.mode == "reverse_takeover":
            if v.state == "REVERSE" and v.speed > 0.35:
                return Input("TAKEOVER")
            if v.state == "ARMING":
                return Input(drive=1 if age < 6 else 0)
            if v.state == "MANUAL":
                if age >= 42:
                    return Input("END")
                return Input(drive=-1 if age < 10 else 1 if age < 32 else 0)
        if self.mode == "blocked_resume" and v.state == "HOLD" and not self.sent:
            self.sent = True
            return Input("PAUSE")
        if v.state == "PAUSED" and age >= (
            5 if self.mode in ("repeat", "blocked_resume") else 40
        ):
            return Input("RESUME")
        if v.state == "MANUAL":
            return (
                Input("END")
                if age >= 22
                else Input(drive=1 if age < 12 else 0, steer=-1 if age < 5 else 0)
            )
        if (
            self.mode in ("pause", "takeover", "stop")
            and not self.sent
            and v.speed > 0.35
            and v.state == ("REVERSE" if self.mode == "stop" else "FORWARD")
        ):
            self.sent = True
            return Input(
                dict(pause="PAUSE", takeover="TAKEOVER", stop="STOP").get(self.mode, "")
            )
        return Input()


def panel_trial():
    """用真实画布的点击区域走一遍选位、确认、暂停、恢复。"""
    from types import SimpleNamespace
    from apa.apps.panel import Panel

    class ClickPanel(Panel):
        def __init__(self):
            super().__init__(hidden=True)
            self.sent = set()

        def poll(self, v):
            action = {
                "SELECT": "SELECT",
                "CONFIRM": "CONFIRM",
                "FORWARD": "PAUSE",
                "PAUSED": "RESUME",
            }.get(v.state)
            if (
                action
                and action not in self.sent
                and (v.state != "FORWARD" or v.speed > 0.35)
                and (v.state != "PAUSED" or v.clear >= v.required + 2)
            ):
                self.draw(v)
                poly = next(q for q, c in self.zones if c.action == action)
                x, y = poly.mean(axis=0)
                self.click(SimpleNamespace(x=int(x), y=int(y)))
                self.sent.add(action)
            return super().poll(v)

    panel = ClickPanel()
    try:
        return trial("panel", panel)
    finally:
        panel.root.destroy()


def trial(name, panel):
    suite, key = (
        ("obstruction", "crossing")
        if name in ("blocked_resume", "repeat", "early_pause")
        else ("driver", name)
        if name in ("choice", "unavailable")
        else ("nearfield", "stationary")
    )
    case = expand(suite)[key]
    case["request"] = dict(mode="user")
    case["layout"]["target"] = "auto"
    snap = inputs(case, "robust")
    if name == "nav_loss":
        snap["parameters"]["transport"]["channels"]["nav"]["drop_sequences"] = [
            106,
            106,
        ]
    if name == "fault":
        snap["parameters"]["transport"]["channels"]["lidar"]["drop_sequences"] = [
            52,
            90,
        ]
    return run_single(
        connect(case),
        ROOT / "results/trials" / ("driver-" + name),
        suite,
        key,
        case,
        snap,
        "robust",
        panel=panel,
        expected_fault=name == "nav_loss",
    )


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
    from apa.evaluation.benchmark import load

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


def report():
    from apa.evaluation.benchmark import load, score_run

    results = {}
    for name, expected in EXPECTED.items():
        d = ROOT / "results/trials" / ("driver-" + name)
        if not (d / "run.json").exists():
            continue
        entry = load(d / "run.json")
        row = score_run(d, entry, load(d / "inputs.json"), entry["step_s"])
        if row.get("evidence_valid") is False or (
            row["status"] == "ERROR" and not row.get("driver_checks")
        ):
            raise ValueError(f"{name} 记录无效，保留原报告")
        results[name] = dict(
            session=entry.get("session"),
            provenance=entry.get("provenance"),
            expected=expected,
            source="canvas" if name == "panel" else "commands",
            passed=check_trial(d, name, row),
            score=row,
        )
    target = ROOT / "results/diagnostics/driver"
    if not results or (
        (target / "report.json").exists()
        and set(load(target / "report.json")) - results.keys()
    ):
        raise ValueError("驾驶员专项记录不完整，保留原报告")
    with experiment(target) as out:
        write_json(out / "report.json", results)
    return results


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    group = parser.add_mutually_exclusive_group()
    group.add_argument("--panel", action="store_true", help="仅执行隐藏窗口点击联调")
    group.add_argument("--case", choices=EXPECTED)
    group.add_argument("--rescore", action="store_true", help="仅离线重算当前记录")
    args = parser.parse_args(argv)
    selected = ["panel"] if args.panel else [args.case] if args.case else list(EXPECTED)
    if not args.rescore:
        for name in selected:
            if name == "panel":
                panel_trial()
            else:
                trial(name, Script(name))
    results = report()
    for name, r in results.items():
        print(name, r["passed"], r["score"].get("reason"))
    if not all(results.get(k, {}).get("passed") for k in selected):
        raise SystemExit(1)
