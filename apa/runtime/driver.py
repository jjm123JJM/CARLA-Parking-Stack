"""驾驶员仲裁。界面和试验脚本只接收估计状态，不能访问仿真真值。"""
from dataclasses import dataclass
from time import monotonic
from apa.control import limited, ticks
from apa.planning.motion import footprint


@dataclass(frozen=True)
class Input:
    action: str = ""
    track: int | None = None
    drive: int = 0
    steer: int = 0
    held: bool = False


@dataclass(frozen=True)
class View:
    frame: int
    state: str
    speed: float
    selected: int | None
    slots: tuple
    body: object
    cells: object
    path: tuple
    reason: str | None
    clear: int
    required: int
    reverse: bool
    grid: object = None


# GUI、命令处理和事后核验共用权限表。停车在所有运行态有效。
MOVING = frozenset(("SHIFT", "FORWARD", "REVERSE", "BRAKE", "HOLD"))
PERMISSIONS = {
    "PAUSE": MOVING,
    "RESUME": {"PAUSED"},
    "TAKEOVER": MOVING | {"PAUSED"},
    "SELECT": {"SELECT", "CONFIRM"},
    "CONFIRM": {"CONFIRM"},
    "CANCEL": {"SELECT", "CONFIRM"},
    "END": {"MANUAL", "ARMING"},
}


# 相邻运行态。终态单独封存，任何活动状态均可切入停车。
NEXT = {
    None: {"SEARCH"},
    "SEARCH": {"SELECT", "UNAVAILABLE"},
    "SELECT": {"CONFIRM"},
    "CONFIRM": {"SELECT", "PLANNING"},
    "PLANNING": {"SHIFT"},
    "SHIFT": {"FORWARD", "REVERSE", "BRAKE"},
    "FORWARD": {"SHIFT", "BRAKE"},
    "REVERSE": {"SHIFT", "BRAKE"},
    "BRAKE": {"PAUSED", "HOLD"},
    "HOLD": {"PAUSED", "PLANNING"},
    "PAUSED": {"HOLD", "PLANNING"},
    "STOPPING": {"ARMING"},
    "ARMING": {"MANUAL"},
    "MANUAL": set(),
    "UNAVAILABLE": set(),
}


def transition(source, target):
    return target == "STOPPING" or target in NEXT.get(source, ())


def allowed(state, action):
    return action in ("STOP", "CLOSE") or state in PERMISSIONS.get(action, ())


def rejection(preview):
    kinds = set(preview.values())
    if not kinds:
        return "NO_TARGET"
    if "ok" in kinds:
        return None
    if "constrained" in kinds:
        return "NO_FEASIBLE_PATH"
    if "risk" in kinds:
        return "RISK_REJECTED"
    if "margin" in kinds:
        return "INSUFFICIENT_MARGIN"
    if kinds == {"occupied"}:
        return "ALL_OCCUPIED"
    return "INSUFFICIENT_EVIDENCE"


class Interrupt(Exception):
    """由任务边界接管制动，原跟踪调用栈不可继续。"""


def validate_driver(cfg, dt, *, stop_mps=0.015, response_s=0.6):
    from math import isfinite

    fields = (
        "selection_s",
        "pause_s",
        "manual_s",
        "stop_timeout_s",
        "stable_s",
        "manual_mps",
        "manual_steer",
    )
    if set(cfg) != set(fields) or not isfinite(dt) or dt <= 0:
        raise ValueError("驾驶员配置字段或周期错误")
    for key in fields:
        if (
            type(cfg[key]) not in (float, int)
            or not isfinite(cfg[key])
            or cfg[key] <= 0
        ):
            raise ValueError(key)
        if key.endswith("_s") and (
            cfg[key] > 300 or abs(round(cfg[key] / dt) * dt - cfg[key]) > 1e-9
        ):
            raise ValueError(key)
    if (
        cfg["stable_s"] + response_s + dt > cfg["stop_timeout_s"] + 1e-9
        or min(cfg["pause_s"], cfg["manual_s"]) <= cfg["stable_s"]
        or cfg["manual_mps"] <= stop_mps
        or max(cfg["manual_mps"], cfg["manual_steer"]) > 1
    ):
        raise ValueError("接管参数无效")
    return dict(cfg, dt=dt)


class Driver:
    def __init__(self, panel, policy):
        self.panel = panel
        self.p = policy
        self.selected = None
        self.state = None
        self.slots = ()
        self.path = ()
        self.history = []
        self.paused = False
        self.clear = 0
        self.owner = "AUTO"
        self.reverse = False
        self.cause = None
        self.refusal = None

    def read(self, m, state):
        if self.state != state:
            if not transition(self.state, state):
                raise RuntimeError(f"异常交互状态 {self.state} -> {state}")
            self.state = state
            self.history.append(dict(frame=m.t, state=state, owner=self.owner))
        body = cells = None
        if m.map is not None:
            body = footprint(m.rear(), m.vehicle)
            cells = m.map.cells(m.t)
        view = View(
            m.t,
            state,
            m.speed,
            self.selected,
            self.slots,
            body,
            cells,
            self.path,
            m.inhibit,
            self.clear,
            ticks(m.params["tracking"], "clear_s"),
            self.reverse,
            getattr(m.map, "grid", None),
        )
        action = self.panel.poll(view)
        if action.action == "PAUSE" and self.paused:
            return Input()
        if action.action and not allowed(state, action.action):
            return Input()
        if action.action:
            self.history.append(
                dict(frame=m.t, state=state, action=action.action, track=action.track)
            )
        return action

    def poll(self, m, state):
        inp = self.read(m, state)
        if inp.action in ("STOP", "CLOSE"):
            raise Interrupt("SAFE_STOP")
        if inp.action == "TAKEOVER":
            raise Interrupt("TAKEOVER")
        if inp.action == "PAUSE" and not self.paused:
            self.paused = True
            self.clear = 0
        if inp.action == "RESUME" and state == "PAUSED":
            self.paused = False
            return True
        return False

    def choose(self, m, preview):
        self.slots = tuple(
            (
                a["track_id"],
                tuple(map(tuple, a["corners_m"])),
                preview[str(a["track_id"])],
            )
            for a in m.slots
        )
        self.refusal = rejection(preview)
        if self.refusal:
            return None
        # 搜位结束后车辆已制动。同步仿真在驾驶员确认前不推进，保持标识和地图一致。
        end = monotonic() + self.p["selection_s"]
        while monotonic() < end:
            inp = self.read(m, "SELECT" if self.selected is None else "CONFIRM")
            if inp.action in ("CANCEL", "CLOSE", "STOP"):
                raise Interrupt("CANCELLED" if inp.action == "CANCEL" else "SAFE_STOP")
            if inp.action == "SELECT":
                self.selected = (
                    inp.track
                    if type(inp.track) is int and preview.get(str(inp.track)) == "ok"
                    else None
                )
            elif (
                inp.action == "CONFIRM"
                and self.selected is not None
                and inp.track == self.selected
            ):
                return self.selected
        raise Interrupt("SELECTION_TIMEOUT")

    def finish(self, m, reason):
        self.owner = "NONE"
        self.state = reason
        self.history.append(dict(frame=m.t, state=reason, owner=self.owner))

    def terminate(self, m, reason):
        # 锁止自动控制。制动和人工操作均沿用同一仿真车、控制时钟和转向限幅。
        self.path = ()
        p = m.params["tracking"]
        self.owner = "SAFETY"
        self.cause = reason
        m.event(reason + "_REQUEST")
        last = m.record.log[-1]["control"]
        self.reverse = last.get("reverse", False)
        self.steer = last.get("steer", 0.0)
        self.stop(m)
        if reason == "TAKEOVER" and self.cause == "TAKEOVER":
            # 接管前必须观察到整轮中性输入，提前按住的键不能产生油门。
            armed = False
            m.phase = "ARMING"
            m.event("ARMING")
            for _ in range(ticks(self.p, "manual_s")):
                inp = self.read(m, m.phase)
                if inp.action in ("STOP", "CLOSE", "END"):
                    if inp.action != "END":
                        self.cause = "SAFE_STOP"
                    elif not armed:
                        self.cause = "CANCELLED"
                    break
                if not m.sensors_ready():
                    self.cause = m.inhibit
                    break
                if not armed:
                    self.step(m, 0.0, 0.0, 1.0)
                    m.record.log[-1]["held"] = bool(inp.held or inp.drive or inp.steer)
                    if not m.record.log[-1]["held"] and m.speed < p["stop_mps"]:
                        armed = True
                        m.event("MANUAL")
                        self.owner = "DRIVER"
                        m.phase = "MANUAL"
                    continue
                if inp.drive not in (-1, 0, 1) or inp.steer not in (-1, 0, 1):
                    raise ValueError("非法人工输入")
                moving = inp.drive in (-1, 1)
                if moving and (inp.drive < 0) != self.reverse:
                    if m.speed < p["stop_mps"]:
                        self.reverse = inp.drive < 0
                    moving = False
                throttle = 0.0
                brake = 1.0
                if moving:
                    cap = self.p["manual_mps"]
                    throttle = min(
                        p["throttle_max"], max(0.0, p["speed_gain"] * (cap - m.speed))
                    )
                    brake = min(1.0, max(0.0, m.speed - cap))
                self.step(m, inp.steer * self.p["manual_steer"], throttle, brake)
                m.record.log[-1]["manual_input"] = [inp.drive, inp.steer]
            else:
                self.cause = "MANUAL_TIMEOUT"
            self.owner = "SAFETY"
            m.event("MANUAL_BRAKE")
            self.stop(m)
        result = "TAKEN_OVER" if self.cause == "TAKEOVER" else self.cause
        m.record.stop(result, m)

    def step(self, m, steer, throttle, brake):
        self.steer = limited(steer, self.steer, m.params["tracking"])
        m.tick(
            steer=self.steer,
            reverse=self.reverse,
            throttle=float(throttle),
            brake=float(brake),
        )

    def stop(self, m):
        m.phase = "STOPPING"
        stable = 0
        for _ in range(ticks(self.p, "stop_timeout_s")):
            if self.read(m, "STOPPING").action in ("CLOSE", "STOP"):
                if self.cause in ("TAKEOVER", "CANCELLED"):
                    self.cause = "SAFE_STOP"
            self.step(m, 0.0, 0.0, 1.0)
            stable = stable + 1 if m.speed < m.params["tracking"]["stop_mps"] else 0
            if stable >= ticks(self.p, "stable_s"):
                return
        raise RuntimeError("安全停车未能确认停稳")
