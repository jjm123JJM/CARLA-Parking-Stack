"""换挡、跟踪和受阻停车。执行器只用近期回波判定扫掠区是否可用。"""
import numpy as np
import cv2


def renew(m, mask):
    stamp = m.stamp
    if stamp.plan_id != m.plan_id or stamp.issued > m.bus.clock:
        return False
    if stamp.valid(m.map.version, m.bus.clock):
        return True
    if m.poses.version <= stamp.pose_version or not m.sensors_ready():
        return False
    if np.any(m.map.cells(m.t)[mask] != 1):
        return False
    m.stamp = m.bus.stamp(m.map.version, m.plan_id, m.poses.version)
    return True


class Tracker:
    def __init__(self, mission):
        self.m = mission
        self.base = mission.t
        self.p = mission.params["tracking"]

    def step(self, **control):
        m = self.m
        m.tick(reverse=self.reverse, **control)
        if (m.t - self.base) % 5 == 0:
            m.record.maps[m.t] = m.map.cells(m.t)

    def brake(self):
        if getattr(self.m, "inhibit", None):
            self.m.record.log[-1]["inhibit"] = self.m.inhibit
        self.m.event("BRAKE")
        self.m.phase = "BRAKE"
        return False

    def execute(self, plan, mask, attempt):
        m = self.m
        if getattr(m, "bus", None) is not None and not m.stamp.valid(
            m.map.version, m.bus.clock
        ):
            raise RuntimeError("规划已过期")
        self.watch = cv2.dilate(
            mask.astype(np.uint8), np.ones((31, 31), np.uint8)
        ).astype(bool)
        self.novel = (
            cv2.dilate((m.map.base == 2).astype(np.uint8), np.ones((9, 9), np.uint8))
            == 0
        )
        for j, part in enumerate(plan):
            self.reverse = part["direction"] < 0
            m.phase = "SHIFT"
            if m.speed > 0.03:
                raise RuntimeError("尚未停车")
            steer = m.controller(part, m.rear(), m.speed, self.p)["steer"]
            for _ in range(20):
                m.tick(steer=steer, reverse=self.reverse)
            m.phase = "REVERSE" if self.reverse else "FORWARD"
            m.event(m.phase)
            for _ in range(600):
                if not m.sensors_ready() or np.any(mask & m.map.active(m.t)):
                    return self.brake()
                if getattr(m, "bus", None) is not None:
                    # 换挡可能超过有效期。必须有更新的位姿、传感器及完整扫掠复核。
                    if not renew(m, mask):
                        return self.brake()
                cmd = m.controller(part, m.rear(), m.speed, self.p)
                if abs(cmd["lateral"]) > 0.3 or cmd["remaining"] < -0.14:
                    raise RuntimeError("跟踪超限")
                if cmd["remaining"] < 0.02 and m.speed < 0.015:
                    break
                if not attempt and not j:
                    m.intervention.trigger(m, cmd["progress"])
                self.step(**{k: cmd[k] for k in ("steer", "throttle", "brake")})
                m.record.log[-1].update(
                    lateral=cmd["lateral"], remaining=cmd["remaining"]
                )
                hits = int(np.count_nonzero(mask & m.map.active(m.t)))
                if hits:
                    m.record.log[-1]["blocked_cells"] = hits
                    return self.brake()
            else:
                raise RuntimeError("跟踪超时")
            for _ in range(12):
                m.tick(reverse=self.reverse)
        return True

    def wait(self, mask):
        m = self.m
        clear = 0
        for _ in range(180):
            self.step()
            if m.speed < 0.02 and m.phase == "BRAKE":
                m.phase = "HOLD"
                m.event("STOP")
            m.intervention.update(m.t)
            blocked = not m.sensors_ready() or np.any(
                (mask | (self.watch & self.novel)) & m.map.active(m.t)
            )
            clear = clear + 1 if m.speed < 0.02 and not blocked else 0
            if clear >= 32:
                return True
        if m.speed < 0.02 and np.any(mask & m.map.active(m.t)):
            return False
        raise RuntimeError(getattr(m, "inhibit", None) or "前方持续受阻，保持停车")
