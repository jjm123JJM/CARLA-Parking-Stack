"""只负责产生横穿场景，行人状态不传给规划或控制器。"""
import carla
import numpy as np
from apa.localization import rot


def crossing(st, origin, event, z):
    bp = st.world.get_blueprint_library().find("walker.pedestrian.0028")
    if bp.has_attribute("is_invincible"):
        bp.set_attribute("is_invincible", "true")
    pos = origin[:2] + np.array(event["offset_m"]) @ rot(origin[2])
    walker = st.world.spawn_actor(bp, carla.Transform(carla.Location(*pos, z)))
    st.actors.append(walker)
    direction = np.array([0.0, -1.0]) @ rot(origin[2])
    walker.apply_control(
        carla.WalkerControl(
            direction=carla.Vector3D(*direction, 0.0), speed=event["speed_mps"]
        )
    )
    return walker


class Intervention:
    def __init__(self, st, case, dt):
        self.st, self.cfg, self.dt = st, case["event"], dt
        self.z = case["scene"]["walker_z"]
        self.walker = None
        self.triggered = False
        self.trace = {}

    def trigger(self, mission, progress):
        if (
            self.cfg["kind"] == "none"
            or self.triggered
            or progress <= self.cfg["trigger_m"]
        ):
            return
        self.walker = crossing(self.st, mission.map.origin, self.cfg, self.z)
        self.triggered = True
        self.born = mission.t
        self.trace.update(spawn=mission.t, actor=self.walker.id)
        mission.event("CROSSING" if self.cfg["kind"] == "crossing" else "BLOCK")

    def update(self, t):
        if (
            self.walker is not None
            and self.cfg["kind"] == "crossing"
            and t - self.born >= round(self.cfg["duration_s"] / self.dt)
        ):
            if self.walker.destroy():
                self.st.actors.remove(self.walker)
                self.trace["removed"] = t
            self.walker = None
