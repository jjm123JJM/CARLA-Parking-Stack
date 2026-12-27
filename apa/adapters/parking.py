"""布设静态车辆，位置仅供仿真和独立评估。"""
import carla
from apa.storage import write_json


def populate(st, parked, folder, colors=None):
    bp = st.world.get_blueprint_library().find("vehicle.tesla.model3")
    bp.set_attribute("role_name", "apa_parked")
    added = []
    for name, (x, y, yaw) in parked.items():
        if colors and name in colors:
            bp.set_attribute("color", colors[name])
        a = st.world.spawn_actor(
            bp,
            carla.Transform(carla.Location(x=x, y=y, z=0.35), carla.Rotation(yaw=yaw)),
        )
        if colors and name in colors:
            bp = st.world.get_blueprint_library().find("vehicle.tesla.model3")
            bp.set_attribute("role_name", "apa_parked")
        st.actors.append(a)
        a.apply_control(carla.VehicleControl(hand_brake=True))
        added.append((name, a))
    for _ in range(30):
        st.world.tick()
    boxes = {}
    for name, a in added:
        if a.get_velocity().length() > 0.03 or abs(a.get_location().z - 0.176) > 0.08:
            raise RuntimeError("邻车未停稳 " + name)
        a.set_simulate_physics(False)
        boxes[name] = [
            [p.x, p.y] for p in a.bounding_box.get_world_vertices(a.get_transform())
        ]
    write_json(folder / "parked_actors.json", boxes)
