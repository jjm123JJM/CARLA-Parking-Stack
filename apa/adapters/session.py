"""统一管理一次 CARLA 任务。只销毁本会话登记的 Actor。"""
from contextlib import contextmanager
from dataclasses import dataclass, field
from uuid import uuid4
import time
from apa.storage import write_json


@dataclass
class Session:
    client: object
    world: object
    original: object
    actors: list = field(default_factory=list)
    listening: list = field(default_factory=list)
    id: str = field(default_factory=lambda: uuid4().hex)

    def release(self):
        result = {}
        for camera in self.listening:
            try:
                camera.stop()
            except Exception as exc:
                result[f"stop_{camera.id}"] = str(exc)
        for actor in reversed(self.actors):
            try:
                result[str(actor.id)] = bool(actor.destroy())
            except Exception as exc:
                result[str(actor.id)] = str(exc)
        return result


def require_idle(world, *, exclusive=True):
    if world.get_settings().synchronous_mode:
        raise RuntimeError("已有同步控制器")
    if exclusive:
        actors = world.get_actors()
        if any(
            len(actors.filter(kind))
            for kind in ("vehicle.*", "sensor.*", "walker.*", "controller.*")
        ):
            raise RuntimeError("请使用空闲仿真实例")


@contextmanager
def session(folder=None, scene=None, step=0.05, client=None, *, substeps=None):
    if substeps is not None and (
        type(substeps) is not int or not 1 <= substeps <= 16 or not step
    ):
        raise ValueError("物理子步数必须为 1 到 16")
    if client is None:
        import carla

        client = carla.Client("127.0.0.1", 2000)
    client.set_timeout(60)
    world = client.get_world()
    require_idle(world, exclusive=bool(scene or step))
    if scene and world.get_map().name.split("/")[-1] != scene["map"]:
        world = client.load_world(scene["map"])
    original = world.get_settings()
    if original.synchronous_mode:
        raise RuntimeError("不能接管同步世界")
    state = Session(client, world, original)
    weather = world.get_weather() if scene else None
    try:
        if scene:
            changed = world.get_weather()
            for k, v in scene["weather"].items():
                if not hasattr(changed, k):
                    raise ValueError(k)
                setattr(changed, k, v)
            world.set_weather(changed)
        if step:
            options = world.get_settings()
            options.synchronous_mode = True
            options.fixed_delta_seconds = step
            if substeps is not None:
                # 保持传感器与控制周期不变，仅细化物理积分。
                options.substepping = True
                options.max_substeps = substeps
                options.max_substep_delta_time = step / substeps
            world.apply_settings(options)
        yield state
    finally:
        cleanup = state.release()
        try:
            if step:
                world.apply_settings(original)
        finally:
            if scene:
                world.set_weather(weather)
                # 异步世界可能仍在返回上一帧天气。只等待服务端应用，不改变比对容差。
                deadline = time.monotonic() + 3
                while True:
                    restored = world.get_weather()
                    ok = all(
                        abs(getattr(restored, k) - getattr(weather, k)) < 1e-4
                        for k in scene["weather"]
                    )
                    if ok or time.monotonic() >= deadline:
                        break
                    time.sleep(0.05)
                cleanup["weather_restored"] = ok
                if folder:
                    write_json(folder / "weather_cleanup.json", {"restored": ok})
        current = world.get_settings()
        cleanup["settings_restored"] = (
            current.synchronous_mode == original.synchronous_mode
            and current.fixed_delta_seconds == original.fixed_delta_seconds
            and current.substepping == original.substepping
            and current.max_substeps == original.max_substeps
            and current.max_substep_delta_time == original.max_substep_delta_time
        )
        deadline = time.monotonic() + 10
        while state.actors and time.monotonic() < deadline:
            snap = world.wait_for_tick(3)
            if all(snap.find(a.id) is None for a in state.actors):
                break
        cleanup["actors_absent"] = all(
            world.get_snapshot().find(a.id) is None for a in state.actors
        )
        if folder:
            write_json(folder / "cleanup.json", cleanup)
        if not all(v is True for v in cleanup.values()):
            raise RuntimeError(f"会话清理失败 {cleanup}")
