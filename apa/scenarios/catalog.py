"""场景定义不依赖 CARLA Python 包。地图投影由加载后的地图在出生点附近标定。"""
import json, re
from pathlib import Path
from copy import deepcopy
import numpy as np

from apa.resources import SCENARIOS


def check_name(name):
    if not re.fullmatch("[a-z][a-z0-9_]{0,55}", name):
        raise ValueError("非法编号")
    if Path(name).is_reserved():
        raise ValueError(name)


def record(group, name):
    check_name(name)
    return json.loads((SCENARIOS / group / (name + ".json")).read_text(encoding="utf8"))


def exact(d, fields):
    if set(d) != set(fields.split()):
        raise ValueError(f"配置字段不符 {set(d)^set(fields.split())}")


def number(x, lo, hi):
    if type(x) not in (int, float) or not lo <= x <= hi:
        raise ValueError(f"参数超出范围 {x}")


def expand(name="native"):
    suite = record("suites", name)
    exact(suite, "version map template cases")
    if suite["version"] != 1 or not suite["cases"]:
        raise ValueError("空套件或版本错误")
    scene = record("maps", suite["map"])
    exact(scene, "source map ego_spawn overview walker_z camera_fstop reference")
    if scene["source"] not in ("native", "roadrunner") or not re.fullmatch(
        "[a-zA-Z0-9_-]+", scene["map"]
    ):
        raise ValueError("地图无效")
    exact(scene["ego_spawn"], "x y z yaw_deg")
    if len(scene["overview"]) != 4:
        raise ValueError("俯视相机参数错误")
    for x in [*scene["overview"], *scene["ego_spawn"].values(), scene["walker_z"]]:
        number(x, -1e6, 1e6)
    number(scene["camera_fstop"], 0.1, 32)
    validate_reference(record("maps", scene["reference"]))
    base = record("templates", suite["template"])
    exact(base, "task search_m speed_mps weather event limits")
    if base["task"] != "search_reverse_perpendicular":
        raise ValueError("未支持的任务")
    cases = {}
    for raw in suite["cases"]:
        if set(raw) - set(
            "id expect search_m speed_mps weather event ego_spawn layout".split()
        ):
            raise ValueError("未知场景字段")
        case = deepcopy(base)
        case["scene"] = deepcopy(scene)
        key = raw["id"]
        if key in cases or not re.fullmatch("[a-z][a-z0-9_]{0,40}", key):
            raise ValueError("重复或非法场景编号")
        for field in ["search_m", "speed_mps"]:
            if field in raw:
                case[field] = raw[field]
        for f, obj in [
            ("weather", case["weather"]),
            ("event", case["event"]),
            ("ego_spawn", case["scene"]["ego_spawn"]),
        ]:
            if set(raw.get(f, {})) - obj.keys():
                raise ValueError("未知覆盖字段")
            obj.update(raw.get(f, {}))
        case["scene"]["weather"] = case.pop("weather")
        case.update(id=key, expect=raw["expect"])
        if "layout" in raw:
            from apa.scenarios.aisle import configure

            configure(case, raw["layout"])
        validate(case)
        cases[key] = case
    return cases


def validate(case):
    ev = case["event"]
    exact(ev, "kind trigger_m offset_m speed_mps duration_s")
    if {"none": "park", "crossing": "stop_replan_park", "persistent": "hold"}.get(
        ev["kind"], ""
    ) != case["expect"] or not case["expect"]:
        raise ValueError("事件与验收不符")
    number(
        case["search_m"],
        0
        if case["search_m"] == 0 and (case["expect"] == "park" or "layout" in case)
        else 1,
        12 if "request" in case else 10,
    )
    number(case["speed_mps"], 0.2, 1.6)
    number(
        ev["speed_mps"],
        0 if ev["kind"] == "persistent" else 0.1,
        0 if ev["kind"] == "persistent" else 3,
    )
    number(ev["duration_s"], 0.1, 20)
    number(ev["trigger_m"], 0, 8)
    if len(ev["offset_m"]) != 2:
        raise ValueError("行人坐标错误")
    for x in ev["offset_m"]:
        number(x, -10, 10)
    for x in case["scene"]["ego_spawn"].values():
        number(x, -1e6, 1e6)
    exact(
        case["scene"]["weather"],
        "cloudiness precipitation precipitation_deposits wind_intensity sun_azimuth_angle sun_altitude_angle fog_density wetness",
    )
    for k, x in case["scene"]["weather"].items():
        lo, hi = {"sun_altitude_angle": (-90, 90), "sun_azimuth_angle": (0, 360)}.get(
            k, (0, 100)
        )
        number(x, lo, hi)
    exact(
        case["limits"],
        "seconds position_m heading_deg margin_m localization_m stop_mps max_stop_s min_hold_s",
    )
    for x in case["limits"].values():
        number(x, 0, 600)


def affine(origin, east, south, xy):
    basis = np.column_stack([east - origin, south - origin])
    if not np.isfinite(basis).all() or np.linalg.cond(basis) > 100:
        raise ValueError("地图地理坐标退化")
    inv = np.linalg.inv(basis)
    return lambda fix: xy + inv @ (np.array([fix.longitude, fix.latitude]) - origin)


def validate_reference(data):
    exact(data, "source tolerance_m slots")
    number(data["tolerance_m"], 0, 1)
    ids = set()
    if not data["slots"]:
        raise ValueError("缺少参考车位")
    for ref in data["slots"]:
        exact(ref, "id state corners")
        if ref["id"] in ids or ref["state"] not in ("free", "occupied"):
            raise ValueError("参考车位编号或状态错误")
        ids.add(ref["id"])
        q = np.asarray(ref["corners"], float)
        if q.shape != (4, 2) or not np.isfinite(q).all():
            raise ValueError("车位坐标错误")
        # 约定短边在前，其余角点沿边界顺序给出，允许顺时针和逆时针。
        edges = np.roll(q, -1, axis=0) - q
        x, y = edges.T
        cross = x * np.roll(y, -1) - y * np.roll(x, -1)
        lengths = np.linalg.norm(edges, axis=1)
        if not ((cross > 0).all() or (cross < 0).all()) or max(lengths[::2]) >= min(
            lengths[1::2]
        ):
            raise ValueError("参考车位须为短边在前的凸四边形")
