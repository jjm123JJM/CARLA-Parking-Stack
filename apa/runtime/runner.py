"""单次和批量共用的任务装配、参数快照及会话边界。"""
import json
import time
import traceback
from apa.configuration import settings
from apa.scenarios.catalog import record
from apa.adapters.projection import projection
from apa.storage import ROOT, read, write_json
from apa.localization import Navigator
from apa.runtime.mission import Mission
from apa.runtime.recording import Recorder
from apa.evaluation.benchmark import clean

DEFAULT = "robust"
VARIANTS = ("baseline", "robust")
STEP = 0.05


RIGS = ("production", "surround", "dense", "roof")
DEFAULT_RIG = "production"


def batch_name(suite, rig):
    if rig not in RIGS:
        raise ValueError(rig)
    if rig == "dense":
        return suite if suite == "nearfield" else suite + "-nearfield"
    if rig == "roof" and suite != "nearfield":
        return suite
    return suite + "-" + rig


def inputs(case, variant, *, rig=DEFAULT_RIG):
    if variant not in VARIANTS:
        raise ValueError(variant)
    cfg = settings(ROOT / "config/body.json")
    names = ["tracking", "occupancy", "search", "slots", "parking"]
    names.extend(["aisle", "nearfield"])
    if variant == "robust":
        names.append("robust")
    params = {k: json.loads(read(ROOT / "config" / (k + ".json"))) for k in names}
    if rig not in RIGS:
        raise ValueError(rig)
    params["nearfield"]["enabled"] = rig == "dense"
    if rig in ("production", "surround"):
        for key in ("ultrasonic", "transport"):
            params[key] = json.loads(read(ROOT / "config" / (key + ".json")))
    if rig == "production":
        params["fusion"] = json.loads(read(ROOT / "config/fusion.json"))
        params["occupancy"]["lidar"] = json.loads(read(ROOT / "config/forward.json"))
    if (
        "fusion" in params
        and not 0
        < params["fusion"]["partial_segment_m"]
        < params["slots"]["min_segment_m"]
    ):
        raise ValueError("短标线长度配置错误")
    if variant == "robust" and not 0 <= params["robust"]["risk_weight"] <= 100:
        raise ValueError("risk_weight")
    if cfg["rig"]["step_s"] != STEP or params["tracking"]["dt"] != STEP:
        raise ValueError("时钟不一致")
    if params["occupancy"]["grid_m"] != 0.2 or params["tracking"]["cell_m"] != 0.05:
        raise ValueError("当前规划器要求 20 cm 和 5 cm 两级网格")
    return dict(
        **(
            {"evaluation_slots": record("maps", "town05_aisle_labels")["slots"]}
            if "layout" in case
            else {}
        ),
        rig_profile=rig,
        config=cfg,
        parameters=params,
        reference=record("maps", case["scene"]["reference"]),
    )


def connect(case):
    if case["scene"]["map"].endswith("_REPLACE_ME"):
        raise ValueError("RoadRunner example only")
    import carla

    c = carla.Client("127.0.0.1", 2000)
    c.set_timeout(60)
    if [s.split("/")[-1] for s in c.get_available_maps()].count(
        case["scene"]["map"]
    ) != 1:
        raise ValueError("地图尚未安装或名称冲突")
    return c


def execute(client, folder, key, case, snapshot, *, collect=False):
    from apa.runtime.keyframes import Keyframes
    from apa.adapters.session import session
    from apa.adapters.crossing import Intervention
    from apa.adapters.live import Live

    entry = dict(id=key, error=None)
    write_json(folder / "scenario.json", case)
    before = time.perf_counter()
    try:
        scene = case["scene"]
        with session(folder, scene, STEP, client=client) as st:
            entry.update(session=st.id, map=st.world.get_map().name)
            cfg, p = snapshot["config"], snapshot["parameters"]
            if scene.get("parked"):
                from apa.adapters.parking import populate

                populate(st, scene["parked"], folder, scene.get("parked_colors"))
            live = Live(
                st,
                cfg,
                scene,
                p["occupancy"]["lidar"],
                p["nearfield"],
                p.get("ultrasonic"),
                p.get("transport"),
            )
            nav = Navigator(projection(st.world.get_map(), scene["ego_spawn"]))
            recorder = Recorder(folder, live, STEP)
            mission = Mission(
                st.id,
                case,
                cfg,
                p,
                live,
                nav,
                Intervention(st, case, STEP),
                recorder,
                keyframes=Keyframes(folder) if collect else None,
            )
            try:
                mission.run()
            finally:
                if live.bus is not None:
                    recorder.save(
                        "transport",
                        dict(
                            stats=dict(live.bus.stats),
                            sent=dict(live.bus.seq),
                            frames=live.trace,
                        ),
                    )
    except Exception as exc:
        entry["error"] = f"{type(exc).__name__}: {exc}"
        (folder / "failure.txt").write_text(traceback.format_exc(), encoding="utf8")
    entry["wall_s"] = time.perf_counter() - before
    cleanup = folder / "cleanup.json"
    entry["clean"] = cleanup.exists() and clean(json.loads(read(cleanup)))
    return entry
