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


def inputs(case, variant):
    if variant not in VARIANTS:
        raise ValueError(variant)
    cfg = settings(ROOT / "config/body.json")
    names = ["tracking", "occupancy", "search", "slots", "parking"]
    if variant == "robust":
        names.append("robust")
    params = {k: json.loads(read(ROOT / "config" / (k + ".json"))) for k in names}
    if variant == "robust" and not 0 <= params["robust"]["risk_weight"] <= 100:
        raise ValueError("risk_weight")
    if cfg["rig"]["step_s"] != STEP or params["tracking"]["dt"] != STEP:
        raise ValueError("时钟不一致")
    if params["occupancy"]["grid_m"] != 0.2 or params["tracking"]["cell_m"] != 0.05:
        raise ValueError("当前规划器要求 20 cm 和 5 cm 两级网格")
    return dict(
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


def execute(client, folder, key, case, snapshot):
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
            live = Live(st, cfg, scene, p["occupancy"]["lidar"])
            nav = Navigator(projection(st.world.get_map(), scene["ego_spawn"]))
            Mission(
                st.id,
                case,
                cfg,
                p,
                live,
                nav,
                Intervention(st, case, STEP),
                Recorder(folder, live, STEP),
            ).run()
    except Exception as exc:
        entry["error"] = f"{type(exc).__name__}: {exc}"
        (folder / "failure.txt").write_text(traceback.format_exc(), encoding="utf8")
    entry["wall_s"] = time.perf_counter() - before
    cleanup = folder / "cleanup.json"
    entry["clean"] = cleanup.exists() and clean(json.loads(read(cleanup)))
    return entry
