"""单次和批量共用的任务装配、参数快照及会话边界。"""
import json
import time
import traceback
from apa.configuration import settings
from apa.scenarios.catalog import record
from apa.adapters.projection import projection, Receiver, PROFILES
from apa.resources import CONFIG
from apa.storage import read, write_json

from apa.odometry import Odometry
from apa.control import validate_tracking
from apa.runtime.mission import Mission
from apa.runtime.recording import Recorder
from apa.evaluation.benchmark import clean

DEFAULT = "robust"
VARIANTS = ("baseline", "robust")
STEP = 0.05


RIGS = ("production",)
DEFAULT_RIG = "production"


def batch_name(suite, rig):
    if rig not in RIGS:
        raise ValueError(rig)
    return suite + "-" + rig


def inputs(case, variant, *, rig=DEFAULT_RIG, localization="nominal"):
    if variant not in VARIANTS:
        raise ValueError(variant)
    cfg = settings(CONFIG / "body.json")
    names = ["tracking", "occupancy", "search", "slots", "parking"]
    names.extend(["aisle", "ultrasonic", "transport"])
    if variant == "robust":
        names.append("robust")
    params = {k: json.loads(read(CONFIG / (k + ".json"))) for k in names}
    if rig not in RIGS:
        raise ValueError(rig)
    if localization not in PROFILES:
        raise ValueError("localization profile")
    params["localization"] = dict(
        json.loads(read(CONFIG / "localization.json")), profile=localization
    )
    loc = params["localization"]
    if (
        loc["physics_substeps"] != 16
        or cfg["rig"]["vehicle"] != "vehicle.tesla.model3"
        or not 0 < params["tracking"]["approach_brake_mps2"] < 20
    ):
        raise ValueError("当前轮速标定要求 Model 3、16 个子步及有效制动参数")
    params["fusion"] = json.loads(read(CONFIG / "fusion.json"))
    params["occupancy"]["lidar"] = json.loads(read(CONFIG / "forward.json"))
    if not 0 < params["fusion"]["partial_segment_m"] < params["slots"]["min_segment_m"]:
        raise ValueError("短标线长度配置错误")
    if variant == "robust" and not 0 <= params["robust"]["risk_weight"] <= 100:
        raise ValueError("risk_weight")
    if cfg["rig"]["step_s"] != STEP or params["tracking"]["dt"] != STEP:
        raise ValueError("时钟不一致")
    if params["occupancy"]["grid_m"] != 0.2 or params["tracking"]["cell_m"] != 0.05:
        raise ValueError("当前规划器要求 20 cm 和 5 cm 两级网格")
    t = params["tracking"]
    validate_tracking(t)
    from apa.runtime.transport import Bus

    Bus(params["transport"])
    policy = params["parking"]
    search = params["search"]
    if not (
        all(
            type(search[k]) is int and search[k] > 0
            for k in ("history_frames", "expansions", "shot_interval")
        )
        and isinstance(policy["radii_m"], list)
        and policy["radii_m"]
        and all(
            type(x) in (int, float) and 0 < x < float("inf")
            for x in [
                *policy["radii_m"],
                policy["sample_m"],
                search["primitive_m"],
                search["xy_bin_m"],
                search["yaw_bin_deg"],
            ]
        )
        and type(policy["margin_m"]) in (int, float)
        and 0 <= policy["margin_m"] < float("inf")
    ):
        raise ValueError("无效车身余量、搜索半径、步长或历史帧数")
    if not (
        0 <= policy["risk_margin_m"] <= 0.2
        and 0 <= policy["risk_weight_m"] < float("inf")
        and 0 < policy["exposure_limit"] <= policy["risk_limit"] <= 1
    ):
        raise ValueError("无效规划风险参数")
    if case.get("request", {}).get("mode") == "user":
        from apa.runtime.driver import validate_driver

        params["driver"] = validate_driver(
            json.loads(read(CONFIG / "driver.json")),
            STEP,
            stop_mps=params["tracking"]["stop_mps"],
            response_s=case["limits"]["max_stop_s"],
        )
    json.dumps(params, allow_nan=False)
    return dict(
        schema=1,
        rig_profile=rig,
        config=cfg,
        parameters=params,
        reference=record("maps", case["scene"]["reference"]),
    )


def client_for_map(map_name, timeout=60):
    if map_name.endswith("_REPLACE_ME"):
        raise ValueError("RoadRunner example only")
    import carla

    client = carla.Client("127.0.0.1", 2000)
    client.set_timeout(timeout)
    try:
        maps = client.get_available_maps()
    except RuntimeError as exc:
        raise RuntimeError("无法获取地图，请启动 CARLA 0.9.16 并检查本机 2000 端口") from exc
    if [s.split("/")[-1] for s in maps].count(map_name) != 1:
        raise ValueError(f"{map_name} 尚未安装或名称冲突")
    return client


def connect(case):
    return client_for_map(case["scene"]["map"])


def execute(
    client, folder, key, case, snapshot, *, collect=False, panel=None, injection=None
):
    from apa.runtime.keyframes import Keyframes
    from apa.adapters.session import session
    from apa.adapters.crossing import Intervention
    from apa.adapters.live import Live

    live = None
    entry = dict(id=key, error=None, visibility_required=True)
    write_json(folder / "scenario.json", case)
    before = time.perf_counter()
    try:
        scene = case["scene"]
        substeps = snapshot["parameters"]["localization"]["physics_substeps"]
        with session(folder, scene, STEP, client=client, substeps=substeps) as st:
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
                p["ultrasonic"],
                p["transport"],
            )
            live.injection = injection
            project = projection(st.world.get_map(), scene["ego_spawn"])
            nav = Odometry(
                Receiver(project, p["localization"]), cfg["rig"], p["localization"]
            )
            recorder = Recorder(folder, live, STEP, keep_views=panel is None or collect)
            mission = Mission(
                st.id,
                case,
                cfg,
                p,
                live,
                nav,
                Intervention(st, case, STEP),
                recorder,
                panel=panel,
                keyframes=Keyframes(folder) if collect else None,
            )
            try:
                mission.run()
            except BaseException:
                # 独立保存异常制动证据，次生故障不得覆盖原异常。
                evidence = {"confirmed": False, "samples": []}
                try:
                    live.fail_safe(evidence, p)
                except Exception as exc:
                    evidence["error"] = str(exc)
                try:
                    evidence["collisions"] = list(live.hits)
                    recorder.save("emergency", evidence)
                    if mission.driver and recorder.log:
                        # 故障帧可能没有完整定位数据，保留正常遥测前缀及独立制动序列。
                        frame = recorder.log[-1]["frame"]
                        recorder.event("ERROR", frame)
                        mission.driver.finish(mission, "ERROR")
                        recorder.save(
                            "summary",
                            dict(
                                status="ERROR",
                                events=recorder.events,
                                collisions=live.hits,
                            ),
                        )
                except OSError:
                    # 原始故障仍通过 failure.txt 和调用栈报告。
                    import logging

                    logging.exception("异常停车证据写入失败")
                raise
            finally:
                if mission.driver:
                    recorder.save("driver", mission.driver.history)
                if not (folder / "telemetry.json").exists():
                    recorder.save(
                        "telemetry",
                        dict(log=recorder.log, truth=recorder.truth, slot=None),
                    )
                recorder.save(
                    "transport",
                    dict(
                        stats=dict(live.bus.stats),
                        sent=dict(live.bus.seq),
                        frames=live.trace,
                        intervention=mission.intervention.trace,
                        injected=injection.events if injection else [],
                        dropped=live.bus.dropped,
                    ),
                )
    except Exception as exc:
        entry["error"] = f"{type(exc).__name__}: {exc}"
        (folder / "failure.txt").write_text(traceback.format_exc(), encoding="utf8")
    if live is not None:
        entry["final_collisions"] = list(live.hits)
    entry["wall_s"] = time.perf_counter() - before
    cleanup = folder / "cleanup.json"
    entry["clean"] = cleanup.exists() and clean(json.loads(read(cleanup)))
    return entry


def run_single(
    client,
    target,
    suite,
    key,
    case,
    snapshot,
    variant,
    *,
    panel=None,
    expected_fault=False,
):
    from apa.runtime.keyframes import provenance
    from apa.storage import experiment
    from apa.evaluation.benchmark import score_run

    with experiment(target) as out:
        source = provenance()
        write_json(out / "inputs.json", snapshot)
        entry = execute(client, out, key + "_01", case, snapshot, panel=panel)
        write_json(
            out / "run.json",
            dict(entry, provenance=source, variant=variant, suite=suite, step_s=STEP),
        )
        result = score_run(out, entry, snapshot, STEP)
        if (
            not entry["clean"]
            or result.get("evidence_valid") is False
            or (
                result["status"] == "ERROR"
                and not (
                    expected_fault
                    and entry["error"]
                    and result.get("safety") == "STOPPED"
                    and result.get("driver_checks")
                    and all(result["driver_checks"].values())
                )
            )
        ):
            raise RuntimeError(result.get("reason") or "记录不完整，取消发布")
        write_json(out / "score.json", result)
        print(result, flush=True)
    return result
