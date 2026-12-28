"""按条件装配输入并运行一次独立会话。"""
from apa.runtime.runner import inputs, connect, execute, STEP
from apa.scenarios.catalog import expand
from apa.scenarios.acceptance import CASES
from apa.diagnostics import driver
from apa.adapters.injection import Injection
from apa.storage import write_json, experiment


def check_geometry(case, snap):
    """仅核验场景，不把参考标签或测量结果交给规划器。"""
    from math import dist
    from apa.evaluation.acceptance import margin_ceiling
    from apa.scenarios.catalog import record

    margin = case["limits"]["margin_m"]
    if margin != 0.08:
        raise ValueError("V1.0 余量必须为 8 cm")
    refs = snap["reference"]["slots"]
    occupied = {r["id"] for r in refs if r["state"] == "occupied"}
    ids = {r["id"] for r in refs}
    parked = set(case["scene"]["parked"])
    if (
        len(ids) != 20
        or occupied != set(record("maps", "town05_parked"))
        or not parked <= ids - occupied
    ):
        raise ValueError("Town05 标注不完整或邻车布设冲突")
    target = case["layout"]["target"]
    if target == "auto" or case["reject_occupied"]:
        return
    rig = snap["config"]["rig"]
    if target not in ids - occupied - parked:
        raise ValueError("指定泊入目标缺失或被占用")
    a, b, c, d = next(r["corners"] for r in refs if r["id"] == target)
    if (
        margin_ceiling(refs, target, rig) < margin
        or min(dist(a, b), dist(c, d)) / 2 - rig["body_extent"][1] < margin
    ):
        raise ValueError("指定车位尺寸不足以满足 8 cm 余量")


def prepare(key):
    spec = CASES[key]
    if spec.driver:
        case, snap = driver.setup(spec.driver)[2:]
    else:
        case = expand(spec.suite)[spec.case]
        snap = inputs(case, "robust", localization=spec.localization)
    check_geometry(case, snap)
    if spec.injection == "lidar":
        driver.inject_loss(snap, "fault")
    return case, snap


def capture(target, run_id, source):
    key = run_id.split("_")[0]
    spec = CASES[key]
    case, snap = prepare(key)
    client = connect(case)
    panel = None
    fault = (
        Injection(spec.injection)
        if spec.injection in ("camera", "sector", "r3")
        else None
    )
    with experiment(target) as out:
        write_json(out / "inputs.json", snap)
        if spec.driver:
            panel = (
                driver.click_panel()
                if spec.driver == "panel"
                else driver.Script(spec.driver)
            )
        try:
            entry = execute(
                client, out, run_id.lower(), case, snap, panel=panel, injection=fault
            )
        finally:
            if spec.driver == "panel":
                panel.root.destroy()
        entry.update(
            condition=key,
            step_s=STEP,
            provenance=source,
            server=client.get_server_version(),
            client=client.get_client_version(),
        )
        write_json(out / "run.json", entry)
    return entry
