"""用记录的感知结果复核首轮规划，区分搜索初值和实际可执行轨迹。"""
import argparse
import numpy as np
from apa.storage import ROOT, experiment, write_json
from apa.evaluation.benchmark import load
from apa.planning.online import choose, risk_goal, risk_space
from apa.planning.seed import seeds
from apa.planning.target import select, restricted
from apa.planning.hybrid import rollout
from apa.planning.collision import sweep
from apa.geometry import wheelbase_m
from apa.contracts import GridSpec


def recorded_plan(d, frame):
    saved = load(d / "plans.json")[str(frame)]
    trajectory = load(d / f"trajectory_{frame}.json")
    return saved["slot"], [
        dict(
            direction=z["direction"],
            pose=np.array(q),
            s=np.array(z["s"]),
            speed=np.array(z["speed"]),
            k=np.array(z["curvature"]),
        )
        for q, z in zip(saved["path"], trajectory, strict=True)
    ]


def matches(d, frame, choice):
    slot, recorded = recorded_plan(d, frame)
    if (
        choice is None
        or choice[1] != slot["track_id"]
        or len(recorded) != len(choice[2])
    ):
        return False
    return all(
        a["direction"] == b["direction"]
        and all(
            a[k].shape == b[k].shape and np.allclose(a[k], b[k], rtol=0, atol=1e-6)
            for k in ("pose", "s", "k", "speed")
        )
        for a, b in zip(recorded, choice[2])
    )


def replay(d, snap, offset=0.0):
    observed = load(d / "candidates.json")
    slots = select(observed, load(d / "selection.json")["request"])
    p = snap["parameters"]
    v = snap["config"]["rig"]
    grid = GridSpec(400, 400, 0.05)
    cells = np.load(d / "map.npy")
    from apa.runtime.selection import options

    with np.load(d / "evidence.npz") as layers:
        opts = dict(options(p, layers["risk"]), aisle=p["aisle"], observed=observed)
    start = np.array([v["rear_axle_x_m"] + offset, 0.0, 0.0])
    choice, reasons = choose(
        slots, cells, grid, v, opts, p["search"], p["tracking"], start
    )
    result = dict(
        offset_m=offset,
        selected=choice[1] if choice else None,
        reasons={str(k): v for k, v in reasons.items()},
    )
    cells = risk_space(cells, opts["map_risk"], opts["risk_limit"])
    if choice:
        _, _, plan, slot, end, mask = choice
        safe = restricted(cells, grid, slot, p["aisle"], observed)
        seed = plan[0]["search"]
        controls = np.array(seed["controls"])
        t = p["tracking"]
        path = rollout(start, controls, v, t["step_m"])
        initial = sweep(
            path,
            grid,
            v,
            dict(sample_m=t["step_m"], margin_m=t["margin_m"]),
            min(opts["radii_m"]),
        )
        # 曲率变化只累计同挡内的绝对差，排除停车换挡时原地打轮。
        k = np.tan(controls[:, 1]) / wheelbase_m(v)
        same = np.diff(np.sign(controls[:, 0])) == 0
        result.update(
            expanded=seed["expanded"],
            attempt=seed["attempt"],
            seed_m=seed["signed_m"],
            optimized_m=[float(a["direction"] * a["s"][-1]) for a in plan],
            seed_variation=float(abs(np.diff(k)[same]).sum()),
            optimized_variation=float(sum(abs(np.diff(a["k"])).sum() for a in plan)),
            seed_blocked_cells=int((safe[initial] != 1).sum())
            if initial is not None
            else None,
            blocked_cells=int((safe[mask] != 1).sum()),
            position_residual_m=float(
                np.linalg.norm(plan[-1]["pose"][-1, :2] - end[:2])
            ),
        )
    elif "constrained" in reasons.values():
        # 区分搜索无初值与已产生初值但优化或扫掠拒绝。
        result["failed_search"] = []
        for slot in slots:
            if reasons.get(slot["track_id"]) != "constrained":
                continue
            end = risk_goal(slot, v)[0]
            safe = restricted(cells, grid, slot, p["aisle"], observed)

            def endpoint_clear(q):
                mask = sweep(
                    q[None, :],
                    grid,
                    v,
                    dict(
                        sample_m=p["tracking"]["step_m"],
                        margin_m=p["tracking"]["margin_m"],
                    ),
                    min(opts["radii_m"]),
                )
                return mask is not None and bool((safe[mask] == 1).all())

            result["failed_search"].append(
                dict(
                    track=slot["track_id"],
                    start_clear=endpoint_clear(start),
                    end_clear=endpoint_clear(end),
                    has_seed=next(
                        seeds(start, end, safe, grid, v, opts, p["search"]), None
                    )
                    is not None,
                )
            )
    if offset:
        return result
    events = load(d / "summary.json")["events"]
    selected = next(
        (
            int(e["name"].split("_")[1])
            for e in events
            if e["name"].startswith("TARGET_")
        ),
        None,
    )
    same_path = choice is None and not (d / "plans.json").exists()
    if choice is not None:
        same_path = matches(d, events[0]["frame"], choice)
    # 重规划复核使用当时的动态栅格与估计起点，禁止用首次底图替代。
    for i, e in enumerate((e for e in events if e["name"] == "REPLAN"), 1):
        frame = e["frame"]
        with np.load(d / f"replan_{frame}.npz") as data:
            opts["map_risk"] = data["risk"]
            again, why = choose(
                [s for s in observed if s["track_id"] == selected],
                data["cells"],
                grid,
                v,
                opts,
                p["search"],
                p["tracking"],
                data["start"],
            )
        saved = str(frame) in load(d / "plans.json")
        same_path &= (
            (again is None and not saved) or (saved and matches(d, frame, again))
        ) and {str(k): v for k, v in why.items()} == load(d / "decisions.json")[i]
    result["reproduced"] = (
        same_path
        and result["reasons"] == load(d / "decisions.json")[0]
        and result["selected"] == selected
    )
    return result


def main(argv=None):
    parser = argparse.ArgumentParser()
    parser.add_argument("--variant", choices=["baseline", "robust"], default="robust")
    args = parser.parse_args(argv)
    name = (
        "motion-production-robust" if args.variant == "robust" else "motion-production"
    )
    d = ROOT / "results/benchmarks" / name
    snap = load(d / "inputs.json")
    rows = []
    for e in load(d / "manifest.json")["runs"]:
        if e["error"]:
            raise ValueError(e["error"])
        f = d / e["id"]
        row = dict(id=e["id"], session=e["session"], **replay(f, snap))
        if e["id"] == "only_01":
            # 冻结观测与车位，仅平移后轴起点，不能当作新增闭环样本。
            row["offline_offsets"] = [replay(f, snap, x) for x in (1.5, 4.0)]
        rows.append(row)
        print(row, flush=True)
    with experiment(ROOT / "results/diagnostics" / name) as out:
        write_json(out / "planning.json", rows)
    if not rows or not all(r["reproduced"] for r in rows):
        raise RuntimeError("首轮规划复核有差异")
