"""评估每帧作为独立起点的倒车入库可行性，不下发控制。"""
from collections import Counter
import json
import numpy as np
from apa.contracts import GridSpec
from apa.mapping.history import accumulate
from apa.planning.analytic import decide
from apa.evaluation.parking import render, alignment, audit
from apa.storage import ROOT, read, write_json, experiment


def main(argv=None):
    import argparse

    argparse.ArgumentParser(description=__doc__).parse_args(argv)
    source = ROOT / "results/occupancy"
    data = json.loads(read(source / "map.json"))
    maps = np.load(source / "grids.npy", allow_pickle=False)
    p = json.loads(read(ROOT / "config/parking.json"))
    v = json.loads(read(ROOT / "config/vehicles/model3.json"))
    if maps.ndim != 3 or len(maps) == 0:
        raise ValueError("缺少占用图")
    grid = GridSpec(maps.shape[2], maps.shape[1], data["params"]["grid_m"])
    results = []
    diagnostics = []
    fused = np.stack(
        list(accumulate(data["frames"], maps, grid.resolution_m, diagnostics))
    )
    for row, cells in zip(data["frames"], maps, strict=True):
        results.append(
            dict(
                frame=row["frame"],
                time_s=row["time_s"],
                **decide(row["slots"], cells, grid, v, p),
            )
        )
    raw = results
    results = [
        dict(
            frame=row["frame"],
            time_s=row["time_s"],
            **decide(row["slots"], cells, grid, v, p),
        )
        for row, cells in zip(data["frames"], fused, strict=True)
    ]
    summary = dict(
        session=data["session"],
        frames=len(results),
        candidates=sum(r["candidate_id"] is not None for r in results),
        verified=sum(r["target_id"] is not None for r in results),
        counts=dict(Counter(a["status"] for r in results for a in r["checks"])),
        rejected=dict(
            sum(
                (
                    Counter(a["rejected"])
                    for r in results
                    for a in r["checks"]
                    if "rejected" in a
                ),
                Counter(),
            )
        ),
    )
    summary.update(
        single_candidates=sum(r["candidate_id"] is not None for r in raw),
        single_verified=sum(r["target_id"] is not None for r in raw),
    )
    seq_file = ROOT / "results/occupancy_input/sequence.json"
    if seq_file.exists():
        seq = json.loads(read(seq_file))
        if seq["session"] == data["session"]:
            summary["alignment"] = alignment(diagnostics, seq)
            refs = json.loads(
                read(ROOT / "config/town05_parking_slots_reference.json")
            )["slots"]
            summary["audit"] = [
                dict(
                    frame=row["frame"],
                    **audit(row, result, pose, refs, grid, v, p, cells),
                )
                for row, result, pose, cells in zip(
                    data["frames"], results, seq["frames"], fused, strict=True
                )
                if result["target_id"] is not None
            ]
    print(summary["verified"], "map verified frames")
    with experiment(ROOT / "results/parking") as out:
        np.save(out / "history.npy", fused)
        write_json(
            out / "decisions.json",
            dict(
                params=p, vehicle=v, session=data["session"], single=raw, frames=results
            ),
        )
        summary["last"] = render(
            out, grid, v, p, data["frames"][-1], results[-1], maps[-1], fused[-1]
        )
        write_json(out / "summary.json", summary)
