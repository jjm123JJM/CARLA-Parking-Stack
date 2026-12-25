"""固定输入图像，单独注入标定、时间和丢帧故障。仅写一份诊断摘要。"""
import argparse
from pathlib import Path
from dataclasses import replace
import numpy as np
from apa.pipeline import load_frame, build, process
from apa.evaluation.references import read
from apa.evaluation.town05 import measure
from apa.storage import ROOT, write_json
from apa.camera_models import mount_matrix


def probe(run):
    report = read(run / "fusion_report.json")
    cfg = report["config"]
    cfg["fusion"]["ground"] = "local"
    meta = read(run / "capture.json")
    data = load_frame(run, cfg)
    _, spec, fn = build(cfg)
    refs = read(ROOT / "config/town05_parking_slots_reference.json")
    result = {"result_id": report["result_id"], "ground": "local", "perturbations": {}}
    for height, pitch in [(0, 0), (0.05, 0), (0.1, 0), (0, 2)]:
        cameras = {}
        for name, c in data.cameras.items():
            pose = c.calibration.mount_to_actor @ mount_matrix([0, 0, 0, pitch, 0, 0])
            pose[2, 3] += height
            cameras[name] = replace(
                c, calibration=replace(c.calibration, mount_to_actor=pose)
            )
        view = process(replace(data, cameras=cameras), fn, sync=cfg["sync"])
        lines = {}
        for slot in refs["slots"]:
            if slot["id"] in ("P01", "P02"):
                uv = spec.pixels(
                    spec.world_xy(slot["corners_world_m"], meta["reference"])
                )
                lines[slot["id"]] = measure(
                    view.bgr, view.valid, uv, spec, cfg["evaluation"]
                )["p95_to_white_pixel_m"]
        result["perturbations"][f"height_{height}_m_pitch_{pitch}_deg"] = lines
    name = next(iter(data.cameras))
    for case in ("missing", "skew_1s"):
        cams = data.cameras.copy()
        c = cams.pop(name)
        if case == "skew_1s":
            cams[name] = replace(c, time_s=c.time_s + 1)
        try:
            process(replace(data, cameras=cams), fn, sync=cfg["sync"])
        except ValueError as exc:
            result[case] = str(exc)
        else:
            raise AssertionError("故障未被拒绝 " + case)
    write_json(run / "robustness.json", result)
    return result


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("run", type=Path)
    print(probe(p.parse_args().run))
