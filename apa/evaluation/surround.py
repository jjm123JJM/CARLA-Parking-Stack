"""独立检验已发布的图像；确定性使用记录的同版本算法重算。"""
import argparse, json
from pathlib import Path
import cv2
import numpy as np
from apa.storage import MANIFEST
from apa.pipeline import compute, build
from apa.storage import read, write_json


def validate(folder, *, expected=None, fail=True):
    (folder / "validation.json").unlink(missing_ok=True)
    if (folder / "scenario.json").exists():
        parent = folder.parent if folder.name == "latest" else folder
        (parent / "validation_summary.json").unlink(missing_ok=True)
    report = json.loads(read(folder / "fusion_report.json"))
    if json.loads(read(folder / MANIFEST))["id"] != report["result_id"]:
        raise ValueError("产物清单与融合报告不匹配")
    cfg = report["config"]
    version, spec, _ = build(cfg)
    if (
        version != report["version"]
        or expected
        and cfg["fusion"]["algorithm"] != expected
    ):
        raise ValueError("融合实现或版本不匹配")
    sample, view, _ = compute(folder, cfg)
    meta = json.loads(read(folder / "capture.json"))
    external = meta.get("source") == "external"
    cleanup = {} if external else json.loads(read(folder / "cleanup.json"))
    image = cv2.imread(str(folder / "fused.png"))
    mask = cv2.imread(str(folder / "coverage.png"), 0)
    if (
        mask is None
        or image is None
        or mask.shape != view.valid.shape
        or image.shape != view.bgr.shape
    ):
        raise ValueError("缺少结果或尺寸不匹配")
    valid = mask == 255
    xx, yy = spec.mesh()
    box = sample.box
    x, y = np.array(box["matrix"])[:2, 3]
    a, b = box["extent"][:2]
    outside = (abs(xx - x) > a) | (abs(yy - y) > b)
    coverage = float(valid[outside].mean()) if outside.any() else 0.0
    e = cfg["evaluation"]

    def textured(bgr):
        return bool(
            bgr.size and np.std(bgr.reshape(-1, 3), axis=0).max() >= e["min_std"]
        )

    checks = {
        f"{name}_signal": textured(cam.bgr) for name, cam in sample.cameras.items()
    }
    checks.update(
        frame_match=report["frame"] == sample.frame,
        fused_signal=textured(image[valid]),
        coverage=coverage >= e["min_coverage"],
        offline_replay_identical=np.array_equal(image, view.bgr)
        and np.array_equal(mask, view.valid.astype(np.uint8) * 255),
    )
    # 真值核对只在独立评估中执行。local 的自我投影不能证明标定准确。
    calibration = {}
    if not external:
        checks["cleanup"] = (
            cleanup.get("actors_absent") is True
            and cleanup.get("settings_restored") is True
            and all(v is True for v in cleanup.values())
        )
        checks["native_lens"] = all(
            c.get("lens_k") == 0 and c.get("lens_kcube") == 0
            for c in meta["cameras"].values()
        )
        if "ego_to_world" in meta:
            inv = np.linalg.inv(np.asarray(meta["ego_to_world"]))
            for name, cam in sample.cameras.items():
                actual = inv @ np.array(meta["cameras"][name]["camera_to_world"])
                nominal = cam.calibration.mount_to_actor
                error = float(np.linalg.norm(actual[:3, 3] - nominal[:3, 3]))
                rot = float(np.max(np.abs(actual[:3, :3] - nominal[:3, :3])))
                calibration[name] = {
                    "translation_error_m": error,
                    "rotation_matrix_max_error": rot,
                }
                checks[name + "_mount"] = error < 0.001 and rot < 1e-4
    # 与车身矩形的最短距离，单独量化泊车关键的近车盲区。
    distance = np.hypot(np.maximum(abs(xx - x) - a, 0), np.maximum(abs(yy - y) - b, 0))
    near = outside & (distance <= 1.0)
    result = {
        "calibration_comparison": calibration or None,
        "coverage_within_1m": float(valid[near].mean()) if near.any() else None,
        "blind_area_within_1m_m2": float((near & ~valid).sum() * spec.resolution_m**2)
        if near.any()
        else None,
        "result_id": report["result_id"],
        "checks": checks,
        "coverage": coverage,
        "passed": all(checks.values()),
    }
    write_json(folder / "validation.json", result)
    if fail and not result["passed"]:
        raise SystemExit(result)
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs", type=Path, nargs="+")
    parser.add_argument("--expect")
    args = parser.parse_args()
    for folder in args.runs:
        print(folder, validate(folder, expected=args.expect))
