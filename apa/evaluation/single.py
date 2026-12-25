"""Validate recorded single-camera runs without connecting to CARLA."""
import json
from pathlib import Path

import cv2
import numpy as np

from apa.storage import ROOT


def yellow_rows(image):
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, (15, 45, 90), (45, 255, 255))
    profile = (mask[:360, 80:400] > 0).mean(axis=1)
    indices = np.flatnonzero(profile > 0.45)
    groups = np.split(indices, np.where(np.diff(indices) > 1)[0] + 1)
    return [float(np.average(g, weights=profile[g])) for g in groups if len(g) >= 2]


def main():
    base = ROOT / "results/single_bev"
    (base / "validation_report.json").unlink(missing_ok=True)
    summary = []
    selected = {}
    resolutions = {}
    for path in sorted(base.glob("*/capture.json")):
        metadata = json.loads(path.read_text(encoding="utf-8"))
        report = json.loads(
            (path.parent / "bev_report.json").read_text(encoding="utf-8")
        )
        cleanup = json.loads((path.parent / "cleanup.json").read_text(encoding="utf-8"))
        expected = np.array(metadata["ego_to_world"]) @ np.array(
            metadata["mount_to_actor"]
        )
        actual = np.array(metadata["camera_to_world"])
        position_error = float(np.linalg.norm(expected[:3, 3] - actual[:3, 3]))
        rotation_error = float(np.max(np.abs(expected[:3, :3] - actual[:3, :3])))
        img = cv2.imread(str(path.parent / "rgb.png"))
        checks = {
            "image_signal": bool(
                img is not None and img.reshape(-1, 3).std(axis=0).max() > 2
            ),
            "same_frame": metadata["frame"] == metadata["snapshot_frame"],
            "mount_pose_consistent": position_error < 0.001 and rotation_error < 1e-4,
            "roundtrip_consistent": report["algebraic_roundtrip_max_m"] < 1e-6,
            "sampled_ground_nearly_planar": metadata["ground_max_deviation_m"] < 0.05,
            "cleanup_passed": all(value is True for value in cleanup.values()),
        }
        summary.append(
            {
                "run": path.parent.name,
                "checks": checks,
                "mount_position_error_m": position_error,
                "rotation_matrix_max_error": rotation_error,
            }
        )
        resolutions[path.parent] = report["metres_per_pixel"]
        selected[(metadata["spawn_index"], metadata["pitch_deg"])] = path.parent
    comparison = None
    if (0, -25.0) in selected and (0, -8.0) in selected:
        a, b = [selected[(0, p)] for p in (-25.0, -8.0)]
        x, y = [yellow_rows(cv2.imread(str(p / "bev.png"))) for p in (a, b)]
        if len(x) == len(y) and len(x) > 0:
            offsets = np.array(y) - np.array(x)
            comparison = {
                "runs": [a.name, b.name],
                "yellow_stripes_matched": len(x),
                "row_offsets_pixels": offsets.tolist(),
                "max_absolute_offset_m": float(
                    np.max(np.abs(offsets)) * resolutions[a]
                ),
                "meaning": "cross-pitch image consistency on this scene, NOT absolute geometric accuracy",
            }
    result = {"runs": summary, "pitch_comparison": comparison}
    (base / "validation_report.json").write_text(
        json.dumps(result, indent=2), encoding="utf-8"
    )
    print(json.dumps(result, indent=2))
    if not summary or not all(all(s["checks"].values()) for s in summary):
        raise SystemExit("Validation failed; inspect report.")


if __name__ == "__main__":
    main()
