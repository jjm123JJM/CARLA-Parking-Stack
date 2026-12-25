"""少量人工车位参考：从独立俯视 RGB 手工选线，不作为感知输入。"""
import json
from pathlib import Path

import cv2
import numpy as np

from apa.storage import ROOT

# 人工查看 1600×1600 俯视图后选取标线中心和开口端点；不是自动车位检测。
PICKS = [
    ("P01", 688, 751, 430, 543, "free", 0),
    ("P02", 751, 816, 430, 543, "free", 0),
    ("P03", 751, 816, 670, 787, "occupied", 180),
    ("P04", 560, 623, 670, 787, "occupied", 180),
    ("P05", 816, 879, 670, 787, "free", 180),
]


def read(path):
    return json.loads(path.read_text(encoding="utf-8"))


def build_references(run):
    scout = ROOT / "results/parking_scout/town05_parking_detail"
    survey = read(scout.with_suffix(".json"))
    capture = read(run / "capture.json")
    T = np.array(survey["camera_to_world"])
    K = np.array([[800, 0, 800], [0, 800, 800], [0, 0, 1]])
    a, b, c = capture["ground_plane"]
    normal = np.array([-a, -b, 1.0])
    image = cv2.imread(scout.with_suffix(".png").relative_to(ROOT).as_posix())
    slots = []
    for name, u0, u1, v0, v1, status, heading in PICKS:
        pixels = np.array([[u0, v0], [u1, v0], [u1, v1], [u0, v1]], dtype=float)
        rays = np.linalg.solve(K, np.column_stack([pixels, np.ones(4)]).T)
        sensor = np.stack([rays[2], rays[0], -rays[1]])
        directions = T[:3, :3] @ sensor
        C = T[:3, 3]
        distance = (c - normal @ C) / (normal @ directions)
        points = (C[:, None] + directions * distance).T
        center = points.mean(axis=0)
        slot = {
            "id": name,
            "corners_world_m": points.tolist(),
            "center_world_m": center.tolist(),
            "width_m": float(np.linalg.norm(points[1, :2] - points[0, :2])),
            "length_m": float(np.linalg.norm(points[3, :2] - points[0, :2])),
            "target_heading_deg": heading,
            "occupancy_manual": status,
            "source_pixels": pixels.tolist(),
            "source": "manual overhead RGB annotation",
            "estimated_annotation_tolerance_m": 0.10,
        }
        slots.append(slot)
        color = (0, 200, 0) if status == "free" else (0, 0, 255)
        cv2.polylines(image, [pixels.astype(np.int32)], True, color, 3)
        cv2.putText(
            image,
            f"{name} {status}",
            (u0 + 2, int((v0 + v1) / 2)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.47,
            color,
            2,
        )
    references = {
        "map": "Town05_Opt",
        "source_image": scout.with_suffix(".png").relative_to(ROOT).as_posix(),
        "source_frame": survey["frame"],
        "ground_plane": capture["ground_plane"],
        "purpose": "evaluation only, NOT RGB perception input",
        "slots": slots,
        "limitation": "manual approximate line-center rectangles, not surveyed ground truth",
    }
    path = ROOT / "config/town05_parking_slots_reference.json"
    path.write_text(json.dumps(references, indent=2), encoding="utf-8")
    # 在俯视图上标出固定自车起点，便于理解场景布局。
    ego = np.array(capture["ego_to_world"])[:3, 3]
    local = np.linalg.inv(T) @ np.r_[ego, 1.0]
    optical = np.array([local[1], -local[2], local[0]])
    q = K @ optical
    uv = np.rint(q[:2] / q[2]).astype(int)
    cv2.drawMarker(image, tuple(uv), (255, 0, 0), cv2.MARKER_CROSS, 30, 3)
    cv2.putText(
        image, "EGO", (uv[0] + 15, uv[1]), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 0, 0), 2
    )
    cv2.imwrite(
        str(ROOT / "results/parking_scout/parking_reference_overview.png"), image
    )
    return references


def overlay_references(run, spec):
    """单独生成评估叠加图，绝不修改纯 RGB 融合结果 fused.png。"""
    meta = read(run / "capture.json")
    refs = read(ROOT / "config/town05_parking_slots_reference.json")
    picture = cv2.imread(str(run / "fused.png"))
    for slot in refs["slots"]:
        pixel = spec.pixels(spec.world_xy(slot["corners_world_m"], meta["reference"]))
        color = (0, 200, 0) if slot["occupancy_manual"] == "free" else (0, 0, 255)
        cv2.polylines(picture, [pixel], True, color, 2)
        center = pixel.mean(axis=0).astype(int)
        cv2.putText(
            picture, slot["id"], tuple(center), cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 2
        )
    cv2.imwrite(str(run / "evaluation_slots_overlay.png"), picture)
