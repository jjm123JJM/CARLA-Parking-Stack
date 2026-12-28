"""从场景目录读取独立参考，禁止根据泊车结果反写标线。"""
import json
import cv2
from apa.scenarios.catalog import record


def read(path):
    return json.loads(path.read_text(encoding="utf-8"))


def town05():
    return record("maps", "town05_slots")


def overlay_references(run, spec):
    """单独生成评估叠加图，绝不修改纯 RGB 融合结果 fused.png。"""
    meta = read(run / "capture.json")
    refs = town05()
    picture = cv2.imread(str(run / "fused.png"))
    for slot in refs["slots"]:
        pixel = spec.pixels(spec.world_xy(slot["corners"], meta["reference"]))
        color = (0, 200, 0) if slot["state"] == "free" else (0, 0, 255)
        cv2.polylines(picture, [pixel], True, color, 2)
        center = pixel.mean(axis=0).astype(int)
        cv2.putText(
            picture, slot["id"], tuple(center), cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 2
        )
    cv2.imwrite(str(run / "evaluation_slots_overlay.png"), picture)
