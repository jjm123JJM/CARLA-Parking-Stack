"""接入已同步的实拍图像组。原始采集时钟必须已统一到同一秒基准。"""
from pathlib import Path
import argparse, json
import cv2
from apa.storage import experiment, save_image, write_json, read
from apa.configuration import settings, channels
from apa.camera_models import mount_matrix
from apa.pipeline import produce, build


def import_group(manifest, output, cfg):
    if output.resolve() in manifest.resolve().parents:
        raise ValueError("原始数据与结果请分目录保存")
    build(cfg)
    group = json.loads(read(manifest))
    rig = cfg["rig"]
    sensors = channels(rig)
    if cfg["fusion"]["ground"] != "local" or set(group["images"]) != set(sensors):
        raise ValueError("要求 local 模式及完整相机组")
    if not group["session"] or type(group["frame"]) is not int:
        raise ValueError("缺少会话或帧号")
    meta = dict(
        source="external",
        frame=group["frame"],
        snapshot_frame=group["frame"],
        session=group["session"],
        rig=rig,
        cameras={},
    )
    with experiment(output) as folder:
        for name, sensor in sensors.items():
            info = group["images"][name]
            cal = rig["calibration"][name]
            if cal["K"] is None or cal["mount"] is None:
                raise ValueError("实拍数据需要明确提供每路内外参")
            image = cv2.imread(str(manifest.parent / info["path"]))
            if image is None:
                raise FileNotFoundError(info["path"])
            h, w = image.shape[:2]
            if (w, h) != (sensor["width"], sensor["height"]):
                raise ValueError("分辨率不一致")
            save_image(folder / f"{name}_rgb.png", image)
            meta["cameras"][name] = dict(
                width=w,
                height=h,
                frame=group["frame"],
                simulation_time=float(info["time_s"]),
                K=cal["K"],
                mount_to_actor=mount_matrix(cal["mount"]).tolist(),
                model=cal["model"],
                distortion=cal["distortion"],
            )
        write_json(folder / "capture.json", meta)
        return produce(folder, cfg)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("manifest", type=Path)
    p.add_argument("--config", type=Path, required=True)
    p.add_argument("--output", type=Path, required=True)
    args = p.parse_args()
    import_group(args.manifest, args.output, settings(args.config))
