"""回放四路原图，输出垂直车位及跨帧编号，独立评分。"""
import json
import cv2
import numpy as np
from apa.pipeline import build, Stream
from apa.storage import ROOT, experiment, read, save_image, write_json
from apa.adapters.sequence import sample_at
from apa.evaluation.slots import evaluate
from apa.perception.slots import StripeDetector, SlotTracker


def draw(view, grid, slots):
    canvas = view.bgr.copy()
    for s in slots:
        uv = grid.pixels(s.corners_m)
        color = (70, 225, 120) if s.score >= 0.7 else (30, 175, 255)
        cv2.polylines(canvas, [uv], True, (25, 25, 25), 4, cv2.LINE_AA)
        cv2.polylines(canvas, [uv], True, color, 2, cv2.LINE_AA)
        for point in uv[:2]:
            cv2.circle(canvas, point, 4, (240, 70, 30), -1)
        x, y = grid.pixels(s.center)
        cv2.rectangle(canvas, (x - 44, y - 11), (x + 44, y + 11), (32, 30, 25), -1)
        cv2.putText(
            canvas,
            f"#{s.track_id} {s.score:.2f}",
            (x - 39, y + 5),
            0,
            0.43,
            color,
            1,
            cv2.LINE_AA,
        )
    vis = np.vstack(
        [
            cv2.resize(np.hstack([view.bgr, canvas]), (1000, 500)),
            np.full((64, 1000, 3), 26, np.uint8),
        ]
    )
    cv2.putText(
        vis,
        f"BEV  |  frame {view.frame}                        Slot ID + evidence score   |   {len(slots)} candidates",
        (16, 526),
        0,
        0.56,
        (245, 245, 245),
        1,
        cv2.LINE_AA,
    )
    cv2.putText(
        vis,
        "Blue dots: entrance    Green: score >= 0.70    Amber: weaker evidence    Occupancy: unknown",
        (16, 550),
        0,
        0.52,
        (205, 205, 205),
        1,
        cv2.LINE_AA,
    )
    return vis


def main(argv=None):
    import argparse

    argparse.ArgumentParser(description=__doc__).parse_args(argv)
    run = ROOT / "results/drive"
    seq = json.loads(read(run / "sequence.json"))
    cfg = seq["config"]
    if cfg["fusion"]["ground"] != "local":
        raise ValueError("需要局部标定回放")
    _, grid, fn = build(cfg)
    stream = Stream(fn, cfg["sync"])
    params = json.loads(read(ROOT / "config/slots.json"))
    detect = StripeDetector(grid, params)
    tracker = SlotTracker(params)
    results = []
    with experiment(ROOT / "results/slots") as out:
        video = cv2.VideoWriter(
            str(out / "slots.mp4"),
            cv2.VideoWriter_fourcc(*"mp4v"),
            1 / cfg["rig"]["step_s"],
            (1000, 564),
        )
        if not video.isOpened():
            raise RuntimeError("无法创建回放视频")
        try:
            for i, row in enumerate(seq["frames"]):
                view = stream(sample_at(run, seq, row))
                slots = tracker.update(
                    seq["session"], view.frame, row["time"], detect(view)
                )
                results.append(
                    dict(
                        frame=view.frame,
                        time_s=row["time"],
                        slots=[s.record() for s in slots],
                    )
                )
                image = draw(view, grid, slots)
                if i == len(seq["frames"]) // 2:
                    save_image(out / "preview.png", image)
                video.write(image)
        finally:
            video.release()
        write_json(
            out / "tracks.json",
            dict(session=seq["session"], params=params, frames=results),
        )
        refs = json.loads(read(ROOT / "config/town05_parking_slots_reference.json"))[
            "slots"
        ]
        report, matches = evaluate(
            seq["frames"], results, grid, refs, params["match_iou"]
        )
        write_json(out / "matches.json", matches)
        write_json(out / "summary.json", report)
        print(json.dumps(report, indent=2))
