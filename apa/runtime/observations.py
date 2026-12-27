"""每个会话单独创建感知与建图状态。回放和在线使用相同的逐帧更新。"""
from collections import deque
from apa.pipeline import Stream, build
from apa.contracts import GridSpec
from apa.perception.slots import StripeDetector, SlotTracker
from apa.mapping.occupancy import Occupancy, rasterize
from apa.mapping.live import Map
from apa.mapping.grid import returns


class Observations:
    def __init__(self, cfg, slots, occ):
        _, self.grid, fn = build(cfg)
        self.stream = Stream(fn, cfg["sync"])
        self.detector = StripeDetector(self.grid, slots)
        self.tracker = SlotTracker(slots)
        size = round(20 / occ["grid_m"])
        self.coarse = GridSpec(size, size, occ["grid_m"])
        self.classifier = Occupancy(self.coarse, occ)
        self.rig, self.occ = cfg["rig"], occ

    def update(self, session, index, time, img, points):
        view = self.stream(img)
        slots = self.tracker.update(session, index, time, self.detector(view))
        cells = rasterize(points, self.coarse, self.rig, self.occ)
        return view, cells, self.classifier.update(cells, slots, session, index, time)


class SearchBuffer:
    def __init__(self, session, cfg, params, *, map_factory=Map):
        self.near = params.get("nearfield", {})
        self.map_factory = map_factory
        self.session = session
        self.gap = params["tracking"]["ground_gap_m"]
        self.sensor = Observations(cfg, params["slots"], params["occupancy"])
        self.views = deque(maxlen=params["search"]["history_frames"])
        self.rows = []
        self.history = []
        self.scan_poses = {}
        self.scans = {}
        self.params = params
        self.echoes = {}

    def scan(self, t, pose, points):
        self.scans[t] = points
        self.scan_poses[t] = pose.copy()
        while self.scans and next(iter(self.scans)) < t - 10:
            key = next(iter(self.scans))
            self.scans.pop(key)
            self.scan_poses.pop(key)
        self.history.append(
            (t, pose, returns(points, self.sensor.rig, self.sensor.occ))
        )

    def image(self, img):
        if img is None:
            return
        i = len(self.rows)
        view, _, states = self.sensor.update(
            self.session, i, img.snapshot_time_s, img, self.scans[img.frame]
        )
        self.views.append((view.bgr.copy(), view.valid.copy()))
        self.rows.append(
            dict(
                frame=i,
                sensor_frame=img.frame,
                pose=self.scan_poses[img.frame].tolist(),
                time_s=img.snapshot_time_s,
                slots=states,
            )
        )

    def freeze(self, origin):
        if not self.rows:
            raise RuntimeError("无同步图像")
        m = self.map_factory(origin, self.gap)
        for t, pose, scan in self.history:
            m.add(t, pose, scan, True)
        if "fusion" in self.params:
            from apa.mapping.fusion import fuse

            poses = [r["pose"] for r in self.rows[-len(self.views) :]]
            fuse(
                m,
                self.views,
                poses,
                self.sensor.grid,
                list(self.echoes.values()),
                self.sensor.rig,
                self.params,
            )
        if self.near.get("enabled"):
            from apa.mapping.evidence import complete

            complete(m, self.sensor.rig, self.near)
        self.history.clear()
        self.scans.clear()
        self.scan_poses.clear()
        return m


def finalize(slots, buffer, pose, environment, params):
    """仅合并已证实占用的局部候选，禁止将短标线用于空位放行。"""
    from apa.perception.refine import at_origin, occluded_candidates
    from apa.mapping.fusion import classify

    at_origin(slots, buffer.rows, pose)
    if "fusion" in params:
        partial = occluded_candidates(
            buffer.rows, buffer.views, buffer.sensor.grid, params, pose, slots
        )
        classify(slots + partial, environment, params["occupancy"])
        slots.extend(s for s in partial if s["occupancy"] == "occupied")
