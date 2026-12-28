"""局部平地 APA。使用到达的原始测距、配准后的环视和激光观测。"""
import numpy as np
import cv2
from apa.localization import local, rot
from apa.mapping.evidence import posterior


def visual(views, poses, origin, grid, bev, cfg):
    # 限制同一视角的重复置信度。只取末段短窗口，并在地面坐标中对齐。
    x, y = grid.mesh()
    counts = np.zeros((3, *x.shape), np.uint8)
    for (image, valid), pose in zip(views, poses, strict=True):
        rel = local(np.asarray(pose), origin)
        xy = (np.stack((x, y), -1) - rel[:2]) @ rot(-rel[2])
        uv = bev.pixels(xy).astype(np.float32)
        rgb = cv2.remap(image, uv, None, cv2.INTER_NEAREST)
        ok = cv2.remap(valid.astype("uint8"), uv, None, cv2.INTER_NEAREST) > 0
        gray = cv2.cvtColor(rgb, cv2.COLOR_BGR2GRAY).astype(float)
        valid_weight = cv2.GaussianBlur(ok.astype(float), (3, 3), 0)
        gray = cv2.GaussianBlur(gray * ok, (3, 3), 0) / np.maximum(valid_weight, 1e-6)
        neutral = cv2.medianBlur(np.ptp(rgb, axis=2), 3) < cfg["chroma"]
        # 由车头和车尾附近的通道路面自适应估计亮度，保留浅色标线。
        sample = gray[
            ok
            & neutral
            & (abs(xy[..., 1]) < 0.85)
            & (abs(xy[..., 0]) > 2.7)
            & (abs(xy[..., 0]) < 4.5)
        ]
        if len(sample) < 150 or not 65 < np.median(sample) < 215:
            continue
        floor = np.median(sample)
        # 自车投影边缘常有阴影。仅容许亮度降低且色度稳定的连续近身路面。
        near = (abs(xy[..., 0]) < 2.75) & (abs(xy[..., 1]) < 1.65)
        shaded = near & neutral & (gray > 0.43 * floor)
        road = (neutral & (gray >= floor - cfg["road_tolerance"])) | shaded
        obj = ((gray < floor - 48) | (~neutral)) & ~shaded
        # 按物理宽度区分细标线与大面积高亮/过曝物。后者禁止作为路面。
        bright = ok & neutral & (gray >= floor + cfg["bright_delta"])
        width = cv2.distanceTransform(bright.astype("uint8"), cv2.DIST_L2, 5)
        core = width * grid.resolution_m > cfg["paint_half_width_m"]
        wide = bright & (
            cv2.dilate(core.astype("uint8"), np.ones((7, 7), np.uint8)) > 0
        )
        road &= ~wide
        obj |= wide
        counts += np.stack([ok & road, ok & obj, ok])
    return counts


def beams(echoes, origin, grid, p, cfg):
    # 宽波束只确定圆弧，单个距离不能定位到轴线。无回波不清空栅格。
    x, y = grid.mesh()
    arc = np.zeros_like(x)
    inside = np.zeros_like(x)
    half = np.deg2rad(p["horizontal_deg"] / 2)
    for e, pose in echoes:
        if e.status != "range":
            continue
        a, b, _, yaw = p["mounts"][e.sensor_id]
        rel = local(np.asarray(pose), origin)
        ox, oy = np.array([a, b]) @ rot(rel[2]) + rel[:2]
        heading = rel[2] + np.deg2rad(yaw)
        d = e.distance_m
        patch = np.s_[
            max(0, int(grid.height / 2 - (ox + d + 0.3) / grid.resolution_m)) : max(
                0, int(grid.height / 2 - (ox - d - 0.3) / grid.resolution_m) + 1
            ),
            max(0, int(grid.width / 2 + (oy - d - 0.3) / grid.resolution_m)) : max(
                0, int(grid.width / 2 + (oy + d + 0.3) / grid.resolution_m) + 1
            ),
        ]
        dx = x[patch] - ox
        dy = y[patch] - oy
        r = np.hypot(dx, dy)
        cos = (dx * np.cos(heading) + dy * np.sin(heading)) / np.maximum(r, 1e-6)
        weight = np.clip((cos - np.cos(half)) / (1 - np.cos(half)), 0, 1)
        arc[patch] += weight * (abs(r - d) <= cfg["arc_m"])
        inside[patch] += weight * ((r < d - cfg["arc_m"]) & (r >= p["min_m"]))
    return np.minimum(arc / 3, 1), np.minimum(inside / 3, 1)


def shadows(grid, obstacle, rig):
    # 用对应方向相机近似可见性，按方位角记录最近遮挡面。
    x, y = grid.mesh()
    out = np.zeros_like(obstacle)
    side = abs(y) > abs(x) * 0.6
    for name, region in [
        ("left", side & (y < 0)),
        ("right", side & (y >= 0)),
        ("front", ~side & (x >= 0)),
        ("rear", ~side & (x < 0)),
    ]:
        a, b = rig["sensors"][name]["mount"][:2]
        angle = (
            np.floor((np.arctan2(y - b, x - a) + np.pi) * 360 / np.pi).astype(int) % 720
        )
        dist = np.hypot(x - a, y - b)
        depth = np.full(720, np.inf)
        np.minimum.at(depth, angle[obstacle], dist[obstacle])
        depth = np.minimum.reduce([depth, np.roll(depth, 1), np.roll(depth, -1)])
        out |= region & (dist > depth[angle] + 0.08)
    return out & ~obstacle


def fuse(m, views, poses, bev, echoes, rig, params):
    cfg = params["fusion"]
    confirm = params["occupancy"]["confirm_frames"]
    count = cfg["window"]
    if not (
        confirm <= count <= 255
        and 0 < cfg["free_max"] < 0.5 < cfg["occupied_min"] < 1
        and 0 < cfg["arc_m"] <= 0.3
        and 0 < cfg["bright_delta"] < 150
        and 0 < cfg["paint_half_width_m"] < 0.5
    ):
        raise ValueError("无效融合配置")
    road, obj, seen = visual(
        list(views)[-count:], poses[-count:], m.origin, m.grid, bev, cfg
    )
    arc, inside = beams(echoes, m.origin, m.grid, params["ultrasonic"], cfg)
    raw = m.base.copy()
    m.measured = raw
    x, y = m.grid.mesh()
    own = (abs(x - rig["body_center"][0]) <= rig["body_extent"][0]) & (
        abs(y) <= rig["body_extent"][1]
    )
    stable = (road >= confirm) & (road >= 0.8 * seen)
    appearance = (obj >= confirm) & (obj >= 0.8 * seen)
    # 孤立纹理不能判为硬障碍，保留未知。测距弧支持的小目标除外。
    strong = appearance & (
        (cv2.boxFilter(appearance.astype(float), -1, (5, 5)) > 0.5) | (arc > 0.45)
    )
    shadow = shadows(m.grid, (raw == 2) | strong, rig)
    p = posterior(m.support, cfg)
    odds = np.log(p / (1 - p))
    odds += np.where(strong, 2.1, 0) - 1.65 * (stable & ~shadow)
    odds += arc * (0.65 + 1.25 * appearance) - 0.45 * inside * (~shadow)
    prob = 1 / (1 + np.exp(-np.clip(odds, -12, 12)))
    # 冲突时保留直接障碍，遮挡和证据不足不由概率先验填空。
    hit = (raw == 2) | (strong & (prob >= cfg["occupied_min"]))
    clear = (
        (stable | (raw == 1))
        & ~shadow
        & ~appearance
        & (arc < 0.65)
        & (prob <= cfg["free_max"])
    )
    m.base[:] = 0
    m.base[clear] = 1
    m.base[own] = 1
    m.base[hit] = 2
    # 闭运算只补窄缝或孤立噪声，不跨遮挡、反射弧与持续外观冲突。
    free = (m.base == 1).astype("uint8")
    gap = cv2.morphologyEx(free, cv2.MORPH_CLOSE, np.ones((7, 7), np.uint8)) > 0
    surrounded = cv2.boxFilter(free.astype(float), -1, (5, 5)) >= 0.92
    bridge = (
        gap
        & (m.base == 0)
        & ~shadow
        & (arc < 0.45)
        & ~appearance
        & ((seen < confirm) | surrounded)
    )
    m.base[bridge] = 1
    m.source = np.select(
        [hit, own, bridge, clear & (raw == 1), clear], [2, 3, 4, 1, 5], 0
    ).astype("uint8")
    m.probability = prob
    m.uncertainty = np.maximum(4 * prob * (1 - prob), shadow.astype(float))
    m.risk = np.where(
        own & ~hit, 0, np.clip(prob + 0.35 * m.uncertainty + 0.28 * arc, 0, 1)
    )
    m.frozen = True
    m.version += 1
    m.layers = dict(
        vision=np.stack([road, obj, seen]),
        occluded=shadow,
        echo_arc=arc,
        echo_inside=inside,
        uncertainty=m.uncertainty,
        risk=m.risk,
    )


def classify(slots, m, p):
    x, y = m.grid.mesh()
    for s in slots:
        q = np.array(s["corners_m"])
        axis = q[3] - q[0]
        dx = x - s["center_m"][0]
        dy = y - s["center_m"][1]
        along = (dx * axis[0] + dy * axis[1]) / np.linalg.norm(axis)
        across = (dx * axis[1] - dy * axis[0]) / np.linalg.norm(axis)
        inner = (abs(across) < s["width_m"] / 2 - p["grid_m"]) & (
            abs(along) < s["depth_m"] / 2 - p["grid_m"]
        )
        free = (m.base == 1) & (m.source != 3) & (m.source != 4)

        def fraction(mask):
            return float((free & mask).sum() / max(1, mask.sum()))

        halves = min(fraction(inner & side) for side in [along < 0, along >= 0])
        hits = int(((m.base == 2) & inner).sum())
        # 平面 IPM 会把邻车立面沿视线拉长。远端单一外观证据不能定位车身。
        # 仅降低车位状态的确定性，不清空扫掠图，也不将未知变成可用。
        hit_mask = (m.base == 2) & inner
        corroborated = (m.measured == 2) | (m.layers["echo_arc"] > 0.45)
        entrance = inner & (along < 0)
        # 入口已有大片测距路面而深处被遮挡，单视角无法判定纵深。
        ground = m.support[0] >= p["confirm_frames"]
        near_hits = int(np.count_nonzero(hit_mask & entrance))
        supported = bool(np.any(hit_mask & corroborated))
        ground_fraction = float((ground & entrance).sum() / max(1, entrance.sum()))
        conflict = ground_fraction >= p["min_half_fraction"] and not supported
        evidence_hits = hits if supported else (0 if conflict else near_hits)
        s.update(
            entrance_hits=near_hits,
            range_supported=supported,
            entrance_ground_fraction=ground_fraction,
            lidar_state=s["occupancy"],
            fused_fraction=fraction(inner),
            half_coverage=halves,
            fused_hits=hits,
        )
        if (
            s["occupancy"] == "occupied"
            or evidence_hits * m.grid.resolution_m**2
            >= p["min_hits"] * p["grid_m"] ** 2
        ):
            s["occupancy"] = "occupied"
        elif (
            not s.get("reject_only", False)
            and not hits
            and fraction(inner) >= p["min_free_fraction"]
            and halves >= p["min_half_fraction"]
            and s["observations"] >= p["confirm_frames"]
            and not ("edge_frames" in s and "edge_risk_m" not in s)
        ):
            s["occupancy"] = "free"
        else:
            s["occupancy"] = "unknown"
