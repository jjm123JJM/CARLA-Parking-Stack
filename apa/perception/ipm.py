"""多路平面 IPM 基线。只处理内存数据。"""
import cv2
import numpy as np
from apa.geometry import ground_points, AXES
from apa.camera_models import camera_model
from apa.contracts import Frame, BirdView, GridSpec, BODY_MARGIN_M

COLORS = [(0, 0, 255), (255, 0, 0), (0, 255, 0), (0, 255, 255)]


def blocked_by_box(camera, targets, box):
    """射线段与三维包围盒相交：排除被自车遮住的地面。

    所有输入均在车辆 Actor 局部坐标内。slab 算法分别计算各轴的
    进入/离开参数，三个区间有交集则被车身挡住。包围盒是保守近似。
    """
    rotation = np.array(box["matrix"])
    inv = np.linalg.inv(rotation)
    origin = (inv @ np.r_[camera, 1.0])[:3, None]
    endpoints = (inv @ targets)[:3]
    direction = endpoints - origin
    extent = np.array(box["extent"])[:, None] + BODY_MARGIN_M
    near = np.full(direction.shape[1], -np.inf)
    far = np.full(direction.shape[1], np.inf)
    possible = np.ones(direction.shape[1], dtype=bool)
    for axis in range(3):
        parallel = np.abs(direction[axis]) < 1e-10
        possible &= ~(parallel & (np.abs(origin[axis, 0]) > extent[axis, 0]))
        safe = np.where(parallel, 1.0, direction[axis])
        a = (-extent[axis, 0] - origin[axis, 0]) / safe
        b = (extent[axis, 0] - origin[axis, 0]) / safe
        near = np.maximum(near, np.where(parallel, -np.inf, np.minimum(a, b)))
        far = np.minimum(far, np.where(parallel, np.inf, np.maximum(a, b)))
    return possible & (np.maximum(near, 1e-5) < np.minimum(far, 1.0 - 1e-5))


def fuse(sample: Frame, spec: GridSpec, *, nearest=False) -> BirdView:
    """对统一米制网格做反向采样，再归一化融合多路颜色。"""
    previews = {}
    rows, cols, resolution = spec.height, spec.width, spec.resolution_m
    xx, yy = spec.mesh()
    # 本地模式完全在车体坐标系投影，不读取世界位姿。
    sim = sample.simulation
    ref = sim.reference if sim else dict(x=0, y=0, yaw_deg=0)
    ego = sim.ego_to_world if sim else np.eye(4)
    world = ground_points(xx, yy, ref, sample.ground.z).reshape(4, -1)
    if sample.ground.plane is not None:
        a, b, c = sample.ground.plane
        world[2] = a * world[0] + b * world[1] + c
    ego_inv = np.linalg.inv(ego)
    targets = ego_inv @ world
    numerator = np.zeros((rows, cols, 3), np.float64)
    total = np.zeros((rows, cols), np.float64)
    weights, images, masks = [], [], []
    details = {}
    checks = []
    for name, camera in sample.cameras.items():
        image = camera.bgr
        h, w = image.shape[:2]
        T = np.array(
            sim.camera_poses[name] if sim else camera.calibration.mount_to_actor
        )
        cal = camera.calibration
        model = camera_model(w, h, cal)
        optical = AXES @ (np.linalg.inv(T) @ world)[:3]
        uv, depth = model.project(optical)
        valid = model.is_valid(uv, depth)
        if cal.model == "fisheye" or any(cal.distortion):
            # 畸变多项式可能在边缘折返。剔除不能反投影回原方向的射线。
            idx = np.flatnonzero(valid)
            if idx.size:
                rays = model.unproject(uv[:, idx])
                residual = np.linalg.norm(rays - optical[:, idx] / depth[idx], axis=0)
                valid[idx] = residual < 1e-3
        camera_ego = (ego_inv @ T)[:3, 3]
        occluded = blocked_by_box(camera_ego, targets, sample.box)
        valid &= ~occluded
        maps = [
            np.where(valid, c, -1).reshape(rows, cols).astype(np.float32) for c in uv
        ]
        warped = cv2.remap(
            image, *maps, cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT
        )
        # 边缘逐渐降权，同时优先使用更靠近该相机的地面图像。
        edge = np.clip(
            np.minimum.reduce([uv[0] / w, 1 - uv[0] / w, uv[1] / h, 1 - uv[1] / h]) * 6,
            0,
            1,
        )
        distance2 = np.sum((world[:2] - T[:2, 3:4]) ** 2, axis=0)
        weight = (valid * edge**2 / np.maximum(distance2, 1.0)).reshape(rows, cols)
        mask = valid.reshape(rows, cols)
        if nearest:
            # 作为对照，重叠区域仅选水平距离最近的一路。
            score = (valid / np.maximum(distance2, 1.0)).reshape(rows, cols)
            take = score > total
            numerator[take] = warped[take] * score[take, None]
            total[take] = score[take]
            weight = score
        else:
            numerator += warped * weight[:, :, None]
            total += weight
        weights.append(weight)
        images.append(warped)
        masks.append(mask)
        previews[f"{name}_bev"] = warped
        previews[f"{name}_valid"] = mask.astype(np.uint8) * 255
        previews[f"{name}_weight"] = np.rint(
            weight / max(weight.max(), 1e-12) * 255
        ).astype(np.uint8)
        expected = np.array(ego) @ np.array(camera.calibration.mount_to_actor)
        error = float(np.linalg.norm(expected[:3, 3] - T[:3, 3]))
        checks.append(
            error < 0.001 and np.max(np.abs(expected[:3, :3] - T[:3, :3])) < 1e-4
        )
        details[name] = {
            "frame": camera.frame,
            "valid_fraction": float(mask.mean()),
            "mount_position_error_m": error if sim else None,
            "self_occlusion_count": int(occluded.sum()),
        }
    fused = (
        np.rint(numerator / np.maximum(total[:, :, None], 1e-12))
        .clip(0, 255)
        .astype(np.uint8)
    )
    covered = total > 1e-10
    fused[~covered] = 0
    count = np.sum(masks, axis=0)
    previews["overlap_count"] = np.minimum(count * 60, 255).astype(np.uint8)
    owner = np.argmax(weights, axis=0)
    ownership = np.zeros_like(fused)
    for i in range(len(images)):
        color = (
            COLORS[i]
            if i < len(COLORS)
            else tuple(
                int(x)
                for x in cv2.cvtColor(
                    np.uint8([[[(i * 37) % 180, 220, 255]]]), cv2.COLOR_HSV2BGR
                )[0, 0]
            )
        )
        ownership[(owner == i) & covered] = color
    previews["dominant_camera"] = ownership
    grid = fused.copy()
    # 偏置网格也按车体坐标的整数米绘制刻度。
    for m in range(int(np.floor(yy.min())), int(np.ceil(yy.max())) + 1):
        u = int(spec.pixels([0, m])[0])
        if 0 <= u < cols:
            cv2.line(grid, (u, 0), (u, rows - 1), (90, 100, 90), 1)
    for m in range(int(np.floor(xx.min())), int(np.ceil(xx.max())) + 1):
        v = int(spec.pixels([m, 0])[1])
        if 0 <= v < rows:
            cv2.line(grid, (0, v), (cols - 1, v), (90, 100, 90), 1)
    box = sample.box
    center = np.array(box["matrix"])[:2, 3]
    ex, ey = box["extent"][:2]
    corners = np.array(
        [
            [center[0] + a * ex, center[1] + b * ey]
            for a, b in [(1, 1), (1, -1), (-1, -1), (-1, 1)]
        ]
    )
    pixels = spec.pixels(corners)
    cv2.polylines(grid, [pixels], True, (255, 255, 255), 2)
    cv2.arrowedLine(
        grid, tuple(spec.pixels([0, 0])), tuple(spec.pixels([1.4, 0])), (0, 0, 255), 2
    )
    cv2.putText(
        grid,
        "1m grid; forward up; right right",
        (8, 20),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.45,
        (255, 255, 255),
        1,
    )
    previews["fused_grid"] = grid
    # 车身区域从覆盖率分母中单独排除；黑色仍可能是外部未覆盖区域。
    body = (np.abs(xx - center[0]) <= ex) & (np.abs(yy - center[1]) <= ey)
    if body.all():
        raise ValueError("网格未覆盖车外区域")
    overlap = {}
    for i in range(len(images)):
        for j in range(i + 1, len(images)):
            both = masks[i] & masks[j]
            if both.any():
                delta = np.abs(images[i].astype(float) - images[j].astype(float)).mean(
                    axis=2
                )
                overlap[f"{list(sample.cameras)[i]}_{list(sample.cameras)[j]}"] = {
                    "pixels": int(both.sum()),
                    "median_BGR_difference": float(np.median(delta[both])),
                }
    report = {
        "all_frames_match": all(
            c.frame == sample.frame for c in sample.cameras.values()
        ),
        "all_mounts_match": bool(all(checks)) if sim else None,
        "cameras": details,
        "resolution_m": resolution,
        "extent_m": [rows * resolution, cols * resolution],
        "size": [rows, cols],
        "coverage_outside_body": float(covered[~body].mean()),
        "overlap_fraction_outside_body": float((count[~body] >= 2).mean()),
        "overlap_photometric_comparison": overlap,
        "limitations": [
            "single ground plane only",
            "Actor origin, not rear axle",
            "no external obstacle occlusion mask",
            "RGB fusion not occupancy",
            "box self-mask is conservative; not a mesh visibility test",
        ],
    }

    if not report["all_frames_match"] or report["all_mounts_match"] is False:
        raise RuntimeError("帧或安装位姿检查失败")
    return BirdView(sample.frame, fused, covered, resolution, previews, report)
