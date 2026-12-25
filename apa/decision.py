"""静态快照决策。候选仅供分析，严格通过的路径才可作为规划目标。"""
import cv2
import numpy as np
from apa.planning.motion import goal, footprint, maneuver
from apa.planning.collision import sweep


def assess(slot, cells, grid, vehicle, p):
    out = dict(track_id=slot["track_id"], status=slot["occupancy"])
    if slot["occupancy"] != "free":
        return out
    target = goal(slot, vehicle)
    out.update(goal_rear_m_rad=target.tolist(), status="too_small")
    poly = np.asarray(slot["corners_m"], np.float32)
    if any(
        cv2.pointPolygonTest(poly, tuple(pt), False) < 0
        for pt in footprint(target, vehicle, p["margin_m"])
    ):
        return out
    options = []
    rejected = dict(outside=0, collision=0, geometry=0)
    for r in p["radii_m"]:
        result = maneuver(target, r, vehicle, p["sample_m"])
        if result is None:
            rejected["geometry"] += 1
            continue
        path, segments = result
        mask = sweep(path, grid, vehicle, p, r)
        if mask is None:
            rejected["outside"] += 1
            continue
        if (cells[mask] == 2).any():
            rejected["collision"] += 1
            continue
        unknown = int(np.sum(cells[mask] == 0))
        fraction = unknown / int(mask.sum())
        length = sum(abs(s["signed_m"]) for s in segments)
        options.append(
            dict(
                status="unverified" if unknown else "verified",
                radius_m=r,
                segments=segments,
                length_m=length,
                unknown_cells=unknown,
                unknown_fraction=fraction,
                cost=length + p["unknown_weight"] * fraction,
            )
        )
    out.update(rejected=rejected, status="no_path")
    if options:
        out.update(min(options, key=lambda a: (a["unknown_cells"] > 0, a["cost"])))
    return out


def decide(slots, cells, grid, vehicle, p):
    if cells.shape != (grid.height, grid.width) or not np.isin(cells, [0, 1, 2]).all():
        raise ValueError("地图尺寸或类别无效")
    if (
        not p["radii_m"]
        or min(p["radii_m"]) <= 0
        or p["sample_m"] <= 0
        or p["margin_m"] < 0
    ):
        raise ValueError("几何参数无效")
    checks = [assess(s, cells, grid, vehicle, p) for s in slots]
    viable = [s for s in checks if "cost" in s]
    best = min(
        viable,
        key=lambda a: (a["unknown_cells"] > 0, a["cost"], a["track_id"]),
        default=None,
    )
    return dict(
        target_id=best["track_id"] if best and best["status"] == "verified" else None,
        candidate_id=best["track_id"] if best else None,
        checks=checks,
    )
