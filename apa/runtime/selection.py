"""规划参数装配、候选试算与驾驶员选择。"""


def options(p, risk):
    parking = dict(p["parking"], risk_weight=p.get("robust", {}).get("risk_weight", 0))
    cfg = p["parking"]
    parking.update(
        map_risk=risk,
        map_weight=cfg["risk_weight_m"],
    )
    return parking


def request_target(m, parking, cells, start):
    p = m.params
    if m.request["mode"] != "user":
        return m.request
    # 仅对确认空闲的候选试算，展示可执行性，人工确认后按相同地图正式求解。
    preview = {}
    for candidate in m.slots:
        key = candidate["track_id"]
        state = candidate["occupancy"]
        if state == "free":
            _, why = m.planner(
                [candidate],
                cells,
                m.map.grid,
                m.vehicle,
                dict(parking, observed=m.slots, aisle=p["aisle"]),
                p["search"],
                p["tracking"],
                start,
            )
            state = why[key]
        preview[str(key)] = state
    m.record.save("preview", preview)
    if not m.driver:
        raise ValueError("手选模式需要驾驶员输入")
    return dict(mode="track", track=m.driver.choose(m, preview))
