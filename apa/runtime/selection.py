"""规划参数装配、候选试算与终端选择。"""


def options(p, risk):
    parking = dict(p["parking"], risk_weight=p.get("robust", {}).get("risk_weight", 0))
    if p.get("nearfield", {}).get("enabled"):
        parking.update(map_risk=risk, map_weight=p["nearfield"]["risk_weight_m"])
    if "fusion" in p:
        cfg = p["fusion"]
        parking.update(
            map_risk=risk,
            map_weight=cfg["risk_weight_m"],
            risk_margin_m=cfg["risk_margin_m"],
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
        print(
            key,
            candidate["center_m"],
            candidate["occupancy"],
            state,
            flush=True,
        )
    m.record.save("preview", preview)
    value = (
        input("选择标记为 ok 的感知车位编号，直接回车取消泊车 ").strip() if "ok" in preview.values() else ""
    )
    return dict(
        mode="track",
        track=int(value) if value.isdecimal() and preview.get(value) == "ok" else None,
    )
