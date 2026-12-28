"""Town05 实验布景与任务意图。人工验收编号不进入感知或规划。"""
from apa.scenarios.catalog import exact


def configure(case, layout):
    exact(layout, "traffic target")
    traffic, target = layout["traffic"], layout["target"]
    if (
        case["scene"]["map"] != "Town05_Opt"
        or traffic
        not in (
            "adjacent",
            "full",
            "narrow",
            "adjust",
            "white",
            "choice",
            "unavailable",
        )
        or target not in ("B03", "P05", "P06", "auto", "B08", "A10")
    ):
        raise ValueError("不支持的通道实验")
    parked = {"P05": [-6.85, -29.96, 0]}
    if traffic != "adjacent":
        parked["B04"] = [-6.85, -35.53, 0]
        for key, y in {
            "P01": -35.53,
            "P02": -32.71,
            "A06": -29.96,
            "A07": -27.19,
            "A09": -21.6,
        }.items():
            parked[key] = [
                3.68 - ({"narrow": 1.20, "adjust": 0.65}.get(traffic, 0.0)),
                y,
                180,
            ]
    if traffic == "choice":
        del parked["P05"], parked["A07"]
    if traffic == "unavailable":
        parked["B10"] = [-6.85, -18.8, 0]
    if traffic in ("white", "unavailable"):
        parked["P06"] = [-6.85, -27.19, 0]
        case["scene"]["parked_colors"] = {"P06": "255,255,255"}
    case["scene"]["parked"] = parked
    case["layout"] = layout
    case["reject_occupied"] = target in parked or target == "B08"
    if case["reject_occupied"] and case["expect"] != "park":
        raise ValueError("占用拒绝任务不应注入横穿")
    case["request"] = (
        dict(mode="auto")
        if target == "auto"
        else dict(
            mode="fixed",
            click_m=[-1.73, -5.35 if target == "B03" else -5.18]
            if target in ("B03", "A10")
            else [{"P06": -1.7, "P05": -4.5, "B08": 1.1}[target], 5.4],
            gate_m=1.0,
        )
    )
