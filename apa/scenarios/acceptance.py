"""验收矩阵只定义输入条件，复用现有场景和交互脚本。"""
from dataclasses import dataclass
from random import Random


@dataclass(frozen=True)
class Condition:
    suite: str
    case: str
    driver: str = ""
    injection: str = ""
    localization: str = "nominal"


# V1.0 八项按固定顺序各执行一次，完整研究矩阵仍由 CASES 定义。
REPRESENTATIVE = ("A01", "A05", "A06", "B01", "C01", "D04", "D10", "E05")

DRIVER = (
    "choice",
    "unavailable",
    "cancel",
    "pause",
    "reverse_pause",
    "panel",
    "blocked_resume",
    "repeat",
    "early_pause",
    "takeover",
    "reverse_takeover",
    "shift_takeover",
    "stop",
    "fault",
    "nav_loss",
)
CASES = {
    "A01": Condition("nearfield", "stationary"),
    "A02": Condition("nearfield", "tilted"),
    "A03": Condition("coverage", "partial"),
    "A04": Condition("motion", "adjust"),
    "A05": Condition("geometry", "left"),
    "A06": Condition("geometry", "offset"),
    "B01": Condition("nearfield", "occupied"),
    "B02": Condition("visibility", "white_occupied"),
    "C01": Condition("obstruction", "crossing"),
    "C02": Condition("obstruction", "persistent"),
    "C03": Condition("obstruction", "close"),
    **{
        f"D{i:02d}": Condition("driver", name, driver=name)
        for i, name in enumerate(DRIVER, 1)
    },
    "E01": Condition("nearfield", "stationary", injection="lidar"),
    "E02": Condition("nearfield", "stationary", injection="camera"),
    "E03": Condition("nearfield", "stationary", injection="r3"),
    "E04": Condition("obstruction", "crossing", injection="sector"),
    "E05": Condition("nearfield", "stationary", localization="outage"),
}


def schedule(ids, rounds):
    if (
        not ids
        or len(ids) != len(set(ids))
        or set(ids) - CASES.keys()
        or rounds not in (1, 2, 3)
    ):
        raise ValueError("无效条件或轮次")
    order = list(ids)
    shuffled = order.copy()
    Random(73).shuffle(shuffled)
    return [
        f"{key}_{i:02d}"
        for i, group in enumerate([order, order[::-1], shuffled][:rounds], 1)
        for key in group
    ]
