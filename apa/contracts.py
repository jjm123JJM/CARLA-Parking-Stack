"""环视输入输出。OpenCV 内存通道顺序 BGR，米制车体网格前向上、右向右。"""
from dataclasses import dataclass, field
from typing import Protocol
import numpy as np

BODY_MARGIN_M = 0.03
VIEWS = ("front", "rear", "left", "right")


@dataclass(frozen=True)
class GridSpec:
    """车辆前向为 x，右向为 y。左上角外边界纳入，右下角外边界排除。"""

    width: int
    height: int
    resolution_m: float
    center_x_m: float = 0.0
    center_y_m: float = 0.0

    def __post_init__(self):
        if (
            any(type(v) is not int or v <= 0 for v in (self.width, self.height))
            or not np.isfinite(
                [self.resolution_m, self.center_x_m, self.center_y_m]
            ).all()
            or self.resolution_m <= 0
        ):
            raise ValueError("网格参数无效")

    def mesh(self):
        r = self.resolution_m
        return np.meshgrid(
            self.center_x_m + self.height * r / 2 - (np.arange(self.height) + 0.5) * r,
            self.center_y_m - self.width * r / 2 + (np.arange(self.width) + 0.5) * r,
            indexing="ij",
        )

    def pixels(self, xy):
        x, y = np.moveaxis(np.asarray(xy), -1, 0)
        return np.floor(
            np.stack(
                [
                    (y - self.center_y_m) / self.resolution_m + self.width / 2,
                    self.height / 2 - (x - self.center_x_m) / self.resolution_m,
                ],
                -1,
            )
        ).astype(np.int32)

    def metres(self, uv):
        u, v = np.moveaxis(np.asarray(uv), -1, 0)
        return np.stack(
            [
                self.center_x_m + (self.height / 2 - v - 0.5) * self.resolution_m,
                self.center_y_m + (u + 0.5 - self.width / 2) * self.resolution_m,
            ],
            -1,
        )

    def contains(self, uv):
        uv = np.asarray(uv)
        return np.all((uv >= 0) & (uv < [self.width, self.height]), axis=-1)

    def world_xy(self, points, reference):
        d = np.array(points)[:, :2] - [reference["x"], reference["y"]]
        a = np.deg2rad(reference["yaw_deg"])
        c, s = np.cos(a), np.sin(a)
        return d @ np.array([[c, -s], [s, c]])


@dataclass(frozen=True)
class Calibration:
    K: np.ndarray
    mount_to_actor: np.ndarray
    model: str = "pinhole"
    distortion: tuple = ()


@dataclass(frozen=True)
class Camera:
    bgr: np.ndarray
    frame: int
    time_s: float
    calibration: Calibration


@dataclass(frozen=True)
class GroundModel:
    source: str
    z: float
    plane: tuple[float, float, float] | None = None


@dataclass(frozen=True)
class SimulationGeometry:
    reference: dict
    ego_to_world: np.ndarray
    camera_poses: dict[str, np.ndarray]


@dataclass(frozen=True)
class Frame:
    frame: int
    cameras: dict[str, Camera]
    box: dict
    ground: GroundModel
    simulation: SimulationGeometry | None = None
    session: str = "default"
    snapshot_time_s: float | None = None
    required_views: tuple[str, ...] = ()

    def __post_init__(self):
        if not self.cameras:
            raise ValueError("缺少相机观测")
        if not self.required_views:
            object.__setattr__(self, "required_views", tuple(self.cameras))


@dataclass(frozen=True)
class BirdView:
    frame: int
    bgr: np.ndarray
    valid: np.ndarray
    resolution_m: float
    # 诊断信息可选，下游感知仅消费上面四项。
    previews: dict[str, np.ndarray] = field(default_factory=dict)
    metrics: dict = field(default_factory=dict)


class Fusion(Protocol):
    def __call__(self, sample: Frame, /) -> BirdView:
        ...
