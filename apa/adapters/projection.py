"""从当前地图采样地理坐标基。"""
import numpy as np
from apa.scenarios.catalog import affine


def projection(world_map, spawn):
    import carla

    def point(dx, dy):
        g = world_map.transform_to_geolocation(
            carla.Location(spawn["x"] + dx, spawn["y"] + dy, spawn["z"])
        )
        return np.array([g.longitude, g.latitude])

    return affine(
        point(0, 0), point(1, 0), point(0, 1), np.array([spawn["x"], spawn["y"]])
    )
