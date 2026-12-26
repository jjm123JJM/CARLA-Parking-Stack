import carla


def environment_manifest(world):
    """地图车辆可能由多个网格组件组成，组件数量不能当作车辆数量。"""
    return sorted(
        [
            {
                "id": o.id,
                "name": o.name,
                "xyz": [
                    o.transform.location.x,
                    o.transform.location.y,
                    o.transform.location.z,
                ],
            }
            for o in world.get_environment_objects(carla.CityObjectLabel.Car)
        ],
        key=lambda o: o["id"],
    )
