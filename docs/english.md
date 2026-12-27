# CARLA-Parking-Stack

[中文首页](../README.md) · [Results](results.md) · [Runtime](runtime.md) · [Development](../CONTRIBUTING.md)

Private research software for closed-loop reverse parking in CARLA 0.9.16. No open-source license has been granted.

![A pedestrian crosses the planned path in Town05](assets/parking_demo.gif)

The vehicle searches a straight aisle using four rigid RGB cameras, a 64-channel LiDAR, GNSS and an IMU. It detects markings in a bird’s-eye view, checks ground coverage and selects a feasible slot. Hybrid A* with Reeds–Shepp connections produces a path. The controller follows the smoothed path using curvature feedforward and Pure Pursuit feedback. After a blockage clears, planning restarts from the current rear axle pose using the updated map and the locked target.

## Run locally

Use Windows x64 and Python 3.10. Run from the checkout root in an activated virtual environment. The distribution is called CARLA-Parking-Stack and the Python import remains `apa`.

```powershell
python -m pip install -c requirements/constraints-py310.txt -e .
python -m pip check
python -m unittest discover -s tests -v
python -m apa.apps.benchmark --suite native --list
```

Offline tests skip the paired replay when local recordings are absent. For a live run, start an idle, exclusive, asynchronous CARLA 0.9.16 server on localhost port 2000. The job can change the map to Town05_Opt and leaves it loaded.

```powershell
python -m pip install -c requirements/constraints-py310.txt -e ".[simulation]"
python -m apa.apps.online
```

Inspect `results/online/score.json` and `results/online/online.mp4`. Runs replace the last result for the same condition.

## Scope

The default production rig uses four cameras, one forward LiDAR and twelve ultrasonic probes. See [fusion experiments](fusion.md). The following results use the historical roof rig. Across 48 runs in one Town05 aisle, robust passed 12 of 21 parking tasks and all three sustained stops. Baseline passed 9 of 21 parking tasks and ended before the intervention in all three sustained-stop scenarios. Neither method passed the ±3° initial heading cases. No collisions were recorded. The demo is separate. The [development dataset](field.md) shares physical spaces across all runs. Sensor perturbations were evaluated offline. Flat ground, idealized localization, synchronous simulation and a single direction change in that benchmark limit generalization. Real-time performance and physical vehicle operation are unverified. The [motion trials](aisle.md) include a five-direction-change maneuver. Custom RoadRunner maps are outside the V1.0 scope.
