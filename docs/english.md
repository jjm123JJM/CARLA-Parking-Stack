# CARLA-Parking-Stack

[中文首页](../README.md) · [Results](results.md) · [Runtime](runtime.md) · [Development](../CONTRIBUTING.md)

Private research software for closed-loop reverse parking in CARLA 0.9.16. No open-source license has been granted.

![A pedestrian crosses the planned path in Town05](assets/parking_demo.gif)

The vehicle searches a straight aisle using four rigid RGB cameras, a 64-channel LiDAR, GNSS and an IMU. It detects markings in a bird’s-eye view, checks ground coverage and selects a feasible slot. Hybrid A* with Reeds–Shepp connections produces a path. The controller follows the smoothed path using curvature feedforward and Pure Pursuit feedback. After a blockage clears, planning restarts from the current rear axle pose using the updated map and the original slot candidates.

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

In the recorded native suite, robust passed three parking tasks and one sustained-stop task. Baseline passed two parking tasks and the sustained stop. Each condition ran once. The demonstration above is a separate run. Flat ground, idealized localization, synchronous simulation and a single direction change limit generalization. Real-time performance and physical vehicle operation are unverified. RoadRunner support currently consists of a configuration example.
