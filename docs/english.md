# CARLA-Parking-Stack

[中文首页](../README.md) · [Results](v1-summary.md) · [Runtime](runtime.md) · [Documentation](README.md)

Closed-loop reverse parking in CARLA 0.9.16. The original code and accompanying documentation are available under the [MIT License](../LICENSE). [Third-party software and assets](sources.md) retain their respective terms.

![A pedestrian crosses the planned path in Town05](assets/parking_demo.gif)

V1.0 acceptance run C01 at 2× speed. The center view holds the last pre-planning BEV. The right panel shows the planning snapshots, the vehicle estimate and the recorded rear-axle track. [Driver HMI](assets/driver_hmi.gif) · [Illustrated walkthrough](showcase.md)

The vehicle searches a straight aisle using four rigid RGB cameras, a 128-channel forward LiDAR, twelve simulated ultrasonic probes, GNSS and an IMU. It detects markings in a bird’s-eye view, checks ground coverage and selects a feasible slot. Hybrid A* with Reeds–Shepp connections produces a path. The controller follows the smoothed path using curvature feedforward and Pure Pursuit feedback. After a blockage clears, planning restarts from the current rear axle pose using the updated map and the locked target.

## Run locally

Use Windows x64 and Python 3.10. Extract the [CARLA 0.9.16 Windows server](https://github.com/carla-simulator/carla/releases/tag/0.9.16) separately. Choose the source tree containing `apa/apps/cli.py`. Run from the checkout root in Anaconda PowerShell Prompt. The distribution is called CARLA-Parking-Stack and the Python import remains `apa`.

```powershell
conda create -n carla-parking python=3.10 -y
conda activate carla-parking
python -m pip install -c requirements/constraints-py310.txt -e ".[simulation]"
python -m pip check
carla-parking check --offline
```

For a live run, start `CarlaUE4.exe` with an idle, exclusive, asynchronous CARLA 0.9.16 server on localhost port 2000. The job can change the map to Town05_Opt and leaves it loaded.

```powershell
carla-parking check
carla-parking demo
```

Inspect `results/online/score.json` and `results/online/online.mp4`. Runs replace the last result for the same condition.

The demo starts at rest and parks on the right. Expect `PASS` and `PARKED`. Use `python -m apa` if the launcher is missing.

| Goal | Command |
|---|---|
| Run the pedestrian scenario above | `carla-parking run --suite obstruction --case crossing` |
| Pick a green slot and confirm in the Tk window | `carla-parking interactive` |
| Inspect the eight conditions offline | `carla-parking evaluate list` |
| Run all eight once with scripted driver input | `carla-parking evaluate` |

Space pauses or requests resumption. Esc requests a safe stop. The HMI clip reconstructs a separate scripted session with a different slot layout. For the batch, open `results/reproduction/representative/report/index.html`. Use `carla-parking evaluate --name trial2` for another run.

## Scope

The evaluation used a Tesla Model 3 in a flat parking aisle in Town05_Opt. The vehicle parked in six scenarios, declined an occupied bay in one and stopped before handing over control in another. No collisions occurred. The two target bays were in the same row, approached from opposite directions.

Each scenario ran once. These observations cannot establish a statistical success rate or real-world safety margins. The tests cover perpendicular reverse parking only. [Results by scenario](v1-summary.md) · [Version history](../CHANGELOG.md)
