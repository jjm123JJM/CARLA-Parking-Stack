# CARLA-Parking-Stack

[V1.0 主线传感器与消息时序](docs/sensors.md) · 默认使用前向主雷达与 12 颗超声波。[局部多传感器融合与风险规划](docs/fusion.md)已通过 Town05 三个泊入与两个拒绝用例。下方演示沿用原全向雷达。

[静止启动与可选近场补盲](docs/nearfield.md)


[驾驶员停车后选位、地图观测覆盖和可行域实验](docs/activation.md)


[English](docs/english.md) · [系统调用链](docs/runtime.md) · [实验结果](docs/results.md) · [专项诊断](docs/diagnostics.md) · [开发规范](CONTRIBUTING.md)

一套用于研究自动泊车感知、规划与控制的闭环仿真系统。车辆沿通道寻找空位，验证倒车路径，并在行人横穿时制动。通道恢复净空后，系统从停车位置重新规划。

![Town05 横穿场景，左侧为仿真录像，右侧为状态与规划地图](docs/assets/parking_demo.gif)

上图来自 Town05_Opt 的一次独立横穿实验，约 4 倍速。左侧俯视相机只负责录像。右侧显示搜位和跟踪状态。完整日志及原始视频留在本地。

## 系统如何工作

![在线任务与重规划回路](docs/assets/architecture.svg)

| 环节 | 当前实现 | 代码 |
| --- | --- | --- |
| 搜位 | 四路针孔相机 IPM 环视、标线提取、跨帧跟踪、激光占用判断 | [感知装配](apa/runtime/observations.py) |
| 定位与建图 | GNSS、IMU 航向与局部激光栅格，保留近期障碍 | [定位](apa/localization.py) · [地图](apa/mapping/live.py) |
| 选位与规划 | 边界风险缓冲、Hybrid A*、Reeds–Shepp、路径平滑和扫掠复核 | [规划器](apa/planning/online.py) |
| 跟踪与重规划 | 分挡速度曲线、Pure Pursuit 反馈、受阻制动与等待 | [跟踪](apa/runtime/tracking.py) |
| 评价 | 独立参考车位、目标偏差、碰撞、响应时间和任务终态 | [评分](apa/evaluation/benchmark.py) |

[传感器安装图](docs/assets/sensor_layout.svg) · [模块边界与替换方法](docs/architecture.md) · [完整任务调度](apa/runtime/mission.py)

## 当前主线与历史实验

production / robust 在 Town05 复核静止启动、偏航、8 m 历史、已占用位和白色车辆遮挡。每种条件一次的结果和复现方法见[融合实验](docs/fusion.md)。这些样例只验证指定条件。

### 历史全向雷达开发集（roof）

Town05_Opt 同一通道，8 种条件、2 种算法、各重复 3 次。持续阻挡要求停车保持，单独计分。

| 方案 | 泊入通过 | 持续阻挡通过 | 发生碰撞的运行 |
| --- | --- | --- | --- |
| baseline | 9/21 | 0/3 | 0/24 |
| robust（默认） | 12/21 | 3/3 | 0/24 |

历史 robust 原生套件 12/12，偏移套件 3/12。初始航向偏离 ±3° 时两组均未通过。样本集中于同一停车通道，不能据此推断可靠性。详见[逐场景指标与成本](docs/results.md)。

## 快速开始

推荐 Windows x64、Python 3.10，在仓库根目录运行。可用现有环境，或在新 PowerShell 窗口创建独立环境。

```powershell
py -3.10 -m venv .venv
.\.venv\Scripts\Activate.ps1
python -m pip install -c requirements/constraints-py310.txt -e .
python -m pip check
python -m unittest discover -s tests -v
python -m apa.apps.benchmark --suite native --list
```

离线测试无需仿真器。没有本地成对记录时回放测试会跳过。普通兼容性安装也可用 `python -m pip install -e .`。配置和场景按工作目录读取，请保留完整检出目录。

### 在线运行

准备独占、空闲、异步的 CARLA 0.9.16 服务端，监听本机 2000 端口。下面的安装命令包含 Python 客户端，服务端需单独准备。

```powershell
python -m pip install -c requirements/constraints-py310.txt -e ".[simulation]"
python -m apa.apps.online
```

默认运行 native / crossing / robust，历史演示使用 --rig roof。可选 `--case overcast` 或 `--variant baseline`。按需切换 Town05_Opt，结束时保留地图并恢复天气和时钟。查看 `results/online/score.json` 和 `online.mp4`。非 PASS 返回非零状态。异常后核对运行记录，避免误读上次结果。

### 批量复现

```powershell
python -m apa.apps.benchmark --suite native --variant baseline --repeat 3 --collect --rig roof
python -m apa.apps.benchmark --suite native --variant robust --repeat 3 --collect --rig roof
python -m apa.apps.compare_benchmarks --suite native --rig roof
```

前两条运行 CARLA，第三条离线生成 `results/benchmarks/native-comparison/report.html`。已有固定采集基准时，在线重跑写入 results/trials，第三条应追加 --trials 对比本次结果，原始数据及索引保持不变。完整四批与离线重建见下方开发集说明。查看逐项失败和错误，命令结束不保证所有场景通过。[套件、重复运行与重新评分](docs/benchmark.md) · [按需核查历史记录](CONTRIBUTING.md)

[多场景开发集、传感器与定位压力测试](docs/field.md) · [起点偏移套件](scenarios/suites/offsets.json)

## 工程边界与路线

- `apa/` 放正式实现，`config/` 放车辆和算法参数，`scenarios/` 放任务与独立标注，`tests/` 放回归，`docs/` 放技术说明。
- 当前只验证了平坦直行通道的垂直泊入，采用理想化定位和同步仿真。重规划锁定已选车位，持续更新激光地图。[受限通道实验](docs/aisle.md)已观察到一次和五次换向。未验证实车安全和实时性能。
- 后续先扩大重复实验与场景覆盖，再评估更真实的定位误差、持续感知与复杂泊车规划。RoadRunner 已验证 API 和项目读取，尚未导入完整自建地图。

## 项目状态

私有闭源，尚未授予开源许可。[版本记录](CHANGELOG.md) · [第三方组件与材料来源](docs/sources.md)
