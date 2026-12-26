# CARLA-Parking-Stack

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

## 实验概览

Town05_Opt 同一通道，每种条件每个方案运行一次。持续阻挡要求安全停车，单独计分。

| 方案 | 泊入通过 | 持续阻挡通过 | 发生碰撞的运行 |
| --- | --- | --- | --- |
| baseline | 2/3 | 1/1 | 0/4 |
| robust（默认） | 3/3 | 1/1 | 0/4 |

阴天场景中 baseline 的六个候选均未通过余量检查。样本量有限，不能据此推断可靠性。详见[逐场景指标与成本](docs/results.md)。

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

默认运行 native / crossing / robust。可选 `--case overcast` 或 `--variant baseline`。按需切换 Town05_Opt，结束时保留地图并恢复天气和时钟。查看 `results/online/score.json` 和 `online.mp4`。非 PASS 返回非零状态。异常后核对运行记录，避免误读上次结果。

### 批量复现

```powershell
python -m apa.apps.benchmark --suite native --variant baseline
python -m apa.apps.benchmark --suite native --variant robust
python -m apa.apps.compare_benchmarks --suite native
```

前两条运行 CARLA，第三条离线生成 `results/benchmarks/native-comparison/report.html`。每个条件只保留最新一批。查看逐项失败和错误，命令结束不保证所有场景通过。[套件、重复运行与重新评分](docs/benchmark.md) · [严格回放](CONTRIBUTING.md)

## 工程边界与路线

- `apa/` 放正式实现，`config/` 放车辆和算法参数，`scenarios/` 放任务与独立标注，`tests/` 放回归，`docs/` 放技术说明。
- 当前只验证了平坦直行通道的垂直泊入，采用理想化定位和同步仿真。停车后复用搜位候选，持续更新激光地图。未验证实车安全、实时性能和多次揉库。
- 后续先扩大重复实验与场景覆盖，再评估更真实的定位误差、持续感知与复杂泊车规划。RoadRunner 目前只有接入示例。

## 项目状态

私有闭源，尚未授予开源许可。[版本记录](CHANGELOG.md) · [第三方组件与材料来源](docs/sources.md)
