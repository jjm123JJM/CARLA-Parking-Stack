# CARLA-Parking-Stack

CARLA-Parking-Stack 是基于 CARLA 0.9.16 的自动泊车仿真系统。车辆从停车通道内起步，利用四路环视相机、前向激光雷达和模拟超声波探头识别车位与障碍物。驾驶员确认目标后，系统规划前进、换挡和倒车轨迹。遇到行人横穿时，车辆制动停车，待通道恢复净空后重新规划并继续泊入。

[安装与排错](docs/quickstart.md) · [演示与图解](docs/showcase.md) · [技术文档](docs/README.md) · [八场景结果](docs/v1-summary.md) · [English](docs/english.md)

![C01 行人横穿时停车，等待后重新规划并倒入 P06](docs/assets/parking_demo.gif)

**行人横穿场景（C01）** · 车辆停稳后从当前位置重新规划，最终车角到参考车位边界的最小距离为 10.33 cm。左侧是仿真俯视录像，中间保留搜位结束时的环视图，右侧在重规划时更新地图。俯视录像和真值轨迹只供回看。[逐帧说明](docs/showcase.md#行人横穿与恢复)

## 快速开始

使用 Windows x64、Python 3.10 和 [CARLA 0.9.16 服务端](https://github.com/carla-simulator/carla/releases/tag/0.9.16)。请分别解压项目与仿真器。打开包含 `pyproject.toml`、`apa` 和 `requirements` 的项目目录，在 Anaconda PowerShell Prompt 中运行以下命令。无需训练模型、ROS 2 或历史实验数据。

```powershell
conda create -n carla-parking python=3.10 -y
conda activate carla-parking
python -m pip install -c requirements/constraints-py310.txt -e ".[simulation]"
python -m pip check
carla-parking check --offline
```

单独启动 `CarlaUE4.exe`，等待地图加载。请使用空闲的本机实例，关闭其他仿真客户端。在线任务会切换到 Town05_Opt 并控制仿真时钟。回到刚才的终端运行自检，通过后运行第一例。

```powershell
carla-parking check
carla-parking demo
```

第一例从静止开始，自动倒入右侧车位。终端正常结束后，打开 `results/online/score.json`，预期 `status` 为 `PASS`，`outcome` 为 `PARKED`。输出相对于执行命令时的目录。若命令找不到，可把 `carla-parking` 换成 `python -m apa`。[下载、无 Conda 安装和常见问题](docs/quickstart.md)

## 选择体验方式

一次只运行一个任务。普通单例共用同一输出目录，下一次成功运行会更新记录。

| 想看什么 | 命令 | 关注点 |
|---|---|---|
| 重现首页的行人横穿 | `carla-parking run --suite obstruction --case crossing` | 刹停、等待、重新规划 |
| 亲自选择车位 | `carla-parking interactive` | 点击绿色候选，再确认。空格暂停或恢复，Esc 请求停车 |
| 查看可用场景 | `carla-parking scenarios` | 用套件名和场景名指定单例 |
| 独立复现八项 | `carla-parking evaluate` | 打开 `results/reproduction/representative/report/index.html` |

![驾驶员选择车位、确认、暂停和恢复](docs/assets/driver_hmi.gif)

上图来自独立的脚本点击实验，按界面绘制记录重现。手动入口提供多个候选，布局与图中单目标场景不同。[按键与接管规则](docs/driver.md)

## 从传感器到控制

![系统架构与独立评分链路](docs/assets/architecture.svg)

| 阅读顺序 | 核心问题 | 实测图解 |
|---|---|---|
| [传感器与时序](docs/sensors.md) | 四路相机、前向激光雷达、12 个模拟超声探头怎样配合定位？ | [安装布局](docs/assets/sensor_layout.svg) |
| [环视与车位识别](docs/perception.md) | 地面标线怎样变成稳定的车位编号？ | [环视投影](docs/assets/surround_bev.png) · [候选判定](docs/assets/parking_detection.png) |
| [融合建图](docs/fusion.md) | 如何区分空闲、占用和未知？ | [占用与风险](docs/assets/occupancy_grid.png) |
| [受限通道规划](docs/aisle.md) | 如何让整个车身通过，并选择换挡位置？ | [两次规划](docs/assets/path_planning.png) |
| [跟踪控制](docs/tracking.md) | 路径跟得准，为什么仍可能停偏？ | [速度与偏差](docs/assets/control_tracking.png) |

## 仿真结果

测试车辆为 Tesla Model 3，场景位于 Town05_Opt 停车场的平坦通道。测试覆盖垂直倒车入位，左右车位按车辆行驶方向区分，两个目标位于同一排。

| 场景 | 观测结果 |
|---|---|
| 右侧泊入、左侧泊入、起点横向偏移 20 cm | 3 次均完成泊入 |
| 行人横穿、驾驶员暂停与恢复、GNSS 短时失锁 | 3 次均在恢复后完成泊入 |
| 目标车位已占用 | 车辆保持静止，拒绝泊入 |
| 驾驶员接管 | 车辆停稳后移交控制权 |

8 个场景各运行 1 次，均未发生碰撞。6 次泊入中，车身四角到参考车位边界的最小距离为 **10.33–11.71 cm**。评分要求车角到参考框和检测框边界的距离均不低于 8 cm。

这些数据仅描述本次仿真，无法估计统计成功率或实车安全余量。测试未覆盖跨停车场自主找位、平行泊车和斜列泊车。

[逐场景数据](docs/v1-summary.md) · [评价指标](docs/acceptance.md) · [版本记录](CHANGELOG.md) · [依赖与素材来源](docs/sources.md)

## 许可

本项目的原创代码与配套文档采用 [MIT 许可证](LICENSE)。CARLA、第三方依赖及演示画面中的第三方素材适用各自的许可条款，详见[材料来源](docs/sources.md)。
