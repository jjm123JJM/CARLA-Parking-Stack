# CARLA-Parking-Stack

**在 CARLA 里，从驾驶员选中一个车位，到车辆自己倒进去。** 本项目用传统视觉、概率栅格、运动学搜索和反馈控制实现局部自动泊车（APA）。车辆已经在停车通道内。系统判断哪些车位可用，决定如何前进调整、换挡和倒车，遇到行人时停车，确认净空后重新规划。

[安装与排错](docs/quickstart.md) · [演示与图解](docs/showcase.md) · [技术文档](docs/README.md) · [八场景结果](docs/v1-summary.md) · [English](docs/english.md)

![C01 行人横穿时停车，等待后重新规划并倒入 P06](docs/assets/parking_demo.gif)

**看右侧路径如何变化。** C01 中车辆前进时遇到行人，停稳后从当前位置重新算路，最终车角距参考框最近 **10.33 cm**。左侧是仿真俯视录像，中间保留搜位结束时的环视图，右侧在重规划时更新地图。俯视录像和真值轨迹只供回看。[逐帧说明](docs/showcase.md#行人横穿与恢复)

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

## V1.0 验证范围

在 Town05_Opt 平坦通道，用 Model 3 进行垂直倒车入位。**八个场景各运行一次，六次泊入、一次拒绝占用位、一次停稳后交权，均符合预期，零碰撞。** 左右按驾驶员朝向区分，两处目标在同一排。每项只有一次记录，无法估计统计成功率。8 cm 余量按仿真标注和检测框核算，不能推断实车安全性。

本项目只交付 Windows V1.0。范围不含跨停车场自主找位、平行或斜列泊车和实车部署。当前源码包版本为 `1.0.1`，历史验收使用冻结候选，详见[版本说明](CHANGELOG.md)。项目未授予开源许可，仿真器和地图需另行获取。[第三方材料](docs/sources.md)
