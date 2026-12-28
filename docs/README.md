# CARLA-Parking-Stack 技术文档

[项目首页](../README.md) · [English](english.md) · Windows V1.0

**第一次运行**请从[安装与排错](quickstart.md)开始。暂时没有 CARLA 时，可以先看[两段演示与五张实测图](showcase.md)，再用离线自检核对环境。

## 跟着一次泊车读源码

从 [CLI](../apa/apps/cli.py) 进入 [在线入口](../apa/apps/online.py)，由 [runner](../apa/runtime/runner.py) 创建会话，[Mission](../apa/runtime/mission.py) 推进仿真。先看[架构和数据约定](architecture.md)，再沿[单帧调用顺序](runtime.md)追踪数据。下表按实际问题查阅。

| 问题 | 技术说明 | 适合先看的实现 |
|---|---|---|
| 各路传感器装在哪里，观测何时到达？ | [安装与消息时序](sensors.md) | [观测管理](../apa/runtime/observations.py) |
| 如何把不同时间的观测放到同一坐标系？ | [定位与 GNSS 退化](localization.md) | [任务更新](../apa/runtime/mission.py) |
| 一帧图像如何产生稳定的车位候选？ | [环视与检测](perception.md) | [标线和关联](../apa/perception/slots.py) |
| 车辆没走过的区域能否通行？ | [静止启动](nearfield.md) · [覆盖与效率](activation.md) · [融合与风险](fusion.md) | [局部地图](../apa/mapping/live.py) |
| 哪些车位允许驾驶员确认？ | [交互和控制权](driver.md) | [候选选择](../apa/runtime/selection.py) |
| 前进几次、何时倒车由谁决定？ | [通道与车身约束](aisle.md) | [在线规划](../apa/planning/online.py) |
| 如何停车、等待及重新起步？ | [风险、跟踪与停车](tracking.md) | [跟踪执行](../apa/runtime/tracking.py) |

## 复现与判断结果

1. [验收总结](v1-summary.md)列出冻结版本的八次实测值。[判定规则](acceptance.md)解释为什么拒绝启动或交出控制权也可以合格。
2. [独立复现](quickstart.md#复现八个代表场景)在本机生成新报告。实验条件相同也可能出现不同的仿真帧号、路径和误差。
3. [场景库](benchmark.md)说明普通单例和研究批次。[专项诊断](diagnostics.md)用于隔离模块问题，部分步骤需要自行采集输入。

## 资料边界

- [首轮问题](field.md)与[早期开发实验](results.md)保留设计依据。旧传感器、离线回放和开发集数字不能与八项验收合并统计。
- [版本与交付内容](../CHANGELOG.md) · [工程验证规范](../CONTRIBUTING.md) · [第三方依赖与展示材料](sources.md)。文中 `results/` 路径指运行者本地输出，源码不附历史会话。
