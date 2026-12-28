# Town05 受限通道泊车

[文档中心](README.md) · [规划实现](../apa/planning/online.py) · [跟踪控制](tracking.md)

![C01 首次规划与停车后重规划](assets/path_planning.png)

左右两图属于同一任务。行人离开后目标保持锁定，新的起点取自停稳时的估计位姿。下文另列早期实验。

[当前传感器和时序](sensors.md)已切换为 production。

## 复现

从仓库根目录执行。先启动空闲异步 CARLA 0.9.16 服务。在线运行会切换至 Town05_Opt，清理本次创建的车辆、传感器，恢复时钟和天气。单次和批量使用同一套决策与评分。

```powershell
python -m apa.apps.benchmark --suite motion --list
carla-parking run --suite motion --case adjust
carla-parking run --suite motion --case only --select user
python -m apa.apps.benchmark --suite motion
```

下列命令仅重新评分或复核已有记录。开发时按研究问题选场景，首轮 48 次与早期六场试验仅保留为研究证据。

```powershell
python -m apa.apps.benchmark --suite motion --rescore
python -m apa.apps.diagnose aisle
```

## 从任务到动作

1. 场景给出车辆布置和选位意图。支持自动选位、局部点击和人工输入感知编号。指定点击必须唯一匹配。识别为占用或未知时不执行。重规划仍锁定同一目标。
2. [约束地图](../apa/planning/target.py)在直行通道上使用感知入口、5.45 m 通道宽度先验、对排入口和障碍回波，只允许在通道和目标车位的横向范围内运动。未知与障碍保持不可通行。限制依赖轴对齐和局部平地假设，目标纵深仍靠地图和终点余量检查，尚不支持任意多边形停车场。
3. [搜索](../apa/planning/hybrid.py)从受限目标向后轴起点扩展，用 Reeds–Shepp 尝试连接。执行时反转控制顺序、反转弧长符号、保留转角。同号段合并，异号处必须停车。单段短于 0.25 m 的初值被过滤。换向有代价，段数没有模板。
4. [优化](../apa/planning/aisle.py)每个车位最多尝试三个初值。每段调节长度及七个曲率节点，距离场提供靠近障碍的惩罚。优化保持该初值的挡序，不能自行增加一挡。最终用 5 cm 栅格复核全车身和 8 cm 余量，任何禁行格都拒绝。在有限初值内比较合格候选的风险、长度和换向代价后参与跨车位排序，不能保证换向最少或全局最优。
5. 速度规划在每次换向前降至零。跟踪期间新回波进入扫掠区域会触发停车，清空后从当前后轴位姿重新求解。评分分别检查停稳、终点、碰撞、整车侵入其他车位的面积以及与邻车轮廓的距离。

## 历史 Town05_Opt 定向试验（旧传感器）

本轮每场一次。四个泊入任务完成三个，另有一个占用拒绝任务。五次均无碰撞，三次入位均未侵入其他标注车位。邻车距离按仿真采样和轮廓量测，人工边界存在约 10 cm 标注容差。

| 场景 | 结果 | 换向 | 邻车最近距离 | 首次规划墙钟时间 |
|---|---|---:|---:|---:|
| adjust 对排前移 0.65 m | 泊入 P06 | 5 | 27.9 cm | 5.249 s |
| only 两侧有车 | 泊入 P06 | 1 | 24.9 cm | 0.312 s |
| unseen 出生点前移 0.38 m | 中断后重规划一次，仍泊入 P06 | 1 | 22.9 cm | 0.346 s |
| narrow 对排前移 1.20 m | 泊入失败，停在搜位终点 | 0 | — | 0.253 s |
| occupied 指定已占用 B08 | 核实占用并拒绝 | 0 | — | <0.001 s |

adjust 的执行计划按米依次为前 2.34、倒 2.16、前 1.87、倒 3.08、前 0.73、倒 4.83。搜索初值按最终标准复核有 11 个禁行格，优化后为零。only 和 unseen 的首条初值分别有 14 和 8 格，优化后均为零。初值只供优化，不能直接下发。同步仿真求解时世界暂停，5.249 s 是后续性能瓶颈。

五场首轮决策、拒绝原因和已有轨迹逐点复现。narrow 两端车身均通过检查，在当前搜索预算和过滤条件下没有可用初值，不能据此判定物理上无法泊入。固定 only 的感知和目标，只将后轴起点向前平移 1.5 m，得到倒 0.29、前 1.61、倒 8.40 m。前移 4 m 可直接倒 9.44 m。这两次只验证规划，未重采传感器或执行闭环。历史六场与首轮采集不参与本轮统计。

## RoadRunner 可行性

实测 MATLAB R2023b 与 Automated Driving Toolbox 23.2 使用内置 roadrunner 接口连接 RoadRunner R2024a，无界面读取空项目、场景及世界范围后关闭。未生成或导出地图。后续可先用 [OpenDRIVE 联调](https://www.mathworks.com/help/roadrunner-scenario/ug/export-scenes-visualizations-to-carla.html)验证路网，标线、材质与碰撞仍需完整三维地图。Windows 发行版不直接运行 [CARLA 0.9.16 的 Linux Docker 导入流程](https://carla.readthedocs.io/en/0.9.16/tuto_M_add_map_package/)。另一路径是准备兼容的源码、UE4 工程及插件，先验证最小地图和目标平台打包。
