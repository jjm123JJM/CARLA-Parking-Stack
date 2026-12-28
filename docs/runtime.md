# 从一条命令读懂在线自动泊车

[文档中心](README.md) · [架构与接口](architecture.md) · [运行指南](quickstart.md)

[统一命令行](../apa/apps/cli.py)选择任务，再交给[在线入口](../apa/apps/online.py)。下面以 `carla-parking run` 的默认 native/crossing 为主线。各入口共享闭环，差异在于起始观测和驾驶员指令。

| 入口 | 输入 | 如何读下文 |
|---|---|---|
| `demo` | nearfield/stationary | 静止采样，跳过通道行驶 |
| `interactive` | driver/choice，用户确认 | 选位时进入[驾驶员状态机](driver.md) |
| `run` | 默认 native/crossing | 阅读完整直行搜位过程 |
| `run --suite obstruction --case crossing` | 首页 C01 | 结合[实测图解](showcase.md)阅读等待与重规划 |

先打开 [Mission.run](../apa/runtime/mission.py)，再按章节进入各模块。每帧观测的采样时刻和到达时刻见[传感器时序](sensors.md)。

```mermaid
flowchart TD
  A[online.main 或 benchmark.main] --> B[runner.execute 创建会话]
  B --> C[Mission.search 直行搜位]
  C --> D[Mission.tick 下发指令并推进一帧]
  D --> E[轮速、转角、IMU 和 GNSS 更新位姿和速度]
  D --> F[同帧环视与点云]
  F --> G[BEV 标线检测 关联 占用判定]
  E --> H[带位姿的激光历史]
  D --> H
  G --> I[停车后 estimate 细化车位和风险]
  H --> J[freeze 固定原点 累积地图]
  I --> K[choose 候选评估]
  J --> K
  K -->|无初始解| N[NO_TARGET]
  K -->|轨迹及扫掠掩码| L[Tracker.execute 跟踪]
  L --> M[每步 tick 更新位姿和近期障碍]
  M -->|继续| L
  M -->|受阻| O[制动与等待]
  O -->|净空 当前后轴与新地图| K
  O -->|持续占用且停稳| P[BLOCKED]
  L -->|各段完成| Q[PARKED]
  N --> R[清理 评分 发布]
  P --> R
  Q --> R
```

图中搜位内部也循环调用 tick。停车后先 freeze 再 estimate。无可选空位记 NO_TARGET，存在空位但找不到可执行路径记 NO_FEASIBLE_PATH。

## 1. 入口、配置与会话

1. [online.main](../apa/apps/online.py) 解析 suite、case、variant。[catalog.expand](../apa/scenarios/catalog.py) 展开[套件](../scenarios/suites/native.json)、模板、地图与覆盖项，取出场景。场景给定通道、起点、搜位距离、干预与验收条件，目标车位由后续观测产生。
2. [runner.inputs](../apa/runtime/runner.py) 加载 [body.json](../config/body.json)、tracking、occupancy、search、slots、parking。robust 额外加载 [robust.json](../config/robust.json)。检查步长和网格。参考车位单独放入 reference，构造 Mission 时只传配置和算法参数等运行依赖，参考角点不送给选位器。
3. connect 检查本机 2000 端口服务的地图列表。[experiment](../apa/storage.py) 建立临时输出，写 inputs.json。[execute](../apa/runtime/runner.py) 写 scenario.json，进入 [session](../apa/adapters/session.py)。要求独占空闲的异步世界，按需切换 Town05_Opt，应用天气并切到 0.05 s 同步步进。
4. [Live](../apa/adapters/live.py) 经 [attach_rig](../apa/adapters/carla_capture.py) 生成 Model 3，制动落稳。车身刚性安装四路针孔 RGB，前后 1280×720、140°，左右 1536×1152、145°。另有 GNSS、IMU、128 线前向主激光雷达、12 路模拟超声波和碰撞传感器。高位相机用于录像，碰撞回调负责异常保护。
5. execute 装配 Live、Odometry、[Intervention](../apa/adapters/crossing.py)、[Recorder](../apa/runtime/recording.py)，调用 Mission.run。默认注入 estimate、choose、command、SearchBuffer 和 Tracker。批量入口 [benchmark.main](../apa/apps/benchmark.py) 在外层遍历场景和重复次数，共用 execute。诊断入口、离线解析规划和批量对比不会在默认单次中串行执行。

## 2. 理解每 50 ms 的闭环

[Mission.tick](../apa/runtime/mission.py) 是搜位、换挡、跟踪、制动共用的最小动作。控制器用上一步状态计算命令，Live.tick 先 apply_control 再 world.tick，之后读回新状态。没有指定控制量时默认零油门、全制动，遥测中的空字典也要这样理解。

| 输入 | 处理 | 交给谁 |
| --- | --- | --- |
| IMU、底盘、可用 GNSS | 以 IMU 为时间基准，按帧接收。前向雷达与相机按采样帧配对 | 定位、搜位缓存及在线地图 |
| 局部投影、轮速和转角 | [接收机](../apa/adapters/projection.py)处理投影与退化，[Odometry](../apa/odometry.py)融合观测 | 车身原点平面位姿与速度 |
| GPU 相机回调 | Live.image 按帧分组，取最新完整组，延迟超过 6 帧报错，无完整组则本步跳过视觉 | Frame 含 BGR、内外参、车身框、局部地面、会话和时间戳 |
| 车辆状态、命令、阶段 | 碰撞或速度超过 2.5 m/s 中断。Recorder.sample 单独记录仿真真值 | telemetry.json，用于事后评价 |

**三个时间索引**。tick 是仿真帧号，sensor_frame 是图像拍摄帧号，搜位 rows 中的 frame 是完整图像组序号。搜位缓存保留最近十帧点云，用 scans[img.frame] 配对。若当前 tick 为 100，最新完整图像是 98，就配第 98 帧点云。定位和地图仍用各自时刻的数据。同步步长只描述仿真时间，不能推断计算在 50 ms 内完成。

## 3. 直行搜位，视觉和点云分别做什么

[Mission.search](../apa/runtime/mission.py) 先制动 18 步，记录起点。用相对航向和横向偏移做比例纠偏，转向限幅 ±0.15，按速度差调油门和制动。默认目标 1.25 m/s，按 6.32 m 目标减去预计制动距离提前制动，速度连续 23 步低于 0.025 m/s 才结束，循环上限 240 步。

- [SearchBuffer.scan](../apa/runtime/observations.py) 每次雷达到达时保存采样位姿、激光地面点和障碍点。SearchBuffer.image 收到完整图像后才调用 Observations.update。
- [Stream](../apa/pipeline.py) → [IPM](../apa/perception/ipm.py)。在车辆局部 z=0 平面铺 500×500 网格，每格 4 cm。将每个地面采样点用外参和内参投到各相机，反向采样、屏蔽车身并加权融合，得到 view.bgr 与 view.valid。有效像素仅表示有图像覆盖，立体物体投到地面会变形。
- [StripeDetector → SlotTracker](../apa/perception/slots.py)。HSV 高亮低饱和筛白线，水平与垂直形态学提取长线，fitLine 拟合，按平行关系、宽 2.2–3.4 m、深 4.2–5.8 m 组合候选。匀速预测加距离门限和贪心一对一关联，生成 track_id。该编号只在当前跟踪上下文有意义。
- [rasterize → Occupancy.update](../apa/mapping/occupancy.py)。去除自车附近点，按高度分地面和障碍，投到 100×100、20 cm 的网格。检查内缩车位，空闲要求无障碍命中、地面覆盖至少 60%、两个半区各至少 35%，连续三次确认。达到 5 个命中格判占用，证据不足保留未知。白线框存在、内部空闲、整车能安全驶入是三个独立问题。

## 4. 停稳后把历史变为一次规划输入

**地图支路先执行**。SearchBuffer.freeze 用搜位结束时的 Actor 位姿固定原点。将每帧激光按采集位姿变换到同一坐标系，[Map.add](../apa/mapping/live.py) 锁定历史障碍。400×400、每格 5 cm，0 未知、1 可用地面、2 障碍。[地图融合](fusion.md)结合视觉、激光与有效超声回波形成概率及风险图。冻结后近期激光障碍可暂时覆盖底图，单次地面回波不再修改底图。

**车位支路随后执行**。[estimate](../apa/perception/refine.py) 取最近 25 组观测，按各帧估计位姿补偿横移和偏航，关联角点后拟合车位并投到停车原点。这里假设直行且末段已停稳，没有做任意姿态的全局建图。

- baseline 用角点中位数和离散度，按标线半宽修正远端。robust 还从 [edge_observations](../apa/perception/boundaries.py) 重读 BEV 亮度剖面，估计入口与后边界。至少 8 帧有效证据，离散度用 1.4826 × MAD 并设 2 cm 下限，证据不足的候选降为未知。
- 输出包括 corners_m、center_m、occupancy、scatter_xy_m，以及可用时的 edge_risk_m。三个风险量依次对应侧边、入口、后端，单位米。它们反映观测离散度，不能解释成已经标定的碰撞概率。
- record.search 保存 slots.json、views.npz、candidates.json 和 map.npy。跟踪期间仍收图、更新定位和点云地图，但不重新检测车位。重规划复用停车时确定的候选几何。

## 5. 从多个空位中选择可执行轨迹

[Mission.plan → choose](../apa/planning/online.py) 对每个 free 候选分别做下列检查，最后才排序。

1. **统一参考点**。规划局部 x 向前、y 向右，距离米、姿态角弧度，带 deg 后缀的字段使用度。车身 Actor 与后轴相差约 1.386 m。初始后轴为 (−1.386405, 0, 0)，重规划用 rear_pose 先变换到固定原点，再沿当前航向平移。goal 根据车身框和车位计算目标后轴。
2. **余量**。risk_goal 沿入口指向后端移动 (入口风险 − 后端风险)/2。纵向净余量等于 (车位深度 − 车长 − 入口风险 − 后端风险)/2，横向同样扣侧边风险。结合实际车身角点到边线的距离检查 8 cm 门限。baseline 用角点离散度加缓冲。
3. **搜索**。[空间约束](../apa/planning/target.py)只放行通道与目标车位范围内的可通行格。[Hybrid A*](../apa/planning/hybrid.py) 从目标后轴反搜，按 0.24 m、6° 与行驶方向去重，每次前后各用五种转角扩展 0.6 m。优先级 g + 1.4h，代价考虑长度和换向，最多扩展 1050 次，每隔 3 次或接近起点时尝试 Reeds–Shepp 连接。[还原执行顺序](../apa/planning/seed.py)时逆序并取反弧长，保持转角。按弧长符号切分动作。
4. **优化与速度**。[优化器](../apa/planning/aisle.py)保留搜索得到的挡序，用非线性最小二乘调整每段长度和七个曲率节点。距离场引导车身远离边界。[速度规划](../apa/planning/profile.py)按前后挡上限、横向加速度和加减速包络生成速度。每段包含 direction、pose、s、k、speed。
5. **复核与排序**。[sweep](../apa/planning/collision.py)以细网格检查带余量的车身扫掠，出界、未知、禁行和障碍均拒绝。[风险约束和跟踪](tracking.md)在候选间比较长度、换向成本和扫掠暴露，再叠加车位边界风险，平分按编号。decisions.json 记录 margin、risk、constrained 或 ok，search_帧号.json 保存入选初值。详见[实验](aisle.md)。

## 6. 执行、受阻与重规划

[Tracker.execute](../apa/runtime/tracking.py) 每段起步前确认已停，带预转向制动 20 步。每段最多 600 步，结束制动 12 步。[command](../apa/control.py) 找最近轨迹点，沿切向投影得到进度与剩余距离，前视 0.65 m。曲率前馈提前 75 ms 采样，跟踪误差使用插值参考位姿，末段平滑转入航向反馈。按前进和倒车标定表分别转换转向，速度误差与剩余距离决定油门、制动。横向偏差超过 0.3 m 或越过终点超过 0.14 m 会中断。

首次前进时 Intervention 根据进度生成横穿干预。触发场景和检测障碍分开。控制前检查扫掠掩码与近期障碍的交集，步进后再检查新命中。BRAKE 标记决策时刻，下一步默认全制动。速度低于 0.02 m/s 进入 HOLD 并记 STOP。等待时额外检查扫掠附近的新障碍，连续 32 步停稳且净空才 REPLAN。最多等待 180 步，健康且停稳但未满足连续净空条件时返回 BLOCKED。最多重规划两次，达到上限后停车并记录 REPLAN_LIMIT。等待期逐帧保存 watch_hits、inhibit 和 clear_ticks。超声近障持续到停稳超时归入 BLOCKED，传感器故障、失时和定位异常分别保留原因。恢复前由评价侧独立复算连续窗，不能只看 STOP 和 REPLAN 的顺序。

重规划用当前后轴、更新后的地图和已锁定的目标车位重新求解。Mission.run 最多进入三轮执行。完成后记 PARKED，再制动 16 步，Recorder.finish 汇总。PARKED 是执行状态，是否通过还要评分。

## 7. 退出、评价与定位问题

会话清理本次参与者并恢复天气与时钟，保留切换后的地图。execute 返回运行信息，异常写 failure.txt。[score_run](../apa/evaluation/benchmark.py) 结合场景期望、遥测真值、参考车位与清理情况评分。检查事件顺序、碰撞、用时及终态。泊入检查包括后轴误差小于 5 cm、航向误差小于 2°、停速小于 0.03 m/s、独立匹配 IoU 至少 0.65、感知和参考边界余量至少 8 cm。横穿还要求制动与重规划，持续阻挡要求安全保持。人工边界约有 10 cm 标注容差，跟踪误差不等于真实泊位定位精度。

| 想回答的问题 | 从 results/online 依次看 |
| --- | --- |
| 本次到底运行了什么 | run.json、scenario.json、inputs.json，异常时核对会话避免读到上次结果 |
| 为什么没选这个车位 | slots.json → candidates.json → decisions.json → map.npy |
| 为什么停车或改变路径 | summary.json 的事件帧 → telemetry.json 的控制与速度 → plans.json 的两次路径 |
| 为什么停好仍失败 | score.json 的 reason、参考匹配和余量 → cleanup.json、weather_cleanup.json |

单次入口先发布结果，非 PASS 返回非零状态。普通 benchmark 批量按场景期望统计，必须看 scores.json 中的分母、错误与失败。当前范围是平坦直行通道的垂直泊入，使用地图投影、局部里程计与 GNSS 融合和固定标定。尚不能据此推断实车定位、坡道、任意多次揉库或实时运行表现。
