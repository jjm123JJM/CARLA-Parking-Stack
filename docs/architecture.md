# 架构与模块替换

[文档中心](README.md) · [在线调用顺序](runtime.md) · [模块验证](../CONTRIBUTING.md)

![主链路、控制权和独立评分](assets/architecture.svg)

从主链路和数据约定开始。下半篇保留独立诊断和算法对照，理解在线执行时不必逐项运行。

## 当前主链路

所有在线任务共用[受限通道规划器](aisle.md)。layout 只展开布景、选位和事后评价。零行驶距离的启动与历史观测走同一感知与规划接口，见[启动与建图](activation.md)。

```text
apps.cli → apps.online（单例） / apps.acceptance（八项复现）
apps.benchmark（开发批测）与上述入口共享运行层
    └─ runtime.runner → adapters.session → runtime.mission
         ├─ odometry / localization ← 轮速、转角、IMU 和投影后的 GNSS
         ├─ runtime.observations → perception + mapping
         ├─ planning.online → hybrid / profile / collision
         ├─ runtime.tracking → control → adapters.live
         └─ runtime.recording → evaluation.online → evaluation.benchmark
apps.compare_benchmarks → evaluation.paired
apps.diagnose → diagnostics
```

同一场景由 runner 读取一次算法配置与独立参考。Mission 只接收算法参数与运行条件，参考几何仅在离线评分使用。单次和批测共用 execute，结束会话后由 score_run 判断。默认 robust，显式 baseline 关闭边界精化与车位边界风险项。production 下两种算法均保留融合地图、地图风险优化与整车检查。两者都使用相同的场景模板、车辆和控制限制。配置拒绝尚未适配的时钟和两级规划分辨率。

| 边界 | 职责与替换位置 |
| --- | --- |
| runtime.transport | 实时与历史配对、传感器健康、规划有效期。消息序号按主题维护 |
| odometry / localization | Odometry 传播车身状态与车角不确定性。PoseHistory 按帧和时间戳查询估计位姿。transform_xy 将历史点转至目标车体坐标 |
| runtime.selection | 组装规划参数与候选试算 |
| apps.panel / runtime.driver | [驾驶员交互](driver.md)。窗口只读估计状态，运行时校验意图并仲裁控制权 |
| mapping.live | Map 管理底图与近期障碍，MapSnapshot 给规划器提供同一版本只读地图和风险 |
| runtime.mission | 任务生命周期。可在构造时注入 estimator、planner、controller、buffer_factory、tracker_factory |
| runtime.observations | 在线与回放共享逐帧感知处理。SearchBuffer 负责按图像帧配对雷达，首次规划时锁定原点，支持注入地图工厂 |
| mapping | grid 统一点云分类、地面填充和位移估计。history 处理栅格平移，live 处理带时效的动态回波。两者输入和时间假设不同 |
| runtime.tracking | 换挡和控制、阻挡判断和等待。干预创建及清理由 adapters.crossing 处理 |
| runtime.recording | 独立保存观测、规划记录、仿真真值和视频。无可行目标也输出可评分证据 |
| evaluation | terminal_checks 统一终点阈值。静态专项另检查扫掠，场景评测另检查事件顺序、独立标注、清理与限时 |

### 模块迁移与保留依据

| 旧位置 | 现位置 | 保留理由 |
| --- | --- | --- |
| apps.online.drive | runtime.runner.execute、runtime.mission.Mission | 单次和批量共享一套任务编排。保留 CLI，无旧函数转发 |
| perception.live_map | localization、mapping.live、mapping.grid | 分离地理定位、坐标变换和动态回波。Odometry 必须接收地图投影，移除 Town05 硬编码兜底 |
| perception.history、occupancy | mapping 下同名模块 | 保留不同输入的历史实验，公共计算归入 grid |
| decision.decide | planning.analytic.decide | 解析方法用于离线可行性对照，不在在线搜索失败时绕过安全约束 |
| apps.local_map | diagnostics.local_map | 多传感器回放经 diagnose occupancy 调用，和在线共用 Observations |
| apps.compare_benchmarks 中的计算 | evaluation.paired | CLI 只负责选择套件和发布，回放与在线共用 estimate |

更换算法前运行 `python -m unittest discover -s tests -v`。有本地完整记录时，test_architecture 还会核对每个已录制场景的评分状态、首次筛选原因和目标选择。新环境没有记录时该项跳过。全流程验收需要再运行单次、批测和配对报告。算法层依赖、默认方案一致性与诊断注册由测试约束。

### 历史工具的边界

采集、离线与静态控制实验统一由 apps.diagnose 分发。共享采集逻辑在 diagnostics.capture。保留静态控制试验用于隔离感知与控制误差，解析方法在 planning.analytic，作为固定目标对照。基线和默认方案各保留一份最新结果。历史入口迁移表见 [诊断手册](diagnostics.md#专项诊断与旧命令迁移)。

### 环视采集诊断链路

```text
diagnostics/town05 或 diagnostics/surround
    └─ adapters/session → adapters/carla_capture → capture.json + 四路原图
回放 ────────────────────────────────────────────────┘
             pipeline.load_frame → Frame
             pipeline.build → Stream → process → BirdView
             pipeline.produce → storage.experiment → 当前结果
             evaluation.surround → evaluation.town05 ← 人工参考
```

应用决定场景和运行顺序。适配器独占仿真时钟，管理车辆、相机和天气。单路诊断与勘察也复用会话，分别保留各自的视场和采样方式。多路采集结束后释放资源再进行离线融合。算法只处理内存数据。人工参考、环境车辆清单和评估结果不进入融合。

## 数据约定

- [contracts.py](../apa/contracts.py) 的 Camera 组织 uint8 BGR 图、帧号、仿真秒和 Calibration（K 及相机到车体外参）。Frame 提供已配置各方向的观测、车身几何、GroundModel、会话标识及可选的快照时间。
- simulator 路径显式传入 SimulationGeometry，依赖 CARLA 世界位姿、车身包围盒和射线拟合地面。local 路径使用安装标定、配置的车身几何和局部水平面，simulation 为 None。局部模式采集时仍保存仿真位姿用于独立评价，融合可在无世界位姿数据时运行。车辆参考点为 Actor 原点，x 前、y 右、z 上，单位为米。偏航角为度。
- GridSpec 管理行列、分辨率和中心偏移。对像素中心有 x=cx+(H/2-row-0.5)r，y=cy+(col+0.5-W/2)r。pixels 取点所在像素，metres 取像素中心，contains 在索引前检查边界，world_xy 将世界坐标转成航向对齐的车体平面坐标。默认 500×500、0.04 m/像素。单相机诊断使用前移 10 m 的独立网格。
- BirdView 提供帧号、BGR、布尔掩码及分辨率。网格完整定义随报告保存。无效像素表示未知，投影覆盖与可通行性含义不同。previews、metrics 仅供诊断。
- 同一组多路图像要求帧号相同。默认最大时间跨度 1 ms，包括可用的快照时间。Stream 在会话切换、帧号不连续、时间回退或间隔大于 0.15 s 时调用实现的可选 reset()。坏帧清空历史并报错。连续调用方应复用一个 Stream。town05 入口每次只采一帧，不提供实时控制循环或硬件时钟校准。

## 传感器与车辆参考系

[system.json](../config/system.json) 保持仿真辅助基线。[body.json](../config/body.json) 为车身附近的局部平面对照。相对文件名以该配置所在目录为基准。操作前先确定传感器和标定文件的通道名一一对应。每次采集会将解析后的参数写入报告，旧四路记录仍可回放。

| 文件 | 物理含义 |
| --- | --- |
| [车辆参数](../config/vehicles/model3.json) | CARLA 蓝图、车身中心、半尺寸和前后轴 x 坐标，单位为米 |
| [基线](../config/sensors/baseline.json) 和 [车身布置](../config/sensors/body.json) | 各路 width、height、水平 fov_deg、物理安装 mount，顺序 x、y、z、pitch、yaw、roll，米和度 |
| [标定](../config/calibration/native.json) | 每路 model、K、distortion、估计 mount。原生采集的 null 使用采集记录。实际安装与算法采用的估计值可区分 |

[相机模型](../apa/camera_models.py) 使用右、下、前的光学坐标，project 接受 3×N 列向量，返回 2×N 像素与深度，unproject 返回 z=1 的视线，is_valid 判断正深度及图像边界。IPM 额外检查有畸变射线的反投影一致性。pinhole 使用 OpenCV 顺序 k1,k2,p1,p2，可补 k3 及 k4,k5,k6；fisheye 使用 k1 至 k4。仅覆盖正深度半球，未处理大于 180° 的背向射线、镜头成像圆遮罩或非零斜切内参。CARLA 原生采集只开放零畸变针孔，不模拟鱼眼。预检拒绝相机原点落在外扩 3 cm 的保守遮挡盒中。若相机真实位置在包围盒内，需换用更准确的遮挡模型。

### 外部图像

[recorded.py](../apa/adapters/recorded.py) 导入单组已同步图像。准备独立的 local 配置与对应车辆、传感器、标定文件。每路 K 和 mount 必须显式提供。mount 将相机机械坐标映射到车体，不能直接填入 OpenCV 光学世界到相机的矩阵。外部数据不需要 CARLA 服务端、世界位姿或清理记录。以下单通道示例要求配置也只包含 front，多路时在 images 增加同名条目。

```json
{"session":"parking-a","frame":12,"images":{"front":{"path":"front.png","time_s":1.2}}}
```

```powershell
python -m apa.adapters.recorded data/group.json --config config/measured.json --output results/recorded
python -m apa.evaluation.surround results/recorded
```

上述路径为自备数据示例。time_s 必须来自统一时基，图像路径相对于清单。外部适配器按组使用共同帧号，不负责硬件触发或时钟校正。通用评估默认要求 95% 车外覆盖，单相机通常无法满足。无独立位姿时安装一致性为未评估。实拍接入流程目前只用合成输入验证。

### 向规划与控制传递数据

[geometry.py](../apa/geometry.py) 的 rear_axle_xy 在平行的 Actor 与后轴平面坐标系间转换同一批点。以世界轮心位置从厘米转为米，再用同时刻车辆逆变换计算前后轮心，两个不同车辆朝向下得到前轴约 +1.61824 m、后轴约 −1.386405 m，轴距约 3.004645 m。数据仅对应本次 CARLA 蓝图。后轴原点的世界位置需要把局部偏移旋转到世界系后再平移。更换车型要重新测量。

环境建模区分未知、空闲、占用三种状态，单帧投影覆盖不能代替可行驶判定。规划前需验证连续运动中的时延、地面姿态、车位跨帧一致性，再测转角限制和低速运动模型。控制接入前测试换挡停车约束及传感器中断后的安全停车。相机缺路仍拒绝输入，离线地图跟踪实验另有超时和制动逻辑。

## 更换融合算法

[system.json](../config/system.json) 分为 rig、fusion、sync、evaluation 四组。[场景文件](../config/town05_parking.json) 单独管理地图、起点、天气、光圈及参考区域。preserve_parked_vehicles 仅支持 true。改变图像尺寸或视场角需重新采集，K 由生效参数计算。回放不允许伪造相机参数。

在 [ALGORITHMS](../apa/pipeline.py) 注册名称、版本及工厂。工厂接收 GridSpec，返回满足 Fusion 的可调用对象。修改算法行为时更新版本。单独的 process 调用可直接注入函数；需回放和评分时必须注册实现。当前 ipm 按边缘及距离加权，nearest 对每个有效地面点选择水平距离最近的相机，两者共用平面投影。示例在相同记录上比较两种方法。

```python
from pathlib import Path
from apa.configuration import settings
from apa.pipeline import compute

run = Path("results/town05_parking/latest")
cfg = settings()
for name in ("ipm", "nearest"):
    cfg["fusion"]["algorithm"] = name
    sample, view, version = compute(run, cfg)
    print(name, version, sample.frame, view.valid.mean())
```

## 环视诊断的文件写入与检查

1. 先在同盘临时目录计算，成功后以目录为单位切换。artifacts.json 记录产物和标识，未登记的个人文件保留，发生同名冲突时拒绝覆盖。发布异常会尝试恢复原目录。不要并发写同一实验。异常回滚不保证断电恢复。
2. 重新发布使旧评价失效。fusion_report.json 记录结果 ID、算法版本、网格、配置及地面来源。评估核对清单 ID，按记录的算法重新生成图像和掩码，逐像素比较。评估报告携带相同 ID。独立验证检查各路与融合图信号、车外投影覆盖、清理结果。仿真 IPM 内部另查安装矩阵。
3. 固定场景还检查 P01、P02 三条涂漆边，排除开口。无白像素、越界或不可见时返回原因及空值。默认 P95 距离上限 0.20 m，白色阈值 V≥215、S≤65。最小单通道标准差 2、最小车外覆盖 95%。这些是当前场景的工程检查阈值，未在多天气样本上标定。人工参考约 0.1 m 不确定度，白线有宽度，距离为零不能推出定位误差为零。
4. 只有相同场景及系统配置才沿用上次位姿。首次运行 repeat_checked 为 false，复测要求三维位置差小于 1 cm。通用场景不要求有白线。

## 规划与控制边界

| 模块 | 输入 | 输出 |
| --- | --- | --- |
| 规划 | 起点、目标、地图、车辆运动约束 | 带前进/倒车方向的路径和速度计划，或失败原因 |
| 控制 | 分挡轨迹及沿弧长的速度曲线、后轴位姿与车速 | 转角与纵向请求，由车辆适配器转换执行 |

向实车推进时还需验证实际外参、姿态估计、时钟偏差与地面模型。规划接入前明确后轴中心与 Actor 原点的变换。

## 源码对照与架构审查

### 工程验收

[集成测试](../tests/test_integration.py) 覆盖独立候选实现、错误版本、全黑输入、时间跳变及发布中断。[网格与标线测试](../tests/test_review.py) 覆盖非方形网格、标线错位、越界和旧产物。运行命令见[离线测试](quickstart.md#离线测试)。

在线验证包含单路采集、道路四路采集、Town05 两次同配置采集、局部地面加 nearest 的 200×200 对照和主动中断后的状态恢复。默认融合在两组道路回放上与原始融合图逐字节一致。Town05 临时副本四路全黑时，通用信号与标线检查均失败，无白像素的距离为空。

### 八个项目的源码依据

链接均固定到本次读取的提交。CARLA 选 0.9.16，其余取审查时各仓库 HEAD。Autoware 主仓清单指定 core 1.10.1，另查的 core 为独立 HEAD 示例。各项目分别静态阅读，没有编译运行，也未验证跨版本兼容。

| 项目与源码目录 | 接口、依赖和配置方式 | APA 取舍 |
| --- | --- | --- |
| Autoware · [repositories 清单](https://github.com/autowarefoundation/autoware/blob/930efdb886b7d9b4a055b0e390503b065ae08787/repositories/autoware.repos#L35) · control/autoware_simple_pure_pursuit | [控制计算](https://github.com/autowarefoundation/autoware_core/blob/483b0cab9a124193fd75a3b1c51799cd5480b50e/control/autoware_simple_pure_pursuit/src/simple_pure_pursuit.hpp#L59)接收里程计与轨迹，输出控制消息。[节点](https://github.com/autowarefoundation/autoware_core/blob/483b0cab9a124193fd75a3b1c51799cd5480b50e/control/autoware_simple_pure_pursuit/src/simple_pure_pursuit_node.cpp#L38)把车辆参数和 [YAML](https://github.com/autowarefoundation/autoware_core/blob/483b0cab9a124193fd75a3b1c51799cd5480b50e/control/autoware_simple_pure_pursuit/config/simple_pure_pursuit.param.yaml) 配置组装成参数结构，[package.xml](https://github.com/autowarefoundation/autoware_core/blob/483b0cab9a124193fd75a3b1c51799cd5480b50e/control/autoware_simple_pure_pursuit/package.xml#L15) 声明消息包依赖。 | 保留入口与计算分离。控制与车辆适配分开，无需 ROS 2 多包部署。 |
| Apollo · modules/planning | [DAG](https://github.com/ApolloAuto/apollo/blob/706a47a971c1a8d6f671fe86c0bb58c4a35d014e/modules/planning/planning_component/dag/planning.dag#L3)连接组件、通道和配置。[组件](https://github.com/ApolloAuto/apollo/blob/706a47a971c1a8d6f671fe86c0bb58c4a35d014e/modules/planning/planning_component/planning_component.cc#L226)调用 RunOnce。[Task](https://github.com/ApolloAuto/apollo/blob/706a47a971c1a8d6f671fe86c0bb58c4a35d014e/modules/planning/planning_interface_base/task_base/task.h#L37)定义 Init、Execute，[场景流水线](https://github.com/ApolloAuto/apollo/blob/706a47a971c1a8d6f671fe86c0bb58c4a35d014e/modules/planning/scenarios/lane_follow/conf/pipeline.pb.txt#L2)用名称和类型组织阶段内任务。 | 区分场景运行顺序与算法实现。当前用显式函数组合，暂不需要动态库或 DAG 引擎。 |
| CARLA · LibCarla 与 PythonAPI/examples | [Sensor](https://github.com/carla-simulator/carla/blob/294096eb1c38eabf246e4f3a9cdab704e33a7f4c/LibCarla/source/carla/client/Sensor.h#L20)负责监听与停止，[序列化映射](https://github.com/carla-simulator/carla/blob/294096eb1c38eabf246e4f3a9cdab704e33a7f4c/LibCarla/source/carla/sensor/SensorRegistry.h#L68)关联传感器与数据编码。[同步示例](https://github.com/carla-simulator/carla/blob/294096eb1c38eabf246e4f3a9cdab704e33a7f4c/PythonAPI/examples/synchronous_mode.py#L44)将 FPS 转为固定步长，队列按世界帧配对。 | 保留同帧检查。由单一会话管理时钟和资源，数据适配器只输出观测。 |
| MMDetection3D · mmdet3d 与 configs | [检测器](https://github.com/open-mmlab/mmdetection3d/blob/fe25f7a51d36e3702f961e198894580d83c4387b/mmdet3d/models/detectors/base.py#L74)区分训练、预测与张量输出。[注册表](https://github.com/open-mmlab/mmdetection3d/blob/fe25f7a51d36e3702f961e198894580d83c4387b/mmdet3d/registry.py#L71)依赖 MMEngine。[实验配置](https://github.com/open-mmlab/mmdetection3d/blob/fe25f7a51d36e3702f961e198894580d83c4387b/configs/second/second_hv_secfpn_8xb6-80e_kitti-3d-3class.py#L1)组合模型、数据、调度、运行环境，[模型配置](https://github.com/open-mmlab/mmdetection3d/blob/fe25f7a51d36e3702f961e198894580d83c4387b/configs/_base_/models/second_hv_secfpn_kitti.py#L4)按类型装配组件。 | 现阶段使用明确名称到构造函数的映射和参数校验。多算法复用相同数据配置，暂不引入框架依赖。 |
| nuPlan · nuplan/planning/simulation 与 script | [AbstractPlanner](https://github.com/motional/nuplan-devkit/blob/e9241677997dd86bfc0bcd44817ab04fe631405b/nuplan/planning/simulation/planner/abstract_planner.py#L31)区分初始化、历史观测、轨迹输出和报告。[构造器](https://github.com/motional/nuplan-devkit/blob/e9241677997dd86bfc0bcd44817ab04fe631405b/nuplan/planning/script/builders/planner_builder.py#L36)使用 Hydra 按 [YAML](https://github.com/motional/nuplan-devkit/blob/e9241677997dd86bfc0bcd44817ab04fe631405b/nuplan/planning/script/config/simulation/planner/simple_planner.yaml#L2) 注入依赖。 | 规划器接入时分开静态车辆参数、每帧输入与运行指标；避免把仿真世界交给算法。 |
| NAVSIM · navsim/agents 与 planning/script | [AbstractAgent](https://github.com/autonomousvision/navsim/blob/0a380a9063d7162ec93d0f51e9990ebac585f720/navsim/agents/abstract_agent.py#L31)声明传感器需求。[配置](https://github.com/autonomousvision/navsim/blob/0a380a9063d7162ec93d0f51e9990ebac585f720/navsim/planning/script/config/common/agent/constant_velocity_agent.yaml#L4)复用 nuPlan 轨迹采样。[评分入口](https://github.com/autonomousvision/navsim/blob/0a380a9063d7162ec93d0f51e9990ebac585f720/navsim/planning/script/run_pdm_score.py#L52)分别实例化 Agent、仿真器和评分器，并显式区分是否需要完整场景。 | 评估器与候选算法独立装配，声明可用输入权限。优先修正当前评估写死 IPM 的问题。 |
| BEVFormer · projects/configs 与 mmdet3d_plugin | [基础配置](https://github.com/fundamentalvision/BEVFormer/blob/66b65f3a1f58caf0507cb2a971b9c0e7f842376c/projects/configs/bevformer/bevformer_base.py#L6)选择插件、队列长度和视频模式。[检测器](https://github.com/fundamentalvision/BEVFormer/blob/66b65f3a1f58caf0507cb2a971b9c0e7f842376c/projects/mmdet3d_plugin/bevformer/detectors/bevformer.py#L20)注册至检测框架，[跨场景逻辑](https://github.com/fundamentalvision/BEVFormer/blob/66b65f3a1f58caf0507cb2a971b9c0e7f842376c/projects/mmdet3d_plugin/bevformer/detectors/bevformer.py#L243)根据场景标识清除上一帧 BEV。 | 后续引入时序特征时定义 reset 和会话边界。特征张量与 BGR 预览应分开建模。 |
| UniAD · projects/configs/stage2_e2e 与 uniad/detectors | [阶段配置](https://github.com/OpenDriveLab/UniAD/blob/609ee083ea51c3521c323f1279dfc4cee0e60467/projects/configs/stage2_e2e/base_e2e.py#L74)组织任务头。[模型构造](https://github.com/OpenDriveLab/UniAD/blob/609ee083ea51c3521c323f1279dfc4cee0e60467/projects/mmdet3d_plugin/uniad/detectors/uniad_e2e.py#L17)继承 [跟踪模块](https://github.com/OpenDriveLab/UniAD/blob/609ee083ea51c3521c323f1279dfc4cee0e60467/projects/mmdet3d_plugin/uniad/detectors/uniad_track.py#L24) 并构造多个任务头。[推理](https://github.com/OpenDriveLab/UniAD/blob/609ee083ea51c3521c323f1279dfc4cee0e60467/projects/mmdet3d_plugin/uniad/detectors/uniad_e2e.py#L326)将 BEV、运动、占用与指令共同送入规划。 | 保留传统可解释链路。对照端到端架构时以轨迹和场景指标为共同评价依据。 |

## 低速行驶序列

从本节到静态地图跟踪，按独立实验介绍数据流。在线任务的参数与结束条件以[运行链路](runtime.md)为准。

apa.diagnostics.drive 统一调度。adapters.drive 使用仿真状态控制起步和制动，按帧号配对快照与相机回调，按仿真时间每 50 ms 记录一组。evaluation.drive 从序列组装 Frame，融合只使用图像、标定、时间和车体局部地面。两条独立 Stream 分别处理正常标定与四路共同增加俯仰角的标定。

评估时才用仿真位姿和人工参考线定位 P01 与 P02 的公共边。在中间 70% 上取 41 个截面，在法向 ±0.6 m 内搜索白线中心。统计车速超过 0.3 m/s 的帧，报告有符号偏差的中位数、标准差和绝对偏差的 95 分位。延迟对照将旧观测与当前位姿配对，在共同有效的帧上比较。俯仰扰动单独计算。阈值和行程见 config/drive.json 与 config/body.json。

该方法用于验证已知标线附近的投影稳定性。人工标注、栅格量化及搜索窗口均影响结果，无法据此推断未知车位的检出率。

## 垂直车位检测与跟踪

diagnostics.slots 用 adapters.sequence.sample_at 读取同步帧，复用 Stream。替换检测器时保持 BirdView → list[Slot]，替换跟踪器时保持 update(session, frame, time, slots) → list[Slot]。两者均不接收世界位姿或参考标注。

- perception.slots.StripeDetector 在有效区域内阈值分割白线，经横向和纵向形态学开运算分离分隔线与底线。适用范围为近似平行于通道的车身、两侧横向垂直车位，入口距车辆纵轴 1 至 4.5 m。配对检查宽度、斜率差及入口对齐。深度优先取底线中心，遮挡时使用同排可见底线深度中位数，最后才使用同排长分隔线长度。连续遮挡、弯道、斜列及其他颜色标线可能失效。
- Slot.record 输出车体米制坐标。corners_m 前两个点为入口，按 x 递增排列，后两个点依次为第二、第一入口点的远端。heading_deg 从车头朝车右为正，表示从入口指向车位内部的方向。score 为两条分隔线的可见长度比例各占 35%，底线支持度占 30%，未经概率校准。occupancy 固定为 unknown。
- SlotTracker 使用相对匀速预测，按中心距离从小到大做同向一对一关联。短时丢失最多保留 4 帧，仅输出本帧实测结果。会话变化、帧号跳变、时间回退或间隔超过 150 ms 时清空关联。编号只在本次运行内有效。
- evaluation.slots 以四角都在网格内的标注车位帧为分母，包括遮挡实例。按多边形 IoU 降序一对一匹配，阈值 0.65。中心误差与平均 IoU 只统计命中项。每个参考车位连续两次命中的编号不一致计一次切换，跨漏检仍比较。未匹配候选单独计数。Town05 本通道 20 个参考位统一读取 scenarios/maps/town05_slots.json，首边为入口。当前只有单条开发序列，无独立测试集。原生相机按整数像素中心定义主点 ((W−1)/2, (H−1)/2)，焦距仍按完整视口宽度计算。

## 局部占用地图

当前车身侧相机位于车身纵向原点两侧，横向 ±1.12 m、高 1.12 m，分辨率 1536×1152。调整后需重新采集图像，原外参下的图像不能直接当作新视角。采用实测底线中心的精化框不再扣除先验线宽。停车评分与通道检查已统一标注，见[验收方案](acceptance.md)。

融合分类区分直接回波、近半区外观和远端投影。测距未佐证时，只计入口半区视觉命中。若入口半区有达到覆盖要求的多帧激光路面，深处外观仍有歧义，保留未知。直接占用保持否决，未知不能放行，任何内部占用格均阻止自由判定。车位分类不清空规划栅格。短标线候选仍仅允许确认占用。


adapters.drive.record 可选同步车顶雷达。原生 ray_cast 64 线、20 Hz、量程 25 m，车体系安装点 (0,0,1.85) m，轴向与车体平行。仅模拟该传感器配置。四路 RGB 仍独立执行检测跟踪。雷达回放使用采集时外参，拒绝缺帧及时间偏差超过 1 ms 的雷达输入。世界位姿用于采集控制和独立评价。

- mapping.occupancy.rasterize 输入车体系 XYZ 米制点云，去除自车外扩 8 cm 内回波。假设平地，高度绝对值不超过 9 cm 为地面，14 cm 至 2.1 m 为障碍，同格障碍优先。未观测区域保持未知。grids.npy 按 map.json 的帧序排列，默认 uint8 [帧,100,100]，每格 20 cm，原点居中，上前右右。0 未知，1 有地面证据，2 障碍。每帧独立建图，无世界坐标累计。contours_m 是较大可见回波簇轮廓，细小回波保留于栅格。
- Occupancy.update 以检测编号维护历史。车位向内收缩一格，至少 5 个障碍格即占用。无障碍格、地面覆盖至少 60%、前后半区各至少 35%，连续 3 帧才报空闲。其他情况未知。丢失检测、会话或时序异常会清除相应历史。边缘障碍、低矮物、坡地及远处漏扫仍可能误判。
- map.json 提供逐帧车位几何、状态、地面覆盖、障碍格数及可见轮廓。summary.json 按人工标注统计，区分未检出和未知。状态评分不能验证每个栅格或轮廓的准确性。未覆盖行人、运动障碍与独立场景。

## 泊车决策与几何试算

- mapping.history.accumulate 使用至少三个共同跟踪车位的中心位移中位数估算纵向平移，以整格平移合并最多约 6 秒观测，障碍优先。仅限当前静态直行序列，假定航向和横向位置不变。不能用于有行人、车辆移动或转弯的环境。
- planning.analytic.decide 筛选 free，按入口朝外放置车头，车身中心对准车位中心。检查外扩 8 cm 后车身四角是否落在检测多边形内。planning.motion 使用后轴中心，x 前 y 右，航向以弧度计，右转为正。按前后轴差求轴距，曲率为等效前轮转角正切除以轴距。倒车弧长为负。按 3 至 5 m 半径构造直线调整、倒车圆弧、倒直线的解析解。仅枚举五种半径，no_path 仅表示当前模板无解。
- planning.collision.sweep 保守覆盖整车。每段采样间距不超过 8 cm，额外外扩半步平移与车角转动位移上界。将栅格半宽投影到车身双轴检查交叠，可能多拒绝部分路径。地图越界或已知占用即拒绝。优先无未知格路径，再最小化长度加未知面积比例乘 5 m。verified 表示通过当前检测几何和地图检查，unverified 仅供观察。每帧是独立静态起点，未做跨帧锁定、转角速率、换挡、制动距离或速度规划。
- diagnostics.turning 在 Town05_Opt 记录短弧。以起步后累计弧长超过 0.35 m 的后轴位移和航向增量估算半径。结果用于人工选择保守半径范围，不把蓝图车轮限角当作等效自行车转角。
- evaluation.parking 在同会话原始序列存在时，以仿真位移对照位移估计，以 IoU 至少 0.65 匹配人工参考复核终点车角余量。参考仅作评价。外扩障碍一格和两格后另算目标。占用栅格的可见性不能消除边线定位误差。该模块无控制输出。

## 定位优化与规划对比

- perception.refine 只用于直行垂直车位。使用最多 25 帧的同编号四角，通过至少三个共同车位估计纵向平移，拒绝异常位移，取中位数并施加垂直约束。粗估时把远端从底线中心向入口收半个假定标线宽度（0.10 m）。这是针对本场景的可用边界假设，会改变矩形深度和停车目标。原始、时序加垂直约束、再加底线修正三组独立评分。垂直约束依赖通道方向，不能直接搬到斜列停车场。
- scatter_xy_m 取对齐后各角点坐标 MAD 乘 1.4826，按轴取四角最大值，下限 2 cm。目标余量门槛为 8 cm 加两轴离散度中的较大值。用作重复观测波动的启发式筛选，不能界定系统偏差、障碍轮廓误差或地图对齐误差。fit 只检查 8 cm，robust 再加入波动项。不到门槛仍可进行路径对比，不能选为目标。
- planning.hybrid.search 接收任意后轴起终位姿 [x,y,yaw]（米、弧度）。以离散位置、航向和方向为键，连续自行车模型扩展前后各五种转角。代价为长度加换向惩罚，启发项为直线距离与最小转弯弧长下界中的较大值乘 1.4。按间隔调用 rsplan 1.0.10 的内部枚举接口，分段重积分 Reeds-Shepp 连接，逐条检查终点与整车扫掠。使用首个有效连接，不保证最优。最多扩展 120 个节点，失败不能证明无解。升级 rsplan 前需复测接口及转向符号。
- diagnostics.compare 对同一空闲目标和静态历史地图运行两个方法。原模板仍枚举五个半径，两个方法都以最小半径计算统一采样补偿，拒绝未知格、障碍及越界。controls 中每段为有符号行程（米）、等效前轮转角（弧度）。换向不计初始挂挡。耗时包括失败目标及统一复核。对双方均成功的目标比较长度和换向。选择时仅考虑通过余量筛选的可达车位。合成输入覆盖垂直、斜向、平行、通道受阻和终点受阻，独立于实采序列。
- evaluation.compare 在候选生成后以标注进行匹配，在三组共同匹配上统计定位误差。角点 RMS 按四角欧氏距离平方均值开根，匹配前统一顶点顺序。对所选目标单独验证参考空闲状态和终点车角，stress 记录将占用外扩一格后原路径触及的格数。所有结果局限于同一开发序列，没有端到端闭环保证。

## 静态地图闭环跟踪

- diagnostics.closed_loop 读取当前 nearfield 静止场景的地图、规划轨迹、车辆与物理子步快照，重建相同邻车布景。标准起点与横向偏移 ±5 cm 共用固定目标和轨迹。使用仿真位姿与速度隔离控制误差，不能据此评估在线定位。
- planning.aisle 统一生成曲率轨迹，planning.profile 负责积分与分挡速度包络。静态专项直接使用在线保存的几何、速度和曲率，删除了原静态专用细栅格重建和第二套平滑器。当前专项不再复现旧 P05 实验。
- TrackingState 只传递同挡进度、速度和已发转向。Control 分开携带状态、执行指令、诊断和停车请求。在线与静态执行共用转向限幅、预转向时长、跟踪偏差保护及停稳约束。换挡清除进度记忆，转向限速跨挡保持。风险接受参数由 parking.json 提供。
- control.command 使用后轴 Pure Pursuit 误差反馈和曲率前馈。标定表由 Town05 Model 3 双向短弧估计，按转向输入从 0.2 到 0.9 采样并补满舵点。纵向采用分挡油门前馈、速度误差反馈和停车制动。adapters.parking_loop 每 50 ms 用 CARLA 实时位姿和速度计算控制量。停车后换挡预转向。碰撞、偏差、超速、超时异常时退出跟踪并制动。
- evaluation.closed_loop 检查终点后轴位置、航向、碰撞、停稳及独立标注四角余量。summary.json 的 passed 只针对标准起点，要求后轴误差小于 5 cm、方向误差小于 2°、速度小于 0.03 m/s、标注余量至少 8 cm，实测扫掠无占用和未知格。左右扰动与障碍外扩压力测试独立列出。视频右侧换挡停留时保持前一帧位置，蓝线前进、绿线倒车。仿真状态反馈、静态地图和插补假设均限制本实验适用范围。

## 在线搜位与动态阻挡

- runtime.mission 驱动同一辆车从固定起点沿通道搜索约 6.4 m。adapters.live 按仿真帧按 20 Hz 步进，GNSS 降频到 5 Hz，雷达按 10 Hz 发布。四路 RGB 按编号组装，搜位时只使用已完整返回的最新一组并匹配同帧雷达。车位跟踪使用处理序号和原始时间戳，图像延迟超过 6 步拒绝过期组。停车后冻结候选几何，泊车期继续用雷达更新地图。该试验只在泊车阶段注入障碍。
- 默认 production 使用 [局部里程计与五状态 EKF](localization.md)，超出车角不确定性上限时抑制行驶。初次落地静止检查使用仿真接口，行驶中的车身真值和俯视相机仅用于评估。
- 以搜位结束时的车体坐标系为固定局部参考，聚合点云。静态障碍保留，距实测地面 10 cm 内的未知格可插补。新障碍保留 6 个仿真步。planning.online 统一调用[受限空间搜索和优化](aisle.md)，在 5 cm 图上检查整车扫掠。换向顺序由搜索产生，重规划沿用目标并更新后轴起点。
- adapters.crossing 在首次规划后车辆前进时生成仿真行人，以 1.25 m/s 横穿，76 步后由场景脚本清理。控制器不读行人位姿，依据雷达新回波与路径的重合停车。等待路径及周边新增障碍连续 32 步清空后再搜索，持续阻挡超时退出。未实现语义分类、行人轨迹预测或绕行策略。没有测试长期静止后被遮挡的障碍物。
- evaluation.online 在停车后输出原始测量与录像，录像略去末尾 7 个静止步等待 GPU 回调。独立评分条件见[评测约定](benchmark.md)。

## 场景和评测

[场景库与批量评测](benchmark.md)由 scenarios 下的数据驱动。apa.scenarios.catalog 负责展开和校验，apps.benchmark 管理套件会话，runtime.mission.Mission 复用同一控制流程。地图配置、传感器标定和算法配置各自独立。adapters.crossing 只注入干预，不给规划器提供行人真值。evaluation.benchmark 读取运行证据和参考标注，evaluation.dashboard 输出离线页面。地图替换只改变场景数据，新增任务类型还需定义执行逻辑和评分条件。

### 可替换的车位边界估计

StripeDetector、SlotTracker 和 Occupancy 输出逐帧候选。perception.refine.estimate 对齐末段历史，robust 通过 perception.boundaries.edge_observations 在同帧图像测量边界，基础分支使用跟踪角点。两种方法共用 fit，每个车位只构建一次矩形。增强候选包含 edge_frames，证据充分时增加 edge_risk_m，顺序为侧边、入口、底线，单位米。风险代价权重由规划调用端提供。planning.online.risk_goal 调整后轴目标和几何余量。evaluation.paired 复用同一估计接口，人工参考仅在事后匹配。
