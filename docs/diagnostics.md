# 专项诊断手册

[文档中心](README.md) · [快速开始](quickstart.md) · [接口说明](architecture.md)

以下是独立模块的研究工具。先按各节采集输入，再运行依赖本地记录的回放。只想完成泊车时使用 `carla-parking demo`。

[驾驶员交互、控制权移交和停车评价](driver.md)

[静止启动与近场观测](nearfield.md)


[驾驶员停车后选位、地图观测覆盖和可行域实验](activation.md)


从[项目首页](../README.md)完成安装。以下命令在仓库根目录执行，在线采集需要独占 CARLA 实例。

[首轮问题记录](field.md)仅保留摘要。按需采集同步帧使用 benchmark --collect。

## 专项诊断与旧命令迁移

早期行驶与占用实验原始序列已清理。需要重新生成时先运行 drive 和 occupancy --capture，再按下文顺序生成各自的派生结果。

运行 `python -m apa.apps.diagnose --help` 列出专项工具。原 `python -m apa.apps.<工具名>` 统一改为 `python -m apa.apps.diagnose <工具名>`，工具参数不变。原模块路径不再提供转发。单次在线任务和批测无需先做这些实验。

| 任务 | 子命令 | 用途 |
| --- | --- | --- |
| 标定与采集 | single、surround、town05、scout、turning | 单相机与环视诊断、地图勘察和车辆转向测量 |
| 序列回放 | drive、slots、occupancy | 直行采集与回放、纯视觉跟踪和多传感器占用 |
| 专项验证 | parking、compare、closed_loop | 解析可行性、同目标规划对照、静态地图跟踪 |

### 固定车位诊断

启动独立的 CARLA 实例，使用 127.0.0.1:2000。Town05 命令会在需要时切换到 Town05_Opt，实验后保留该地图。请勿与其他仿真任务共用实例。每次采集一个同步帧，临时使用 0.05 秒固定步长，结束后释放车辆与相机并恢复世界设置和天气。

```powershell
python -m apa.apps.diagnose town05
python -m apa.apps.diagnose town05
python -m apa.evaluation.town05
```

第二次采集覆盖第一次图像，仅留同配置上次位姿供比较。第三条命令验证当前结果，首次采集也能验证，缺少对照时 repeat_checked 为 false。输出位于 `results/town05_parking/latest/`。查看 `camera_views.png`、`fused.png`、`coverage.png`、`fusion_report.json` 和评估生成的 `evaluation_slots_overlay.png`。人工参考框只用于评估。汇总见 `validation_summary.json`。

已有记录可直接回放，无需启动服务端。默认原地更新派生图，之后需重新运行评估。单路按俯仰角和出生点、四路道路按出生点、固定停车场按场景覆盖保存。

```powershell
python -m apa.apps.diagnose surround --replay results/town05_parking/latest
```

| 其他命令 | 用途 |
| --- | --- |
| `python -m apa.apps.diagnose surround --spawn-index 0` | 当前地图道路出生点四路采集 |
| `python -m apa.apps.diagnose single --pitch -25` | 单路 IPM 诊断 |
| `python -m apa.apps.diagnose scout --x -10 --y -32 --height 35 --name town05_parking_detail` | 在 Town05 上独立俯视勘察，供人工评估 |
| `python -m apa.evaluation.surround results/surround_bev/spawn0` | 基线融合回放一致性和掩码检查 |
| `python -m apa.evaluation.single` | 单路当前结果检查 |

## 采集诊断的配置与切换

编辑 [config/system.json](../config/system.json) 或通过 `--config` 指定同结构文件。四路采集和 Town05 支持该参数。未指定配置时，回放沿用已发布的配置。若修改默认文件后要用于已有记录，显式指定它。评估自动读取结果中的算法和版本。

```powershell
python -m apa.apps.diagnose surround --replay results/town05_parking/latest --config config/system.json
python -m apa.evaluation.town05
```

- `fusion.algorithm` 可选 `ipm`（默认加权）或 `nearest`（最近相机对照）。
- `fusion.ground` 可选 `simulator`（默认仿真辅助）或 `local`（车体标定和局部水平面）。local 采集不查询射线。没有射线记录时不能反向切换到 simulator。
- `fusion.grid` 默认 500×500、0.04 m/像素。改为 200×200、0.10 m/像素仍覆盖 20 m 见方的地面。
- 同一目录只发布一套结果。独立对照可追加 `--output results/town05_parking/nearest`，再运行 `python -m apa.evaluation.town05 results/town05_parking/nearest`。禁止并发覆盖同一目录。

## 车身附近的相机安装实验

默认基线保持不变。以下命令运行独立的 local 实验。前后相机 1280×720、140°，左右相机 1536×1152、145°。位置来自仿真包围盒估计，未使用量产标定。

```powershell
python -m apa.apps.diagnose town05 --config config/body.json --output results/town05_parking/body
python -m apa.evaluation.town05 results/town05_parking/body
python -m apa.evaluation.robustness results/town05_parking/body
```

同配置重复采集两次后再评估可比较落地位置。validation.json 包含车外 1 m 内的投影覆盖和盲区面积。robustness.json 记录保持原图不变时各路共同高度、俯仰偏差造成的标线距离，以及缺路和时间错位拒绝结果。[配置和外部图像接口](architecture.md#传感器与车辆参考系)。

## 低速行驶中的四路 BEV

启动独占的 CARLA 服务，保持异步、无其他活动车辆或行人。在线命令会按需切换到 Town05_Opt，结束后恢复天气和仿真设置，地图保持 Town05_Opt。

```powershell
python -m apa.apps.diagnose drive
```

一次完成起步、直行、制动、四路采集与离线评估。车辆与相机使用 config/body.json，行程和扰动参数见 config/drive.json。results/drive 保存当前原图、位姿和标定。results/drive_metrics 输出 drive.mp4、offsets.png、frames.csv 和 summary.json。

已有序列时运行 `python -m apa.apps.diagnose drive --replay`，无需启动 CARLA。回放使用采集时保存的配置，更新评估结果。

## 垂直车位检测与跟踪

在生成 results/drive 后运行 `python -m apa.apps.diagnose slots`。无需启动 CARLA。更换采集序列后重新执行命令，按 tracks.json 的 session 核对数据来源。

- results/slots/slots.mp4 和 preview.png 显示原始 BEV 与检测结果。蓝点为入口，绿色表示标线证据分数至少 0.70，橙色表示低于该值。所有候选的占用状态均为未知。
- tracks.json 保存车体坐标下逐帧几何及跟踪编号。matches.json 和 summary.json 单独记录参考车位匹配和评分。人工标注仅覆盖部分车位，不能据此计算全场精确率。
- [检测参数](../config/slots.json)和[输入输出约定](architecture.md#垂直车位检测与跟踪)。

## 车位占用、障碍物与局部地图

使用独占空闲的异步 CARLA 实例。首次执行 `python -m apa.apps.diagnose occupancy --capture`，按需切换到 Town05_Opt，保留地图并恢复天气和仿真设置。独立保存同步序列至 results/occupancy_input，不覆盖纯视觉实验。后续执行 `python -m apa.apps.diagnose occupancy` 离线重算。只采集可用 --capture-only，此时应按 session 核对旧报告。

[配置](../config/occupancy.json) · [模型和输出](architecture.md#局部占用地图)。results/occupancy 下的 occupancy.mp4 和 preview.png 左侧为车位状态，右侧为同帧激光雷达栅格。绿框空闲、红框占用、橙框未知。空闲是当前传感器条件下的估计，不能直接作为泊车执行许可。

## 目标选择和倒车可行性

完成占用回放后，在项目根目录运行 `python -m apa.apps.diagnose parking`。无需 CARLA。读取 results/occupancy 的逐帧车位和栅格，分别对单帧和静态历史地图进行试算。结果在 results/parking 下。

- decisions.json 提供各车位筛选原因、后轴目标和分段运动参数。candidate_id 是几何候选，target_id 只代表通过当前地图检查的目标。两者均不可直接用于执行。
- summary.json 汇总拒绝原因、可用时的独立标注复核及位移误差。history.npy 是车体坐标系历史栅格。最后一帧有候选时，preview.png 与 maneuver.mp4 对照同一路径在两幅地图中的覆盖。动画按采样点播放，不代表控制速度。
- [参数](../config/parking.json) · [运动与碰撞约定](architecture.md#泊车决策与几何试算)。可选的 `python -m apa.apps.diagnose turning` 仅用于独占的空闲异步 CARLA 实例，按需切换至 Town05_Opt，运行四次短距离满舵试验，结果在 results/turning。

## 定位优化与规划对比

依次完成占用回放与几何试算后，运行 `python -m apa.apps.diagnose compare`。无需连接 CARLA，必须保留同一会话的 occupancy_input、occupancy 与 parking。配置见 [search.json](../config/search.json)。

[方法与限制](architecture.md#定位优化与规划对比)。results/comparison 内 runs.json 保存定位结果、逐目标路径和合成测试，localization.json 保存人工参考误差，summary.json 为汇总。当前数据还生成 preview.png 和 comparison.mp4，按归一化路径进度播放。左侧画出被拒绝的最小半径模板，右侧为搜索结果。路径只用于离线分析。

## CARLA 泊车闭环验证

先运行 `python -m apa.apps.benchmark --suite nearfield` 生成静止任务的实测计划。启动独占、空闲、异步的 CARLA 服务后执行 `python -m apa.apps.diagnose closed_loop`。程序按需切换到 Town05_Opt，在同一个静态场景执行标准起点和左右各偏移 5 cm 的三个实验。恢复天气和时钟，地图保持 Town05_Opt。

使用同一静止任务的冻结地图与已下发轨迹，按原场景重新生成邻车。CARLA 提供实时位姿和速度。俯视相机只录制标准组。未在线重做感知、定位或动态避障。只适用于该仿真场景。

[实验参数](../config/tracking.json) · [算法和验收](architecture.md#静态地图闭环跟踪)。results/closed_loop 包含 closed_loop.mp4、parked.png、tracking.png、summary.json、log.json、trajectory.json、grid.npz 和两组偏移试验日志。

在线控制诊断见[规划与跟踪](tracking.md)。`python -m apa.apps.diagnose tracking` 离线复核当前主线配置、评分、几何路径、曲率与速度，包括重规划。加 `--repeat` 会重新执行两次静止和一次失锁。加 `--actuator` 单独运行五条阶跃标定。

## 适用范围

静止车辆和低速直行、近似平坦地面、CARLA 原生针孔 RGB。高位采集诊断默认使用仿真位姿、车身包围盒和射线地面采样。在线任务使用局部平面和无噪声定位。车身以外的立体物体会拉伸或遮挡地面，覆盖率不能用于推断车位空闲。未验证实时性能或实车部署。

详见[架构与模块替换](architecture.md)、[在线场景配置](../scenarios/suites/native.json)和[静态采集配置](../config/town05_parking.json)。

motion 首次规划复核与起点扰动试算用 `python -m apa.apps.diagnose aisle`，需先生成 motion-production-robust 批次。详见[受限通道](aisle.md)。
