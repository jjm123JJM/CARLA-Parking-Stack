# V1.0 传感器与通信时序

## 运行与对照

在项目根目录使用 carla 环境。第一条独立运行，后三条需要空闲的 CARLA 0.9.16，加载 Town05_Opt。

```powershell
python -m apa.apps.diagnose sensors
python -m apa.apps.benchmark --suite nearfield
python -m apa.apps.benchmark --suite coverage
python -m apa.apps.benchmark --suite coverage --rig surround
```

online 与 benchmark 共用 --rig。production 是开发配置名，当前融合能力见[建图与规划](fusion.md)，不能据此认定具备量产能力。

| --rig | 主雷达 | 近场与时序 | 批测目录示例 |
|---|---|---|---|
| production（默认） | 前向 120° | USS、消息总线 | coverage-production-robust |
| surround | 原全向 | USS、消息总线 | coverage-surround-robust |
| roof | 原全向 | 原同步链路 | coverage-robust |
| dense | 原全向 | 原四颗补盲与证据融合 | nearfield-robust（nearfield 套件） |

三个入口统一使用 --rig，默认 production。历史报告复现请显式指定 --rig roof 或 --rig dense。单次结果仍在 results/online。批测在 results/benchmarks，每种配置独立保留最新结果。

## 从物理采样到控制

1. [前向雷达](../config/forward.json)在车体原点前 0.45 m、高 1.58 m，垂直 −15° 至 +10°，128 线，最远 100 m。配置噪声与丢点。实测在 50 ms 步长下直接使用 10 Hz 旋转会交替产生左右半幅，因此引擎每步生成整幅，隔步发布一次。每幅理论 153600 条射线，发布上限每秒 153.6 万条，实际有效点更少。该模型不模拟扫描期间的运动畸变。平地近端约 5.9 m，车侧和车后没有直接覆盖。
2. [12 个探头](../config/ultrasonic.json)安装在前后保险杠各六处，车体坐标 x 前、y 右、z 上，单位米，偏航角单位度。四组轮询，每次三颗，每颗 5 Hz。引擎逐步生成几何交点，只有当组探头发射。[模拟适配器](../apa/adapters/live.py)借用 CARLA 语义射线的局部坐标及入射余弦，不读取类别或对象 ID。几何点不接入占用地图。
3. [回波模型](../apa/ultrasonic.py)采用 120° × 60° 的 25 × 9 离散波束。声速取 331.3 + 0.606T 米每秒，T 为摄氏温度。计算双程传播时间，按波束方向、入射角和距离衰减，在 120 微秒时间窗内叠加能量，取首个过阈时间窗，进行温度补偿、噪声和厘米量化。默认 20°C，最远 5 m，最长等待约 29.1 ms。可配置故障和同组串扰。入射余弦指数取 12 是平地杂波实验后的工程近似，斜面、细杆、低矮物仍可能漏检。未标定材料、多径及车身振动。
4. 输出仅含探头 ID、发射与接收时间、状态、可选距离和相对强度。小于 3 cm 报 blind，3 至 15 cm 下限前报 presence，其余状态为 range、no_echo、fault。缺失、故障、盲区、极近或距离不超过 20 cm 均抑制运动。no_echo 不提供空闲证据。该门限只做初步保护，未覆盖完整动态制动距离。
5. [进程内总线](../apa/runtime/transport.py)用仿真时间，按主题缓存、序号、到达时间和有效期处理消息，支持延迟、抖动、丢包、过期及迟到丢弃。[默认配置](../config/transport.json)关闭注入丢包与抖动。定位要求当步可用，异常时制动退出。雷达延迟 12 ms，相机在 GPU 图像齐套后增加 20 ms，USS 在回波就绪后增加 5 ms。控制只在 50 ms 步长边界取消息，因此 12 ms 延迟通常在下一步消费。仿真暂停时不累计墙钟耗时。
6. 雷达按采样帧查位姿，实时配对要求两路均未过期且同帧采样差不超过 1 ms。历史建图显式使用 historical=True，允许已到达的历史扫描，图像必须未过期且存在对应采样位姿。历史配对不会延长实时有效期。控制另查各主题新鲜度。规划关联地图版本与 0.5 s 有效期，换挡后及运动期间检查实时扫掠区与传感器状态，过期或地图改变后要求同一规划编号、更新的位姿、传感器健康及扫掠区全部可通行，复核后才续期。尚未模拟执行器通信链路。transport.json 中每行外层时间为消费步，sample 和 arrival 为采样和模拟到达时间，USS 另有 receive_s。末步在途消息不强行交付。

已有以下三批记录时，使用 `python -m apa.apps.diagnose sensors --audit nearfield-production-robust coverage-production-robust coverage-surround-robust` 同时核对时间因果和同帧配对。此命令回放已交付消息的元数据，不重新执行感知算法。

## 融合接入前的结果及边界

Town05_Opt 静止、偏航、指定占用位及 8 m 行驶历史共四次主线运行，均匹配到点击目标，目标占用均为 unknown，终态 NO_TARGET，按原规则四次均未通过。占用位未被明确识别，因此也不计正确拒绝。8 m 对照改用 surround 后通过，扫掠区出现一个近期障碍格，停车并重规划一次后泊入。对照同时改变雷达视场、安装、采样密度及频率，不能单独归因于视场。五次均无碰撞，前四次没有执行泊入。

解析靶标结果见 results/diagnostics/sensors/report.json。各条件在固定几何下重复加入测距噪声，不能代表跨场景检出率。后续融合实验仍保留未知区域，最新同名批测已覆盖原记录。
