# 局部里程计与 GNSS 退化

[文档中心](README.md) · [观测时序](sensors.md) · [E05 失锁结果](v1-summary.md)

V1.0 使用本页的局部估计链路。轮速实验基于仿真数据，未测量实车编码器精度。

## 使用

生产传感器配置 production 采用 [五状态 EKF](../apa/odometry.py)。单次和批量共享 [定位参数](../config/localization.json) 和运行内核。

在空闲的 CARLA 0.9.16 上从项目根目录运行。每次单例会替换对应定位条件的 results/online、online-outage 或 online-multipath。批量退化实验带独立后缀。使用单场景入口运行正常组可避免覆盖同名融合批次。

~~~powershell
carla-parking run --suite nearfield --case stationary
carla-parking run --suite nearfield --case stationary --localization outage
carla-parking run --suite nearfield --case stationary --localization multipath
python -m apa.apps.benchmark --suite coverage --localization outage
carla-parking run --suite coverage --case partial
$env:APA_REQUIRE_REPLAY=1
python -m unittest discover -s tests -v
~~~

## 观测与误差

1. [Live](../apa/adapters/live.py) 在每个同步步读取两后轮转动角和两前轮转向角。前进时轮转角减小，按最短角差乘以物理轮半径再除以 0.05 s 得到有符号轮速。要求相邻帧小于半圈。转向取前轮均值。数据来自仿真车轮接口，未模拟实车编码器量化、CAN 延迟和独立丢包。nav 报文按 IMU 时钟携带原始 GNSS、IMU 和底盘样本，原始 GNSS 可以缺报。关键帧采集仍保留原始传感器观测，滤波器实际使用的降频数据见 telemetry.json。
2. [接收机](../apa/adapters/projection.py) 在地图局部基上投影，每四帧采样一次，叠加每轴标准差 2.5 cm 的独立高斯噪声，固定种子 73。这是高精度定位假设。第 4 秒至第 22 秒前，outage 隐去位置，multipath 在平面叠加 (2, −1) m 偏移。只模拟持续大偏差。初始帧必须有有效 GNSS。静止启动的前两帧不积分加速度，第 3 至 18 帧估计水平重力分量。依赖局部坡度近似不变，罗盘仍使用原生理想观测。
3. 状态为车身原点平面位置、航向和车体系纵横速度。陀螺仪给出角增量，默认转角预测权重为零，转角仍记录用于底盘诊断。先把速度转入新车体系，再用双轴加速度更新速度和位置。轮速与预测速度一致才校正纵向速度，连续三帧近零轮速、低转速和低加速度才允许零速校正。后轴侧向速度近零提供弱约束。角度残差按最短角计算。运动轮速标准差设为 0.06 m/s，后轴横向约束标准差为 0.10 m/s。二维 GNSS 创新平方马氏距离大于 9.21 时拒绝更新。缺测后首次通过门控时，在测量噪声上叠加预测位置协方差，避免首点主导位置。后续按正常权重融合。该设置基于本地回放，未做实车统计标定。状态协方差按 F P Fᵀ + Q 预测，校正使用 Joseph 形式。
4. 对每个车角计算位置协方差 J P Jᵀ，其中 J 为平移与旋转对该点位置的雅可比。最大主轴标准差超过 0.15 m 时禁止继续驱动，复用现有制动、等待和重规划流程。该阈值未经实车标定。绝对车角标准差不能代表相对车位净空，还缺少车位与自车的联合协方差。未做概率标定或逐栅格误差传播。
5. 建图、车位关联和控制使用同一估计位姿。telemetry.json 的 log[].localization 含测量、更新状态、速度、5×5 协方差及车角标准差。truth 单独用于评分。位置 P95 是车身原点的绝对定位误差分位值，终点位置是相对规划起点计算的后轴目标误差，两者含义不同。

## 研究动因

标定前的五次试验中，运动轮速校正仅约 2 至 12 帧，8 m 失锁组检测余量 7.45 cm，未通过。该组结果用于分析低速轮速观测不足时的定位误差。

## 低速轮速专项

[CARLA 0.9.16 车辆源码](https://github.com/carla-simulator/carla/blob/0.9.16/Unreal/CarlaUE4/Plugins/Carla/Source/Carla/Vehicle/CarlaWheeledVehicle.cpp)中，启用物理时 GetWheelPitchAngle 读取轮子旋转角，遥测 omega 读取 PhysX 角速度。[PhysX 4.1 的 integrateWheelRotationAngles](https://github.com/NVIDIAGameWorks/PhysX/blob/4.1/physx/source/physxvehicle/src/PxVehicleUpdate.cpp) 描述了低速数值问题以及无驱动、无制动且接地时的滚动速度混合。此源码是机理参考，未验证本机 UE 二进制的逐行实现。帧末角速度与区间平均转速的时间定义也不同。

[真实编码器研究](https://www.mdpi.com/1424-8220/21/2/577)讨论低速角速度分辨率。以假设每转 48 个计数、半径 0.37 m 为例，每个计数约 4.84 cm，0.1 m/s 时约 0.48 s 才到一个计数。在 50 ms 窗口内无计数不能推出车身静止。真实信号可考虑计数与脉冲间隔联合估计，本实验读取连续仿真轮角，未模拟齿圈、丢脉冲或实车打滑分布。

### 对照、标定与限制

[专项工具](../apa/diagnostics/wheels.py)固定 50 ms 时钟，比较 5、10、16 子步。19 条试验每条 72 帧驱动、20 帧滑行、16 帧制动。真值为相邻帧车身位移投影至当帧纵轴再除以采样时间，仅用于离线标定和评分。固定倒挡油门 0.18 直行时，驱动段后轮平均速度 MAE 分别为 0.767、0.549、0.187 m/s，末帧车身速度绝对值分别为 0.029、0.229、0.691 m/s。16 子步下同段 omega 乘半径的 MAE 为 0.406 m/s，滑行段角差分 MAE 仅 0.005 m/s。动力学对积分精度敏感，仍存在共同偏差。相同指令的轨迹也会变化，不能据此把全部误差归因于传感器或真实轮胎滑移。

主线 production 采用 16 子步，每步上限 3.125 ms。标定只适用于当前 Model 3、当前物理设置和驱动工况。以 181 个直线倒挡样本拟合二次偏差，筛选条件为原始平均轮速幅值 0.56 至 1.20 m/s、相邻车身速度差小于 0.007 m/s。左右转弯各留 31 个同条件样本，MAE 分别从 0.1352、0.0653 降为 0.0030、0.0037 m/s。离线筛选使用参考加速度，在线没有这个信息，不能把该精度当成实际闭环精度。

运行中以横摆角速度乘轮距解释左右轮速差，剩余差值超过 0.12 m/s 时拒绝。制动、瞬态、蠕行和未标定驱动段由惯性传播与可用 GNSS 接续。滑行可用原始平均值，标定倒挡按 v = w + polyval(reverse_bias, −w) 修正。以控制指令近似驱动状态，未测真实扭矩。运动轮速至少间隔四帧，校正后仍需通过原 0.06 m/s 残差门限和创新检查。标定观测标准差取原值两倍。连续静止校正独立保留。日志 wheel_source 为工况，wheel_used 为更新是否发生，rolling_updates 单独统计运动校正。

物理步长改变后，历史采集按旧逻辑行驶到目标距离才开始制动，8 m 的两次停车估计距离为 8.34 和 8.40 m，均检出目标但路径受限。依据约 1.45 m/s 制动段约 0.33 m 的响应，采集结束前按 v²/(2a) 预留距离，a 取 3.2 m/s²，两次重测为 8.12 和 8.04 m。仅补偿采集停止位置，未修改泊入控制器或放宽评分条件。

### 闭环与同输入回放

下表来自轮速标定实验。两组 GNSS 失锁轨迹与[正式测试 E05](v1-summary.md)采用不同的运行记录，结果分开统计。 Town05_Opt 五次泊入均到达 PARKED，四次通过，均未记录碰撞。每种工况一次。位置 P95、检测和参考余量以 cm 计。关闭运动轮速仅在同一轨迹离线重估，保留静止约束。

| 工况 | 运动更新 | 关闭运动轮速 P95 | 融合 P95 | 检测 / 参考余量 | 重规划 | 判定 |
|---|---:|---:|---:|---:|---:|---|
| 静止正常 | 61 | 2.57 | 2.58 | 7.948 / 9.11 | 0 | FAIL |
| 静止失锁 | 38 | 12.14 | 5.07 | 11.10 / 13.95 | 1 | PASS |
| 静止持续偏移 | 38 | 12.14 | 5.07 | 11.16 / 13.88 | 1 | PASS |
| 8 m 正常 | 60 | 2.34 | 2.36 | 8.93 / 12.48 | 0 | PASS |
| 8 m 失锁 | 34 | 2.59 | 2.69 | 8.48 / 10.97 | 0 | PASS |

静止正常组检测余量低于 8 cm，参考余量通过。二者分别使用检测边界与独立标注，同一车身会得到不同余量。保留失败，不能仅凭差值判定标注、感知或控制哪一项有误。运动轮速改善了两个静止启动退化样例，8 m 失锁组略有恶化。额外的 occupied 拒绝验证匹配到 B08，未换挡，未移动，通过。

仅统计门控后使用标定观测的帧，原始轮速 MAE 为 0.108 至 0.123 m/s，修正后约 0.019 至 0.023 m/s。单次结果无法证明普遍增益。实验未覆盖真实编码器建模、在线偏差估计及实车协方差标定。

~~~powershell
python -m apa.apps.diagnose wheels
python -m apa.apps.diagnose wheels --closed-loop
python -m apa.apps.diagnose wheels --replay results/trials/wheel-stationary-nominal results/trials/wheel-stationary-outage results/trials/wheel-stationary-multipath results/trials/wheel-partial-nominal results/trials/wheel-partial-outage
~~~

第一条重测并拟合，生成 results/diagnostics/wheels/summary.json，不自动修改参数。第二条用现有配置运行五次闭环。第三条读取这五次记录并写入 results/diagnostics/wheel_replay.json。
