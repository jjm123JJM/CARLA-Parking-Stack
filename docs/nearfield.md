# 静止启动与近场观测

[文档中心](README.md) · [静止启动示例](quickstart.md) · [覆盖与试算](activation.md)

前向激光雷达无法直接覆盖车侧与车后。早期四颗补盲雷达用于研究覆盖对规划的影响，密集点云不能代表超声波的能力。现用[四环视、前向雷达和十二个超声波探头](sensors.md)，[融合层](fusion.md)保留未知与遮挡，短标线只能支持占用拒绝。

在空闲的 CARLA 上运行 `python -m apa.apps.benchmark --suite nearfield`。stationary 与 tilted 检查不同初始朝向下的泊入。occupied 要求正确匹配并识别占用，漏检或规划失败不能替代正确拒绝。另见[定位闭环](localization.md)。
