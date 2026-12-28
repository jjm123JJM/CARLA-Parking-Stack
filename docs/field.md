# 首轮实验留下的问题

[文档中心](README.md) · [历史实验](results.md) · [最终结论](v1-summary.md)

[48 次结果](results.md)使用原全向激光雷达。初始航向 +3° 时，控制跟踪误差小仍可能停偏，必须独立评价参考车位。横向扰动后，少量未知格即可改变扫掠结论，因此分开检查观测覆盖、可行空间和规划失败。阻挡实验还应检查干预是否真的触发。

本地 results/diagnostics/history 保留 runs.csv、summary.json、labels.json、map_stress.json。crossing.png 来自 native-robust 的 crossing_01，parked.png 来自 offsets-robust 的 yaw_plus_01，展示已停入但评价失败的例子。48 个会话、1,235 个关键帧的原始批次已清理，不能重建数据集或逐帧复算。

当前用 [场景库](benchmark.md) 定向验证。需要同步观测时才加 `--collect`。同一批次重跑将替换对应输出。不要把历史通过率作为当前版本回归要求。
