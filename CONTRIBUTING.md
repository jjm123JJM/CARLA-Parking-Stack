# 工程验证与记录规范

[文档中心](docs/README.md) · [版本说明](CHANGELOG.md)

本文记录 Windows V1.0 的工程验证方法。一般运行只需[安装指南](docs/quickstart.md)。

## 先确定影响范围

| 改动 | 至少提供的证据 | 不能由它推断的结论 |
| --- | --- | --- |
| 文档、目录、导入 | 链接与示例可用，干净环境能加载入口 | 仿真性能 |
| 标定、时间同步、IPM、初检、占用 | 帧号与坐标契约测试，同一输入回放受影响的上游，原生闭环 | 仅重放已检测框不能验证原始图像处理 |
| 边界、选位、规划 | 固定观测对比候选、拒绝原因、目标和耗时，再做闭环 | 同一目标不保证轨迹相同 |
| 控制、干预、会话 | 闭环检查轨迹、制动响应、碰撞、超时、清理 | 静态规划通过不能证明停车成功 |
| 场景、验收、默认方案 | 核对场景展开、阈值边界及分母，旧数据重新评分，列出变化与回退命令 | 评分改变不能归因于算法进步 |

## 三种验证环境

1. **无数据离线检查**。按 [README](README.md) 安装并运行测试。[工作流](.github/workflows/offline.yml)还会展开 native、offsets 和 rr_example 三个套件。无需 CARLA 和本地记录，缺少成对数据时允许跳过回放。RoadRunner 示例只检查配置。
2. **本地回放检查**。已有当前轮速闭环记录时，用以下命令核对定位、评分和通道约束。启用强制回放时也需要本地融合批次和驾驶员专项材料。

```powershell
$env:APA_REQUIRE_REPLAY = "1"
try {
    python -m unittest discover -s tests -v
    if ($LASTEXITCODE -ne 0) { throw "回归失败" }
} finally {
    Remove-Item Env:APA_REQUIRE_REPLAY
}
```
[回放测试](tests/test_architecture.py)使用当前记录。首轮 48 次仅留研究结论和精简证据。

3. **本地在线闭环**。根据改动风险选择实际场景。说明命令、样本、失败和未验证项。独立闭环与同输入离线分析分开解释。没有固定必跑或必须全通过的场景集。

## 交付和回退

- 在 [问题模板](.github/ISSUE_TEMPLATE/bug.yml) 记录第一个偏离预期的帧。修复先补能复现的测试。相同方法原处修复，独立对照共用接口和配置来源。
- [PR 模板](.github/pull_request_template.md) 记录提交号、工作区差异、命令、失败案例和未验证项。默认方案变动单独说明选择依据。不要同时放宽阈值。行为回退可显式选 `--variant baseline`，代码回退使用经过审核的 Git 变更。
- 交付前检查新增文件和暂存差异，确保包、配置、场景、测试和文档一起交付。结果、录像、个人笔记和环境文件留在本地。每个独立条件只保留最新一批。覆盖前把必要的指标摘要写入评审记录。

## 为什么这样组织

| 参考源码 | 适用于本项目的决策 |
| --- | --- |
| [Autoware Universe 差异构建](https://github.com/autowarefoundation/autoware_universe/blob/ca2ac55cd3c9f331bbdc0419b88bca56d3b46c00/.github/workflows/build-and-test-differential.yaml) | 按变更影响确定昂贵验证的范围。当前 Python 测试很快，每次全跑，暂不维护 ROS 包依赖矩阵。 |
| [ScenarioRunner 单测](https://github.com/carla-simulator/scenario_runner/blob/0790213876fd3bbde39c3aafc22f7004f8d069bc/.github/workflows/unit_test.yml) 与 [场景管理器](https://github.com/carla-simulator/scenario_runner/blob/0790213876fd3bbde39c3aafc22f7004f8d069bc/srunner/scenariomanager/scenario_manager.py) | 让普通检查脱离仿真实例，把场景结束、评价、超时与清理分开检查。沿用本项目现有适配器和记录，不在云端启动游戏。 |
| [PythonRobotics 贡献检查](https://github.com/AtsushiSakai/PythonRobotics/blob/ef64608ceb0012f2a0b3d532fddc80243e807cfa/.github/pull_request_template.md) 与 [Hybrid A* 测试](https://github.com/AtsushiSakai/PythonRobotics/blob/ef64608ceb0012f2a0b3d532fddc80243e807cfa/tests/test_hybrid_a_star.py) | 让示例能无界面执行，要求变更附测试、问题与文档。自动泊车还要核对数值、拒绝原因及安全停稳。 |

## 交付范围

源码、配置、场景、测试、文档、精选演示、依赖和工程管理文件构成项目主体。历史会话、学习笔记、个人配置和仿真器留在本机。工程复核应注明源码标识和本地差异、客户端与服务端版本、依赖、地图、硬件、场景重复数及失败记录。关键指标注明单位，并区分仿真时间和墙钟时间。

## 本地实验写入

以下约定针对开发采集与普通批测。独立八项复现按[运行指南](docs/quickstart.md)管理。

从源码根目录运行。单次与批测清单记录 Git HEAD、代码和配置摘要及开发目录改动状态。artifacts.json 逐文件登记相对路径。保留未登记文件，同名冲突中止发布。旧目录清单需要逐项核实文件归属后再更新。批次清理、完整性校验、评分及报告渲染在发布前完成。离线 --rescore 会临时复制登记文件，需要相应磁盘空间。普通批测的 driver 套件只支持列举，交互验证使用 python -m apa.apps.diagnose driver。
