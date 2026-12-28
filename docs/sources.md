# 组件与材料来源

[文档中心](README.md) · [展示图解](showcase.md)

[MIT 许可证](../LICENSE)适用于本项目的原创代码与配套文档。以下为当前依赖与展示材料的来源记录，组件版本见[约束文件](../requirements/constraints-py310.txt)。本仓库不分发仿真器安装包、第三方 wheel 或地图资源包。

| 组件 | 用途与核对入口 |
| --- | --- |
| [CARLA](https://github.com/carla-simulator/carla) | 服务端、可选 Python 客户端、Town05_Opt 及车载传感器。地图、模型、素材与客户端分别核查来源。 |
| [NumPy](https://github.com/numpy/numpy) | 数组、位姿变换与栅格计算 |
| [OpenCV Python](https://github.com/opencv/opencv-python) | 投影、标线处理、图像与视频输出 |
| [SciPy](https://github.com/scipy/scipy) | 曲率和路径段优化 |
| [rsplan](https://github.com/builtrobotics/rsplan) | Reeds–Shepp 连接，使用 1.0.10 的内部枚举接口，升级前验证方向、段长和端点 |

## 展示材料

运行环境为 [CARLA 0.9.16](https://github.com/carla-simulator/carla/tree/0.9.16)（CARLA 团队，Computer Vision Center 等），使用 Town05_Opt 原生场景和 Model 3。参见[上游许可说明](https://github.com/carla-simulator/carla/blob/0.9.16/README.md#licenses)。画面为本项目在模拟器中采集的输出，含裁剪、缩放、时间抽样、数据叠加及色彩编码。

- [架构图](assets/architecture.svg)依据实际任务调用关系绘制。[安装图](assets/sensor_layout.svg)使用 [RGB](../config/sensors/body.json)、[前向激光雷达](../config/forward.json)、[模拟超声](../config/ultrasonic.json) 和 [Live](../apa/adapters/live.py) 的车体坐标。安装点按比例，轮廓和射线长度为示意。
- [综合动图](assets/parking_demo.gif)和五张技术图使用 V1.0 正式 C01 的独立录像、BEV、规划快照及遥测。具体帧与绘图口径见[实测图解](showcase.md)。
- [驾驶员动图](assets/driver_hmi.gif)来自同配置的独立脚本点击任务。由实际 Tk Canvas 图元、文字及栅格图像重绘，拼接同次俯视录像。橙点提示操作位置，交互节点放慢。未录取个人桌面。
- 演示制作使用 Pillow、OpenCV、NumPy、Matplotlib 色表与 FFmpeg。图像处理工具不随项目分发，正常运行无需额外安装这些制作工具。
- 原生场景独立标注见 [town05_slots.json](../scenarios/maps/town05_slots.json)，用于场景核验和独立评分。RoadRunner 示例没有附带真实地图。

第三方组件、地图、车辆模型和标识适用各自的许可条款。

## 测试与代码审查参考

- [Autoware Universe 差异构建](https://github.com/autowarefoundation/autoware_universe/blob/ca2ac55cd3c9f331bbdc0419b88bca56d3b46c00/.github/workflows/build-and-test-differential.yaml)
- [ScenarioRunner 单测](https://github.com/carla-simulator/scenario_runner/blob/0790213876fd3bbde39c3aafc22f7004f8d069bc/.github/workflows/unit_test.yml) 与 [场景管理器](https://github.com/carla-simulator/scenario_runner/blob/0790213876fd3bbde39c3aafc22f7004f8d069bc/srunner/scenariomanager/scenario_manager.py)
- [PythonRobotics 贡献检查](https://github.com/AtsushiSakai/PythonRobotics/blob/ef64608ceb0012f2a0b3d532fddc80243e807cfa/.github/pull_request_template.md) 与 [Hybrid A* 测试](https://github.com/AtsushiSakai/PythonRobotics/blob/ef64608ceb0012f2a0b3d532fddc80243e807cfa/tests/test_hybrid_a_star.py)
