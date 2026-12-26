# 组件与材料来源

项目保持私有。以下为当前依赖与展示材料的来源记录，组件版本见[约束文件](../requirements/constraints-py310.txt)。本仓库不分发仿真器安装包、第三方 wheel 或地图资源包。

| 组件 | 用途与核对入口 |
| --- | --- |
| [CARLA](https://github.com/carla-simulator/carla) | 服务端、可选 Python 客户端、Town05_Opt 及车载传感器。地图、模型、素材与客户端分别核查来源。 |
| [NumPy](https://github.com/numpy/numpy) | 数组、位姿变换与栅格计算 |
| [OpenCV Python](https://github.com/opencv/opencv-python) | 投影、标线处理、图像与视频输出 |
| [SciPy](https://github.com/scipy/scipy) | 曲率和路径段优化 |
| [rsplan](https://github.com/builtrobotics/rsplan) | Reeds–Shepp 连接，使用 1.0.10 的内部枚举接口，升级前验证方向、段长和端点 |

## 展示材料

- 架构图由本项目调用关系整理。安装图依据 [RGB 标定参数](../config/sensors/body.json)、[雷达配置](../config/occupancy.json) 和 [Live](../apa/adapters/live.py) 绘制。示意箭头表示朝向，视场角以表格为准。
- parking_demo.gif 来自本地 online/online.mp4，使用 FFmpeg 加速、抽帧和调色板转换。FFmpeg 仅用于制作展示材料。
- surround_bev.png 来自 town05_parking/body/fused.png。parking_detection.png、occupancy_grid.png、path_planning.png 分别来自 slots、occupancy、parking 的 preview.png。均为已有仿真输出。
- 原生场景独立标注见 [town05_slots.json](../scenarios/maps/town05_slots.json)，仅用于事后评分。RoadRunner 示例没有附带真实地图。

对外分发前，逐项复核具体版本附带的通知、依赖和素材使用范围，尤其是仿真渲染中的地图、车辆和标识。工程管理参考来源列在[开发规范](../CONTRIBUTING.md)。此清单不代表已完成第三方权利审核。
