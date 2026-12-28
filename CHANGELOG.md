# 版本记录

## 1.0.1

- 新增 `carla-parking` 和 `python -m apa` 命令，支持环境自检、自动泊车演示、驾驶员交互与单场景运行。
- 安装包包含配置文件和场景定义，支持从 ZIP 解压安装，无需 Git 或历史实验数据。
- `carla-parking evaluate` 可独立运行八个代表场景，生成 HTML、CSV 和 JSON 报告。
- 补充[演示与技术图解](docs/showcase.md)、[安装指南](docs/quickstart.md)和[模块索引](docs/README.md)。

## 1.0.0

- 实现环视车位检测、多传感器融合建图、定位、路径规划、轨迹跟踪及驾驶员接管。
- [八场景测试](docs/v1-summary.md)使用提交 `38f817e`。该版本的 Python 包元数据显示为 `0.1.0`，尚无统一命令行入口。
