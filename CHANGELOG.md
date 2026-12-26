# CARLA-Parking-Stack 变更记录

## 0.1.0 · 首个正式本地基线（未对外发布）

- 统一单次与批量任务的场景加载、运行会话、评价和结果管理。默认 robust，保留 baseline 对照。
- 将专项工具迁移到 `python -m apa.apps.diagnose`，见[迁移说明](docs/diagnostics.md)。在线命令和 `apa` 导入名保持不变。
- 发行包由 apa-surround 更名为 CARLA-Parking-Stack。建议在新环境中安装，避免同一环境存在两份提供 apa 的发行包。
- 增加固定依赖、离线检查、严格回放、实验报告和中英文入口。

当前无发布标签。变更按接口兼容性和验证证据归档，发布流程见[开发规范](CONTRIBUTING.md)。
