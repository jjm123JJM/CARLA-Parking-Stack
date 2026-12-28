# 安装、自检与场景复现

[文档中心](README.md) · [首页](../README.md) · [查看演示](showcase.md)

## 1. 准备两个独立目录

- **项目源码**。有仓库访问权限时，在包含本说明的代码页使用 Code → Download ZIP 并完整解压，或用该页复制的仓库地址克隆。收到源码压缩包也可直接解压，无需 Git。请选择带有 `apa/apps/cli.py` 的源码。冻结验收标签早于统一命令行工具。
- **仿真器**。从 [CARLA 0.9.16 官方发布页](https://github.com/carla-simulator/carla/releases/tag/0.9.16) 获取 Windows 版并解压。已安装相同版本可以复用。pip 安装的是 Python 客户端，服务端需要独立启动。
- **终端**。使用 Windows x64 和 Python 3.10。在文件管理器中打开项目根目录，在此打开 PowerShell。使用 Anaconda PowerShell Prompt 时，先用 `Set-Location` 切换到这个目录。运行以下检查应得到四个 True。

```powershell
Test-Path .\pyproject.toml
Test-Path .\apa\apps\cli.py
Test-Path .\config
Test-Path .\scenarios
```

## 2. 安装到独立环境

下面两种环境选一种。已有合适的独立环境可直接从安装依赖开始。

**Conda** 用户可在 Anaconda PowerShell Prompt 执行。

```powershell
conda create -n carla-parking python=3.10 -y
conda activate carla-parking
python -m pip install -c requirements/constraints-py310.txt -e ".[simulation]"
python -m pip check
carla-parking --version
```

安装后 `carla-parking --version` 应输出 `carla-parking 1.0.1`。若标识不符，先核对源码目录和当前 Python 环境。

**标准 Python** 用户可用 Windows Python 启动器创建虚拟环境。下列命令无需运行激活脚本。后文所有 `carla-parking` 都可换成 `.\.venv\Scripts\python.exe -m apa`。

```powershell
py -3.10 -m venv .venv
.\.venv\Scripts\python.exe -m pip install -c requirements/constraints-py310.txt -e ".[simulation]"
.\.venv\Scripts\python.exe -m pip check
.\.venv\Scripts\python.exe -m apa check --offline
```

### 安装方式与文件位置

详见 [pyproject.toml](../pyproject.toml)，[Windows Python 3.10 约束](../requirements/constraints-py310.txt)固定 NumPy、SciPy、OpenCV、rsplan 和可选 CARLA 客户端的验证版本。rsplan 1.0.10 使用内部接口，勿单独升级。交互界面需要 Python 的 Tk 支持及可见桌面。无需 ROS 2、MATLAB 或训练权重。

- 开发安装使用 `python -m pip install -c requirements/constraints-py310.txt -e ".[simulation]"`。更新入口、版本或依赖声明后重新执行。若只需离线测试，用 `-e .` 替代最后的安装目标。
- 普通安装可用 `python -m pip install -c requirements/constraints-py310.txt ".[simulation]"`。wheel 随包提供配置和场景。源码或可编辑安装直接读取仓库里的 config、scenarios，适合改参数。普通安装读取包内副本，修改仓库后需重装。
- 运行结果相对于**启动命令时的目录**保存。建议固定在一个可写工作目录，避免误读别的目录中同名实验。不要在 CARLA 安装目录运行。已安装后无需切回源码目录使用统一命令。
- `carla-parking --version` 查看版本。若命令不在 PATH，核对当前解释器，或用 `python -m apa --version`。在源码根目录可直接运行 `python -m apa check --offline`。

## 3. 先离线检查，再启动服务端

```powershell
carla-parking check --offline
```

当前配置应显示 **13 套场景、8 个复现条件** 和输出目录。若只想看算法和测试，可跳到本页的离线测试。

双击仿真器目录下的 `CarlaUE4.exe`，等待场景加载完成并保持窗口开启。无需手动换图，实际任务会加载 Town05_Opt，结束后可能停留在该地图。请先保存其他工作，勿与交通生成器或其他同步客户端共享实例。

```powershell
carla-parking check
```


`carla-parking check --offline` 检查基础依赖、场景、八项输入与结果目录写入能力，不访问 CARLA。Tk 缺少时给出提示。无历史实验数据也可以使用。

`carla-parking check` 额外检查客户端和服务端 0.9.16、本机 2000 端口连接、Town05_Opt 地图可用性以及当前世界是否空闲、异步。只读取模拟器状态。若提示存在其他车辆、传感器、行人或同步控制器，先结束对应任务，避免多个程序同时控制仿真。自检不保证 GPU 性能和闭环行为。

## 4. 跑通第一个场景

```powershell
carla-parking demo
```

静止观测、选位、前进调整与倒车均由程序完成。等待命令正常结束，再读取本次评分。

```powershell
Get-Content -Raw -Encoding UTF8 .\results\online\score.json | ConvertFrom-Json | Select-Object status,outcome,reason
```

预期看到 `PASS` 和 `PARKED`。同目录的 `online.mp4` 用于回看。若命令失败，请先检查终端错误和结果文件时间，目录里可能仍保留上次记录。

### 尝试其他任务

```powershell
carla-parking interactive
carla-parking scenarios
carla-parking run --suite geometry --case left
carla-parking run --suite obstruction --case crossing
carla-parking run --suite nearfield --case stationary --localization outage
```

逐条选择需要的命令。scenarios 只列出场景，其余任务需要在线运行。demo 对应 nearfield/stationary，interactive 对应 driver/choice 加 `--select user`。run 默认 native/crossing，可用 `--scenario` 代替 `--case`。rr_example 是模板，未附自建地图。查看 `carla-parking run --help` 获取参数。

普通单例的结果在 `results/online/`，交互结果在 `results/driver/`，非 nominal 定位会在目录名追加配置后缀。相同输出目录保留最新成功发布的一组记录。查看 score.json 了解独立评分，summary.json 查看事件，telemetry.json 复核轨迹。详见[调用链](runtime.md)。

## 复现八个代表场景

```powershell
carla-parking evaluate list
carla-parking evaluate
```

固定顺序为 A01、A05、A06、B01、C01、D04、D10、E05。每项一次，驾驶员指令由脚本触发。使用相同的采集和评分接口，复现批次不会写入 `results/acceptance/`，不要求 .git 和历史样本。查看 `results/reproduction/representative/report/index.html`、runs.csv 和 report.json。请区分拒绝、接管和预期泊入。条件不符合或未完成时命令返回非零。

| 需求 | 命令 |
|---|---|
| 从已有批次继续尚未开始的项目 | `carla-parking evaluate resume` |
| 从当前批次原始记录离线重新评分 | `carla-parking evaluate rescore` |
| 保留前一批，开启另一独立批次 | `carla-parking evaluate --name trial2` |

继续或复算指定批次时也要附加对应 `--name`。同名启动拒绝覆盖。续跑和复算核对版本、配置、依赖及会话身份；遇未完成或关键危险项停止在线调度，续跑不会重试已记录项目。离线复算不启动模拟器。开发诊断、完整研究矩阵和历史结论见[验收说明](acceptance.md)。

## 离线测试

在源码根目录执行 `python -m unittest discover -s tests -v`。部分历史回放需要本地证据，缺失时按需跳过。普通用户无需设置 APA_REQUIRE_REPLAY。Git 仓库记录提交和工作区状态，ZIP 或 wheel 不借用当前目录的 Git 元数据。新版记录使用 schema 2，按源码及资源的逻辑路径计算摘要并统一 CRLF/LF。旧版原始记录及摘要保持原样。

## 常见问题

| 现象 | 怎么检查 |
|---|---|
| 找不到约束文件或 pyproject.toml | 检查 ZIP 是否多套了一层目录。回到第一步核对四个路径 |
| 找不到命令或无法导入 carla | 用 `python -c "import sys; print(sys.executable)"` 核对解释器，重新激活安装时的环境，确认安装目标包含 `[simulation]` |
| 安装找不到匹配的 wheel | 核对 Windows 64 位 Python 3.10 及 pip 软件源。避免把其他 CARLA 版本的 egg 混入当前环境 |
| 离线通过，在线连接超时 | 等服务端完整加载，用 `Test-NetConnection 127.0.0.1 -Port 2000` 查看连通性。端口通也要核对在线自检报告的双方版本、地图和世界状态 |
| 提示同步模式或场景非空 | 结束原控制任务，必要时重新启动专用 CARLA，再运行自检 |
| 没有选位窗口 | demo 自动选位。使用 interactive，在桌面环境运行 `python -m tkinter` 验证 Tk 窗口可打开 |
| 批次已存在或续跑身份不一致 | 保留旧目录。核对启动目录、源码与环境，必要时用新的 `--name` 开始独立批次 |
| 泊入后仍然失败 | 先看 score.json 的 reason，再查目标匹配、两套车角余量、碰撞与清理记录。参阅[判据](acceptance.md) |
