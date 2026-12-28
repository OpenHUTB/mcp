# Town10HD VLN

**第一次用 MCP 网页？** 打开[中文用户手册](../docs/vln/用户使用手册.md)，从预览地图开始，按图完成「文化中心正门」地图直达和「文澜喷泉」视觉导航。两个示例均无需云端密钥。

用中文描述在 Town10HD 搜索地标，识别后用 RGB-D 定位并连续接近。CLI 和 MCP 共用同一个任务入口。相关设计见 [VLN 技术路线](Town10HD-VLN技术路线.md)。

## 许可与引用

MCP-VLN 的原创源代码采用 [Apache License 2.0](LICENSE)（`Apache-2.0`）。

模型权重、场景资产和第三方软件各自适用相应条款。分发集成了 YOLO 或 CLIP 的程序时，请核对 AGPL 的适用范围。MobileCLIP2-B 的上游模型条款限非商业科研用途。详见[第三方声明](THIRD_PARTY_NOTICES.md)。

论文或报告中引用本软件时，请使用 [CITATION.cff](CITATION.cff) 中的署名和仓库地址，并注明所用提交。使用专项模型时请另记 [Town10HD v1](../docs/vln/Town10HD-model.md)。

## 与 HUTB 集成

本目录基于 [MASPV/MCP-VLN 的公开版本](https://github.com/MASPV/MCP-VLN/tree/0593073f695a8f41ff7b4d5e3b1bee4e3f9935fb) 集成，随 MCP 一起发布。网页和 MCP 工具共用导航任务管理代码，飞行与视觉推理使用独立的 Python 工作进程。也可在本目录单独运行 CLI。使用 Town10HD 的 AIR 模式，启动时可附加 `--settings "<绝对路径>\settings-vln-camera.json"`，使用 SimpleFlight 和 1280 × 960 相机。请安装与仿真器匹配的 CARLA 客户端。可以设置 `VLN_MODELS_DIR` 指向现有模型目录，`CARLA_CACHE_DIR` 指向可写缓存。权重、密钥、仿真器和飞行记录均不随源码发布。

## 安装与检查

使用 Windows x64、Python 3.10，视觉版另需 Git。双击 MCP 根目录的 `install_vln.bat` 可选择地图、CPU 或 NVIDIA 版。**本页命令均在 MCP 的 `vln/` 目录执行**。安装脚本创建隔离环境 `vln/.venv`，默认从 `../hutb/PythonAPI/carla/dist` 安装配套的 HUTB wheel（内含 CARLA 和 AirSim），不会下载仿真器。独立使用时用 `--hutb "实际的仿真器根目录"` 指定位置。需要特定 CUDA 版本时用 `--torch-index-url` 指定对应的 PyTorch 软件源。安装旧版 msgpack 依赖时可能需要 MSVC C++ 构建工具。

> **下载前请注意**　默认安装包含 MobileCLIP2-B。Apple 的模型条款限非商业科研用途，排除产品开发和商业服务。请先查看[原始条款](licenses/Apple-MobileCLIP.txt)。仅需地图直达时，给第一条命令加 `--map-only`。

```powershell
py -3.10 install.py
py -3.10 install.py --check
```

新建地图环境无需视觉库。运行 `py -3.10 install.py --profile cpu`（默认）或 `--profile gpu` 可升级。用 `--check` 离线检查上次安装的类型，`--repair` 补装缺失依赖和修复模型，`--source-dir` 指定离线权重来源。旧参数 `--skip-models` 仅跳过模型，保留视觉依赖。已有环境可用 `py -3.10 install.py --check --venv "已有环境目录"` 检查包导入、地图文件和模型校验值。检查不会启动仿真器。若使用外部客户端，在当前 PowerShell 的 `PYTHONPATH` 中加入同时包含 `carla` 和 `airsim` 的目录。MCP 网页启动的工作进程可单独设置 `VLN_PYTHONPATH`。

用 `VLN_CARLA_PORT` 指定非默认 CARLA 端口。同一系统用户下，新版 CLI、VLN 工作进程和启用了内置导航的 MCP 共享本机 SimpleFlight 的控制锁，跨项目目录生效。任务状态、取消请求和日志仍按项目目录保存。同一目录的服务重启后可通过任务 ID 查询或取消仍在运行的任务。进度损坏时显示恢复中，进程已退出且无结果时返回 `worker_exited`，结果损坏时返回 `invalid_result`。这些状态都不表示成功到达。起飞阶段取消会先完成垂直起飞，再刹停并确认悬停。若返回 `insufficient_clearance`，请检查起飞路径和机体下方净空，必要时重置无人机。

### 导航环境检查

启动 Town10HD AIR 后，可在 `vln/` 目录用实际飞行环境检查。地图直达不依赖视觉模型。第二条命令还会验证模型文件和实时 RGB、深度图。检查不解锁无人机、不调整相机、不向云端发送数据。

```powershell
.\.venv\Scripts\python.exe -X utf8 main/readiness.py --mode map_only
.\.venv\Scripts\python.exe -X utf8 main/readiness.py --mode open
```

MCP 提交任务前会自动执行对应模式的检查。服务使用工作进程的 Python 和环境变量，检查失败或超时不会入队。视觉检查只接受仓库登记的模型校验值，专项权重可省略。检查不运行模型推理，不验证云端密钥额度。RGB 应为 1280 × 960，深度图按实际尺寸校验。

### 地图和模型

[地名详图](map_data/Town10HD_澄湾城区地名详图.png) 和 [建筑门牌图](map_data/Town10HD_澄湾城区建筑门牌图.png) 与 [地点目录](map_data/Town10HD.json) 直接随仓库提供。地图坐标、模型来源和第三方使用条款入口见[资源说明](RESOURCES.md)。

脚本从 [Ultralytics v8.4.0](https://github.com/ultralytics/assets/releases/tag/v8.4.0) 获取 `yoloe-26s-seg.pt` 和 `mobileclip2_b.ts`，从 [Town10HD v1](https://github.com/MASPV/MCP-VLN/releases/tag/town10hd-v1) 获取可选的 14 类专项权重。总计约 290 MB，默认存入 `Models`。支持 `VLN_MODELS_DIR` 或 `--dir`。已有文件校验通过后跳过，校验失败时保留原文件，显式加 `--repair` 才会在新文件校验成功后替换。

```powershell
py -3.10 download_models.py
py -3.10 download_models.py --check
# 离线导入，路径替换为存放三个文件的目录
py -3.10 download_models.py --source-dir ".\offline"
```

只装通用模型时，先用 `install.py --skip-models` 安装依赖，再用 `download_models.py --no-specialist` 下载、`download_models.py --no-specialist --check` 校验，运行 CLI 时也加 `--no-specialist`。显式执行 `install.py --profile cpu --check` 或 `--profile gpu --check` 会要求三个文件齐全。

## Town10HD 专项检测

`Models/town10hd-yolo26n-14class.pt` 是本项目在 Town10HD 场景上训练的 14 类 YOLO26n 权重。喷泉、栈桥和明确要求篮球场的任务优先使用专项检测，未检出时使用 YOLOE 补漏。需要确认视觉属性时，可使用 YOLOE 分割或云端复核。检测框和掩膜仍须结合机载深度才能生成靠近位置。可用 `--no-specialist` 做仅 YOLOE 的对照。

长青里球场（`T10-P19`）在这批训练数据中标为篮球场。明确搜索足球场时使用 YOLOE，并要求视觉复核确认球门或足球场专属标线。这类任务不会仅凭通用球场类别优先搜索长青里，也不会仅凭绿色和浅色线条锁定目标。

长青里篮球场任务可以在一次清晰观测后开始靠近。专项检测须与场内标线、同帧深度定位和地点坐标一致。较早的云端不确定结果只影响仍然难判的观测。`result.json` 的 `first_detection.confirmation` 会记录锁定依据。

验证使用同一 Town10HD 场景的 85 张验证图。按 IoU ≥ 0.50 比对，置信度 0.55 时喷泉正确检出 6/6，未匹配框 0 个，篮球场正确检出 2/10，未匹配框 1 个。栈桥在置信度 0.25 时正确检出 5/12，未匹配框 1 个。专项框为篮球场和栈桥提供候选，后续仍要进行视觉复核。

## 命令行

在 CarlaAir 的 Town10HD 异步模式启动仿真。CARLA 默认监听 2000，AirSim 默认监听 41451，车辆名为 `SimpleFlight`。

命令行默认使用 `open` 模式。需要直接飞往地图地点时，使用 `--mode map_only`。

```powershell
# 默认模式，解析中文描述并按需复核
& '.\.venv\Scripts\python.exe' main\main.py --instruction '找一个带浅色边线的绿色球场，在距目标表面30米处悬停'

# 固定测试描述，纯本地。提前停止观察时会返回 search_incomplete
& '.\.venv\Scripts\python.exe' main\main.py --mode open --target court --instruction '测试绿色球场' --cloud-budget 0 --max-viewpoints 2 --no-preview

# 按地图坐标直达文化中心正门
& '.\.venv\Scripts\python.exe' main\main.py --mode map_only --map-prior T10-P11 --standoff 30
```

`--target court|pier|fountain` 用固定视觉描述做可复现实验，自然语言入口会提取目标和属性。无有效百炼配置时可用固定描述和 `--cloud-budget 0` 运行本地测试。自然语言与云端复核读取 `DASHSCOPE_API_KEY`，或沿用现有 Windows 用户加密配置。云端不确定和失败的候选记入报告，搜索继续。

## 使用 Town10HD 地点数据

项目内的 [Town10HD 地点目录](map_data/Town10HD.json) 有 96 条地点记录。开放搜索先在本地匹配指令中的地名、别名、地址、编号或目标类别。例如「带浅色边线的绿色球场」会匹配到长青里球场。本地没有唯一结果时，再用百炼文本模型判断同音错字、俗称或地址描述。模型只接收地点文本和编号，候选必须来自地图目录，程序根据编号读取本地坐标。模型也无法确定时，继续按几何网格搜索。

唯一匹配时优先飞往附近观察点并朝地点取景。目标锁定和悬停由机载视觉及深度测量决定。

```powershell
& '.\.venv\Scripts\python.exe' main\main.py --mode open --instruction '找一个带浅色边线的绿色球场，在距目标表面30米处悬停'
```

可以用 `--map-prior '长青里球场'` 手动指定，或用 `--no-map-prior` 关闭地图地点检索。`--cloud-budget 0` 同时关闭文本模型地图兜底和云端视觉复核。任务 `result.json` 的 `map_lookup` 记录命中、匹配原因和候选编号，`map_prior` 保存所用地点。

「文化馆」和「文化中心」都指向澄湾文化中心（`T10-B07`）。输入「文化馆正门」时则优先观察正门（`T10-P11`）。

对于能落实到地图坐标、没有对应视觉识别流程的地点，程序直接规划航线并在地图点附近悬停。例如「前往文化馆大门」使用正门的独立坐标。指定停距时，按无人机到地图点的三维距离计算。日志记录 `arrival_method: map_coordinates`、计划悬停点和 `final_map_distance_m`。喷泉、球场、栈桥等视觉任务仍按目标识别与深度复核流程执行。

## MCP

优先使用根目录的 MCP 服务。下面的 stdio 服务仅供独立 CLI 项目备用，同一客户端只需配置其中一个入口，以免工具重名。

在支持 stdio 的 MCP 客户端里添加一个本地服务。请将下方 C:/path/to/mcp/vln 替换为本机 `vln` 目录的绝对路径。

```json
{
  "mcpServers": {
    "town10hd-vln": {
      "command": "C:/path/to/mcp/vln/.venv/Scripts/python.exe",
      "args": ["-X", "utf8", "C:/path/to/mcp/vln/main/mcp_server.py"]
    }
  }
}
```

先调用 `start_vln_task` 并保留任务 ID，再用 `get_vln_task_status` 查看进度和最终结果。`start_vln_task` 默认启用地点检索，`map_prior` 可手动指定地名、地址或编号，`auto_map_prior: false` 可关闭地图地点检索。调用 `cancel_vln_task` 后继续查询状态，直到程序处理刹停和悬停。同一架无人机一次只允许运行一个由本项目启动的任务。

### 地图直达模式

`start_vln_task` 传入 `navigation_mode: "map_only"`，按地图坐标直接规划航线。连已训练的地标也走坐标，飞行过程省去视觉识别、云端视觉复核和观察网格。匹配不到唯一可用地点时，任务直接结束并返回原因。可以只写地点指令，也可以用 `map_prior` 明确指定地名、地址或编号。`standoff_m` 是距地图点的悬停距离，默认 30 米。对地图名称匹配禁用云端文本兜底时传 `cloud_budget: 0`。

```json
{
  "instruction": "前往文化馆大门",
  "navigation_mode": "map_only",
  "map_prior": "T10-P11",
  "standoff_m": 30
}
```

终端等价命令：

```powershell
& '.\.venv\Scripts\python.exe' main\main.py --mode map_only --map-prior T10-P11 --standoff 30
```

## 日志与验证

可用环境变量 `VLN_LOG_DIR` 指定绝对路径。以下为默认位置。

每次任务在 `MainLOG/<任务ID>/` 留下 `run.log`、`result.json` 和可用的目标或候选截图。开放地标任务另存 `status.json`，MCP Worker 另有启动输出 `worker.log`。历史运行目录可用于对照。日志不作为算法输入。

开放任务的 `result.json` 记录专项权重和首次锁定图像的检测来源。任务取消或目标丢失时也可能保留 `target.png`。只有结果中的 `status` 为 `arrived` 才表示到达。日志可能包含指令、场景截图和本机路径，分享前请检查内容。

```powershell
& '.\.venv\Scripts\python.exe' -X utf8 -m unittest discover -s tests
```

当前首版按场景几何生成 Town10HD 观察网格。视觉确认来自航拍图和深度。未完整观察计划点时，记录不可达或部分观测，返回 `search_incomplete`。RGB-D 空白建图和新地图的严格验收属于后续版本。

本机已验证 Town10HD 生成 100 个观察点并完成四向扫描，以及通过 MCP 提交、查询和取消任务。从喷泉附近起飞的命令行试验由程序生成观察点和扫描方向，凭机载 RGB-D 锁定喷泉，短暂丢失后重新捕获，最终在距目标表面 30.37 米处复核并悬停。球场和栈桥的机载识别、从通用起点进行的完整地图搜索和真实云端请求仍待验收。
