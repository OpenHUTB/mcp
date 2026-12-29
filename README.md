# HUTB 模拟器的 MCP 实现

> **完整文档**（实现原理、环境配置、场景/路网生成、轨迹合成、运行效果）：<https://openhutb.github.io/mcp/>

基于 MCP 实现和具身人、无人车、无人机的大模型交互。

## VLN 无人机导航

Town10HD 导航源码和 96 个地点随仓库提供。首次预览会按需下载[两张标注地图](vln/RESOURCES.md#地图与坐标)（约 25.5 MB），缓存后可离线查看。地点搜索和飞行不依赖预览图。已有网页环境时，**只看地图可直接打开网页**，无需安装导航环境和模型。若不使用导航，在根目录的本地 `.env` 中设置 `VLN_ENABLED=0`，重启后会隐藏导航栏、停用三个导航工具，保留普通无人机操作。

**[中文用户手册 · 安装与第一次飞行](docs/vln/用户使用手册.md)** · [命令行与算法](vln/README.md) · [第三方许可](vln/THIRD_PARTY_NOTICES.md)

飞行需 Windows x64、Python 3.10 和配套的 `hutb` 目录。可以联接已有仿真器。需要先准备网页环境时，在根目录运行 `.\mcp.bat --setup-only`。这会检查仿真器和网页依赖，缺少仿真器目录时会调用下载器，不启动服务。

**首次使用**　双击 `mcp.bat`，在本机打开「无人机操作 → 导航设置」，选择基础导航或智能视觉导航，点「开始安装」。系统自动选择推理设备，也可在高级设置中指定。网页显示安装进度，完成后切换到无人机模式。也可双击 [install_vln.bat](install_vln.bat) 使用命令行菜单。网页使用根目录 `.venv` 或配套 Conda，推理环境位于 `vln/.venv`。

> 智能视觉导航包含基础导航，需 Git 和约 290 MB 模型，Python 依赖另计。MobileCLIP2-B 限非商业科研用途，请先查看第三方许可。只需按地名飞行可选基础导航，干净安装不会下载 PyTorch、CLIP、YOLO 或权重。

日常启动仍用 `mcp.bat` 或下方手动启动方式。导航源码和地图随 MCP 一起更新，依赖发生变化时才需重新运行安装命令。

1. 启动或重启主项目的网页服务，打开 [MCP 智能助手](http://127.0.0.1:3000/)，点击「无人机操作 → 地图预览」，搜索 `P11`。看地图无需启动仿真器。
2. 飞行前切换到「无人机模式」，等待 Town10HD AIR 就绪。**切换会重启本项目登记的仿真器并清空场景**，已有适配场景时可直接检查。选「基础导航」或「视觉导航」，点「环境检查」。
3. 点「前往地点」，在聊天框输入 `文化中心正门`（基础导航）或 `文澜喷泉`（视觉导航）并发送。两个示例都可本地运行。自定义视觉指令会在确认后发给百炼解析。密钥请用「配置 AI 服务」在本机保存，避免粘贴进对话框。

<details>
<summary>手动启动、复用已有环境及 MCP 工具参数</summary>

默认检查 Web 环境，尝试启动本项目的模拟器，再启动 SSE 和网页。`.\mcp.bat --no-sim` 仅启动服务。`MCP_NO_BROWSER=1` 可关闭自动打开浏览器。默认端口对为 3000/3001，冲突时依次尝试 3317/3318 和 13317/13318。显式指定 `MCP_WEB_PORT` 或 `MCP_SSE_PORT` 时不自动换端口。

用主项目的 Python 在根目录执行 `python -X utf8 -m uvicorn main_ai:app --app-dir llm --host 127.0.0.1 --port 3000`。网页与 `mcp.bat` 通过 `logs/hutb-owner.json` 登记本项目启动的仿真器。导航模型在独立工作进程中加载。

默认使用 `vln/.venv` 和 `vln/Models`。复用已有环境时，可在主项目本地 `.env` 中指定以下绝对路径，保存后重启服务。仅在需要覆盖 CARLA 客户端时设置 `VLN_PYTHONPATH`，目录下应包含与模拟器匹配的 `carla` 和 `airsim` 包。

```dotenv
VLN_PYTHON=D:/VLN/.venv/Scripts/python.exe
VLN_MODELS_DIR=D:/VLN/Models
# VLN_PYTHONPATH=D:/VLN/hutb-client
```

`GET /vln/state` 仅查看当前任务、文件和端口。端口已连接但尚未检查时，`navigation_ready` 为 `null`。请求 `/vln/state?check=map_only` 或 `/vln/state?check=open` 可获取对应模式的实时检查结果，单次检查限时 40 秒。

Windows 如果保留了 3000 端口，可将网页启动命令中的端口改为 3317，打开 [备用地址](http://127.0.0.1:3317/)。启动「无人机模式」时，导航服务会检查 CARLA RPC 和其后两个端口。默认 2000–2002 不可用时，依次尝试从 3200、22000 开始的端口组，网页会显示所选 RPC 端口并传给 VLN。设置 `VLN_CARLA_PORT` 可固定导航端口，冲突时会提示重试。小车模式仍使用 2000。

通过 MCP 或网页 `POST /tool` 均可调用以下工具。网页使用同源地址，无 Origin 的脚本 POST 需设置请求头 `X-MCP-Client: 1`。请求使用表单字段 `tool` 和 JSON 字符串 `args`，结果在 `data` 中。详见[本地验收、接口访问和故障恢复](docs/vln/部署与验收.md)。

| 工具 | 参数示例 |
| --- | --- |
| `start_vln_task` | `{"instruction":"找文澜喷泉","navigation_mode":"open","target_profile":"fountain","map_prior":"T10-P10","standoff_m":30}` |
| `start_vln_task` | `{"instruction":"前往文化中心正门","navigation_mode":"map_only","map_prior":"T10-P11","standoff_m":30}` |
| `get_vln_task_status` | `{"task_id":"启动时返回的任务编号"}` |
| `cancel_vln_task` | `{"task_id":"启动时返回的任务编号"}` |

同一份代码目录中的 Web、SSE 和 stdio 服务共享任务记录。启用 VLN 后，同一系统用户下的新版 CLI 和 MCP 即使位于不同目录，也会互斥控制本机 SimpleFlight。导航、手动飞行、巡航、切图和仿真重启需依次执行，详见[导航期间受限的操作](docs/vln/部署与验收.md#导航期间受限的操作)。请求超时后，后台调用结束才会释放控制权。起飞阶段取消会先完成垂直起飞，再刹停并确认悬停。停止巡航请在发起巡航的服务上操作。启动成功只代表已入队，轮询到 `phase=finished` 后检查 `status`。仅 `arrived` 表示到达。执行期间请保持发起任务的服务运行，避免从其他程序操控同一架无人机。

任务有截图时，网页按结果标注图片。只有 `arrived` 显示「最终确认图」，目标丢失显示「最后检测画面」，取消显示「取消前画面」，其他结果显示「最后采集画面」。地图直达可以没有截图，以任务状态和报告为准。

</details>


## 🏗️ 项目架构

```mermaid
graph LR
    A[用户] --> B[人机界面：语音对话/键盘交互]
    B --> C[FastMCP 工具层]
    C --> D[HUTB 模拟器 API 客户端]
    C --> E[Deepseek AI]
    
    style B fill:#e1f5fe
    style C fill:#ccffcc
    style D fill:#fff3e0
    style E fill:#f3e5f5
```


## 1. 部署运行

**运行推荐的软硬件**

* Intel i7 gen 9th - 11th+ / AMD ryzen 9+
* +16 GB 内存
* NVIDIA RTX 3070+
* Windows 10/11

双击 [mcp.bat](./mcp.bat) 启动模拟器（第一次启动会下载相关依赖，需要等待一段时间）。

### 1.1 常用对话

**基础操作**
```
连接服务器
设置雨天天气条件
生成车辆
开启自动驾驶
生成行人（默认开启自由移动）
切换视角
切换第三人称视角ID
切换第一人称视角ID
切换旁观者视角
开启录制
结束录制
生成默认网格路网
```

**道路结构场景**
```
构建高速匝道汇入场景
构建高速匝道驶出场景
构建城市车道合并场景
构建城市分合流路口场景
构建城市主辅路场景
```

**路口与特殊形态目标**
```
构建城市十字路口红绿灯场景（支持十字/T型/Y型）
构建隧道场景（自动寻找下穿通道，车辆开车灯）
构建环岛场景
生成儿童行走
生成儿童蹲下 / 躺下 / 打伞（硬摆姿态）
生成自行车倒地 / 摩托车站立 / 摩托车行进
生成救护车 / 警车（特殊任务车辆）
```

**特殊群体、光照与危险行为**
```
生成交警站在车道中央（可伴行）
生成坐轮椅的人（use_wheelchair=True）
设置弱光条件：清晨 / 黄昏 / 阴天 / 夜晚
构建逆光场景（低角度太阳+对向车开大灯）
生成侧翻货车 / 仰翻汽车（货车用Sprinter近似）
构建前车急刹场景
构建危险切入场景
```

**复杂危险场景**
```
构建前车消失场景（前车切出露出障碍）
构建路口行人/机动车/二轮车危险横穿场景
构建前方低重叠率目标场景
构建逆行场景
构建路口无保护通行场景
清理场景
```

**环境限制说明**（工具会返回明确提示）
- 婴儿车、自动配送物流车、动物、施工车辆等无蓝图，调用后返回"无法完成"说明
- 蹲下/躺下/打伞为 set_transform 硬摆姿态（无对应动画）
- 隧道检测目标为桥下/下穿通道（官方地图无地质下沉隧道）
- 运行时切图限制：会话使用过自动驾驶后，需用目标地图重新启动 CARLA 再连接；
  隧道/环岛推荐用 Town04 启动 CARLA（Town03 地图包加载即崩溃，已禁用）

### 1.2 网页快捷按钮面板

启动后浏览器打开 Web 界面（默认 `http://127.0.0.1:3000`），页面顶部
"⚡ 场景快捷按钮"面板按场景类别分组，**点击即直接执行对应场景，
无需输入文字**；另有"连接 CARLA"和"清理场景"按钮。按钮与对话调用的是同一套
MCP 工具（通过 `POST /tool` 接口直达，含连接健康探测与自动重连）。


## 2. 实现

### 2.1 大模型

[基于FastMCP框架的 HUTB 智能助手](llm/README.md) 。

![](./llm/screenshots/hutb_control.png)


### 2.2 交互增强
（待实现）加上语音识别和合成的整个工作流依次包括：[麦克风](https://item.m.jd.com/product/100025694525.html) /Web浏览器、 [语音](https://mp.weixin.qq.com/s?src=11&timestamp=1754125763&ver=6150&signature=6MJAq932niAOOc0qQSU0kuIulTwbkRstev6RvAM0Q*v*bGEZEINUcdtIN4zu23ZW71o0-GD1OB7DU7YjJcCqaWt6Iv63U4SKUIy1z1cK3khakAGz-BcQuDzPMdsJEK9P&new=1) 识别（方言、老人言： PaddleSpeech ）、QWen/DeepSeek 大模型、流式语音合成 PP-TTS （语音播报/控制模拟器的模型或实体机器人）。

### 2.3 其他：[人形机器人模拟环境搭建](./model/humanoid.md)


## 3. 参考

### 3.1 车辆标注导出

Issue #157 支持离线车辆标注和连接本机 CARLA 的 MCP 单帧采集，输出原始 RGB、带框预览、JSON 和训练 ZIP。[使用说明与验收记录](llm/docs/bounding_box_export.md)

* [基于FastMCP框架的 Github 助手](https://github.com/wink-wink-wink555/ai-github-assistant)

* [carla-mcp](https://github.com/shikharvashistha/carla-mcp)

* [网易云音乐 MCP 控制器](https://modelscope.cn/mcp/servers/lixiande/CloudMusic_Auto_Player)


* [机器人本体的仿真环境使用教程](https://kuavo.lejurobot.com/manual/basic_usage/kuavo-ros-control/docs/4%E5%BC%80%E5%8F%91%E6%8E%A5%E5%8F%A3/%E4%BB%BF%E7%9C%9F%E7%8E%AF%E5%A2%83%E4%BD%BF%E7%94%A8/) 
* [机器人本体三维模型](https://gitee.com/OpenHUTB/kuavo-ros-opensource/tree/master/src/kuavo_assets/models)
* [基于虚幻引擎的PR2机器人集成和调试](sim/README.md)（根据 [OpenSim](https://github.com/OpenHUTB/move) 建模）

* [训练MuJoCo和真实人形机器人行走](https://github.com/rohanpsingh/LearningHumanoidWalking) 
