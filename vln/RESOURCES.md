# Town10HD 地图、模型与依赖来源

[第三方许可与署名](THIRD_PARTY_NOTICES.md) · [专项模型训练记录](../docs/vln/Town10HD-model.md) · [软件引用](CITATION.cff)

## 地图与坐标

本项目依据 [CARLA](https://github.com/carla-simulator/carla) 的 Town10HD 仿真场景制作地图，在 [OpenHUTB](https://github.com/OpenHUTB/hutb) 中使用。项目为场景拟定了「澄湾城区」的地名、门牌和地点编号，绘制了定位标注和局部详图。这些名称仅用于仿真。CARLA 分别说明了代码和场景资产的使用条件，复用地图图像时请查阅 [CARLA 的资源说明](https://github.com/carla-simulator/carla#carla-licenses)及所用场景版本的随附声明。

**场景署名**　Town10HD 场景资产由 CARLA 团队提供，采用 [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/)（[资产目录中的许可声明](licenses/CARLA-assets.txt)）。MASPV 对场景俯视图做了裁切、局部放大和排版，叠加地名、门牌与定位标注。单独转引图片时请一并保留[署名说明](THIRD_PARTY_NOTICES.md#town10hd-场景与地图署名)。

地点目录随仓库提供。网页按需下载 [MCP-VLN town10hd-v1](https://github.com/MASPV/MCP-VLN/tree/e116377a278456ac409348ad097891adcf0cbc37/map_data) 的两张原图，合计约 25.5 MB。单次预览遇到网络中断会自动重试至多两次，服务端支持时从已收到的部分继续。每张图校验大小和 SHA-256 后才写入 `vln/map_data/cache/`。缓存损坏会在下次服务端读取时重新下载。无网络时，在其他电脑下载下表两张 PNG，保留原文件名，复制到运行 MCP 的电脑的 `vln/map_data/`。已有原图通过校验后会直接使用，不会被覆盖。

| 文件 | 用途 |
| --- | --- |
| [地名详图](https://raw.githubusercontent.com/MASPV/MCP-VLN/e116377a278456ac409348ad097891adcf0cbc37/map_data/Town10HD_澄湾城区地名详图.png) | 全景定位及广场、街道、栈桥等区域的局部标注 |
| [建筑门牌图](https://raw.githubusercontent.com/MASPV/MCP-VLN/e116377a278456ac409348ad097891adcf0cbc37/map_data/Town10HD_澄湾城区建筑门牌图.png) | 通过楼栋编号查找建筑。例如 B07 对应 `T10-B07` |
| [地点目录](map_data/Town10HD.json) | 66 条建筑门牌和 30 条其他地点记录，供地图检索和导航使用 |

- `position.image_px` 的原点在 4096 × 4096 标定底图的左上角。两张展示图经过排版，不能直接用该字段在展示图上取点。原始底图未随仓库提供，导航直接读取地点目录。
- `position.carla_world_m` 为 CARLA 世界坐标，按 X、Y、Z 排列，单位为米，Z 向上。目录的 `calibration` 记录了参考图摘要、图像配准、深度采样和射线核对信息。
- `position.role` 标明参考点的用途。屋顶、楼体中心和门口可能对应不同坐标。前往文化中心正门时请选择 `T10-P11`，楼体编号为 `T10-B07`。

## 视觉模型

安装前请核对[视觉模型使用条件](THIRD_PARTY_NOTICES.md#mobileclip2-b-文本编码器)。默认获取的 MobileCLIP2-B 按 Apple 原始条款限非商业科研使用。`--no-specialist` 仍会下载该编码器。仅用地图直达时执行 `py -3.10 install.py --skip-models`。

[下载脚本](download_models.py) 记录了文件名、下载地址和 SHA-256。默认目录为 `Models`，可用 `VLN_MODELS_DIR` 更改。代码仓库不包含权重。

| 文件 | 来源与用途 | 上游说明 |
| --- | --- | --- |
| `yoloe-26s-seg.pt` | [Ultralytics Assets v8.4.0](https://github.com/ultralytics/assets/releases/tag/v8.4.0)，通用目标检测与分割 | [Ultralytics](https://github.com/ultralytics/ultralytics#-license) |
| `mobileclip2_b.ts` | 同一 Ultralytics 发行页提供的 MobileCLIP2-B 文件，用于文本特征编码 | [Apple MobileCLIP 模型条款](https://github.com/apple-aiml-research/ml-mobileclip/blob/main/LICENSE_MODELS) |
| `town10hd-yolo26n-14class.pt` | 本项目用 Town10HD 场景训练的 14 类 YOLO26n 专项模型，见 [Town10HD v1](https://github.com/MASPV/MCP-VLN/releases/tag/town10hd-v1) | [Ultralytics](https://github.com/ultralytics/ultralytics#-license) |

在 MCP 的 `vln/` 目录运行 `py -3.10 download_models.py --check` 可离线校验三个文件。使用通用模型时可追加 `--no-specialist`。校验只检查文件内容，不验证识别效果。

## 运行依赖

- 仿真客户端由用户已有的 HUTB 发行包提供，使用其中配套的 CARLA 和 [AirSim](https://github.com/microsoft/AirSim) 接口。仓库不分发仿真器和客户端安装包。
- [requirements-map.txt](requirements-map.txt) 提供地图与飞行依赖。[requirements.txt](requirements.txt) 追加视觉依赖。请使用 `install.py` 同时安装 HUTB 客户端与适配单一 OpenCV 包的 Ultralytics 本地构建，详见[第三方声明](THIRD_PARTY_NOTICES.md)。CLIP Python 包来自 [Ultralytics/CLIP 固定版本](https://github.com/ultralytics/CLIP/blob/7ffa84b3bfa40c42ecc1c77147a855e69cb2dd40/LICENSE)，与单独下载的 MobileCLIP2-B 模型文件分开安装。
- [requirements-mcp.txt](requirements-mcp.txt) 指定独立 VLN 服务使用的 [MCP Python SDK](https://github.com/modelcontextprotocol/python-sdk)。各依赖的版本和使用条件请查看对应发行包。
- 自定义指令解析和可选的图像复核通过 OpenAI Python 客户端调用阿里云百炼。密钥由使用者在本机配置。纯本地预设的使用方法见 [README](README.md)。
