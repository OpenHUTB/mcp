# 第三方资源与许可

本文说明 MCP-VLN 使用的外部模型、场景资产和软件。MCP-VLN 的原创源代码采用 [Apache License 2.0](LICENSE)。该授权不涵盖模型权重、场景资产或第三方软件，也不取代分发组合程序时适用的许可义务。[软件引用信息](CITATION.cff)用于学术署名，不授予额外使用权。

## 安装前先选择用途

| 使用方式 | 涉及的资源 |
| --- | --- |
| 在 MCP 网页预览地图 | 地点目录随仓库提供，[两张地图](RESOURCES.md#地图与坐标)首次预览下载，缓存后可离线使用。无需下载模型。 |
| 基础导航 | 在网页选择基础导航，或在命令行运行 `py -3.10 install.py --map-only`。全新安装无需视觉权重或视觉推理包。 |
| 视觉导航 | 默认安装会从上游下载 YOLOE 和 MobileCLIP2-B，并从本项目 Release 下载专项模型。请先核对下方研究用途限制。 |

以上命令在 MCP 的 `vln/` 目录执行。`download_models.py --no-specialist` 仅跳过专项模型，仍会获取 MobileCLIP2-B。

## MobileCLIP2-B 文本编码器

视觉导航通过 [Ultralytics 的文本编码器实现](https://github.com/ultralytics/ultralytics/blob/v8.4.115/ultralytics/nn/text_model.py)加载 [Ultralytics Assets](https://github.com/ultralytics/assets/releases/tag/v8.4.0) 提供的 TorchScript 文件 `mobileclip2_b.ts`。本仓库不托管该文件。它与下表中的 CLIP Python 包分别获取。

> Apple Machine Learning Research Model is licensed under the Apple Machine Learning Research Model License Agreement.

[Apple 原始模型条款](https://huggingface.co/apple/MobileCLIP2-B/blob/main/LICENSE)（[本地全文](licenses/Apple-MobileCLIP.txt)）限定非商业科学研究和以推进科研为目的的学术开发，排除产品开发、商业利用以及商业产品或服务。未核实该 TorchScript 文件具有额外授权，请按上述限制使用。计划用于其他用途时，请先取得相应许可或更换模型。

再分发适用该协议的模型或衍生版本时，须随附协议全文和上方英文声明。衍生版本还须标明其衍生性质并披露修改。请保留来源及格式转换信息，勿暗示 Apple 背书。

## Ultralytics 软件与权重

| 组件 | 来源与条款 |
| --- | --- |
| `ultralytics==8.4.115` | [对应版本许可证](https://github.com/ultralytics/ultralytics/blob/v8.4.115/LICENSE)，GNU AGPL v3 |
| `clip` Python 包 | [Ultralytics/CLIP 固定提交](https://github.com/ultralytics/CLIP/blob/7ffa84b3bfa40c42ecc1c77147a855e69cb2dd40/LICENSE)，GNU AGPL v3 |
| `yoloe-26s-seg.pt` | [Ultralytics Assets v8.4.0](https://github.com/ultralytics/assets/releases/tag/v8.4.0)，见 [Ultralytics 模型授权说明](https://www.ultralytics.com/license) |
| `town10hd-yolo26n-14class.pt` | 基于 `yolo26n.pt` 微调。[发布记录](https://github.com/MASPV/MCP-VLN/releases/tag/town10hd-v1)和检查点标注 AGPL-3.0，见[训练与校验说明](../docs/vln/Town10HD-model.md)。 |

两份软件许可证原文一致，见 [GNU AGPL v3 全文](licenses/AGPL-3.0.txt)。Ultralytics 将其预训练模型和使用其训练代码生成的模型纳入默认 AGPL 授权说明。分发前请按实际包含的内容判断适用范围，保留版权与许可声明、标明修改并按条款提供对应源码。若修改受该协议覆盖的程序并允许用户经网络远程交互，请留意第 13 条对提供对应源码的要求。单独列出依赖或引用论文不能替代这些义务。

## Town10HD 场景与地图署名

两张[地图](RESOURCES.md#地图与坐标)和[使用手册](../docs/vln/用户使用手册.md)中的场景画面涉及 CARLA Town10HD。转引场景画面时可随图保留下列说明，并补上自己的改动。

> Town10HD 场景资产来自 [CARLA 团队](https://github.com/carla-simulator/carla/tree/ue4-dev)，采用 [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/)。MASPV 在 MCP-VLN 中基于场景俯视图制作「澄湾城区」地图，裁切、放大和编排局部视图，并添加虚构地名、门牌、编号与定位标注。

版本依据为 CarlaAir 的 `Unreal/CarlaUE4/Content/Carla/LICENSE`（[随附声明副本](licenses/CARLA-assets.txt)），另见 [CARLA 对代码和场景资产的区分](https://github.com/carla-simulator/carla/blob/ue4-dev/README.md#carla-licenses)。这一声明限于相应场景资产。使用其他发行版、第三方素材或界面截图时，请另查各自的权利声明。

## 运行环境

**本地打包变更**　视觉安装器通过 [vision_wheel.py](vision_wheel.py) 校验 PyPI 上的 Ultralytics 8.4.115 wheel，构建本地版本 `8.4.115+hutb.1`。仅调整发行版本及 OpenCV 依赖元数据，保留原约束，将提供方改为 HUTB 已使用的 `opencv-contrib-python`。重新生成 RECORD，保留原代码、署名和许可证。仓库不分发该 wheel。上游源码和许可见 [Ultralytics v8.4.115](https://github.com/ultralytics/ultralytics/tree/v8.4.115)。

以下组件由安装器或用户环境提供。版本范围见 [requirements-map.txt](requirements-map.txt)、[requirements.txt](requirements.txt) 和 [requirements-mcp.txt](requirements-mcp.txt)。本仓库不捆绑 Python 安装包、仿真器或模型二进制文件。

| 组件 | 许可或核对位置 |
| --- | --- |
| [MCP Python SDK](https://github.com/modelcontextprotocol/python-sdk) | MIT，附 [2.3.0 发行包原文](licenses/MCP-Python-SDK-MIT.txt) |
| [OpenHUTB](https://github.com/OpenHUTB/hutb)、[CARLA](https://github.com/carla-simulator/carla/tree/ue4-dev)、[AirSim](https://github.com/microsoft/AirSim) | 客户端由本机 HUTB 发行包提供。核对发行包及组件的 MIT 声明，场景资产另见上节。 |
| [PyTorch](https://github.com/pytorch/pytorch)、[TorchVision](https://github.com/pytorch/vision) | 核对所选 CPU 或 CUDA 发行包中的 LICENSE 及其二进制依赖声明。 |
| [NumPy](https://github.com/numpy/numpy)、[Pillow](https://github.com/python-pillow/Pillow) | 分别核对 NumPy 的 BSD 许可、Pillow 的 MIT-CMU 许可和随包库声明。 |
| [opencv-contrib-python](https://github.com/opencv/opencv-python#licensing) | 区分打包脚本、OpenCV 库和随包编解码器，保留对应的许可与第三方声明。 |
| [msgpack-rpc-python](https://pypi.org/project/msgpack-rpc-python/0.4.1/)、[msgpack-python](https://pypi.org/project/msgpack-python/0.5.6/)、[Tornado](https://pypi.org/project/tornado/4.5.3/)、[OpenAI Python SDK](https://github.com/openai/openai-python) | Apache 系列许可，按实际安装版本核对 LICENSE 和 NOTICE。 |

可选的百炼文本解析与图像复核由用户自行配置，云服务条款单独适用。若另行制作离线包、容器或安装镜像，请随包核查并保留所含组件及其传递依赖的许可、版权和其他必需声明。
