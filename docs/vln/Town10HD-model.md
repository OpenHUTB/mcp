# Town10HD v1 · 14 类专项检测模型

[下载页](https://github.com/MASPV/MCP-VLN/releases/tag/town10hd-v1) · [第三方许可](../../vln/THIRD_PARTY_NOTICES.md) · [模型安装](../../vln/README.md#地图和模型)

`town10hd-yolo26n-14class.pt` 是 MASPV 基于 Ultralytics 的 `yolo26n.pt` 在 Town10HD 场景微调的目标检测模型。视觉导航用它提议喷泉、篮球场和栈桥候选，再结合 YOLOE、机载深度和任务条件判断是否接近。地图直达不使用该权重。

## 来源与发布

| 项目 | 记录 |
| --- | --- |
| 训练框架 | [Ultralytics 8.4.115](https://github.com/ultralytics/ultralytics/tree/v8.4.115)，任务为 `detect` |
| 训练日期 | 2026-12-09（检查点记录） |
| 训练方式 | 载入预训练权重，按 14 类标签微调，使用训练输出的 `best.pt` |
| 发布处理 | 清除本机训练路径元数据，保持 14 个类别和 708 个张量不变。发布文件与训练原件的文件摘要不同。 |
| 权重许可 | 上游检查点及发布记录标注 AGPL-3.0。参阅[许可原文](../../vln/licenses/AGPL-3.0.txt)和 [Ultralytics 授权说明](https://www.ultralytics.com/license)。 |

发布文件的 SHA-256 为 `01fee65912c515f4f55974e96eb5206076fae5abc8cbbc54e47dc228fd141cc7`。在 MCP 的 `vln/` 目录执行以下命令可单独核对默认路径下的文件。

```powershell
Get-FileHash -Algorithm SHA256 .\Models\town10hd-yolo26n-14class.pt
```

## 数据和局限

在 CarlaAir 的 [CARLA Town10HD 场景](../../vln/THIRD_PARTY_NOTICES.md#town10hd-场景与地图署名)中同步采集 RGB、实例分割和深度图。根据可见实例、场景组件范围及深度自动生成目标框，并抽查标注。原图分辨率为 1024 × 768。

| 划分 | 图像 | 目标框 |
| --- | ---: | ---: |
| 训练 | 266 | 4,863 |
| 验证 | 85 | 1,555 |

道路样本按采集点分组。训练与验证中的球场、栈桥及选定喷泉来自同一场景实例的不同角度。结果只能描述该场景内的表现，不能推断新地图或实景精度。按类别的检出结果见[专项检测说明](../../vln/README.md#town10hd-专项检测)。

## 训练参数

以下命令展示原训练的主要设置。训练上限为 80 轮，记录共 76 轮。仓库未附原始图像、标签和完整训练环境，无法仅凭本页精确复现发布权重。使用自己的合规数据时，请按如下类别顺序在数据目录配置 `data.yaml`，并将示例路径替换为实际路径。

```yaml
train: images/train
val: images/val
names: [building, car, person, truck, bus, van, motorcycle, bicycle, traffic_light, traffic_sign, crosswalk, fountain, basketball_court, pier]
```

```powershell
yolo detect train model=yolo26n.pt data="./data.yaml" pretrained=True imgsz=640 batch=8 epochs=80 patience=16 optimizer=AdamW lr0=0.0015 lrf=0.01 weight_decay=0.0005 seed=42 deterministic=True amp=True device=0
```

训练示例使用第一个 CUDA 设备。模型的发布标签 `town10hd-v1` 仅标识这份专项权重。引用导航软件时请另记实际使用的 Git 提交。
