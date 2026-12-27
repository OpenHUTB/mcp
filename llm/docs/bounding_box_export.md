# Issue 157：车辆三维边界框导出

## 已冻结的边界与验收标准

本实现采用 offline-first：离线测试不依赖 CARLA/HUTB，实机采集连接已运行的模拟器，不加载或切换地图。核心模块只依赖官方示例使用的 CARLA 对象表面（`get_transform()`、`get_inverse_matrix()`、`bounding_box.get_world_vertices()`）。

固定协议 `vehicle-3d-bbox-export-v1`：每帧生成三个同名文件：

- `frame_XXXXXXXX.rgb.png`：原始 RGB 训练图，不绘制框。
- `frame_XXXXXXXX.preview.png`：带可见框和 actor ID 的预览图。
- `frame_XXXXXXXX.json`：投影标注、帧号、尺寸和来源信息。

- 只导出 `vehicle.*` actor；非车辆被忽略。
- 三个文件使用同一个 `frame_id`；JSON 同时记录 `raw_file` 和 `preview_file`。
- 图像帧与请求帧不一致时立即拒绝；actor 帧不一致时保留对象记录并标记 `stale_actor_frame`。
- 完全位于相机后方、完全在图像外的对象分别标记 `behind_camera` / `outside_image`；部分越界框裁剪到图像边界。
- 空场景仍导出合法 PNG 与 `objects: []` JSON。
- `package_annotations` 打包原始 RGB PNG + JSON，不把 preview 放入训练数据 ZIP，并附带 `manifest.json`；manifest 明确列出 `synthetic_sources`。
- ZIP 不再兼容扫描旧的 `.png + .json` 配对，避免旧带框 PNG 被误当训练图；只有明确的 `.rgb.png + .json` 配对可进入新协议 ZIP。
- `export_live_frame` 保留兼容入口；推荐真实联调使用 `export_live_snapshot`。

## 真实 CARLA 同帧设计

`export_live_snapshot(world, camera, image, out_dir)` 先取得 `world.get_snapshot()`，要求 `snapshot.frame == image.frame`，再从同一 `WorldSnapshot` 中读取每个 `ActorSnapshot.id` 和 `get_transform()`。因此不会把 `camera.listen()` 收到的图像与稍后调用 `actor.get_transform()` 得到的状态混合。相机快照必须存在；相机位姿和 FOV 只来自同帧 `Image.transform` / `Image.fov`，不会回退到 Sensor 或当前 camera 状态。后续 RenderOffScreen 实机验收应在同步模式下以 `world.tick()` 返回帧号、相机队列帧号和 snapshot 帧号三者相等为准。

仅有 RGB 图像时，模块保留重叠车辆的投影框，不伪造遮挡结论；深度/实例分割接入后可在 JSON 增加遮挡状态。当前测试覆盖重叠对象保留、越界裁剪、后方对象、错帧和空场景。

## MCP 接口

现有 `main_ai.py` 的 FastMCP 注册方式保持不变，新增：

- `export_vehicle_bbox_frame(out_dir, fixture_path, frame_id, max_distance?)`
- `package_vehicle_annotations(out_dir, zip_path)`
- `capture_live_vehicle_bbox_frame(out_dir, mode="acceptance")`

第一个工具只接受显式标记为 `synthetic-bounding-box-v1` 的 fixture，因而不会误把离线数据伪装成真实仿真结果。真实传感器接入使用 `src.bounding_box_export.export_live_frame`，由调用方提供已同步的 `FrameImage`。

实机工具连接已运行的 `127.0.0.1:2000`，在当前地图创建临时目标车和固定 RGB 相机。采集会短暂接管 world tick，结束时恢复 world 设置并清理临时 actor。请在没有其他同步 tick 控制器的时段调用。旧 `existing` 模式调用外部相机的 `listen()` 和 `stop()`，可能接管或中断已有监听，因此实机工具只提供 `acceptance`。

## 依赖与执行

原 MCP 服务不强制导入新增图像依赖。只有实际调用车辆导出时才需要 `numpy` 和 `opencv-python`；缺失时返回明确安装提示，不影响其他 MCP 工具启动。FastMCP 使用项目已有 `llm/requirements.txt` 声明，实测版本以当前环境为准。

离线回归命令：

```powershell
$env:PYTHONUTF8='1'
python -m unittest discover -s tests -v
```

真实 FastMCP Client 测试会启动本地 streamable-HTTP 测试服务，不连接 CARLA：

```powershell
python -m unittest discover -s tests -p 'test_fastmcp_bounding_box_integration.py' -v
```

离线工具的 fixture 和 ZIP 路径须位于调用指定的 `out_dir` 内。实机工具使用服务器固定的 `llm/work/` 根目录，`out_dir` 可传相对此根目录的路径或根内绝对路径，且必须指向新建子目录。失败后可改用新的子目录重试。

## 验证命令与结果

在 `llm` 目录运行：

```text
$env:PYTHONUTF8='1'
python -m unittest discover -s tests -v
```

验收环境：Python 3.10、FastMCP 4.1.8、MCP 2.3.0、HUTB 2.10.1、NumPy 1.26.4、OpenCV 4.11.0.86、scenariogeneration 0.16.7。

- 项目 `llm/tests` 共 13 项通过，0 跳过，包含本地 FastMCP HTTP 集成测试。旧版场景离线回归：从仓库根目录执行 `python -X utf8 llm/tools/run_regression.py`，19 个模板及三组附加解析/一致性检查全部通过（退出码 0）；未执行 `--carla` 全场景实机回归。补齐依赖后再次复跑 13 项新增测试，全部通过。
- 先前 CLI 实机验收使用 Town10HD 第 `5199` 帧，有效车辆框 1 个，RGB、JSON 与 ZIP 通过 CRC 和逐字节校验。
- MCP 实机验收于 2026-12-27 13:03:49.821 至 13:03:50.833（UTC+08:00）连接已运行的 Town10HD。FastMCP Client 从本地 HTTP 服务发现并调用工具，耗时 1.012 s，返回 `runtime_source=true`、`frame_id=82670`、`valid_vehicle_boxes=1`，目标框为 `[539, 307, 742, 513]`。
- 输出位于 `llm/work/mcp_live_acceptance/`。该帧的 `frame_00082670.rgb.png` 和 `frame_00082670.json` 与 `training_annotations.zip` 内对应条目逐字节一致，CRC32 分别为 `449DC2FD`、`3716DB9C`。两张 PNG 的块 CRC 和 ZIP 全部条目的 CRC 均通过，ZIP 含 manifest，JSON 中的相机帧和 world snapshot 帧均为 `82670`。
- 调用前后地图和所核对的 world 设置一致。确认临时目标车 `27`、相机 `28` 已清理，随后结束本次 MCP 测试进程。

从仓库根目录启动仅本地的 MCP 服务。

```powershell
python llm/tools/bounding_box_fastmcp_stdio.py --http 8765
```

客户端连接 `http://127.0.0.1:8765/mcp`，调用 `capture_live_vehicle_bbox_frame`。

```json
{
  "out_dir": "live_bbox_mcp",
  "mode": "acceptance"
}
```

成功结果包含 `raw_png`、`preview_png`、`json` 和 `zip` 的绝对路径。

## 后续 RenderOffScreen 实机验收命令

模拟器启动命令（仅后续实机验收时执行）：

```powershell
.\hutb\CarlaUE4.exe -RenderOffScreen -quality-level=Low -nosound -carla-port=2000
```

然后在已安装 CARLA/HUTB wheel 的 Python 环境中运行真实同步采集脚本，脚本核心调用应为：

```python
snapshot = world.get_snapshot()
image = camera_queue.get(timeout=10)
assert snapshot.frame == image.frame
payload = export_live_snapshot(world, camera, image, out_dir, snapshot=snapshot)
```

上述片段说明同帧导出接口；完整 CLI 和 MCP 实机入口均已通过验收。

独立实机采集脚本已加入 `llm/tools/accept_live_bbox_export.py`。模拟器运行后执行：

```powershell
$env:PYTHONUTF8='1'
python llm/tools/accept_live_bbox_export.py --out-dir llm/work/live_bbox_acceptance
```

脚本不调用 `load_world`，使用当前默认地图；固定同步步长 `0.05s`，验证 `world.tick()`、`WorldSnapshot.frame` 和 camera `Image.frame` 相等，要求 runtime 来源、至少一个有效车辆框，并校验原始 RGB PNG、预览 PNG、JSON、训练 ZIP。运行失败也会执行 settings 恢复与本次 actor 清理。

采集流程负责恢复 world 设置并销毁本次创建的 actor。MCP 验收结束后可关闭本次启动的 MCP 服务，归档本地输出。 `llm/work/` 下的实机数据由 Git 忽略。
