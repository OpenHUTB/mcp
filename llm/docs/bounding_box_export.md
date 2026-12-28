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
- 投影先在相机空间以 0.1 m 近裁剪面截取包围盒，再把投影轮廓与图像矩形求交。相机后方和画面外的对象分别标记为 `behind_camera` 和 `outside_image`。跨越近裁剪面且覆盖整幅图的框记为 `near_plane_full_view`，避免将它作为训练框。中心位于相机平面或后方时，`center_camera` 保留深度，像素坐标为 `null`。
- 空场景仍导出合法 PNG 与 `objects: []` JSON，同样可打包。实机 `acceptance` 工具会另外检查本次临时目标车是否有有效框。
- `package_annotations` 打包原始 RGB PNG + JSON，不把 preview 放入训练数据 ZIP，并附带 `manifest.json`；manifest 明确列出 `synthetic_sources`。
- ZIP 不再兼容扫描旧的 `.png + .json` 配对，避免旧带框 PNG 被误当训练图；只有明确的 `.rgb.png + .json` 配对可进入新协议 ZIP。
- `export_live_frame` 保留兼容入口；推荐真实联调使用 `export_live_snapshot`。

## 真实 CARLA 同帧设计

`export_live_snapshot(world, camera, image, out_dir, snapshot=...)` 要求 `snapshot.frame == image.frame`，并用快照确定 actor ID 和车辆位姿。当前 actor 列表仅用于查询车型和包围盒。采集后新增的车辆记为 `not_in_snapshot`，找不到或读不到快照 actor 元数据时记为 `actor_unavailable`，两者记录在 JSON 的 `skipped_actors`。车辆包围盒数据在投影时不可用则在对应对象上标记 `actor_unavailable`，其余对象继续导出。相机快照必须存在，位姿和 FOV 取自同帧 `Image.transform` 和 `Image.fov`。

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

网页 `POST /tool` 将字典结果显示为格式化 JSON，包含导出 JSON、ZIP 和 preview 的服务器本地路径。原有字符串结果和错误消息保持原格式。

## 验证命令与结果

在 `llm` 目录运行：

```text
$env:PYTHONUTF8='1'
python -m unittest discover -s tests -v
```

验收环境：Python 3.10、FastMCP 4.1.8、MCP 2.3.0、HUTB 2.10.1、NumPy 1.26.4、OpenCV 4.11.0.86、scenariogeneration 0.16.7。

- PR #160 复审回归在 2026-12-28 执行。`llm/tests` 共 21 项通过，0 跳过，含 FastMCP HTTP 路径验证和网页处理器测试。旧版场景离线回归调用 `tools.run_regression.offline_checks`，使用临时输出目录，19 个模板及 3 组附加检查通过。
- 本轮 MCP 实机验收于 2026-12-28 12:00:05 至 12:00:06（UTC+08:00）连接已运行的 Town10HD。第 `7498169` 帧返回 `runtime_source=true`、1 个有效车辆框 `[539, 308, 742, 514]`，耗时 0.971 s。PNG 块 CRC、ZIP CRC 和条目逐字节校验通过，RGB 和 JSON 的 CRC32 分别为 `ED30E5DB`、`77BB98AF`。确认同帧号、world 设置恢复及临时 actor 清理完成。空场景、车辆变化和近裁剪边界由离线用例覆盖。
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

采集流程负责恢复 world 设置并销毁本次创建的 actor。MCP 验收结束后可关闭本次启动的 MCP 服务，归档本地输出。Git 忽略 `llm/work/` 下的采集产物。PR 中已有的 `/hutb/` 和 `/hutb_downloader.exe` 规则保护仓库根目录的本地实机安装资产，防止在验收后被误加入提交。两条规则仅用于本地资产管理，标注功能本身不依赖它们。
