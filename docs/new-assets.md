# 新资产与测试方法

本页说明 Content 仓库新增静态资产（动物、婴幼儿、三轮车、农机/工程车、自动配送物流车等）在
OpenHUTB/mcp 主分支代码中的接入方式，以及**资产修改后如何验证**。

代码侧全部集中在两个文件：

| 文件 | 作用 |
|---|---|
| `llm/main_ai.py` | 文件末尾以 `exec` 方式加载 `llm/new_assets_ext.py`（同一全局命名空间，不改变原有逻辑） |
| `llm/new_assets_ext.py` | 新资产蓝图映射、静态道具统一贴地、新场景（婴幼儿/悬空障碍物/翻车）、配送物流车自动行驶与 OBB 避障、摩托车稳定、跟随相机平滑、婴儿车入口删除 |

> 资产本体（uasset / 贴图 / 材质）在腾讯工蜂 `OpenHUTB/Content` 仓库的
> `Content/Carla/Static/Props/` 下，通过 Git LFS 管理；代码仓库不放二进制资产。

---

## 1. 新资产清单与蓝图映射

`llm/new_assets_ext.py` 中的 `_NEW_PROP_BLUEPRINTS` 给出“道具别名 → CARLA 蓝图名”映射，
`spawn_props` 同时支持直接传 `static.prop.*`（含 `*` 通配）蓝图名。

| 分类 | 别名（英文 / 中文） | 蓝图 |
|---|---|---|
| 动物（站） | `dog` / 狗、`cow` / 牛、`sheep` / 羊、`pig` / 猪、`cat` / 猫、`chicken` / 鸡 | `static.prop.{dog,cow,sheep,pig,cat,chicken}_model_*stand` |
| 动物（躺卧） | `dog_lying`、`cow_lying`、`sheep_lying`、`pig_lying`、`cat_lying`、`chicken_lying` | `static.prop.*_model_*lying` |
| 婴幼儿 | `baby` / `baby_stand` / 婴幼儿站立；`baby_sit` / 婴幼儿坐姿；`baby_lying` / 婴幼儿躺卧 | `static.prop.baby_model_{zhanli,zuozi,tangxia}` |
| 三轮车 | `tricycle`、`cargo_tricycle`、`courier_tricycle`、`tricycle_raincoat`、`tricycle_overturned`、`tricycle_umbrella` | `static.prop.*_vehicle_*` |
| 农机 / 工程 / 货车 | `harvester`、`tree_truck`、`wide_cargo_truck`、`long_cargo_truck`、`crane`、`sprinkler_truck`、`cement_mixer`、`garbage_truck`、`road_sweeper`、`engineering_truck` | `static.prop.*_vehicle_*` |
| 自动配送物流车 | `delivery_vehicle` / 配送车 / 物流车 / 自动配送物流车 | `static.prop.delivery_vehicle_vehicle_zidongpeisongwuliuche` |

注意两个双下划线蓝图：`static.prop.crane_vehicle__qizhongji`、`static.prop.road_sweeper_vehicle__lumianqingsaoche`。

### 工具入口变化

| 工具 | 行为 |
|---|---|
| `spawn_prop(query, count)` | 支持上表全部新别名、中文别名与 `static.prop.*` 通配；不传位置时自动在广场空位放置（网格占满后回退车道空位），生成后自动近景取景 |
| `scenario_infant(pose, count)` | **新增**。`pose`: `stand` 站立 / `sit` 坐姿 / `lie` 躺卧，自动贴地并近景 |
| `scenario_suspended_obstacle(mode, prop, height, lateral, distance, vehicle_type)` | **新增**。`mode`: `top` 顶部 / `side` 侧向 / `rear` 后向悬空，`trunk_front` 后备箱前向突出，`trunk_side` 后备箱侧向突出（关闭物理保持悬空） |
| `spawn_special_vehicle(vehicle_type, moving)` | 保留 `ambulance`/`police`；**新增** `delivery`（生成后沿车道自动行驶，OBB 避障，前方有车/道具会等待或绕行）以及 `crane`、`mixer`、`oversize_truck`、`harvester`、`sprinkler`、`garbage_truck`、`road_sweeper`、`engineering_truck`、`tree_truck`、`long_cargo_truck`（静态道具按车道位姿摆放） |
| `scenario_two_wheeler(vehicle_type, state)` | 保留自行车/电动车/摩托车（摩托车扭矩 ×0.5 稳定）；**新增**三轮车系列：`stand` 站立 / `move` 沿车道行进 / `fallen` 倒地（用 `tricycle_overturned` 模型） |
| `spawn_rollover_vehicle(vehicle_type, rollover)` | 侧翻 `side` / 仰翻 `upside`，按翻转后包围盒最低点贴地（+3 cm），近景 3/4 视角 |
| `scenario_officer(element='stroller')`、`spawn_prop('婴儿车')`、`spawn_props('stroller')` | 婴儿车模型与入口**已删除**：统一拒绝生成并提示“已删除” |

### 稳定性改动（与资产相关）

- **首次即贴地**：所有静态道具（`spawn_props` / 婴幼儿 / 三轮车 / 特殊车辆 / 行人姿态）生成时先在
  地下隐藏生成，再按包围盒最低点抬到深度相机实测地表（0.1 m 网格缓存），不再先陷地/悬空再跳正；挂载子物体随父体一起纠正。
- **配送物流车 & 摩托车行驶抖动**：静态车按 0.5 m 步长密采样车道中心线（120 点前瞻）推进，OBB
  避障（障碍物 8 cm 安全边距），yaw 连续平滑；摩托车物理扭矩系数 ×0.5。
- **跟随相机**：第三人称跟随改为一阶低通平滑（τ=0.06 s，约 60 Hz 更新），跳变 >6 m / 切换目标自动 snap。
- **Web 页面**：婴幼儿/动物/三轮车/物流车/农机等按钮改为可直接生成，新增“物流车-自动行驶/静止”、
  “三轮车-行进/侧翻”等按钮；婴儿车按钮已移除。

---

## 2. 效果截图

以下截图均在 **主分支代码**（`llm/main_ai.py` + `llm/new_assets_ext.py`）连接 `Town10HD_Opt`（CARLA 0.9.16）后，
通过扩展接口逐项生成并实拍；图片位于 `docs/img/new-assets/`。

### 2.1 婴幼儿（`scenario_infant`）

| 站立 `pose=stand` | 坐姿 `pose=sit` | 躺卧 `pose=lie` |
|---|---|---|
| ![婴幼儿-站立](img/new-assets/infant_stand.jpg) | ![婴幼儿-坐姿](img/new-assets/infant_sit.jpg) | ![婴幼儿-躺卧](img/new-assets/infant_lie.jpg) |

### 2.2 动物道具（站姿 / 躺卧，共 12 项）

| 站姿 | 躺卧 | 站姿 | 躺卧 |
|---|---|---|---|
| ![狗-站](img/new-assets/animal_dog.jpg) | ![狗-躺](img/new-assets/animal_dog_lying.jpg) | ![牛-站](img/new-assets/animal_cow.jpg) | ![牛-躺](img/new-assets/animal_cow_lying.jpg) |
| ![羊-站](img/new-assets/animal_sheep.jpg) | ![羊-躺](img/new-assets/animal_sheep_lying.jpg) | ![猪-站](img/new-assets/animal_pig.jpg) | ![猪-躺](img/new-assets/animal_pig_lying.jpg) |
| ![猫-站](img/new-assets/animal_cat.jpg) | ![猫-躺](img/new-assets/animal_cat_lying.jpg) | ![鸡-站](img/new-assets/animal_chicken.jpg) | ![鸡-躺](img/new-assets/animal_chicken_lying.jpg) |

### 2.3 三轮车（静态 6 项 + 行进 + 倒地）

| 三轮车 | 载货三轮车 | 快递三轮车 |
|---|---|---|
| ![三轮车](img/new-assets/tricycle_tricycle.jpg) | ![载货三轮车](img/new-assets/tricycle_cargo_tricycle.jpg) | ![快递三轮车](img/new-assets/tricycle_courier_tricycle.jpg) |
| **雨衣三轮车** | **侧翻三轮车** | **打伞三轮车** |
| ![雨衣三轮车](img/new-assets/tricycle_tricycle_raincoat.jpg) | ![侧翻三轮车](img/new-assets/tricycle_tricycle_overturned.jpg) | ![打伞三轮车](img/new-assets/tricycle_tricycle_umbrella.jpg) |
| **行进（`state=move`）** | **倒地（`state=fallen`）** | |
| ![三轮车-行进](img/new-assets/tricycle_move.jpg) | ![三轮车-倒地](img/new-assets/tricycle_fallen.jpg) | |

### 2.4 农机 / 工程车 / 特殊货车（10 项，沿车道摆放）

| 吊车 | 水泥罐车 | 收割机 |
|---|---|---|
| ![吊车](img/new-assets/vehicle_crane.jpg) | ![水泥罐车](img/new-assets/vehicle_cement_mixer.jpg) | ![收割机](img/new-assets/vehicle_harvester.jpg) |
| **洒水车** | **垃圾清运车** | **路面清扫车** |
| ![洒水车](img/new-assets/vehicle_sprinkler_truck.jpg) | ![垃圾清运车](img/new-assets/vehicle_garbage_truck.jpg) | ![路面清扫车](img/new-assets/vehicle_road_sweeper.jpg) |
| **工程车** | **拉树货车** | **超宽货车** |
| ![工程车](img/new-assets/vehicle_engineering_truck.jpg) | ![拉树货车](img/new-assets/vehicle_tree_truck.jpg) | ![超宽货车](img/new-assets/vehicle_wide_cargo_truck.jpg) |

**超长货车**：![超长货车](img/new-assets/vehicle_long_cargo_truck.jpg)

### 2.5 自动配送物流车（静止 / 自动行驶 / OBB 避障）

| 静止近景 | 自动行驶 | 前方 7 m 放障碍箱后停车避让（6 s 内最小中心距 2.8 m） |
|---|---|---|
| ![配送车-静止](img/new-assets/delivery_static.jpg) | ![配送车-行驶](img/new-assets/delivery_moving.jpg) | ![配送车-避障](img/new-assets/delivery_avoid_obstacle.jpg) |

### 2.6 悬空障碍物（5 种模式）

| 顶部悬空 `top` | 侧向悬空 `side` | 后向悬空 `rear` |
|---|---|---|
| ![顶部悬空](img/new-assets/suspended_top.jpg) | ![侧向悬空](img/new-assets/suspended_side.jpg) | ![后向悬空](img/new-assets/suspended_rear.jpg) |
| **后备箱前向突出 `trunk_front`** | **后备箱侧向突出 `trunk_side`** | |
| ![后备箱前向突出](img/new-assets/suspended_trunk_front.jpg) | ![后备箱侧向突出](img/new-assets/suspended_trunk_side.jpg) | |

### 2.7 翻车车辆（货车侧翻 / 仰翻）

| 侧翻 `rollover=side` | 仰翻 `rollover=upside` |
|---|---|
| ![货车侧翻](img/new-assets/rollover_truck_side.jpg) | ![货车仰翻](img/new-assets/rollover_truck_upside.jpg) |

### 2.8 网页入口

新资产/新场景快捷按钮组（婴幼儿站/坐/躺、三轮车站立/侧翻、动物、农机工程车、配送物流车、悬空障碍物等），
原「婴儿车/预期无模型」占位按钮已移除：

![网页新资产按钮组](img/new-assets/web_ui_new_assets.jpg)

---

## 3. 测试资产修改的方法

### 3.1 修改 / 新增资产（Content 仓库）

1. 在 `OpenHUTB/Content` 仓库 `Content/Carla/Static/Props/<资产目录>/` 下放入导出的
   `SM_*.uasset`、材质/贴图（保持原相对目录，如 `Materials/`、`Textures/`）。
2. 资产目录遵循现有约定：`Content/Carla/Static/Props/<分组>/`，贴图与材质放在同组目录内，
   LFS 跟踪由仓库根 `.gitattributes` 统一处理（`filter=lfs`），不要手工改写。
3. 本地 cook 后部署到运行时：
   - 将修改的 `Content/Carla/Static/Props/<资产目录>` 同步到 UE 4.26 cook 工程（本机 `D:/propscook/Content/Carla/Static/Props/`）；
   - 用 UE 4.26 对 `propscook` 工程执行 Cook，产物位于 `Saved/Cooked/.../Content/Carla/Static/Props/<资产目录>`；
   - 把 cook 产物覆盖到仿真器运行目录 `CARLA_0.9.16/CarlaUE4/Content/Carla/Static/Props/<资产目录>`；
   - 重启 CARLA 服务端（`CarlaUE4.exe`）后再验证。
4. 蓝图名必须与 §1 表一致（`static.prop.<资产名>`）；**改名或新增资产时**同步修改
   `llm/new_assets_ext.py` 的 `_NEW_PROP_BLUEPRINTS`（必要时补充
   `_SPECIAL_VEHICLE_PROP_ALIASES` / `_TRICYCLE_PROP_ALIASES` / `scenario_infant` 的 `pose_map`）。

### 3.2 蓝图存在性检查（不启动 Web 服务）

```python
import carla
world = carla.Client('localhost', 2000).get_world()
lib = world.get_blueprint_library()
for bp in ['static.prop.dog_model_dogstand', 'static.prop.baby_model_tangxia',
           'static.prop.tricycle_sanlunche', 'static.prop.crane_vehicle__qizhongji',
           'static.prop.delivery_vehicle_vehicle_zidongpeisongwuliuche']:
    print(bp, '->', bool(lib.find(bp)))
```

### 3.3 Web 页面 / HTTP 工具验证

启动主分支服务后（`http://localhost:3000/`），可点按钮，也可直接调用 `/tool`：

```bash
curl -s http://127.0.0.1:3000/tool \
  --data-urlencode "tool=spawn_prop" --data-urlencode 'args={"query":"dog"}'
curl -s http://127.0.0.1:3000/tool \
  --data-urlencode "tool=scenario_infant" --data-urlencode 'args={"pose":"lie"}'
curl -s http://127.0.0.1:3000/tool \
  --data-urlencode "tool=spawn_special_vehicle" --data-urlencode 'args={"vehicle_type":"delivery","moving":true}'
curl -s http://127.0.0.1:3000/tool \
  --data-urlencode "tool=scenario_officer" --data-urlencode 'args={"element":"stroller"}'
```

预期：前三条返回 `✅` 且镜头自动切近景/跟随；最后一条返回“婴儿车场景已删除，不再生成”。

### 3.4 无头脚本回归（推荐用于资产修改后逐项检查）

```python
import asyncio, sys
sys.path.insert(0, r'<mcp 仓库>/llm')
import main_ai

async def check():
    c = main_ai.carla_client
    await c.connect('localhost', 2000)
    world = c.world
    before = {a.id for a in world.get_actors()}
    try:
        # 1) 新资产生成 + 第一次出现是否就贴地（gap 应在 0.01~0.05 m）
        for q in ['dog', 'baby_sit', 'tricycle', 'crane']:
            props = await c.spawn_props(q, count=1)
            a = props[0]
            tf = a.get_transform()
            minz = min(p.z for p in a.bounding_box.get_world_vertices(tf))
            surf = main_ai._probe_surface_z(world, tf.location.x, tf.location.y, hint_z=tf.location.z)
            print(q, a.type_id, 'gap=%.3f' % (minz - surf))
        # 2) 婴幼儿场景
        print(await c.scenario_infant(pose='lie'))
        # 3) 三轮车
        print(await c.scenario_two_wheeler('tricycle', 'stand', 1))
        # 4) 配送车自动行驶（等 4 s 看位移；前方放障碍物看 min 中心距不 < 0.6 m）
        r = await c.spawn_special_vehicle('delivery', moving=True)
        print(r)
        await asyncio.sleep(4)
    finally:
        for t in getattr(c, 'scenario_tasks', []):
            t.cancel()
        if getattr(c, 'view_follow_task', None):
            c.view_follow_task.cancel()
        c.is_view_following = False
        await asyncio.sleep(0.5)
        for a in [x for x in world.get_actors() if x.id not in before]:
            try: a.destroy()
            except Exception: pass

asyncio.run(check())
```

### 3.5 判定标准（本次主分支实测结果）

在 `Town10HD_Opt` 地图、同步模式 20 Hz、CARLA 0.9.16 + 已部署全部新资产的环境下，主分支代码实测：

| 检查项 | 结果 |
|---|---|
| 17 类新/旧道具（狗站/躺、牛、羊、猪、猫、鸡、婴幼儿站/坐/躺、三轮车、载货三轮车、吊车、水泥罐车、收割机、配送车等）生成 | 全部成功，蓝图正确 |
| 首次贴地 `minz - surface` | 全部 0.01 m（婴幼儿/道具无陷地、无悬空） |
| 婴幼儿场景（躺卧）、三轮车（站立） | 成功且 gap = 0.01 m |
| 婴儿车：`spawn_props('stroller')` / `scenario_officer('stroller')` / `spawn_prop_impl('婴儿车')` | 全部拒绝（返回空 / “已删除”） |
| 配送物流车自动行驶 | 4 s 前进 16.06 m，轨迹平滑（z 恒定 1.61），贴地 gap = 0.01 m |
| 配送车前方 7 m 放障碍箱 | 6 s 内与障碍中心最小距离 2.8 m（未穿模，OBB 避障生效） |
| 吊车（静态车辆资产） | 生成于车道、gap = 0.01 m |
| 顶部悬空障碍物 | 离地 5.0 m 悬空成功 |
| 仰翻货车（`rollover='upside'`） | roll=180°，翻转后最低点 gap = 0.03 m |
| Web 界面 | 婴幼儿/物流车/悬空/三轮车新按钮存在；婴儿车按钮已移除 |
| 工具 schema / 快速意图 | `scenario_infant`、`scenario_suspended_obstacle` 已注册；`spawn_prop` 不再限制枚举；“婴幼儿坐姿/生成配送车/放一只狗”命中本地意图 |
| 测试后清理 | 自建 actors 全部销毁，剩余 0 |

> 贴地检查时若同一位置上方有其他道具（如 2.7 m 高的水泥罐车），深度探针会先打到上方道具，
> 造成 `gap` 为负的假象；请像 2.4 示例那样单独生成少量道具后再测，或用 `_waypoint_z` 作参考。

---

## 4. 提交方式

- **资产（工蜂 Content）**：`feature/add-custom-static-props` 分支，Git LFS 上传更新后的 uasset/材质/README，
  向 `OpenHUTB/Content` 的 `master` 提 MR。
- **代码（GitHub mcp）**：分支 `feature/new-assets-and-stability`，包含 `llm/main_ai.py`（末尾扩展加载）、
  `llm/new_assets_ext.py`、本页文档与 `mkdocs.yml` 导航项，向 `OpenHUTB/mcp` 的 `main` 提 PR。
- 提交前本地验证文档：`python -m mkdocs build --strict`（或 `mkdocs build`）。

常用改动自检命令：

```bash
python -c "import ast; ast.parse(open('llm/main_ai.py', encoding='utf-8').read())"
python -c "import ast; ast.parse(open('llm/new_assets_ext.py', encoding='utf-8').read())"
python -m mkdocs build
```
