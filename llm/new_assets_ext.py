# -*- coding: utf-8 -*-
# ============================================================================
# new_assets_ext.py —— 新资产与稳定性扩展（由 main_ai.py 末尾 exec 进同一全局命名空间）
# 内容：
#   1) 新资产道具映射（动物/婴幼儿/三轮车/农机工程车/配送物流车等 33+ 项，兼容中文别名）
#   2) 静态道具统一贴地（首次出现即贴地，不先陷地/悬空再跳正）
#   3) 场景：婴幼儿（站/坐/躺）、悬空障碍物（顶部/侧向/后向/后备箱）、翻车（侧翻/仰翻）
#   4) 特殊车辆：配送物流车沿车道自动行驶（OBB 避障，不穿模）+ 吊车/搅拌车/超宽货车等
#   5) 稳定性：行驶抖动（60Hz 密采样路径 + 平滑）、摩托车扭矩稳定、跟随相机平滑
#   6) 婴儿车（stroller）模型与入口删除；Web 快捷按钮更新
# ============================================================================
import time as _time
try:
    import numpy as _np
except Exception:
    _np = None

# 新资产道具蓝图映射（prop 别名 -> CARLA 蓝图名）
_NEW_PROP_BLUEPRINTS = {
    # —— 既有路面障碍物（保持兼容）——
    'cone': 'static.prop.constructioncone',
    'barrier': 'static.prop.barrier',
    'streetbarrier': 'static.prop.streetbarrier',
    'water_barrier': 'static.prop.barrel',
    'barrel': 'static.prop.barrel',
    'warning': 'static.prop.trafficwarning',
    'traffic_warning': 'static.prop.trafficwarning',
    'construction_sign': 'static.prop.warningconstruction',
    'warning_construction': 'static.prop.warningconstruction',
    'accident_sign': 'static.prop.warningaccident',
    'warning_accident': 'static.prop.warningaccident',
    'chain_barrier': 'static.prop.chainbarrier',
    'chain': 'static.prop.chainbarrier',
    'chain_end': 'static.prop.chainbarrierend',
    'box': 'static.prop.box01',
    'box01': 'static.prop.box01',
    'box02': 'static.prop.box02',
    'box03': 'static.prop.box03',
    'broken_box': 'static.prop.creasedbox01',
    'plastic_bag': 'static.prop.plasticbag',
    'trash_bag': 'static.prop.trashbag',
    'haybale': 'static.prop.haybale',
    'iron_plank': 'static.prop.ironplank',
    'container': 'static.prop.container',
    'kiosk': 'static.prop.kiosk_01',
    'toll_booth': 'static.prop.kiosk_01',
    'busstop': 'static.prop.busstop',
    'bus_stop': 'static.prop.busstop',
    'foodcart': 'static.prop.foodcart',
    # —— 动物（站/躺 成对）——
    'dog': 'static.prop.dog_model_dogstand',
    'dog_stand': 'static.prop.dog_model_dogstand',
    '狗': 'static.prop.dog_model_dogstand',
    'dog_lying': 'static.prop.dog_model_doglying',
    '狗躺卧': 'static.prop.dog_model_doglying',
    'cow': 'static.prop.cow_model_cowstand',
    '牛': 'static.prop.cow_model_cowstand',
    'cow_lying': 'static.prop.cow_model_cowlying',
    '牛躺卧': 'static.prop.cow_model_cowlying',
    'sheep': 'static.prop.sheep_model_sheepstand',
    '羊': 'static.prop.sheep_model_sheepstand',
    'sheep_lying': 'static.prop.sheep_model_sheeplying',
    '羊躺卧': 'static.prop.sheep_model_sheeplying',
    'pig': 'static.prop.pig_model_pigstand',
    '猪': 'static.prop.pig_model_pigstand',
    'pig_lying': 'static.prop.pig_model_piglying',
    '猪躺卧': 'static.prop.pig_model_piglying',
    'cat': 'static.prop.cat_model_catstand',
    '猫': 'static.prop.cat_model_catstand',
    'cat_lying': 'static.prop.cat_model_catlying',
    '猫躺卧': 'static.prop.cat_model_catlying',
    'chicken': 'static.prop.chicken_model_chickenstand',
    '鸡': 'static.prop.chicken_model_chickenstand',
    'chicken_lying': 'static.prop.chicken_model_chickenlying',
    '鸡躺卧': 'static.prop.chicken_model_chickenlying',
    # —— 婴幼儿（站/坐/躺）——
    'baby': 'static.prop.baby_model_zhanli',
    'baby_stand': 'static.prop.baby_model_zhanli',
    '婴幼儿': 'static.prop.baby_model_zhanli',
    '婴幼儿站立': 'static.prop.baby_model_zhanli',
    'baby_sit': 'static.prop.baby_model_zuozi',
    '婴幼儿坐姿': 'static.prop.baby_model_zuozi',
    'baby_lying': 'static.prop.baby_model_tangxia',
    '婴幼儿躺卧': 'static.prop.baby_model_tangxia',
    # —— 三轮车 ——
    'tricycle': 'static.prop.tricycle_sanlunche',
    '三轮车': 'static.prop.tricycle_sanlunche',
    'cargo_tricycle': 'static.prop.cargo_tricycle_vehicle_lahuosanlun',
    '载货三轮车': 'static.prop.cargo_tricycle_vehicle_lahuosanlun',
    'courier_tricycle': 'static.prop.courier_tricycle_vehicle_kuaidisanlun',
    '快递三轮车': 'static.prop.courier_tricycle_vehicle_kuaidisanlun',
    'tricycle_raincoat': 'static.prop.tricycle_raincoat_vehicle_chuanyuyijiashiyuan',
    '雨衣三轮车': 'static.prop.tricycle_raincoat_vehicle_chuanyuyijiashiyuan',
    'tricycle_overturned': 'static.prop.tricycle_overturned_cefansanlunche',
    '侧翻三轮车': 'static.prop.tricycle_overturned_cefansanlunche',
    'tricycle_umbrella': 'static.prop.tricycle_umbrella_vehicle_sanlunchedayusanjiashiyuan',
    '打伞三轮车': 'static.prop.tricycle_umbrella_vehicle_sanlunchedayusanjiashiyuan',
    # —— 农机 / 工程车 / 货车 / 物流车 ——
    'harvester': 'static.prop.harvester_vehicle_shougeji',
    '收割机': 'static.prop.harvester_vehicle_shougeji',
    'tree_truck': 'static.prop.tree_truck_vehicle_lashuhuoche',
    '拉树货车': 'static.prop.tree_truck_vehicle_lashuhuoche',
    'wide_cargo_truck': 'static.prop.wide_cargo_truck_vehicle_lachaokuanhuowu',
    '超宽货车': 'static.prop.wide_cargo_truck_vehicle_lachaokuanhuowu',
    'long_cargo_truck': 'static.prop.long_cargo_truck_vehicle_lachaochanghuowu',
    '超长货车': 'static.prop.long_cargo_truck_vehicle_lachaochanghuowu',
    'crane': 'static.prop.crane_vehicle__qizhongji',
    '吊车': 'static.prop.crane_vehicle__qizhongji',
    'sprinkler_truck': 'static.prop.sprinkler_truck_vehicle_sashuiche',
    '洒水车': 'static.prop.sprinkler_truck_vehicle_sashuiche',
    'cement_mixer': 'static.prop.cement_mixer_vehicle_shuiniguanche',
    '水泥罐车': 'static.prop.cement_mixer_vehicle_shuiniguanche',
    'garbage_truck': 'static.prop.garbage_truck_vehicle_lajiqingyunche',
    '垃圾清运车': 'static.prop.garbage_truck_vehicle_lajiqingyunche',
    'road_sweeper': 'static.prop.road_sweeper_vehicle__lumianqingsaoche',
    '路面清扫车': 'static.prop.road_sweeper_vehicle__lumianqingsaoche',
    'engineering_truck': 'static.prop.engineering_truck_vehicle_gongchengche',
    '工程车': 'static.prop.engineering_truck_vehicle_gongchengche',
    'delivery_vehicle': 'static.prop.delivery_vehicle_vehicle_zidongpeisongwuliuche',
    '配送车': 'static.prop.delivery_vehicle_vehicle_zidongpeisongwuliuche',
    '物流车': 'static.prop.delivery_vehicle_vehicle_zidongpeisongwuliuche',
    '自动配送物流车': 'static.prop.delivery_vehicle_vehicle_zidongpeisongwuliuche',
}


# ---------------------------------------------------------------------------
# 视角辅助（近景 / 偏移近景 / 聚焦；广场空位查找）
# ---------------------------------------------------------------------------
def _set_spectator_closeup(self, loc, yaw=None, distance=8.0, height=3.0, look_z=0.0):
    """把观察镜头摆到 loc 的 yaw 方向 distance 处、抬高 height，并看向 loc（+look_z）。"""
    try:
        self.stop_view_follow_sync()
        if getattr(self, 'world', None) is None or loc is None:
            return
        if yaw is None:
            yaw = 45.0
        rad = math.radians(float(yaw))
        cx = float(loc.x) + float(distance) * math.cos(rad)
        cy = float(loc.y) + float(distance) * math.sin(rad)
        cz = float(loc.z) + float(height)
        look_pitch = -math.degrees(math.atan2(float(height) - float(look_z), max(float(distance), 0.1)))
        look_yaw = float(yaw) + 180.0
        self.world.get_spectator().set_transform(carla.Transform(
            carla.Location(cx, cy, cz),
            carla.Rotation(pitch=look_pitch, yaw=look_yaw, roll=0.0)))
    except Exception as e:
        app_logger.warning(f"⚠️ 设置近景视角失败: {e}")


def _set_spectator_off(self, loc, off_x, off_y, height=3.0, look_z=0.0):
    """相对 loc 的偏移量 (off_x, off_y) 摆近景镜头。"""
    try:
        cam_yaw = math.degrees(math.atan2(float(off_y), float(off_x)))
        _set_spectator_closeup(self, loc, yaw=cam_yaw,
                               distance=math.hypot(float(off_x), float(off_y)),
                               height=height, look_z=look_z)
    except Exception as e:
        app_logger.warning(f"⚠️ 设置偏移视角失败: {e}")


def _focus_spectator_on(self, actors, fallback_loc=None, overhead_height=45.0, follow=False):
    """把镜头聚焦到 actors 里第一个存活目标；follow=True 时切换为第三人称跟随。"""
    target = None
    for a in actors or []:
        try:
            if a is not None and a.is_alive:
                target = a
                break
        except Exception:
            continue
    if target is not None:
        if follow:
            try:
                self.start_view_follow('third_person', target)
                self._update_third_person_view(target)
                return
            except Exception as e:
                app_logger.warning(f"⚠️ 跟随新目标失败，回退俯视: {e}")
        try:
            loc = target.get_location()
        except Exception:
            loc = None
        if loc is None or (abs(loc.x) < 1e-3 and abs(loc.y) < 1e-3):
            loc = fallback_loc
    else:
        loc = fallback_loc
    if loc is not None:
        self._set_spectator_overhead(loc, height=overhead_height)


_PLAZA_CENTER = (96.6, 136.4)
_PLAZA_OFFSETS = [(0, 0), (3, 0), (-3, 0), (6, 0), (0, 3), (3, 3), (-3, 3), (6, 3),
                  (0, 6), (3, 6), (-3, 6), (6, 6), (0, -2.5), (3, -2.5), (6, -2.5),
                  (-2.0, 4.5), (4.5, 1.5), (1.5, -4.5), (4.5, -4.5)]


def _plaza_candidates(self):
    cx, cy = _PLAZA_CENTER
    return [carla.Location(cx + dx, cy + dy, 0.2) for dx, dy in _PLAZA_OFFSETS]


def _find_free_plaza_spot(self, min_dist=2.0, used=None):
    """在广场网格候选中找一个与现有车/道具/行人（及 used）距离都 >= min_dist 的空位。"""
    try:
        occupied = []
        w = getattr(self, 'world', None)
        if w is not None:
            for a in w.get_actors():
                try:
                    if not str(a.type_id).startswith(('vehicle.', 'static.', 'walker.')):
                        continue
                    L = a.get_location()
                    if abs(float(L.x)) < 1e-3 and abs(float(L.y)) < 1e-3:
                        continue
                    occupied.append((float(L.x), float(L.y)))
                except Exception:
                    continue
        if used:
            occupied.extend(list(used))
        cands = _plaza_candidates(self)
        for c in cands:
            ok = True
            for ox, oy in occupied:
                if math.hypot(float(c.x) - ox, float(c.y) - oy) < float(min_dist):
                    ok = False
                    break
            if ok:
                return c
        # 广场网格已占满：返回 None，由调用方回退到车道空位，避免多个道具叠在同一格
        return None
    except Exception as e:
        app_logger.warning(f"⚠️ 查找广场空位失败: {e}")
        return None


def stop_view_follow_sync(self):
    """同步停止视角跟随（供近景取景前调用，不等待任务完成）。"""
    try:
        self.is_view_following = False
        t = getattr(self, 'view_follow_task', None)
        if t is not None and not t.done():
            t.cancel()
        self.view_follow_task = None
    except Exception:
        pass


CarlaClient._set_spectator_closeup = _set_spectator_closeup
CarlaClient._set_spectator_off = _set_spectator_off
CarlaClient._focus_spectator_on = _focus_spectator_on
CarlaClient._plaza_candidates = _plaza_candidates
CarlaClient._find_free_plaza_spot = _find_free_plaza_spot
CarlaClient.stop_view_follow_sync = stop_view_follow_sync


# ---------------------------------------------------------------------------
# 扩展版 spawn_props：新资产映射 + 中文别名 + static.prop.* 通配 + 自动空位/近景取景
# ---------------------------------------------------------------------------
async def _spawn_props_ext(self, prop_type='cone', count=1, location=None, height=None, yaw=None):
    count = int(count or 1)
    if getattr(self, 'world', None) is None:
        app_logger.error("❌ 未连接到CARLA服务器")
        return []
    world = self.world
    key = str(prop_type or 'cone').strip()
    low = key.lower()
    if '婴儿车' in key or 'stroller' in low:
        app_logger.warning("⚠️ 婴儿车模型已删除，不再生成")
        return []
    blueprint_library = world.get_blueprint_library()
    blueprint = None
    if low.startswith('static.prop.'):
        if '*' in low:
            try:
                cands = list(blueprint_library.filter(low))
                blueprint = random.choice(cands) if cands else None
            except Exception:
                blueprint = None
        else:
            try:
                blueprint = blueprint_library.find(key)
            except Exception:
                blueprint = None
    else:
        bp_id = _NEW_PROP_BLUEPRINTS.get(low) or _NEW_PROP_BLUEPRINTS.get(key) or f'static.prop.{key}'
        try:
            blueprint = blueprint_library.find(bp_id)
        except Exception:
            blueprint = None
    if blueprint is None:
        app_logger.warning(f"⚠️ 找不到道具蓝图: {prop_type}")
        return []

    spawned_props = []
    used = []
    for i in range(count):
        try:
            if location is not None:
                jitter = 2.0 if count > 1 else 0.0
                sx = float(location.x) + (random.uniform(-jitter, jitter) if jitter else 0.0)
                sy = float(location.y) + (random.uniform(-jitter, jitter) if jitter else 0.0)
                sz = float(location.z) + 0.1
            else:
                spot = self._find_free_plaza_spot(min_dist=2.0, used=used)
                if spot is None:
                    wps = self._get_driving_waypoints(6.0)
                    w = random.choice(wps) if wps else None
                    if w is None:
                        continue
                    spot = carla.Location(w.transform.location.x,
                                          w.transform.location.y,
                                          w.transform.location.z + 0.1)
                sx, sy, sz = float(spot.x), float(spot.y), float(spot.z)
            used.append((sx, sy))
            rot = carla.Rotation(yaw=float(yaw) if yaw is not None else (random.uniform(0, 360) if location is None else 0.0))
            prop = world.try_spawn_actor(blueprint, carla.Transform(carla.Location(sx, sy, sz), rot))
            if prop:
                self.actors.append(prop)
                spawned_props.append(prop)
                try:
                    tl = prop.get_transform().location
                except Exception:
                    tl = carla.Location(sx, sy, sz)
                app_logger.info(f"🚧 [第{len(spawned_props)}个] ID={prop.id} | {blueprint.id} | 位置=({tl.x:.1f}, {tl.y:.1f})")
            else:
                app_logger.warning("⚠️ 道具生成失败，位置可能被占用")
        except Exception as e:
            app_logger.error(f"❌ 生成道具出错: {e}")

    if spawned_props:
        try:
            last = spawned_props[-1]
            tf = last.get_transform()
            ext = last.bounding_box.extent
            size = max(float(ext.x), float(ext.y), float(ext.z))
            self._set_spectator_closeup(tf.location, yaw=float(tf.rotation.yaw) + 35.0,
                                        distance=max(5.0, size * 3.0 + 2.2),
                                        height=max(2.0, size * 1.6 + 1.2), look_z=0.0)
        except Exception:
            try:
                xs = [p.get_location().x for p in spawned_props]
                ys = [p.get_location().y for p in spawned_props]
                zs = [p.get_location().z for p in spawned_props]
                self._set_spectator_overhead(
                    carla.Location(sum(xs) / len(xs), sum(ys) / len(ys), sum(zs) / len(zs)), height=18.0)
            except Exception as e:
                app_logger.warning(f"⚠️ 道具取景失败，回退俯视: {e}")
    app_logger.info(f"✅ 共生成 {len(spawned_props)} 个道具，ID列表: {[p.id for p in spawned_props]}")
    return spawned_props


CarlaClient.spawn_props = _spawn_props_ext


# ---------------------------------------------------------------------------
# 静态道具沿车道自动行驶（配送物流车等）
# ---------------------------------------------------------------------------
def _start_driving_static(self, actor, speed=6.0, dt=0.05):
    try:
        loop = asyncio.get_event_loop()
        task = loop.create_task(self._drive_static_actor(actor, speed=speed, dt=dt))
        tasks = getattr(self, 'scenario_tasks', None)
        if tasks is None:
            tasks = []
            self.scenario_tasks = tasks
        tasks.append(task)
        return task
    except Exception as e:
        app_logger.warning(f"⚠️ 启动静态道具行驶失败: {e}")
        return None


CarlaClient._start_driving_static = _start_driving_static


_SPECIAL_VEHICLE_PROP_ALIASES = {
    'delivery': 'delivery_vehicle', 'delivery_vehicle': 'delivery_vehicle',
    '物流车': 'delivery_vehicle', '配送车': 'delivery_vehicle',
    '配送物流车': 'delivery_vehicle', '自动配送物流车': 'delivery_vehicle',
    'crane': 'crane', '吊车': 'crane', '起重机': 'crane',
    'mixer': 'cement_mixer', 'cement_mixer': 'cement_mixer',
    '搅拌车': 'cement_mixer', '水泥罐车': 'cement_mixer',
    'oversize_truck': 'wide_cargo_truck', 'wide_cargo_truck': 'wide_cargo_truck',
    '超宽货车': 'wide_cargo_truck',
    'long_cargo_truck': 'long_cargo_truck', '超长货车': 'long_cargo_truck',
    'harvester': 'harvester', '收割机': 'harvester',
    'garbage_truck': 'garbage_truck', '垃圾清运车': 'garbage_truck',
    'sprinkler': 'sprinkler_truck', 'sprinkler_truck': 'sprinkler_truck', '洒水车': 'sprinkler_truck',
    'road_sweeper': 'road_sweeper', '路面清扫车': 'road_sweeper',
    'engineering_truck': 'engineering_truck', '工程车': 'engineering_truck',
    'tree_truck': 'tree_truck', '拉树货车': 'tree_truck',
}

_orig_spawn_special_vehicle = CarlaClient.spawn_special_vehicle


async def _spawn_special_vehicle_ext(self, vehicle_type='ambulance', moving=True, count=1, anchor_loc=None):
    raw = str(vehicle_type or '').strip()
    prop_key = _SPECIAL_VEHICLE_PROP_ALIASES.get(raw.lower()) or _SPECIAL_VEHICLE_PROP_ALIASES.get(raw)
    if prop_key is None:
        return await _orig_spawn_special_vehicle(self, vehicle_type, moving, count, anchor_loc=anchor_loc)
    if getattr(self, 'world', None) is None:
        return {"success": False, "error": "未连接到CARLA服务器"}
    waypoints = self._get_driving_waypoints(8.0)
    if anchor_loc is not None:
        waypoints.sort(key=lambda w: w.transform.location.distance(anchor_loc))
    else:
        random.shuffle(waypoints)
    is_delivery = (prop_key == 'delivery_vehicle')
    spawned, desc, used = [], [], []
    for _ in range(int(count)):
        pick = None
        for wp in waypoints[:40]:
            L = wp.transform.location
            if any(math.hypot(L.x - ux, L.y - uy) < 5.0 for ux, uy in used):
                continue
            busy = False
            try:
                for a in self.world.get_actors().filter('vehicle.*'):
                    if a.get_location().distance(L) < 5.0:
                        busy = True
                        break
            except Exception:
                pass
            if busy:
                continue
            pick = wp
            used.append((L.x, L.y))
            break
        if pick is None:
            continue
        L = pick.transform.location
        yaw = pick.transform.rotation.yaw
        props = await self.spawn_props(prop_key, count=1,
                                       location=carla.Location(L.x, L.y, L.z + 0.1), yaw=yaw)
        if not props:
            continue
        a = props[0]
        spawned.append(a)
        if is_delivery and moving:
            self._start_driving_static(a, speed=6.0)
            desc.append(f"自动行驶 ID={a.id} ({a.type_id})")
        else:
            desc.append(f"静止 ID={a.id} ({a.type_id})")
    if not spawned:
        return {"success": False, "scenario": f"特殊任务车辆-{vehicle_type}",
                "error": "生成失败（未找到蓝图或车道空位）"}
    if is_delivery and moving:
        try:
            self._focus_spectator_on(spawned, fallback_loc=None, overhead_height=20.0, follow=True)
        except Exception:
            pass
        note = "自动配送物流车为 Content 静态资产，沿车道自动行驶并带 OBB 避障（前方有车/道具会等待）"
    else:
        note = "该资产为静态道具（无动力学蓝图），按车道位姿摆放展示"
    return {"success": True,
            "scenario": f"特殊任务车辆-{vehicle_type}({'行进' if (is_delivery and moving) else '静止'})",
            "map": self.world.get_map().name.split('/')[-1],
            "spawned_count": len(spawned),
            "note": note,
            "details": desc}


CarlaClient.spawn_special_vehicle = _spawn_special_vehicle_ext


_TRICYCLE_PROP_ALIASES = {
    'tricycle': 'tricycle', '三轮车': 'tricycle',
    'cargo_tricycle': 'cargo_tricycle', '载货三轮车': 'cargo_tricycle',
    'courier_tricycle': 'courier_tricycle', '快递三轮车': 'courier_tricycle',
    'tricycle_raincoat': 'tricycle_raincoat', '雨衣三轮车': 'tricycle_raincoat',
    'tricycle_overturned': 'tricycle_overturned', '侧翻三轮车': 'tricycle_overturned',
    'tricycle_umbrella': 'tricycle_umbrella', '打伞三轮车': 'tricycle_umbrella',
}

_orig_scenario_two_wheeler_ext = CarlaClient.scenario_two_wheeler


async def _scenario_two_wheeler_ext(self, vehicle_type='bicycle', state='stand', count=2, anchor_loc=None):
    raw = str(vehicle_type or '').strip()
    key = _TRICYCLE_PROP_ALIASES.get(raw.lower()) or _TRICYCLE_PROP_ALIASES.get(raw)
    if key is None:
        return await _orig_scenario_two_wheeler_ext(self, vehicle_type, state, count, anchor_loc=anchor_loc)
    if getattr(self, 'world', None) is None:
        return {"success": False, "error": "未连接到CARLA服务器"}
    st = str(state or 'stand').lower()
    prop_key = 'tricycle_overturned' if st == 'fallen' else key
    waypoints = self._get_driving_waypoints(6.0)
    if anchor_loc is not None:
        waypoints.sort(key=lambda w: w.transform.location.distance(anchor_loc))
    else:
        random.shuffle(waypoints)
    spawned, desc, used = [], [], []
    for _ in range(int(count)):
        pick = None
        for wp in waypoints[:40]:
            L = wp.transform.location
            if any(math.hypot(L.x - ux, L.y - uy) < 4.0 for ux, uy in used):
                continue
            busy = False
            try:
                for a in self.world.get_actors().filter('vehicle.*'):
                    if a.get_location().distance(L) < 4.0:
                        busy = True
                        break
            except Exception:
                pass
            if busy:
                continue
            pick = wp
            used.append((L.x, L.y))
            break
        if pick is None:
            continue
        L = pick.transform.location
        props = await self.spawn_props(prop_key, count=1,
                                       location=carla.Location(L.x, L.y, L.z + 0.1),
                                       yaw=pick.transform.rotation.yaw)
        if not props:
            continue
        a = props[0]
        spawned.append(a)
        if st == 'move':
            self._start_driving_static(a, speed=5.0)
            desc.append(f"行进 ID={a.id} ({a.type_id})")
        elif st == 'fallen':
            desc.append(f"倒地 ID={a.id} ({a.type_id})")
        else:
            desc.append(f"站立 ID={a.id} ({a.type_id})")
    return {"success": bool(spawned),
            "scenario": f"{vehicle_type}-{state}",
            "map": self.world.get_map().name.split('/')[-1],
            "spawned_count": len(spawned),
            "note": "三轮车为 Content 静态资产，行进/倒地使用对应姿态模型",
            "details": desc}


CarlaClient.scenario_two_wheeler = _scenario_two_wheeler_ext


async def _scenario_infant(self, height=None, pose='stand', count=1, anchor_loc=None):
    """婴幼儿场景：pose=stand 站立 / sit 坐姿 / lie 躺卧（均为 Content 静态资产，自动贴地）。"""
    if getattr(self, 'world', None) is None:
        return {"success": False, "error": "未连接到CARLA服务器"}
    p = str(pose or 'stand').strip().lower()
    pose_map = {'stand': 'baby', '站立': 'baby', 'baby': 'baby', 'baby_stand': 'baby',
                'sit': 'baby_sit', 'sitting': 'baby_sit', '坐姿': 'baby_sit', '坐': 'baby_sit',
                'baby_sit': 'baby_sit',
                'lie': 'baby_lying', 'lying': 'baby_lying', '躺卧': 'baby_lying',
                '躺下': 'baby_lying', 'baby_lying': 'baby_lying'}
    key = pose_map.get(p, 'baby')
    label_map = {'baby': '婴幼儿-站立', 'baby_sit': '婴幼儿-坐姿', 'baby_lying': '婴幼儿-躺卧'}
    label = label_map[key]
    spawned = []
    for _ in range(int(count or 1)):
        props = await self.spawn_props(key, count=1, location=anchor_loc)
        spawned.extend(props)
    if not spawned:
        return {"success": False, "scenario": label,
                "error": "婴幼儿模型生成失败（未找到蓝图或位置被占用）"}
    return {"success": True, "scenario": label,
            "map": self.world.get_map().name.split('/')[-1],
            "spawned_count": len(spawned),
            "note": "婴幼儿为 Content 静态资产（站/坐/躺），生成即按包围盒最低点贴地",
            "details": [f"ID={a.id} ({a.type_id})" for a in spawned]}


CarlaClient.scenario_infant = _scenario_infant

# ---- 原 wrapper 已测试代码块（贴地/持久化/避障/摩托/相机）----
_RIGID_TASKS = set()
_RIGID_OFFSETS = {}  # (child.id, parent.id) -> 可变 offset（供贴地/叠放修正调整局部高度）
_GROUND_Z_CACHE = {}  # (round(x,1), round(y,1)) -> 深度相机实测的真实地面高度
_SPAWN_AUTOFIX_SKIP = 0  # >0 时跳过生成期自动贴地（如外卖箱由挂载逻辑自行定位）


def _local_to_world(parent_tf, offset):
    """把 parent 局部坐标 offset（x 前 / y 右 / z 上）换算为世界坐标。"""
    rot = parent_tf.rotation
    fwd = rot.get_forward_vector()
    right = rot.get_right_vector()
    up = rot.get_up_vector()
    loc = parent_tf.location
    return carla.Location(
        x=loc.x + fwd.x * offset.x + right.x * offset.y + up.x * offset.z,
        y=loc.y + fwd.y * offset.x + right.y * offset.y + up.y * offset.z,
        z=loc.z + fwd.z * offset.x + right.z * offset.y + up.z * offset.z)


async def _spawn_rollover_vehicle(self, vehicle_type='car', rollover='side',
                                  map_name=None, anchor_loc=None):
    """翻车车辆：side 侧翻 / upside 仰翻；truck 用重型卡车蓝图表现货车。"""
    if self.world is None:
        return {"success": False, "error": "未连接到CARLA服务器"}
    blueprint_library = self.world.get_blueprint_library()
    bp_map = {
        'car': ['vehicle.tesla.model3', 'vehicle.audi.a2', 'vehicle.ford.mustang'],
        'van': ['vehicle.mercedes.sprinter'],  # 厢式货车
        'truck': ['vehicle.carlamotors.european_hgv', 'vehicle.carlamotors.firetruck',
                  'vehicle.carlamotors.carlacola', 'vehicle.mercedes.sprinter'],  # 重型卡车/货柜车
    }
    candidates = bp_map.get(vehicle_type.lower())
    if not candidates:
        return {"success": False, "error": f"不支持的类型: {vehicle_type}（car汽车/van货车近似）"}
    blueprint = None
    for c in candidates:
        blueprint = blueprint_library.find(c)
        if blueprint:
            break
    if not blueprint:
        return {"success": False, "error": f"找不到蓝图: {candidates}"}
    # 显式设色，避免翻倒车辆随机成灰白不易辨认
    if blueprint.has_attribute('color'):
        palette = {'car': ['198,40,40', '33,87,178', '245,245,245'],
                   'van': ['235,235,235'], 'truck': ['231,0,0']}
        blueprint.set_attribute('color', random.choice(palette.get(vehicle_type.lower(), ['198,40,40'])))

    spawn_points = self.world.get_map().get_spawn_points()
    random.shuffle(spawn_points)
    if anchor_loc is not None:
        spawn_points.sort(key=lambda sp: sp.location.distance(anchor_loc))
    roll = 180 if rollover == 'upside' else random.choice([85, -85])
    yaw = random.uniform(0, 360)
    target_rot = carla.Rotation(pitch=0, yaw=yaw, roll=roll)
    vehicle = None
    loc = spawn_points[0].location
    spawn_loc = None
    current_map = self.world.get_map()
    for sp in spawn_points[:25]:
        base = sp.location
        base.z = max(base.z, 0.5)
        # 带翻转角直接 spawn 会与地面碰撞返回 None：先无旋转生成，再按包围盒抬升后旋转贴地
        try:
            v = self.world.try_spawn_actor(blueprint, carla.Transform(
                carla.Location(base.x, base.y, base.z + 0.5), carla.Rotation()))
        except Exception:
            v = None
        if not v:
            continue
        v.set_simulate_physics(False)
        try:
            probe_tf = carla.Transform(carla.Location(base.x, base.y, base.z + 0.5), target_rot)
            minz = min(p.z for p in v.bounding_box.get_world_vertices(probe_tf))
            # spawn_points 的 z 比实际路面高约 0.6m，这里用车道点高度作为真实地面
            ground_z = base.z
            try:
                ground_z = current_map.get_waypoint(
                    carla.Location(base.x, base.y, base.z)).transform.location.z
            except Exception:
                pass
            dz = (ground_z + 0.03) - minz  # 让翻转后车体最低点贴地（+3cm 防穿模）
            spawn_loc = carla.Location(base.x, base.y, base.z + 0.5 + dz)
            v.set_transform(carla.Transform(spawn_loc, target_rot))
            vehicle = v
            loc = base
            break
        except Exception:
            try:
                v.destroy()
            except Exception:
                pass
    if not vehicle:
        return {"success": False, "error": "翻倒车生成失败（未找到空位）"}
    self.actors.append(vehicle)
    # 以翻转后包围盒世界中心为焦点，车头侧前方 3/4 近景展示翻倒姿态与车身
    try:
        actual_tf = carla.Transform(spawn_loc, target_rot)
        verts = vehicle.bounding_box.get_world_vertices(actual_tf)
        center = carla.Location(x=sum(p.x for p in verts) / 8.0,
                                y=sum(p.y for p in verts) / 8.0,
                                z=sum(p.z for p in verts) / 8.0)
        ext = vehicle.bounding_box.extent
        size = max(ext.x, ext.y) * 2.0
        self._set_spectator_closeup(center, yaw=yaw + 34.0,
                                    distance=size * 0.92 + 2.6,
                                    height=max(2.0, ext.z + 1.2),
                                    look_z=0.0)
    except Exception:
        self._focus_spectator_on([vehicle], fallback_loc=loc, overhead_height=20.0)
    note = ("重型卡车蓝图表现货车" if vehicle_type.lower() == 'truck'
            and 'sprinter' not in blueprint.id else
            "无载货货车蓝图，货车用奔驰Sprinter厢式车近似"
            if vehicle_type.lower() in ('van', 'truck') else "")
    return {"success": True,
            "scenario": f"翻车车辆-{vehicle_type}({'仰翻' if rollover == 'upside' else '侧翻'})",
            "map": self.world.get_map().name.split('/')[-1],
            "spawned_count": 1,
            "details": [f"ID={vehicle.id} ({blueprint.id}) roll={roll}°"],
            "note": note}


async def _scenario_suspended_obstacle(self, mode='top', prop='box01', height=None,
                                       lateral=None, distance=25.0, vehicle_type='car',
                                       anchor_loc=None):
    """固定悬空障碍物（顶部/侧向/后向）与车身突出悬空物（后备箱前向/侧向）。

    mode: top 车道上方悬空 / side 车道侧向悬空 / rear 车道后方悬空
          trunk_front 后备箱货物向前突出 / trunk_side 后备箱货物向侧面突出
    """
    if self.world is None:
        return {"success": False, "error": "未连接到CARLA服务器"}
    mode_map = {'top': 'top', 'overhead': 'top',
                'side': 'side', 'lateral': 'side',
                'rear': 'rear', 'back': 'rear',
                'trunk_front': 'trunk_front',
                'trunk_side': 'trunk_side'}
    mode_key = mode_map.get(str(mode).lower(), 'top')
    label_map = {'top': '顶部悬空', 'side': '侧向悬空', 'rear': '后向悬空',
                 'trunk_front': '后备箱前向突出', 'trunk_side': '后备箱侧向突出'}
    label = label_map.get(mode_key, '顶部悬空')
    lib = self.world.get_blueprint_library()
    current_map = self.world.get_map().name.split('/')[-1]
    # 车道中心线上、附近无车且非路口的点
    waypoints = [w for w in self._get_driving_waypoints(20.0) if not w.is_junction]
    if anchor_loc is not None:
        waypoints.sort(key=lambda w: w.transform.location.distance(anchor_loc))
    if not waypoints:
        return {"success": False, "error": "未找到可用车道"}
    wp = None
    for c in waypoints[:150]:
        cl = c.transform.location
        if all(cl.distance(a.get_location()) >= 6 for a in self.world.get_actors()
               if a.type_id.startswith(('vehicle.', 'static.', 'walker.'))):
            wp = c
            break
    if wp is None:
        wp = waypoints[0]
    base = wp.transform.location
    yaw = wp.transform.rotation.yaw
    rad = math.radians(yaw)
    fwd = (math.cos(rad), math.sin(rad))
    right = (-math.sin(rad), math.cos(rad))

    is_trunk = mode_key in ('trunk_front', 'trunk_side')

    if is_trunk:
        # 生成载货车辆（默认静止），货物从车身前部/侧面向外突出并刚性挂到车身上
        bp_map = {
            'car': ['vehicle.tesla.model3', 'vehicle.audi.a2', 'vehicle.ford.mustang'],
            'van': ['vehicle.mercedes.sprinter'],
            'truck': ['vehicle.carlamotors.european_hgv', 'vehicle.carlamotors.firetruck',
                      'vehicle.carlamotors.carlacola', 'vehicle.mercedes.sprinter'],
        }
        vt = str(vehicle_type).lower()
        candidates = bp_map.get(vt)
        if not candidates:
            return {"success": False, "error": f"不支持的类型: {vehicle_type}（car汽车/van厢式货车/truck货车）"}
        blueprint = None
        for c in candidates:
            blueprint = lib.find(c)
            if blueprint:
                break
        if not blueprint:
            return {"success": False, "error": f"找不到蓝图: {candidates}"}
        if blueprint.has_attribute('color'):
            palette = {'car': ['198,40,40', '33,87,178', '245,245,245'],
                       'van': ['235,235,235'], 'truck': ['231,0,0']}
            blueprint.set_attribute('color', random.choice(palette.get(vt, ['198,40,40'])))
        vehicle = None
        try:
            vehicle = self.world.try_spawn_actor(blueprint, self._lifted_transform(wp.transform))
        except Exception:
            vehicle = None
        if not vehicle:
            return {"success": False, "error": "载货车辆生成失败（未找到空位）"}
        self.actors.append(vehicle)

        # 货物道具蓝图
        prop_names = [prop] if str(prop).startswith('static.prop.') else [f'static.prop.{prop}']
        prop_names += ['static.prop.box01']
        obj_bp = None
        for pn in prop_names:
            try:
                obj_bp = lib.find(pn)
            except Exception:
                obj_bp = None
            if obj_bp:
                break
        box = None
        if obj_bp is not None:
            ext = vehicle.bounding_box.extent
            if mode_key == 'trunk_side':
                z_off = min(1.55, max(1.0, ext.z * 1.15))
                offset = carla.Location(x=-ext.x * 0.35, y=ext.y + 0.15, z=z_off)
            else:
                z_off = min(1.35, max(0.9, ext.z * 0.95))
                offset = carla.Location(x=ext.x + 0.10, y=0.0, z=z_off)
            try:
                vtf = vehicle.get_transform()
                spawn_tf = carla.Transform(_local_to_world(vtf, offset), vtf.rotation)
                box = self.world.try_spawn_actor(obj_bp, spawn_tf)
            except Exception:
                box = None
            if box:
                self.actors.append(box)
                self._rigid_attach(box, vehicle, offset)
        # 近景相机对准车辆与突出货物的中间位置
        try:
            vloc = vehicle.get_location()
            ext = vehicle.bounding_box.extent
            if box is not None:
                bl = box.get_location()
                center = carla.Location(x=(vloc.x + bl.x) / 2.0,
                                        y=(vloc.y + bl.y) / 2.0,
                                        z=(vloc.z + bl.z) / 2.0)
            else:
                center = carla.Location(x=vloc.x, y=vloc.y, z=vloc.z + 1.0)
            size = max(ext.x, ext.y) * 2.0
            self._set_spectator_closeup(center, yaw=yaw + 34.0,
                                        distance=size * 0.95 + 2.8,
                                        height=max(2.2, ext.z + 1.2),
                                        look_z=0.0)
        except Exception:
            self._focus_spectator_on([vehicle] + ([box] if box else []),
                                     fallback_loc=base, overhead_height=20.0)
        note = "刚性挂载到车身随车运动"
        if vt == 'truck' and 'sprinter' not in blueprint.id:
            note += "；重型卡车蓝图表现货车"
        elif vt in ('van', 'truck'):
            note += "；货车用奔驰Sprinter厢式车近似"
        details = [f"载车 ID={vehicle.id} ({blueprint.id})"]
        if box is not None:
            details.append(f"货物 ID={box.id} ({obj_bp.id})")
        return {"success": True,
                "scenario": f"车身突出悬空物-{label}",
                "map": current_map,
                "spawned_count": 1 + (1 if box is not None else 0),
                "details": details,
                "note": note}

    # 顶部/侧向/后向：静态道具悬空放置（关闭物理，保持固定高度）
    if height is None:
        height = 5.0 if mode_key == 'top' else 2.5
    if lateral is None:
        lateral = 0.0 if mode_key in ('top', 'rear') else 3.0
    along = distance if mode_key != 'rear' else -distance
    target = carla.Location(
        x=base.x + fwd[0] * along + right[0] * lateral,
        y=base.y + fwd[1] * along + right[1] * lateral,
        z=base.z + height)
    prop_names = [prop] if str(prop).startswith('static.prop.') else [f'static.prop.{prop}']
    prop_names += ['static.prop.box01']
    obj_bp = None
    for pn in prop_names:
        try:
            obj_bp = lib.find(pn)
        except Exception:
            obj_bp = None
        if obj_bp:
            break
    if obj_bp is None:
        return {"success": False, "error": f"找不到道具蓝图: {prop}"}
    actor = None
    try:
        actor = self.world.try_spawn_actor(obj_bp, carla.Transform(target, wp.transform.rotation))
    except Exception:
        actor = None
    if not actor:
        return {"success": False, "error": "悬空障碍物生成失败（未找到空位）"}
    try:
        actor.set_simulate_physics(False)  # 关闭物理保持悬空
    except Exception:
        pass
    self.actors.append(actor)
    try:
        ext = actor.bounding_box.extent
        size = max(ext.x, ext.y) * 2.0
        self._set_spectator_closeup(target, yaw=yaw + 34.0,
                                    distance=size * 2.2 + 3.2,
                                    height=max(2.6, size * 1.2),
                                    look_z=0.0)
    except Exception:
        self._focus_spectator_on([actor], fallback_loc=base, overhead_height=12.0)
    return {"success": True,
            "scenario": f"悬空障碍物-{label}",
            "map": current_map,
            "spawned_count": 1,
            "details": [f"ID={actor.id} ({obj_bp.id}) 离地{float(height):.1f}m 侧偏{float(lateral):.1f}m 纵距{float(distance):.1f}m"],
            "note": "已关闭物理保持悬空"}


def _rigid_attach(self, child, parent, offset=None):
    """把 child 刚性挂到 parent 上：offset 为 parent 局部坐标（x 前 / y 右 / z 上），
    关闭 child 物理并后台持续同步位姿，使 child 随 parent 一起运动。"""
    if child is None or parent is None:
        return
    if offset is None:
        offset = carla.Location(x=0.0, y=0.0, z=0.0)
    try:
        _RIGID_OFFSETS[(child.id, parent.id)] = offset
    except Exception:
        pass
    try:
        child.set_simulate_physics(False)
    except Exception:
        pass

    def _calc():
        tf = parent.get_transform()
        return carla.Transform(_local_to_world(tf, offset), tf.rotation)

    try:
        child.set_transform(_calc())
    except Exception:
        return

    async def _follow():
        try:
            while True:
                if not child.is_alive or not parent.is_alive:
                    break
                try:
                    child.set_transform(_calc())
                except Exception:
                    break
                await asyncio.sleep(0.03)
        except asyncio.CancelledError:
            pass
        except Exception:
            pass

    try:
        task = asyncio.create_task(_follow())
        _RIGID_TASKS.add(task)
        task.add_done_callback(_RIGID_TASKS.discard)
    except Exception:
        pass


def _attach_delivery_box(self, vehicle):
    """给电动两轮车（Vespa）后座挂载外卖箱 static.prop.box02。"""
    if self.world is None or vehicle is None:
        return None
    try:
        box_bp = self.world.get_blueprint_library().find('static.prop.box02')
    except Exception:
        box_bp = None
    if box_bp is None:
        return None
    offset = carla.Location(x=-0.55, y=0.0, z=1.05)
    global _SPAWN_AUTOFIX_SKIP
    _SPAWN_AUTOFIX_SKIP += 1
    try:
        vtf = vehicle.get_transform()
        spawn_tf = carla.Transform(_local_to_world(vtf, offset), vtf.rotation)
        box = self.world.try_spawn_actor(box_bp, spawn_tf)
    except Exception:
        box = None
    finally:
        _SPAWN_AUTOFIX_SKIP -= 1
    if box is None:
        return None
    try:
        box.set_simulate_physics(False)
    except Exception:
        pass
    self.actors.append(box)
    self._rigid_attach(box, vehicle, offset)
    return box


CarlaClient.spawn_rollover_vehicle = _spawn_rollover_vehicle
CarlaClient.scenario_suspended_obstacle = _scenario_suspended_obstacle
CarlaClient._rigid_attach = _rigid_attach
CarlaClient._attach_delivery_box = _attach_delivery_box

def _probe_surface_z(world, x, y, hint_z=0.0, lift=8.0):
    """用深度相机从正上方俯拍，取视野中心区域的高度直方图峰值作为真实渲染地面高度。

    map.get_waypoint() 的 z 在广场/人行道等区域比实际渲染地面低 0.15~0.3m，不能当贴地基准。
    失败（无 numpy/超时/数值异常）返回 None，由调用方回退到 waypoint z。
    """
    if _np is None:
        return None
    cam = None
    try:
        bp = world.get_blueprint_library().find('sensor.camera.depth')
        if bp is None:
            return None
        bp.set_attribute('image_size_x', '64')
        bp.set_attribute('image_size_y', '64')
        bp.set_attribute('fov', '40')
        cam_z = max(float(hint_z), 0.0) + lift
        cam = world.spawn_actor(bp, carla.Transform(
            carla.Location(x, y, cam_z), carla.Rotation(pitch=-90.0)))
        frames = []
        cam.listen(lambda img: frames.append(img))
        waited = 0
        while not frames and waited < 60:
            _time.sleep(0.02)
            waited += 1
        if not frames:
            return None
        img = frames[-1]
        w, h = img.width, img.height
        arr = _np.frombuffer(img.raw_data, dtype=_np.uint8).reshape(h, w, 4).astype(_np.float64)
        depth_m = (arr[:, :, 2] + arr[:, :, 1] * 256.0 + arr[:, :, 0] * 65536.0) / (256.0 ** 3 - 1) * 1000.0
        m = 8
        patch = depth_m[m:h - m, m:w - m].ravel()
        valid = patch[patch > 0.2]
        if valid.size == 0:
            return None
        gz = cam_z - valid
        gz = gz[(gz > -1.5) & (gz < 3.0)]
        if gz.size == 0:
            return None
        # 地面像素占多数：按 5cm 分箱取直方图峰值，抗树冠/灯杆等局部遮挡；再在峰值附近取均值细化
        bins = _np.round(gz / 0.05).astype(_np.int64)
        vals, counts = _np.unique(bins, return_counts=True)
        peak = float(vals[counts.argmax()] * 0.05)
        near = gz[_np.abs(gz - peak) < 0.04]
        return float(near.mean()) if near.size else peak
    except Exception:
        return None
    finally:
        try:
            if cam is not None:
                cam.stop()
                cam.destroy()
        except Exception:
            pass


def _waypoint_z(map_obj, loc):
    try:
        return map_obj.get_waypoint(carla.Location(loc.x, loc.y, loc.z)).transform.location.z
    except Exception:
        return 0.0


def _surface_z_cached(world, x, y, hint_z=0.0, map_obj=None):
    """真实地面高度（带 0.1m 网格缓存，避免同一位置重复深度探测）。"""
    key = (round(float(x), 1), round(float(y), 1))
    if key in _GROUND_Z_CACHE:
        return _GROUND_Z_CACHE[key]
    z = _probe_surface_z(world, x, y, hint_z=hint_z)
    if z is None:
        z = _waypoint_z(map_obj or world.get_map(), carla.Location(x, y, hint_z))
    if len(_GROUND_Z_CACHE) < 20000:
        _GROUND_Z_CACHE[key] = z
    return z


class _SpawnGroundProxy:
    """生成期就地贴地的 world 代理：static.prop.* 先在视野外（地下）生成，
    接着按包围盒最低点 + 实测地面高度直接 set_transform 到最终位姿。
    这样道具第一次出现在画面里就是贴地正确的，不会“先陷地/悬空再跳正”。"""

    HIDE_Z = -150.0

    def __init__(self, world):
        object.__setattr__(self, '_w', world)

    def __getattr__(self, name):
        return getattr(self._w, name)

    def _fix(self, actor, tf):
        if _SPAWN_AUTOFIX_SKIP > 0:
            return
        bb = actor.bounding_box
        # 先用地面高度占位构造候选位姿，纯客户端算包围盒最低点相对原点的偏移（yaw 等旋转也适用）
        probe_tf = carla.Transform(carla.Location(tf.location.x, tf.location.y, 0.0), tf.rotation)
        minz0 = min(p.z for p in bb.get_world_vertices(probe_tf))
        surf = _surface_z_cached(self._w, tf.location.x, tf.location.y,
                                 hint_z=tf.location.z, map_obj=self._w.get_map())
        final = carla.Transform(
            carla.Location(tf.location.x, tf.location.y, surf + 0.01 - minz0), tf.rotation)
        actor.set_transform(final)

    def _spawn(self, real_spawn, blueprint, transform, *args, **kwargs):
        attached = kwargs.get('attach_to') is not None or (len(args) > 0 and args[0] is not None)
        if (not attached and _SPAWN_AUTOFIX_SKIP <= 0
                and getattr(blueprint, 'id', '').startswith('static.prop.')):
            try:
                hidden = carla.Transform(
                    carla.Location(transform.location.x, transform.location.y, self.HIDE_Z),
                    transform.rotation)
                actor = real_spawn(blueprint, hidden, *args, **kwargs)
                if actor is None:
                    return None
                try:
                    self._fix(actor, transform)
                except Exception:
                    pass
                return actor
            except Exception:
                pass
        return real_spawn(blueprint, transform, *args, **kwargs)

    def try_spawn_actor(self, blueprint, transform, *args, **kwargs):
        return self._spawn(self._w.try_spawn_actor, blueprint, transform, *args, **kwargs)

    def spawn_actor(self, blueprint, transform, *args, **kwargs):
        return self._spawn(self._w.spawn_actor, blueprint, transform, *args, **kwargs)


def _ground_align_actor(actor, map_obj, clearance=0.01, surface_z=None):
    """把一个静态道具按包围盒最低点贴到真实地面（surface_z 为 None 时退回 waypoint z）。"""
    try:
        tf = actor.get_transform()
        bb = actor.bounding_box
        minz = min(p.z for p in bb.get_world_vertices(tf))
        gz = surface_z if surface_z is not None else _waypoint_z(map_obj, tf.location)
        dz = (gz + clearance) - minz
        if abs(dz) < 0.005:
            return 0.0
        tf.location.z += dz
        actor.set_transform(tf)
        return dz
    except Exception:
        return 0.0


def _seat_attached_children(world, parents):
    """把刚性吸附在 parents（id->actor）上的子道具贴到父道具顶面（如婴儿坐到手推车顶）。"""
    tops = {}
    for pid, p in parents.items():
        try:
            t = p.get_transform()
            tops[pid] = (max(v.z for v in p.bounding_box.get_world_vertices(t)), t)
        except Exception:
            pass
    for (cid, pid), off in list(_RIGID_OFFSETS.items()):
        if pid not in tops:
            continue
        try:
            ch = world.get_actor(cid)
            if ch is None or not ch.is_alive:
                continue
            maxz, ptf = tops[pid]
            # 直接 set_transform 会被刚性跟随循环覆盖，这里改挂载的局部 offset
            up_z = ptf.rotation.get_up_vector().z
            if abs(up_z) < 0.2:
                up_z = 1.0
            ct = ch.get_transform()
            loff = min(v.z for v in ch.bounding_box.get_world_vertices(ct)) - ct.location.z
            off.z = ((maxz + 0.005 - loff) - ptf.location.z) / up_z
        except Exception:
            pass


def _new_static_props(world, before, exclude=()):
    return [a for a in world.get_actors()
            if a.id not in before and a.id not in exclude
            and a.type_id.startswith('static.prop.') and a.is_alive]


def _wrap_ground_aligned(method_name):
    """包装指定场景方法：返回前把本次新生成的静态道具按实测地面高度贴地。"""
    orig = getattr(CarlaClient, method_name, None)
    if orig is None or not asyncio.iscoroutinefunction(orig):
        return

    async def wrapper(self, *args, **kwargs):
        world = getattr(self, 'world', None)
        if world is None:
            return await orig(self, *args, **kwargs)
        # 婴儿车已删除：任何途径都不再生成
        if method_name == 'spawn_props':
            _pt = args[0] if args else kwargs.get('prop_type')
            _s = str(_pt or '').strip().lower()
            if '婴儿车' in _s or 'stroller' in _s:
                return []  # spawn_props 返回 actor 列表，空列表表示未生成
        before = {a.id for a in world.get_actors()}
        proxy = world if isinstance(world, _SpawnGroundProxy) else _SpawnGroundProxy(world)
        self.world = proxy
        try:
            result = await orig(self, *args, **kwargs)
        finally:
            try:
                self.world = world
            except Exception:
                pass
        # 生成期代理已把道具直接放到最终贴地位姿；这里只做无延迟兜底（缓存命中则立即复校）
        try:
            map_obj = world.get_map()
            attached = {c for (c, _p) in _RIGID_OFFSETS}  # 刚性吸附在车上的道具（如外卖箱）不接地
            targets = _new_static_props(world, before, attached)
            if not targets:
                # 客户端 actor 列表刷新延迟：最多等 0.15s 再查一次
                await asyncio.sleep(0.12)
                targets = _new_static_props(world, before, attached)
            if targets:
                for a in targets:
                    try:
                        if not a.is_alive:
                            continue
                        tf = a.get_transform()
                        key = (round(tf.location.x, 1), round(tf.location.y, 1))
                        surf = _GROUND_Z_CACHE.get(key)
                        if surf is None:
                            surf = _surface_z_cached(world, tf.location.x, tf.location.y,
                                                     hint_z=tf.location.z, map_obj=map_obj)
                        _ground_align_actor(a, map_obj, surface_z=surf)
                    except Exception:
                        pass
                _seat_attached_children(world, {a.id: a for a in targets})
        except Exception:
            pass
        return result

    wrapper.__name__ = method_name
    setattr(CarlaClient, method_name, wrapper)


def _wrap_officer_group(method_name):
    """scenario_officer 兜底：婴儿车组合已删除，这里仅保留其他元素的静态道具叠放兜底。"""
    orig = getattr(CarlaClient, method_name, None)
    if orig is None or not asyncio.iscoroutinefunction(orig):
        return

    async def wrapper(self, *args, **kwargs):
        world = getattr(self, 'world', None)
        if world is None:
            return await orig(self, *args, **kwargs)
        _el = args[0] if args else kwargs.get('element')
        if str(_el or '').strip().lower() in ('stroller', '婴儿车'):
            return {"success": False, "error": "婴儿车场景已删除，不再生成"}
        before = {a.id for a in world.get_actors()}
        result = await orig(self, *args, **kwargs)
        try:
            map_obj = world.get_map()
            targets = [a for a in world.get_actors()
                       if a.id not in before and a.type_id.startswith('static.prop.') and a.is_alive]
            if not targets:
                await asyncio.sleep(0.12)
                targets = [a for a in world.get_actors()
                           if a.id not in before and a.type_id.startswith('static.prop.') and a.is_alive]
            if targets:
                ref = None
                for a in targets:
                    if 'shoppingtrolley' in a.type_id:
                        ref = a
                        break
                if ref is None:
                    ref = max(targets, key=lambda a: a.bounding_box.extent.z)
                tf = ref.get_transform()
                surf = _probe_surface_z(world, tf.location.x, tf.location.y, hint_z=tf.location.z)
                if surf is None:
                    surf = _waypoint_z(map_obj, tf.location)
                bb = ref.bounding_box
                verts = bb.get_world_vertices(tf)
                minz = min(p.z for p in verts)
                maxz = max(p.z for p in verts)
                dz = (surf + 0.01) - minz
                if abs(dz) >= 0.005:
                    for a in targets:
                        try:
                            t = a.get_transform()
                            t.location.z += dz
                            a.set_transform(t)
                        except Exception:
                            pass
                    maxz += dz
                    await asyncio.sleep(0.3)
                # 同组的婴儿等叠放道具：贴到车顶表面，避免悬空
                ref_tf = ref.get_transform()
                up_z = ref_tf.rotation.get_up_vector().z
                if abs(up_z) < 0.2:
                    up_z = 1.0
                for a in targets:
                    if a.id == ref.id:
                        continue
                    try:
                        b2 = a.bounding_box
                        t = a.get_transform()
                        loff = min(p.z for p in b2.get_world_vertices(t)) - t.location.z
                        off = _RIGID_OFFSETS.get((a.id, ref.id))
                        if off is not None:
                            # 刚性吸附在车上的婴儿：改挂载局部高度（直接 set_transform 会被跟随循环覆盖）
                            off.z = ((maxz + 0.005 - loff) - ref_tf.location.z) / up_z
                        else:
                            new_z = (maxz + 0.005) - loff
                            if abs(new_z - t.location.z) >= 0.005:
                                t.location.z = new_z
                                a.set_transform(t)
                    except Exception:
                        pass
                await asyncio.sleep(0.25)
        except Exception:
            pass
        return result

    wrapper.__name__ = method_name
    setattr(CarlaClient, method_name, wrapper)


# 所有会生成 static.prop 的场景方法统一做贴地修正
for _name in ('spawn_props', 'spawn_pedestrian_pose', 'scenario_infant',
              'scenario_two_wheeler', 'spawn_special_vehicle'):
    _wrap_ground_aligned(_name)
_wrap_officer_group('scenario_officer')

# 婴儿车已删除：道具入口（spawn_prop）直接给出明确提示
_orig_spawn_prop_impl = spawn_prop_impl


async def spawn_prop_impl(query=None, *args, **kwargs):
    _q = str(query or '').strip().lower()
    if '婴儿车' in _q or 'stroller' in _q:
        return "❌ 婴儿车模型/场景已删除，不再生成"
    return await _orig_spawn_prop_impl(query, *args, **kwargs)


# 生成期贴地把道具先放在地下隐藏层(z=-150)；原逻辑在生成后立刻读道具位置去摆观察镜头，
# 会拿到隐藏的 z，导致 CARLA 窗口镜头钻到地下变成灰屏。这里在镜头函数入口把隐藏高度抬回实测地表。
def _lift_hidden_loc(world, loc):
    try:
        if loc is None or float(loc.z) > -30.0:
            return loc
        surf = _surface_z_cached(world, loc.x, loc.y, hint_z=0.0, map_obj=world.get_map())
        return carla.Location(loc.x, loc.y, float(surf))
    except Exception:
        return loc


def _patch_spectator_lift():
    for _n in ('_set_spectator_closeup', '_set_spectator_overhead', '_set_spectator_off'):
        _orig = getattr(CarlaClient, _n, None)
        if _orig is None:
            continue

        def _make(orig):
            def wrapper(self, *args, **kwargs):
                world = getattr(self, 'world', None)
                if world is not None:
                    if args:
                        a0 = _lift_hidden_loc(world, args[0])
                        if a0 is not args[0]:
                            args = (a0,) + args[1:]
                    elif kwargs.get('loc') is not None:
                        kwargs['loc'] = _lift_hidden_loc(world, kwargs['loc'])
                    elif kwargs.get('location') is not None:
                        kwargs['location'] = _lift_hidden_loc(world, kwargs['location'])
                return orig(self, *args, **kwargs)
            return wrapper

        setattr(CarlaClient, _n, _make(_orig))

    _orig_focus = getattr(CarlaClient, '_focus_spectator_on', None)
    if _orig_focus is not None:
        class _LiftLocActor:
            __slots__ = ('_a', '_loc')

            def __init__(self, a, loc):
                object.__setattr__(self, '_a', a)
                object.__setattr__(self, '_loc', loc)

            @property
            def is_alive(self):
                return self._a.is_alive

            def get_location(self):
                return self._loc

            def __getattr__(self, n):
                return getattr(self._a, n)

        def _focus_wrapper(self, actors, *args, **kwargs):
            world = getattr(self, 'world', None)
            if world is not None and actors:
                lst = []
                for a in list(actors):
                    try:
                        if a is not None and getattr(a, 'is_alive', False):
                            loc = a.get_location()
                            lifted = _lift_hidden_loc(world, loc)
                            if lifted is not loc:
                                a = _LiftLocActor(a, lifted)
                    except Exception:
                        pass
                    lst.append(a)
                actors = lst
            return _orig_focus(self, actors, *args, **kwargs)

        setattr(CarlaClient, '_focus_spectator_on', _focus_wrapper)


_patch_spectator_lift()


# 网页界面：移除“婴儿车”快捷按钮（模型组合已删除）
_orig_get_web_interface = get_web_interface


def get_web_interface(*args, **kwargs):
    html = _orig_get_web_interface(*args, **kwargs)
    try:
        import re as _re
        html = _re.sub(r"\s*<button[^>]*element:\s*'stroller'[^>]*>[^<]*</button>", "", html)
    except Exception:
        pass
    return html

# ---------------------------------------------------------------------------
# 配送物流车（自动行驶的 static.prop）避障修正（2026-12-20）
# 原实现 _drive_static_actor 每帧直接 set_transform 沿车道推进，完全不检测其它车辆，
# 会直接穿过新生成的车/道具（穿模）。这里覆盖同名方法：
#   1) 记录生成时车身相对路面的高度偏移 dz_offset，行驶中保持同一高度（新模型轴心在车身中部），
#      不再像原逻辑那样把 z 写死成 a.z+0.1（否则新车会半截陷进路面）；
#   2) 每帧先算候选位置，再用 2D OBB(SAT) 检测候选包围盒是否与其它 vehicle./walker./static.prop.
#      重叠（含竖直方向重叠判断，悬空在车顶上方的障碍不算），重叠就原地等待，障碍移开后继续走。
# ---------------------------------------------------------------------------
# ---------------------------------------------------------------------------
# 行驶抖动修正（2026-12-20）
#   配送物流车/三轮车（运动学沿车道推进）原补丁的问题：
#     a) 每帧 world.get_actors() + 逐个 get_transform() 等大量阻塞 RPC，把 asyncio 事件循环
#        拖到 0.5s 才转一圈，车速被 spent 上限(0.2s)卡死成"每 0.5s 瞬移 1.2m"，且相机跟随同时卡顿；
#     b) 路径点距 2m，yaw 在弯道/折点处按段阶跃；z 直接用当前段起点 a.z 不做插值；
#     c) 路径走完后重新 get_waypoint 重建，偶尔跳到反向车道导致朝向 180° 翻转。
#   现在：快照一次 RPC 取全部位姿 + 障碍元数据缓存；路径 0.5m 密采样并从末尾航点无缝续接；
#        60Hz 逐帧推进、yaw/z 低通平滑、起步加速；OBB 避障保留（含竖直方向与挂载子物体过滤）。
#   摩托车（autopilot/TrafficManager 驱动）：TrafficManager 速度控制与摩托大扭矩叠加导致
#        约 1s 周期的"冲-刹"速度振荡（实测 6~9.4m/s 锯齿）；扭矩曲线 ×0.5 后速度平稳（std 2.0→0.37）。
#   跟随相机：原来 0.05s(20Hz) 硬跟随，改为 60Hz + 轻微低通，消除运动物体的画面顿挫。
# ---------------------------------------------------------------------------
_Avoid_log = globals().get('app_logger')
try:
    import time as _avoid_time
except Exception:
    _avoid_time = None
try:
    # Windows 默认定时器精度 15.6ms，asyncio.sleep(0.003) 实际会睡 15ms 以上；
    # 提到 1ms 后行驶/相机循环才能真正跑到 ~200Hz，服务端出帧(~65Hz)每帧位移均匀无 0/双步交替。
    import ctypes as _avoid_ctypes
    _avoid_ctypes.windll.winmm.timeBeginPeriod(1)
except Exception:
    pass
_Avoid_BLOCK_MARGIN = 0.08
_Avoid_PATH_STEP = 0.5
_Avoid_PATH_POINTS = 120
_Avoid_FRAME_SLEEP = 0.003
_Avoid_CAM_TAU = 0.06

_Avoid_meta_world = None
_Avoid_meta = {}
_Avoid_snap_world = None
_Avoid_snap_t = -1.0
_Avoid_snap = None


def _avoid_reset_caches(world):
    global _Avoid_meta_world, _Avoid_meta, _Avoid_snap_world, _Avoid_snap_t, _Avoid_snap
    if _Avoid_meta_world is not world:
        _Avoid_meta_world = world
        _Avoid_meta = {}
    if _Avoid_snap_world is not world:
        _Avoid_snap_world = world
        _Avoid_snap_t = -1.0
        _Avoid_snap = None


def _avoid_get_snapshot(world, max_age=0.025):
    """共享最新快照（单次 RPC 取回全部 actor 位姿），避免每帧多次阻塞 RPC 拖垮事件循环。"""
    global _Avoid_snap, _Avoid_snap_t
    _avoid_reset_caches(world)
    now = _avoid_time.time()
    if _Avoid_snap is not None and (now - _Avoid_snap_t) <= max_age:
        return _Avoid_snap
    snap = world.get_snapshot()
    _Avoid_snap = snap
    _Avoid_snap_t = now
    return snap


def _avoid_actor_meta(world, aid):
    """返回 (hx, hy, hz, blx, bly, blz, parent_id)；非障碍类型返回 None。结果缓存，每 actor 只查一次。"""
    _avoid_reset_caches(world)
    if aid in _Avoid_meta:
        return _Avoid_meta[aid]
    meta = None
    try:
        a = world.get_actor(aid)
        if a is not None:
            tid = str(getattr(a, 'type_id', '') or '')
            if tid.startswith('vehicle.') or tid.startswith('walker.') or tid.startswith('static.prop.'):
                par_id = -1
                try:
                    par = a.parent
                    if par is not None:
                        par_id = int(par.id)
                except Exception:
                    par_id = -1
                bb = a.bounding_box
                ex, ey, ez = float(bb.extent.x), float(bb.extent.y), float(bb.extent.z)
                bl = bb.location
                if 0.02 < ex <= 50.0 and 0.02 < ey <= 50.0 and 0.02 < ez <= 50.0:
                    meta = (ex, ey, ez, float(bl.x), float(bl.y), float(bl.z), par_id)
    except Exception:
        meta = None
    if len(_Avoid_meta) > 4000:
        _Avoid_meta.clear()
    _Avoid_meta[aid] = meta
    return meta


def _obb2d_overlap(cx1, cy1, hx1, hy1, fx1, fy1, cx2, cy2, hx2, hy2, fx2, fy2):
    """2D OBB 分离轴检测：hx=沿朝向半长, hy=沿右侧半宽, (fx,fy)=朝向单位向量。"""
    rx1, ry1 = -fy1, fx1
    rx2, ry2 = -fy2, fx2
    dx, dy = cx2 - cx1, cy2 - cy1
    for ax, ay in ((fx1, fy1), (rx1, ry1), (fx2, fy2), (rx2, ry2)):
        dist = abs(dx * ax + dy * ay)
        r1 = hx1 * abs(fx1 * ax + fy1 * ay) + hy1 * abs(rx1 * ax + ry1 * ay)
        r2 = hx2 * abs(fx2 * ax + fy2 * ay) + hy2 * abs(rx2 * ax + ry2 * ay)
        if dist > r1 + r2:
            return False
    return True


def _find_blocking_obstacle(world, self_actor, x, y, z, hx, hy, fx, fy):
    """候选位姿 (x,y,z,yaw方向fx/fy) 下，是否有障碍物与自车 3D 重叠（基于快照 + 元数据缓存，轻量）。"""
    try:
        self_id = int(self_actor.id)
        me_meta = _avoid_actor_meta(world, self_id)
        if me_meta is None:
            return False
        _, _, mhz, _, _, mblz, _ = me_meta
        zlo = float(z) + mblz - mhz
        zhi = float(z) + mblz + mhz
        snap = _avoid_get_snapshot(world)
        hxm = hx + _Avoid_BLOCK_MARGIN
        hym = hy + _Avoid_BLOCK_MARGIN
        for asp in snap:
            aid = asp.id
            if aid == self_id:
                continue
            meta = _avoid_actor_meta(world, aid)
            if meta is None:
                continue
            oex, oey, oez, blx, bly, blz, par_id = meta
            if par_id == self_id:  # 挂在自车身上的子物体（如外卖箱）不算障碍
                continue
            otf = asp.get_transform()
            oloc = otf.location
            if float(oloc.z) < -50.0:  # 生成期藏在地下的道具
                continue
            rot = otf.rotation
            # 竖直方向重叠判断（含轻微俯仰/侧倾容差）
            tilt = abs(math.sin(math.radians(float(rot.pitch)))) * oex + abs(math.sin(math.radians(float(rot.roll)))) * oey
            ozlo = float(oloc.z) + blz - oez - tilt
            ozhi = float(oloc.z) + blz + oez + tilt
            if ozlo >= zhi - 0.02 or ozhi <= zlo + 0.02:
                continue
            orad = math.radians(float(rot.yaw))
            ofx, ofy = math.cos(orad), math.sin(orad)
            # 障碍物 OBB 中心（考虑 bounding_box.location 局部偏移）
            ocx = float(oloc.x) + ofx * blx - ofy * bly
            ocy = float(oloc.y) + ofy * blx + ofx * bly
            # 粗筛：明显不相邻的跳过 SAT
            dx = ocx - x
            dy = ocy - y
            reach = (hx + hy) + max(oex, oey) + 0.5
            if abs(dx) > reach or abs(dy) > reach:
                continue
            if _obb2d_overlap(x, y, hxm, hym, fx, fy, ocx, ocy, oex, oey, ofx, ofy):
                return True
    except Exception:
        return False
    return False


def _avoid_build_path(wmap, wp, points=120, step=0.5, dir_fx=None, dir_fy=None):
    """从给定 Waypoint 沿车道中心线密集采样（0.5m 级），多分支路口选与当前行进方向最接近的一支。
    返回 (Location 列表, 末尾 Waypoint)；中途无路可走时末尾 Waypoint 为 None。"""
    pts = []
    try:
        l0 = wp.transform.location
        pts.append(carla.Location(x=float(l0.x), y=float(l0.y), z=float(l0.z)))
    except Exception:
        return pts, None
    fx, fy = dir_fx, dir_fy
    if fx is None:
        try:
            yaw0 = math.radians(float(wp.transform.rotation.yaw))
            fx, fy = math.cos(yaw0), math.sin(yaw0)
        except Exception:
            fx, fy = 1.0, 0.0
    dead = False
    for _ in range(points):
        try:
            nxt = wp.next(step)
        except Exception:
            nxt = None
        if not nxt:
            dead = True
            break
        if len(nxt) == 1:
            cand = nxt[0]
        else:
            best = None
            best_dot = -2.0
            for cw in nxt:
                try:
                    cy = math.radians(float(cw.transform.rotation.yaw))
                    dd = fx * math.cos(cy) + fy * math.sin(cy)
                except Exception:
                    continue
                if dd > best_dot:
                    best_dot = dd
                    best = cw
            cand = best if best is not None else nxt[0]
        try:
            cl = cand.transform.location
            nx, ny, nz = float(cl.x), float(cl.y), float(cl.z)
        except Exception:
            dead = True
            break
        prev = pts[-1]
        dx, dy = nx - prev.x, ny - prev.y
        dist = math.hypot(dx, dy)
        if dist < 1e-4:
            wp = cand
            continue
        fx, fy = dx / dist, dy / dist
        pts.append(carla.Location(x=nx, y=ny, z=nz))
        wp = cand
    return pts, (None if dead else wp)


async def _drive_static_actor_avoid(self, actor, speed=6.0, dt=0.05):
    """沿车道自动行驶（带 OBB 避障 + 60Hz 平滑推进）：前方有车/道具挡路就停车等待，不穿模、不抖动。"""
    try:
        world = getattr(self, 'world', None)
        if world is None:
            return None
        wmap = world.get_map()
        try:
            me_meta = _avoid_actor_meta(world, actor.id)
        except Exception:
            me_meta = None
        if me_meta is not None:
            hx = max(float(me_meta[0]), 0.5)
            hy = max(float(me_meta[1]), 0.3)
        else:
            me = actor.bounding_box
            hx = max(float(me.extent.x), 0.5)
            hy = max(float(me.extent.y), 0.3)
        loc0 = actor.get_location()
        wp0 = wmap.get_waypoint(loc0, project_to_road=True, lane_type=carla.LaneType.Driving)
        if wp0 is None:
            return None
        try:
            tf0 = actor.get_transform()
            yaw_cur = float(tf0.rotation.yaw)
            a0 = math.radians(yaw_cur)
            pts, tail_wp = _avoid_build_path(wmap, wp0, points=_Avoid_PATH_POINTS,
                                             step=_Avoid_PATH_STEP,
                                             dir_fx=math.cos(a0), dir_fy=math.sin(a0))
        except Exception:
            pts, tail_wp = _avoid_build_path(wmap, wp0, points=_Avoid_PATH_POINTS, step=_Avoid_PATH_STEP)
            yaw_cur = math.degrees(math.atan2(pts[1].y - pts[0].y, pts[1].x - pts[0].x)) if len(pts) > 1 else 0.0
        if len(pts) < 2:
            return None
        dz_offset = float(loc0.z) - float(pts[0].z)
        # 轴心在地面附近的旧模型保持原 +0.1；轴心在车身中部的新模型保持生成时的离地偏移
        if dz_offset < -0.3 or dz_offset > 5.0:
            dz_offset = 0.1
        z_cur = float(pts[0].z) + dz_offset
        seg, seg_d = 0, 0.0
        cur_speed = 0.0
        target_speed = float(speed)
        last_t = _avoid_time.time()
        while True:
            try:
                if not actor.is_alive:
                    return
            except Exception:
                return
            now = _avoid_time.time()
            spent = now - last_t
            last_t = now
            if spent < 0.0:
                spent = 0.0
            if spent > 0.08:  # 卡顿时限幅，避免瞬移
                spent = 0.08
            # 路径即将走完时，从末尾航点无缝续接（不再重新 get_waypoint，避免方向翻转/位置跳变）
            if tail_wp is not None and (len(pts) - 1 - seg) < 24:
                ext, tw = _avoid_build_path(wmap, tail_wp, points=_Avoid_PATH_POINTS, step=_Avoid_PATH_STEP)
                if len(ext) >= 2:
                    lastp = pts[-1]
                    if math.hypot(ext[0].x - lastp.x, ext[0].y - lastp.y) < 1e-3:
                        ext = ext[1:]
                    pts.extend(ext)
                    tail_wp = tw
                else:
                    tail_wp = None
            if seg + 1 >= len(pts):
                return
            # 起步/恢复时平滑加速
            if cur_speed < target_speed:
                cur_speed = min(target_speed, cur_speed + 3.0 * spent)
            # 候选位置：沿 0.5m 密采样折线按弧长推进
            n_seg, n_d = seg, seg_d + cur_speed * spent
            a, b = pts[n_seg], pts[n_seg + 1]
            seg_len = math.hypot(b.x - a.x, b.y - a.y) or 0.01
            guard = 0
            while n_d >= seg_len and n_seg + 1 < len(pts) - 1:
                n_d -= seg_len
                n_seg += 1
                a, b = pts[n_seg], pts[n_seg + 1]
                seg_len = math.hypot(b.x - a.x, b.y - a.y) or 0.01
                guard += 1
                if guard > 60:
                    break
            r = min(max(n_d / seg_len, 0.0), 1.0)
            x = a.x + (b.x - a.x) * r
            y = a.y + (b.y - a.y) * r
            z_t = a.z + (b.z - a.z) * r + dz_offset
            # 朝向：沿折线切线 + 一阶低通（消除弯道/拐点处的朝向阶跃）
            chord_yaw = math.degrees(math.atan2(b.y - a.y, b.x - a.x))
            dyaw = (chord_yaw - yaw_cur + 180.0) % 360.0 - 180.0
            k_yaw = 1.0 - math.exp(-max(spent, 0.001) / 0.06)
            yaw_new = yaw_cur + dyaw * k_yaw
            # 高度：沿路段插值 + 低通（消除路面高度台阶）
            k_z = 1.0 - math.exp(-max(spent, 0.001) / 0.05)
            z_new = z_cur + (z_t - z_cur) * k_z
            blocked = False
            try:
                rad = math.radians(yaw_new)
                fx, fy = math.cos(rad), math.sin(rad)
                blocked = _find_blocking_obstacle(world, actor, x, y, z_new, hx, hy, fx, fy)
            except Exception:
                blocked = False
            if not blocked:
                seg, seg_d = n_seg, n_d
                yaw_cur, z_cur = yaw_new, z_new
                actor.set_transform(carla.Transform(
                    carla.Location(x=x, y=y, z=z_cur), carla.Rotation(yaw=yaw_cur)))
            else:
                cur_speed = 0.0
            await asyncio.sleep(_Avoid_FRAME_SLEEP)
    except Exception as e:
        if _Avoid_log is not None:
            try:
                _Avoid_log.warning('_drive_static_actor(avoid) error: {}', repr(e))
            except Exception:
                pass


CarlaClient._drive_static_actor = _drive_static_actor_avoid


# ---------------------------------------------------------------------------
# 摩托车（autopilot/TrafficManager）速度振荡修正：降低扭矩曲线到 0.5 倍
# ---------------------------------------------------------------------------
_Moto_STABILIZE_TORQUE = 0.5
_Moto_Blueprint_IDs = (
    'vehicle.yamaha.yzf',
    'vehicle.kawasaki.ninja',
    'vehicle.harley-davidson.low_rider',
)
_Moto_stab_done = set()


def _stabilize_motorcycle(actor):
    """降低摩托车扭矩，抑制 TrafficManager 速度控制的加减速振荡（幂等，每个 actor 只改一次）。"""
    try:
        aid = int(actor.id)
        if aid in _Moto_stab_done:
            return True
        if not actor.is_alive:
            return False
        ph = actor.get_physics_control()
        ph.torque_curve = [carla.Vector2D(x=float(p.x), y=float(p.y) * _Moto_STABILIZE_TORQUE)
                           for p in ph.torque_curve]
        actor.apply_physics_control(ph)
        _Moto_stab_done.add(aid)
        return True
    except Exception as e:
        if _Avoid_log is not None:
            try:
                _Avoid_log.warning('stabilize_motorcycle error: {}', repr(e))
            except Exception:
                pass
        return False


def _stabilize_all_motorcycles(client):
    try:
        world = getattr(client, 'world', None)
        if world is None:
            return
        if len(_Moto_stab_done) > 4000:
            _Moto_stab_done.clear()
        for a in list(world.get_actors()):
            try:
                if str(a.type_id) in _Moto_Blueprint_IDs:
                    _stabilize_motorcycle(a)
            except Exception:
                continue
    except Exception as e:
        if _Avoid_log is not None:
            try:
                _Avoid_log.warning('stabilize_all_motorcycles error: {}', repr(e))
            except Exception:
                pass


_Moto_orig_setup_autopilot = CarlaClient.setup_autopilot
_Moto_orig_scenario_two_wheeler = CarlaClient.scenario_two_wheeler


async def _setup_autopilot_patched(self, enable=True, radius=0.0):
    res = await _Moto_orig_setup_autopilot(self, enable=True if enable else False, radius=radius)
    try:
        if enable:
            _stabilize_all_motorcycles(self)
    except Exception:
        pass
    return res


async def _scenario_two_wheeler_patched(self, *args, **kwargs):
    res = await _Moto_orig_scenario_two_wheeler(self, *args, **kwargs)
    try:
        _stabilize_all_motorcycles(self)
    except Exception:
        pass
    return res


CarlaClient.setup_autopilot = _setup_autopilot_patched
CarlaClient.scenario_two_wheeler = _scenario_two_wheeler_patched

# ---------------------------------------------------------------------------
# 跟随相机平滑：60Hz 更新 + 一阶低通（保留原 first_person / overhead 逻辑）
# ---------------------------------------------------------------------------
def _update_third_person_view_smooth(self, target_actor):
    try:
        world = getattr(self, 'world', None)
        if world is None:
            return
        spectator = world.get_spectator()
        ttf = target_actor.get_transform()
        tloc = ttf.location
        distance = float(getattr(self, 'chase_distance', 5.0) or 5.0)
        height = float(getattr(self, 'chase_height', 2.0) or 2.0)
        angle = float(getattr(self, 'chase_angle', 0.0) or 0.0)
        pitch = float(getattr(self, 'chase_pitch', -15.0))
        tyaw = float(ttf.rotation.yaw)
        yaw_rad = math.radians(tyaw + 180.0 + angle)
        dx = float(tloc.x) + distance * math.cos(yaw_rad)
        dy = float(tloc.y) + distance * math.sin(yaw_rad)
        dz = float(tloc.z) + height
        dyaw = tyaw + angle
        now = _avoid_time.time()
        st = getattr(self, '_cam_smooth', None)
        tid = getattr(target_actor, 'id', None)
        snap = False
        if st is None or st.get('id') != tid or st.get('mode') != 'third_person':
            snap = True
        else:
            dtc = now - float(st['t'])
            if dtc <= 0.0 or dtc > 0.25:
                snap = True
            elif abs(dx - st['x']) > 6.0 or abs(dy - st['y']) > 6.0 or abs(dz - st['z']) > 6.0:
                snap = True
        if snap:
            x, y, z, yaw = dx, dy, dz, dyaw
        else:
            dtc = now - float(st['t'])
            k = 1.0 - math.exp(-dtc / _Avoid_CAM_TAU)
            x = st['x'] + (dx - st['x']) * k
            y = st['y'] + (dy - st['y']) * k
            z = st['z'] + (dz - st['z']) * k
            ddy = (dyaw - st['yaw'] + 180.0) % 360.0 - 180.0
            yaw = st['yaw'] + ddy * k
        self._cam_smooth = {'id': tid, 'mode': 'third_person', 't': now, 'x': x, 'y': y, 'z': z, 'yaw': yaw}
        spectator.set_transform(carla.Transform(
            carla.Location(x=x, y=y, z=z),
            carla.Rotation(pitch=pitch, yaw=yaw, roll=0.0)))
    except Exception as e:
        if _Avoid_log is not None:
            try:
                _Avoid_log.warning('_update_third_person_view(smooth) error: {}', repr(e))
            except Exception:
                pass


async def _view_follow_loop_patched(self):
    try:
        while bool(getattr(self, 'is_view_following', False)) and getattr(self, 'world', None) is not None:
            target = getattr(self, 'view_target', None)
            if target is None or not getattr(target, 'is_alive', False):
                return None
            mode = getattr(self, 'current_view_mode', 'third_person')
            if mode == 'third_person':
                _update_third_person_view_smooth(self, target)
            elif mode == 'first_person':
                self._update_first_person_view(target)
            elif mode == 'overhead':
                self._update_overhead_view(target)
            await asyncio.sleep(_Avoid_FRAME_SLEEP)
    except asyncio.CancelledError:
        return None
    except Exception as e:
        if _Avoid_log is not None:
            try:
                _Avoid_log.warning('_view_follow_loop(smooth) error: {}', repr(e))
            except Exception:
                pass
        return None


CarlaClient._view_follow_loop = _view_follow_loop_patched


# ============================================================================
# 以下为 upstream(main) 适配：跟随相机平滑入口、新工具注册、Web 按钮、快速意图
# ============================================================================
def _update_third_person_view_compat(self, target_actor, distance=5.0, height=2.0):
    """兼容 upstream 签名 (target_actor, distance=5.0, height=2.0) 的平滑第三人称跟随。"""
    try:
        self.chase_distance = float(distance)
        self.chase_height = float(height)
        self.chase_angle = float(getattr(self, 'chase_angle', 0.0) or 0.0)
        self.chase_pitch = float(getattr(self, 'chase_pitch', -15.0))
    except Exception:
        pass
    _update_third_person_view_smooth(self, target_actor)


CarlaClient._update_third_person_view = _update_third_person_view_compat

_orig_start_view_follow = CarlaClient.start_view_follow


def _start_view_follow_patched(self, view_mode, target_actor):
    ok = _orig_start_view_follow(self, view_mode, target_actor)
    try:
        if ok:
            if getattr(self, 'view_follow_task', None) is not None and not self.view_follow_task.done():
                self.view_follow_task.cancel()
            self.view_follow_task = asyncio.create_task(self._view_follow_loop())
    except Exception as e:
        app_logger.warning(f"⚠️ 启动平滑跟随循环失败: {e}")
    return ok


CarlaClient.start_view_follow = _start_view_follow_patched


# ---- 新工具 impl（供 LLM/Web 工具入口调用）----
async def scenario_infant_impl(pose='stand', count=1, reference_id=None,
                               relative_distance=None, relative_angle=0.0, **kwargs) -> str:
    anchor = _resolve_anchor_from_args(reference_id, relative_distance, relative_angle)
    result = await carla_client.scenario_infant(pose=pose, count=count, anchor_loc=anchor)
    return _format_scenario_result2(result)


async def scenario_suspended_obstacle_impl(mode='top', prop='box01', height=None, lateral=None,
                                           distance=25.0, vehicle_type='car', reference_id=None,
                                           relative_distance=None, relative_angle=0.0, **kwargs) -> str:
    anchor = _resolve_anchor_from_args(reference_id, relative_distance, relative_angle)
    result = await carla_client.scenario_suspended_obstacle(
        mode=mode, prop=prop, height=height, lateral=lateral, distance=distance,
        vehicle_type=vehicle_type, anchor_loc=anchor)
    return _format_scenario_result2(result)


_NEW_TOOL_IMPLS = {
    'scenario_infant': scenario_infant_impl,
    'scenario_suspended_obstacle': scenario_suspended_obstacle_impl,
}

_orig_execute_tool_call = FastMCPGitHubAssistant.execute_fastmcp_tool_call


async def _execute_tool_call_ext(self, tool_call):
    try:
        fn_name = tool_call["function"]["name"]
    except Exception:
        fn_name = None
    if fn_name in _NEW_TOOL_IMPLS:
        try:
            args = tool_call["function"].get("arguments") or "{}"
            if isinstance(args, str):
                args = json.loads(args or "{}")
            res = await _NEW_TOOL_IMPLS[fn_name](**args)
            return {"success": True, "data": res}
        except Exception as e:
            return {"success": False, "error": f"工具 {fn_name} 执行失败: {e}"}
    res = await _orig_execute_tool_call(self, tool_call)
    return res


FastMCPGitHubAssistant.execute_fastmcp_tool_call = _execute_tool_call_ext


# ---- 工具 schema / 快速意图 / Web 界面 ----
def _extend_assistant_metadata():
    try:
        for t in assistant.tools:
            fn = t.get('function', {})
            if fn.get('name') == 'spawn_prop':
                fn['description'] = ("在场景中生成静态道具（Content 新资产）。支持：cone/barrier/warning 等路面道具；"
                                     "动物 dog/dog_lying/cow/cow_lying/sheep/sheep_lying/pig/pig_lying/cat/cat_lying/chicken/chicken_lying；"
                                     "婴幼儿 baby/baby_sit/baby_lying；三轮车 tricycle/cargo_tricycle/courier_tricycle/tricycle_raincoat/tricycle_overturned/tricycle_umbrella；"
                                     "农机/货车/工程车 harvester/tree_truck/wide_cargo_truck/long_cargo_truck/crane/sprinkler_truck/cement_mixer/garbage_truck/road_sweeper/engineering_truck/delivery_vehicle；"
                                     "也可直接传 static.prop.* 蓝图名。自动贴地并取近景。")
                q = fn.get('parameters', {}).get('properties', {}).get('query')
                if isinstance(q, dict):
                    q.pop('enum', None)
                    q['description'] = "道具类型（英文 key、中文别名或 static.prop.* 蓝图名）"
        names = {t.get('function', {}).get('name') for t in assistant.tools}
        if 'scenario_infant' not in names:
            assistant.tools.append({
                "type": "function",
                "function": {
                    "name": "scenario_infant",
                    "description": "婴幼儿场景：在广场空位生成婴幼儿静态资产（站立/坐姿/躺卧），自动贴地并近景取景。",
                    "parameters": {
                        "type": "object",
                        "properties": {
                            "pose": {"type": "string", "enum": ["stand", "sit", "lie"], "default": "stand",
                                     "description": "姿态：stand 站立 / sit 坐姿 / lie 躺卧"},
                            "count": {"type": "integer", "default": 1},
                            "reference_id": {"type": "integer"},
                            "relative_distance": {"type": "number"},
                            "relative_angle": {"type": "number", "default": 0.0},
                        },
                        "required": [],
                    },
                },
            })
        if 'scenario_suspended_obstacle' not in names:
            assistant.tools.append({
                "type": "function",
                "function": {
                    "name": "scenario_suspended_obstacle",
                    "description": ("悬空障碍物场景：mode=top 车道上方悬空 / side 侧向悬空 / rear 后向悬空 / "
                                    "trunk_front 后备箱货物前向突出 / trunk_side 后备箱货物侧向突出。"),
                    "parameters": {
                        "type": "object",
                        "properties": {
                            "mode": {"type": "string",
                                     "enum": ["top", "side", "rear", "trunk_front", "trunk_side"],
                                     "default": "top"},
                            "prop": {"type": "string", "default": "box01", "description": "悬空道具（箱/桶等）"},
                            "height": {"type": "number", "description": "离地高度(m)，默认按 mode 取值"},
                            "lateral": {"type": "number", "description": "侧向偏移(m)"},
                            "distance": {"type": "number", "default": 25.0},
                            "vehicle_type": {"type": "string", "enum": ["car", "van", "truck"], "default": "car"},
                            "reference_id": {"type": "integer"},
                            "relative_distance": {"type": "number"},
                            "relative_angle": {"type": "number", "default": 0.0},
                        },
                        "required": [],
                    },
                },
            })
    except Exception as e:
        app_logger.warning(f"⚠️ 扩展工具 schema 失败: {e}")
    try:
        add = [
            {"keywords": ["婴幼儿站立", "婴幼儿", "婴儿站立", "宝宝站"], "tool": "scenario_infant", "args": {"pose": "stand"}},
            {"keywords": ["婴幼儿坐姿", "婴儿坐姿", "宝宝坐", "婴幼儿坐"], "tool": "scenario_infant", "args": {"pose": "sit"}},
            {"keywords": ["婴幼儿躺卧", "婴幼儿躺下", "婴儿躺下", "宝宝躺"], "tool": "scenario_infant", "args": {"pose": "lie"}},
            {"keywords": ["狗", "小狗"], "tool": "spawn_prop", "args": {"query": "dog"}},
            {"keywords": ["狗躺卧", "躺着的狗"], "tool": "spawn_prop", "args": {"query": "dog_lying"}},
            {"keywords": ["牛"], "tool": "spawn_prop", "args": {"query": "cow"}},
            {"keywords": ["牛躺卧"], "tool": "spawn_prop", "args": {"query": "cow_lying"}},
            {"keywords": ["羊"], "tool": "spawn_prop", "args": {"query": "sheep"}},
            {"keywords": ["羊躺卧"], "tool": "spawn_prop", "args": {"query": "sheep_lying"}},
            {"keywords": ["猪"], "tool": "spawn_prop", "args": {"query": "pig"}},
            {"keywords": ["猪躺卧"], "tool": "spawn_prop", "args": {"query": "pig_lying"}},
            {"keywords": ["猫"], "tool": "spawn_prop", "args": {"query": "cat"}},
            {"keywords": ["猫躺卧"], "tool": "spawn_prop", "args": {"query": "cat_lying"}},
            {"keywords": ["鸡"], "tool": "spawn_prop", "args": {"query": "chicken"}},
            {"keywords": ["鸡躺卧"], "tool": "spawn_prop", "args": {"query": "chicken_lying"}},
            {"keywords": ["三轮车", "三轮"], "tool": "scenario_two_wheeler", "args": {"vehicle_type": "tricycle", "state": "stand"}},
            {"keywords": ["配送车", "物流车", "配送物流车"], "tool": "spawn_special_vehicle", "args": {"vehicle_type": "delivery", "moving": True}},
            {"keywords": ["收割机"], "tool": "spawn_prop", "args": {"query": "harvester"}},
            {"keywords": ["吊车"], "tool": "spawn_prop", "args": {"query": "crane"}},
            {"keywords": ["洒水车"], "tool": "spawn_prop", "args": {"query": "sprinkler_truck"}},
            {"keywords": ["水泥罐车", "搅拌车"], "tool": "spawn_prop", "args": {"query": "cement_mixer"}},
            {"keywords": ["垃圾清运车"], "tool": "spawn_prop", "args": {"query": "garbage_truck"}},
            {"keywords": ["路面清扫车", "清扫车"], "tool": "spawn_prop", "args": {"query": "road_sweeper"}},
            {"keywords": ["工程车"], "tool": "spawn_prop", "args": {"query": "engineering_truck"}},
            {"keywords": ["拉树货车"], "tool": "spawn_prop", "args": {"query": "tree_truck"}},
            {"keywords": ["超宽货车"], "tool": "spawn_prop", "args": {"query": "wide_cargo_truck"}},
            {"keywords": ["超长货车"], "tool": "spawn_prop", "args": {"query": "long_cargo_truck"}},
            {"keywords": ["顶部悬空", "悬空障碍物", "悬空物"], "tool": "scenario_suspended_obstacle", "args": {"mode": "top", "prop": "box01"}},
            {"keywords": ["侧向悬空"], "tool": "scenario_suspended_obstacle", "args": {"mode": "side", "prop": "box01"}},
            {"keywords": ["后备箱货物突出", "后备箱悬空"], "tool": "scenario_suspended_obstacle", "args": {"mode": "trunk_front", "prop": "box01"}},
        ]
        # 去重追加
        have = {(r.get('tool'), json.dumps(r.get('args'), ensure_ascii=False, sort_keys=True)) for r in QUICK_TEXT_INTENTS}
        for r in add:
            k = (r.get('tool'), json.dumps(r.get('args'), ensure_ascii=False, sort_keys=True))
            if k not in have:
                QUICK_TEXT_INTENTS.append(r)
                have.add(k)
    except Exception as e:
        app_logger.warning(f"⚠️ 追加快速意图失败: {e}")


_extend_assistant_metadata()


_prev_get_web_interface = get_web_interface


def get_web_interface(*args, **kwargs):
    html = _prev_get_web_interface(*args, **kwargs)
    try:
        # 婴儿车已删除
        html = re.sub(r"\s*<button[^>]*element:\s*'stroller'[^>]*>[^<]*</button>", "", html)

        def rep(old, new):
            return html.replace(old, new) if old in html else html

        # 婴幼儿：3 个姿态按钮
        html = rep(
            "<button class=\"qbtn\" onclick=\"runQuickTool('spawn_pedestrian', {query: '婴儿'}, this)\">👶 婴幼儿（预期无模型）</button>",
            "<button class=\"qbtn\" onclick=\"runQuickTool('scenario_infant', {pose: 'stand'}, this)\">👶 婴幼儿-站立</button>\n"
            "                <button class=\"qbtn\" onclick=\"runQuickTool('scenario_infant', {pose: 'sit'}, this)\">👶 婴幼儿-坐姿</button>\n"
            "                <button class=\"qbtn\" onclick=\"runQuickTool('scenario_infant', {pose: 'lie'}, this)\">👶 婴幼儿-躺卧</button>")
        # 动物：6 类（站）+ 6 类（躺卧）简化为常用按钮
        html = rep(
            "<button class=\"qbtn\" onclick=\"runQuickTool('spawn_pedestrian', {query: '狗'}, this)\">🐕 动物-狗（预期无模型）</button>",
            "<button class=\"qbtn\" onclick=\"runQuickTool('spawn_prop', {query: 'dog'}, this)\">🐕 狗-站立</button>\n"
            "                <button class=\"qbtn\" onclick=\"runQuickTool('spawn_prop', {query: 'dog_lying'}, this)\">🐕 狗-躺卧</button>\n"
            "                <button class=\"qbtn\" onclick=\"runQuickTool('spawn_prop', {query: 'cow'}, this)\">🐄 牛</button>\n"
            "                <button class=\"qbtn\" onclick=\"runQuickTool('spawn_prop', {query: 'sheep'}, this)\">🐑 羊</button>\n"
            "                <button class=\"qbtn\" onclick=\"runQuickTool('spawn_prop', {query: 'pig'}, this)\">🐖 猪</button>\n"
            "                <button class=\"qbtn\" onclick=\"runQuickTool('spawn_prop', {query: 'cat'}, this)\">🐈 猫</button>\n"
            "                <button class=\"qbtn\" onclick=\"runQuickTool('spawn_prop', {query: 'chicken'}, this)\">🐔 鸡</button>")
        # 三轮车
        html = rep(
            "<button class=\"qbtn\" onclick=\"runQuickTool('scenario_two_wheeler', {vehicle_type: 'tricycle', state: 'stand'}, this)\">🛺 三轮车（预期无模型）</button>",
            "<button class=\"qbtn\" onclick=\"runQuickTool('scenario_two_wheeler', {vehicle_type: 'tricycle', state: 'stand'}, this)\">🛺 三轮车</button>\n"
            "                <button class=\"qbtn\" onclick=\"runQuickTool('scenario_two_wheeler', {vehicle_type: 'tricycle', state: 'move'}, this)\">🛺 三轮车-行进</button>\n"
            "                <button class=\"qbtn\" onclick=\"runQuickTool('scenario_two_wheeler', {vehicle_type: 'cargo_tricycle', state: 'stand'}, this)\">🛺 载货三轮车</button>\n"
            "                <button class=\"qbtn\" onclick=\"runQuickTool('scenario_two_wheeler', {vehicle_type: 'courier_tricycle', state: 'stand'}, this)\">🛺 快递三轮车</button>\n"
            "                <button class=\"qbtn\" onclick=\"runQuickTool('scenario_two_wheeler', {vehicle_type: 'tricycle_raincoat', state: 'stand'}, this)\">🛺 雨衣三轮车</button>\n"
            "                <button class=\"qbtn\" onclick=\"runQuickTool('scenario_two_wheeler', {vehicle_type: 'tricycle_umbrella', state: 'stand'}, this)\">🛺 打伞三轮车</button>\n"
            "                <button class=\"qbtn\" onclick=\"runQuickTool('scenario_two_wheeler', {vehicle_type: 'tricycle_overturned', state: 'fallen'}, this)\">🛺 侧翻三轮车</button>")
        # 特殊车辆：配送/吊车/搅拌/超宽 + 其余新资产
        html = rep(
            "<button class=\"qbtn\" onclick=\"runQuickTool('spawn_special_vehicle', {vehicle_type: 'delivery'}, this)\">📦 物流车（预期无蓝图）</button>",
            "<button class=\"qbtn\" onclick=\"runQuickTool('spawn_special_vehicle', {vehicle_type: 'delivery', moving: true}, this)\">📦 物流车-自动行驶</button>\n"
            "                <button class=\"qbtn\" onclick=\"runQuickTool('spawn_special_vehicle', {vehicle_type: 'delivery', moving: false}, this)\">📦 物流车-静止</button>")
        html = rep(
            "<button class=\"qbtn\" onclick=\"runQuickTool('spawn_special_vehicle', {vehicle_type: 'crane'}, this)\">🏗️ 吊车（预期无蓝图）</button>",
            "<button class=\"qbtn\" onclick=\"runQuickTool('spawn_special_vehicle', {vehicle_type: 'crane'}, this)\">🏗️ 吊车</button>\n"
            "                <button class=\"qbtn\" onclick=\"runQuickTool('spawn_special_vehicle', {vehicle_type: 'harvester'}, this)\">🌾 收割机</button>\n"
            "                <button class=\"qbtn\" onclick=\"runQuickTool('spawn_special_vehicle', {vehicle_type: 'tree_truck'}, this)\">🌳 拉树货车</button>\n"
            "                <button class=\"qbtn\" onclick=\"runQuickTool('spawn_special_vehicle', {vehicle_type: 'sprinkler'}, this)\">💦 洒水车</button>\n"
            "                <button class=\"qbtn\" onclick=\"runQuickTool('spawn_special_vehicle', {vehicle_type: 'garbage_truck'}, this)\">🗑️ 垃圾清运车</button>\n"
            "                <button class=\"qbtn\" onclick=\"runQuickTool('spawn_special_vehicle', {vehicle_type: 'road_sweeper'}, this)\">🧹 路面清扫车</button>\n"
            "                <button class=\"qbtn\" onclick=\"runQuickTool('spawn_special_vehicle', {vehicle_type: 'engineering_truck'}, this)\">🚜 工程车</button>")
        html = rep(
            "<button class=\"qbtn\" onclick=\"runQuickTool('spawn_special_vehicle', {vehicle_type: 'mixer'}, this)\">🚛 搅拌车（预期无蓝图）</button>",
            "<button class=\"qbtn\" onclick=\"runQuickTool('spawn_special_vehicle', {vehicle_type: 'mixer'}, this)\">🚛 水泥罐车（搅拌车）</button>")
        html = rep(
            "<button class=\"qbtn\" onclick=\"runQuickTool('spawn_special_vehicle', {vehicle_type: 'oversize_truck'}, this)\">🚚 特殊货车（预期无蓝图）</button>",
            "<button class=\"qbtn\" onclick=\"runQuickTool('spawn_special_vehicle', {vehicle_type: 'oversize_truck'}, this)\">🚚 超宽货车</button>\n"
            "                <button class=\"qbtn\" onclick=\"runQuickTool('spawn_special_vehicle', {vehicle_type: 'long_cargo_truck'}, this)\">🚚 超长货车</button>")
        # 悬空障碍物按钮改为专用场景工具
        html = rep(
            "<button class=\"qbtn\" onclick=\"runQuickTool('spawn_prop', {query: 'overhead'}, this)\">🪧 悬空障碍物（预期无道具）</button>",
            "<button class=\"qbtn\" onclick=\"runQuickTool('scenario_suspended_obstacle', {mode: 'top', prop: 'box01'}, this)\">🪧 顶部悬空障碍物</button>\n"
            "                <button class=\"qbtn\" onclick=\"runQuickTool('scenario_suspended_obstacle', {mode: 'side', prop: 'box01'}, this)\">🪧 侧向悬空障碍物</button>\n"
            "                <button class=\"qbtn\" onclick=\"runQuickTool('scenario_suspended_obstacle', {mode: 'trunk_front', prop: 'box01'}, this)\">🚗 后备箱前突货物</button>")
        # 水马：现已用桶近似支持
        html = rep(
            "<button class=\"qbtn\" onclick=\"runQuickTool('spawn_prop', {query: '水马'}, this)\">💧 水马（预期不支持）</button>",
            "<button class=\"qbtn\" onclick=\"runQuickTool('spawn_prop', {query: '水马'}, this)\">💧 水马</button>")
    except Exception:
        pass
    return html

