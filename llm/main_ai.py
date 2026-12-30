#!/usr/bin/env python3
"""
FastMCP HUTB Assistant - 使用FastMCP框架的模拟器接口
集成Deepseek AI模型，支持自然语言使用 HUTB 模拟器
使用 FastMCP 装饰器方式实现 MCP 工具调用机制
"""

import socket
import sys
import json
import re
import asyncio
import html
from pathlib import Path
from fastapi import FastAPI, Form
from fastapi.responses import HTMLResponse
import uvicorn
import aiohttp
from typing import Annotated, Optional
from pydantic import Field, TypeAdapter, validate_call
import carla
import subprocess
import os
import xml.etree.ElementTree as ET
import random
import math
import threading
import shutil
import time
from pathlib import Path
from fastapi.responses import FileResponse
# 添加src目录到Python路径
current_dir = Path(__file__).parent
# 这台机器的 D:\Python310 带 python310._pth（隔离模式），不会把脚本目录加进 sys.path，
# 所以这里显式把 llm 目录和 llm/src 都放进去，直接 python main_ai.py 才能 import src.*
sys.path.insert(0, str(current_dir))
sys.path.insert(0, str(current_dir/ "src"))
from src import weather as weather_lib

# ---- 车辆蓝图偏好：场景/演示里优先用「汽车」，避免抽到公交、货车、两轮车 ----
_NON_CAR_MARKERS = (
    "bus", "truck", "sprinter", "carlacola", "t2", "crossbike", "century",
    "omafiets", "harley", "kawasaki", "ninja", "yamaha", "low_rider", "bh.",
    "diamondback", "gazelle", "fusorosa", "cybertruck",
)


def _prefer_car_blueprints(blueprint_library, bp_filter="vehicle.*"):
    """从蓝图库里挑出「汽车」；若过滤后为空则退回全部 vehicle.*。"""
    all_bps = [b for b in blueprint_library.filter(bp_filter) if b.id.startswith("vehicle.")]
    cars = [b for b in all_bps if not any(m in b.id.lower() for m in _NON_CAR_MARKERS)]
    return cars or all_bps

from fastmcp import FastMCP
from src.github_client import GitHubClient
from src.config import config               
from src.utils.logger import app_logger
from src import sim_process
from src import vln_bridge as vln
from src.bounding_box_export import export_fixture_frame, package_annotations, validate_work_paths
from src import vehicle_rgb
from src.live_bbox_capture import capture_live_vehicle_bbox_frame as _capture_bbox

# 创建FastMCP实例
mcp = FastMCP("AI智能助手", lifespan=vln.lifespan)
for vln_tool in vln.TOOLS.values():
    mcp.tool()(vln.mcp_adapter(vln_tool))


@mcp.tool()
def export_vehicle_bbox_frame(out_dir: str, fixture_path: str, frame_id: int,
                              max_distance: Optional[float] = None) -> str:
    """离线导出车辆三维框投影；fixture 必须显式标记为 synthetic-bounding-box-v1。

    真实 CARLA 传感器接入保留在 src.bounding_box_export.export_live_frame，
    本工具不连接模拟器、不切换地图，便于 MCP 客户端在离线环境验收。
    """
    validate_work_paths(out_dir, fixture_path)
    return json.dumps(export_fixture_frame(out_dir, fixture_path, frame_id=frame_id,
                                           max_distance=max_distance), ensure_ascii=False)


@mcp.tool()
def package_vehicle_annotations(out_dir: str, zip_path: str) -> str:
    """将同帧 PNG/JSON 标注打包为可下载 ZIP。"""
    validate_work_paths(out_dir, zip_path)
    return package_annotations(out_dir, zip_path)


@vln.manual_control
async def capture_live_vehicle_bbox_frame(out_dir: str, mode: str = "acceptance") -> dict | str:
    """采集本机 2000 端口车辆标注。需要临时同步模式，不能与导航同时运行。"""
    return await vln.run_blocking(lambda: _capture_bbox(out_dir, mode), timeout=90)


mcp.tool()(capture_live_vehicle_bbox_frame)


class CarlaClient:
    """CARLA客户端封装类"""

    def __init__(self):
        self._reset_session()

    def _reset_session(self):
        self.client = None
        self.world = None
        self.actors = []
        self.tick_task = None
        self.is_ticking = False
        # 视频录制相关
        self.is_recording = False
        self.recording_task = None
        self.recording_output_path = None
        self.recording_fps = 30
        self.recording_frame_count = 0
        self.video_writer = None
        self.camera_sensor = None
        self.image_queue = None
        # 视角控制相关
        self.current_view_mode = "spectator"  # spectator, third_person, first_person, overhead, bystander
        self.view_target = None  # 当前视角跟随的目标
        self.view_follow_task = None  # 视角跟随任务
        self.is_view_following = False  # 是否正在跟随视角
        # 修复3+8: 行人状态管理
        self.walker_controllers = {}   # {walker_id: controller_actor}
        self.walker_goals = {}         # {walker_id: {'last_loc':..., 'stuck':0, 'target':...}}
        self.walker_check_interval = 0
        # 场景后台任务（急刹/切入/逆行动态控制等）
        self.scenario_tasks = []       # [asyncio.Task, ...]
        self._tm_used = False          # 本进程一旦用过自动驾驶(TM)，运行时切图必崩，标记后拒绝切图

    async def prepare_restart(self):
        """Release native CARLA objects while the old server can still answer RPCs."""
        if self.is_recording:
            await self.stop_recording()
        ticking = self.is_ticking
        self.is_ticking = self.is_view_following = False
        pending = [task for task in (self.tick_task, self.view_follow_task,
                                     self.recording_task, *self.scenario_tasks)
                   if task and task is not asyncio.current_task() and not task.done()]
        for task in pending:
            task.cancel()
        if pending:
            await asyncio.gather(*pending, return_exceptions=True)
        if ticking and self.world is not None:
            await self.set_synchronous_mode(False)
        if self._tm_used and self.client is not None:
            self.client.get_trafficmanager().shut_down()
        self._reset_session()

    @vln.manual_control(boolean=True)
    async def connect(self, host='localhost', port=2000):
        """连接CARLA服务器"""
        try:
            if (host in ("127.0.0.1", "localhost") and port == 2000 and vln.camera_profile_available()
                    and vln.CARLA_PORT != 2000 and not vln.available(2000) and vln.available(vln.CARLA_PORT)):
                port = vln.CARLA_PORT
            self.host = host
            self.port = port
            self.client = carla.Client(host, port)
            self.client.set_timeout(10)
            self.world = self.client.get_world()
            if self.world is None:
                app_logger.error("❌ CARLA返回了空的world对象")
                return False
            app_logger.info("✅ CARLA服务器连接成功")
            return True
        except Exception as e:
            app_logger.error(f"❌ 连接CARLA失败: {str(e)}")
            return False
        
    @vln.manual_control(boolean=True)
    async def load_world(self, map_name='Town05'):
        """加载指定地图"""
        try:
            if self.client is None:
                app_logger.error("❌ 未连接到CARLA服务器")
                return False
            from src.carla_runner import (is_hutb, is_carla_mode_ready,
                                          map_url, mark_carla_mode)
            want = map_name.rsplit('/', 1)[-1]
            # 已是目标地图则跳过（重复加载同一地图也会重建世界，耗时且可能超时）
            current = self.world.get_map().name if self.world is not None else ''
            if want in current and (not is_hutb()
                                    or is_carla_mode_ready(self.client, want)):
                app_logger.info(f"✅ 地图已是 {map_name}，无需重复加载")
                return True
            if getattr(self, '_tm_used', False):
                app_logger.error("❌ 本会话已使用过自动驾驶(Traffic Manager)，运行时切图会崩掉服务进程。请用目标地图重新启动CARLA后再连接")
                return False
            # 大地图首次加载要下载 Nav/TM 资源，90s 不够，给 180s 并重试一次
            last = None
            for attempt in range(2):
                try:
                    self.client.set_timeout(180)
                    self.world = self.client.load_world(map_url(map_name))
                    last = None
                    break
                except Exception as e:
                    last = e
                    app_logger.warning(f"⚠️ 地图加载第{attempt + 1}次失败: {e}")
                    time.sleep(5)
            self.client.set_timeout(10)
            if last is not None:
                raise last
            if is_hutb():
                mark_carla_mode(self.client, want)
            app_logger.info(f"✅ 地图加载成功: {map_name}")
            return True
        except Exception as e:
            app_logger.error(f"❌ 加载地图失败: {str(e)}")
            return False

    @vln.manual_control(boolean=True)
    async def set_synchronous_mode(self, enabled=True, fixed_delta_seconds=0.02):
        """设置同步模式 - 参考tuto_G_pedestrian_navigation.py"""
        try:
            if self.world is None:
                app_logger.error("❌ 未连接到CARLA服务器")
                return False
            
            settings = self.world.get_settings()
            settings.synchronous_mode = enabled
            if enabled:
                settings.fixed_delta_seconds = fixed_delta_seconds
            else:
                settings.fixed_delta_seconds = None
            self.world.apply_settings(settings)
            
            if enabled:
                app_logger.info(f"✅ 同步模式已启用，固定时间步长: {fixed_delta_seconds}s")
            else:
                app_logger.info("✅ 同步模式已禁用")
            return True
        except Exception as e:
            app_logger.error(f"❌ 设置同步模式失败: {str(e)}")
            return False

    @vln.manual_control(boolean=True)
    async def start_tick_loop(self):
        """启动后台tick循环，确保世界持续运行，并同步更新视角"""
        import asyncio
        if self.is_ticking:
            app_logger.info("⚠️ tick循环已在运行")
            return
        
        # 先启用同步模式
        if not await self.set_synchronous_mode(True, 0.05):
            return False

        self.is_ticking = True
        app_logger.info("🔄 启动后台tick循环")
        
        async def tick_loop():
            while self.is_ticking and self.world:
                try:
                    self.world.tick()
                    self.check_and_fix_stuck_walkers()
                    
                    # 🔑 关键修复：在每次tick后立即更新视角跟随
                    if self.is_view_following and self.view_target and self.view_target.is_alive:
                        if self.current_view_mode == "third_person":
                            self._update_third_person_view(self.view_target)
                        elif self.current_view_mode == "first_person":
                            self._update_first_person_view(self.view_target)
                        elif self.current_view_mode == "overhead":
                            self._update_overhead_view(self.view_target)
                    
                    await asyncio.sleep(0.05)
                except Exception as e:
                    app_logger.warning(f"⚠️ tick时出错: {e}")
                    await asyncio.sleep(0.1)
        
        self.tick_task = asyncio.create_task(tick_loop())

    async def stop_tick_loop(self):
        """停止后台tick循环"""
        self.is_ticking = False
        if self.tick_task:
            self.tick_task.cancel()
            try:
                await self.tick_task
            except asyncio.CancelledError:
                pass
            self.tick_task = None
        
        # 禁用同步模式
        await self.set_synchronous_mode(False)
        
        app_logger.info("🛑 停止后台tick循环")

    async def spawn_vehicles(self, vehicle_type='model3', count=1, autopilot=False):
        """生成多辆车辆，确保在车道内，返回详细ID列表"""
        count = int(count)  # ← 新增：强制转int，防止LLM传字符串
        if self.world is None:
            app_logger.error("❌ 未连接到CARLA服务器")
            return []
        
        vehicle_blueprints = {
            'model3': 'vehicle.tesla.model3', 'a2': 'vehicle.audi.a2',
            'etron': 'vehicle.audi.etron', 'tt': 'vehicle.audi.tt',
            'grandtourer': 'vehicle.bmw.grandtourer', 'i8': 'vehicle.bmw.i8',
            'mini': 'vehicle.bmw.mini', 'impala': 'vehicle.chevrolet.impala',
            'c3': 'vehicle.citroen.c3', 'charger_police': 'vehicle.dodge.charger_police',
            'charger2020': 'vehicle.dodge.charger2020', 'mustang': 'vehicle.ford.mustang',
            'crown': 'vehicle.ford.crown', 'wrangler_rubicon': 'vehicle.jeep.wrangler_rubicon',
            'mkz_2017': 'vehicle.lincoln.mkz_2017', 'mkz_2020': 'vehicle.lincoln.mkz_2020',
            'benz_coupe': 'vehicle.mercedes.benz_coupe', 'cabrio': 'vehicle.mercedes.cabrio',
            'ccc': 'vehicle.mercedes.ccc', 'cooper_s': 'vehicle.mini.cooper_s',
            'micra': 'vehicle.nissan.micra', 'patrol': 'vehicle.nissan.patrol',
            'leon': 'vehicle.seat.leon', 't2': 'vehicle.volkswagen.t2',
            't3': 'vehicle.volkswagen.t3',
        }
        
        blueprint_path = vehicle_blueprints.get(vehicle_type.lower(), f'vehicle.tesla.{vehicle_type}')
        
        # 获取有效生成点
        valid_points = self.get_valid_vehicle_spawn_points(safe_mode=True)
        if not valid_points:
            app_logger.warning("⚠️ 没有可用的车辆生成点")
            return []
        
        blueprint_library = self.world.get_blueprint_library()
        spawned_vehicles = []
        
        # 遍历所有可用点，直到生成够 count 辆
        for i, transform in enumerate(valid_points):
            if len(spawned_vehicles) >= count:
                break
            
            try:
                blueprint = blueprint_library.find(blueprint_path)
                if blueprint is None:
                    blueprints = [bp for bp in blueprint_library.filter('vehicle.*') if bp.id.startswith('vehicle.')]
                    blueprint = blueprints[i % len(blueprints)] if blueprints else None
                
                if blueprint is None:
                    continue
                
                if blueprint.has_attribute('color'):
                    r, g, b = random.randint(0,255), random.randint(0,255), random.randint(0,255)
                    blueprint.set_attribute('color', f"{r},{g},{b}")
                
                if blueprint.has_attribute('role_name'):
                    blueprint.set_attribute('role_name', 'autopilot')
                
                # 小偏移避免位置被占（±0.5米，自动驾驶启动后会自动修正到车道中心）
                offset_x = random.uniform(-0.5, 0.5)
                offset_y = random.uniform(-0.5, 0.5)
                new_loc = carla.Location(
                    x=transform.location.x + offset_x,
                    y=transform.location.y + offset_y,
                    z=transform.location.z + 0.5
                )
                new_transform = carla.Transform(new_loc, transform.rotation)
                vehicle = self.world.try_spawn_actor(blueprint, new_transform)
                
                if vehicle:
                    if autopilot:
                        vehicle.set_autopilot(True)  # noqa
                        self._tm_used = True
                    self.actors.append(vehicle)
                    spawned_vehicles.append(vehicle)
                    app_logger.info(f"🚗 [第{len(spawned_vehicles)}辆] ID={vehicle.id} | {blueprint.id} | 位置=({transform.location.x:.1f}, {transform.location.y:.1f})")
                else:
                    app_logger.warning(f"⚠️ 位置 ({transform.location.x:.1f}, {transform.location.y:.1f}) 被占用，尝试下一个点")
                    
            except Exception as e:
                app_logger.error(f"❌ 生成出错: {e}")
                continue
        
        # 启动后台tick循环（视角跟随和自动驾驶都依赖它）
        if spawned_vehicles and not self.is_ticking:
            await self.start_tick_loop()
            app_logger.info("🔄 已启动后台tick循环")
        
        app_logger.info(f"✅ 共生成 {len(spawned_vehicles)} 辆车，ID列表: {[v.id for v in spawned_vehicles]}")
        return spawned_vehicles

    async def spawn_bicycles(self, bicycle_type='crossbike', count=1,
                             reference_id=None, relative_distance=10.0, relative_angle=0.0):
        count = int(count)  # ← 新增
        """生成多辆自行车，返回详细ID列表

        支持的自行车类型:
        - crossbike: BH Crossbike
        - century: Diamondback Century
        - omafiets: Gazelle Omafiets

        指定 reference_id 时，第一辆自行车生成在该 actor 的相对位置
        （relative_distance 米、relative_angle 度，0=正前方），其余按地图生成点。
        """
        if self.world is None:
            app_logger.error("❌ 未连接到CARLA服务器")
            return []
        
        bicycle_blueprints = {
            'crossbike': 'vehicle.bh.crossbike',
            'century': 'vehicle.diamondback.century',
            'omafiets': 'vehicle.gazelle.omafiets',
        }
        
        blueprint_path = bicycle_blueprints.get(bicycle_type.lower(), f'vehicle.bh.{bicycle_type}')
        
        valid_points = self.get_valid_vehicle_spawn_points(safe_mode=True)
        if not valid_points:
            app_logger.warning("⚠️ 没有可用的自行车生成点")
            return []
        
        blueprint_library = self.world.get_blueprint_library()
        spawned_bicycles = []

        # 参照物定位：指定 reference_id 时优先在该 actor 相对位置生成第一辆
        anchor_loc = self._resolve_anchor_location(reference_id, relative_distance, relative_angle)
        if anchor_loc is not None:
            try:
                anchor_bp = blueprint_library.find(blueprint_path)
                if anchor_bp is None:
                    anchor_bp = blueprint_library.find('vehicle.bh.crossbike')
                wp = self.world.get_map().get_waypoint(
                    anchor_loc, project_to_road=True, lane_type=carla.LaneType.Driving)
                spawn_tf = self._lifted_transform(wp.transform) if wp else self._lifted_transform(
                    carla.Transform(anchor_loc, carla.Rotation()))
                bicycle = self.world.try_spawn_actor(anchor_bp, spawn_tf)
                if bicycle:
                    self.actors.append(bicycle)
                    spawned_bicycles.append(bicycle)
                    app_logger.info(f"🚲 [参照物定位] ID={bicycle.id} | 参照物={reference_id} 距离{relative_distance}m 角度{relative_angle}°")
                else:
                    app_logger.warning(f"⚠️ 参照物定位位置被占用，回退地图生成点")
            except Exception as e:
                app_logger.warning(f"⚠️ 参照物定位生成失败，回退地图生成点: {e}")

        for i, transform in enumerate(valid_points):
            if len(spawned_bicycles) >= count:
                break
            
            try:
                blueprint = blueprint_library.find(blueprint_path)
                if blueprint is None:
                    # 回退到任意自行车蓝图
                    blueprints = [bp for bp in blueprint_library.filter('vehicle.*') 
                                  if 'crossbike' in bp.id or 'diamondback' in bp.id or 'gazelle' in bp.id or 'bike' in bp.id]
                    blueprint = blueprints[i % len(blueprints)] if blueprints else None
                
                if blueprint is None:
                    continue
                
                # 自行车通常没有颜色属性，跳过颜色设置
                # 小偏移避免位置被占
                offset_x = random.uniform(-0.5, 0.5)
                offset_y = random.uniform(-0.5, 0.5)
                new_loc = carla.Location(
                    x=transform.location.x + offset_x,
                    y=transform.location.y + offset_y,
                    z=transform.location.z + 0.5
                )
                new_transform = carla.Transform(new_loc, transform.rotation)
                bicycle = self.world.try_spawn_actor(blueprint, new_transform)
                
                if bicycle:
                    self.actors.append(bicycle)
                    spawned_bicycles.append(bicycle)
                    app_logger.info(f"🚲 [第{len(spawned_bicycles)}辆] ID={bicycle.id} | {blueprint.id} | 位置=({transform.location.x:.1f}, {transform.location.y:.1f})")
                else:
                    app_logger.warning(f"⚠️ 位置 ({transform.location.x:.1f}, {transform.location.y:.1f}) 被占用，尝试下一个点")
                    
            except Exception as e:
                app_logger.error(f"❌ 生成自行车出错: {e}")
                continue
        
        # 启动后台tick循环
        if spawned_bicycles and not self.is_ticking:
            await self.start_tick_loop()
            app_logger.info("🔄 已启动后台tick循环")
        
        app_logger.info(f"✅ 共生成 {len(spawned_bicycles)} 辆自行车，ID列表: {[b.id for b in spawned_bicycles]}")
        return spawned_bicycles     

    async def spawn_motorcycles(self, motorcycle_type='ninja', count=1,
                                reference_id=None, relative_distance=10.0, relative_angle=0.0):
        count = int(count)  # ← 新增
        """生成多辆摩托车，返回详细ID列表

        支持的摩托车类型:
        - ninja: Kawasaki Ninja
        - yzf: Yamaha YZF
        - low_rider: Harley-Davidson Low Rider

        指定 reference_id 时，第一辆摩托车生成在该 actor 的相对位置
        （relative_distance 米、relative_angle 度，0=正前方），其余按地图生成点。
        """
        if self.world is None:
            app_logger.error("❌ 未连接到CARLA服务器")
            return []
        
        motorcycle_blueprints = {
            'ninja': 'vehicle.kawasaki.ninja',
            'yzf': 'vehicle.yamaha.yzf',
            'low_rider': 'vehicle.harley-davidson.low_rider',
        }
        
        blueprint_path = motorcycle_blueprints.get(motorcycle_type.lower(), f'vehicle.kawasaki.{motorcycle_type}')
        
        valid_points = self.get_valid_vehicle_spawn_points(safe_mode=True)
        if not valid_points:
            app_logger.warning("⚠️ 没有可用的摩托车生成点")
            return []
        
        blueprint_library = self.world.get_blueprint_library()
        spawned_motorcycles = []

        # 参照物定位：指定 reference_id 时优先在该 actor 相对位置生成第一辆
        anchor_loc = self._resolve_anchor_location(reference_id, relative_distance, relative_angle)
        if anchor_loc is not None:
            try:
                anchor_bp = blueprint_library.find(blueprint_path)
                if anchor_bp is None:
                    anchor_bp = blueprint_library.find('vehicle.kawasaki.ninja')
                wp = self.world.get_map().get_waypoint(
                    anchor_loc, project_to_road=True, lane_type=carla.LaneType.Driving)
                spawn_tf = self._lifted_transform(wp.transform) if wp else self._lifted_transform(
                    carla.Transform(anchor_loc, carla.Rotation()))
                motorcycle = self.world.try_spawn_actor(anchor_bp, spawn_tf)
                if motorcycle:
                    self.actors.append(motorcycle)
                    spawned_motorcycles.append(motorcycle)
                    app_logger.info(f"🏍️ [参照物定位] ID={motorcycle.id} | 参照物={reference_id} 距离{relative_distance}m 角度{relative_angle}°")
                else:
                    app_logger.warning(f"⚠️ 参照物定位位置被占用，回退地图生成点")
            except Exception as e:
                app_logger.warning(f"⚠️ 参照物定位生成失败，回退地图生成点: {e}")

        for i, transform in enumerate(valid_points):
            if len(spawned_motorcycles) >= count:
                break
            
            try:
                blueprint = blueprint_library.find(blueprint_path)
                if blueprint is None:
                    blueprints = [bp for bp in blueprint_library.filter('vehicle.*') 
                                  if 'ninja' in bp.id or 'yzf' in bp.id or 'low_rider' in bp.id or 'harley' in bp.id]
                    blueprint = blueprints[i % len(blueprints)] if blueprints else None
                
                if blueprint is None:
                    continue
                
                offset_x = random.uniform(-0.5, 0.5)
                offset_y = random.uniform(-0.5, 0.5)
                new_loc = carla.Location(
                    x=transform.location.x + offset_x,
                    y=transform.location.y + offset_y,
                    z=transform.location.z + 0.5
                )
                new_transform = carla.Transform(new_loc, transform.rotation)
                motorcycle = self.world.try_spawn_actor(blueprint, new_transform)
                
                if motorcycle:
                    self.actors.append(motorcycle)
                    spawned_motorcycles.append(motorcycle)
                    app_logger.info(f"🏍️ [第{len(spawned_motorcycles)}辆] ID={motorcycle.id} | {blueprint.id} | 位置=({transform.location.x:.1f}, {transform.location.y:.1f})")
                else:
                    app_logger.warning(f"⚠️ 位置 ({transform.location.x:.1f}, {transform.location.y:.1f}) 被占用，尝试下一个点")
                    
            except Exception as e:
                app_logger.error(f"❌ 生成摩托车出错: {e}")
                continue
        
        if spawned_motorcycles and not self.is_ticking:
            await self.start_tick_loop()
            app_logger.info("🔄 已启动后台tick循环")
        
        app_logger.info(f"✅ 共生成 {len(spawned_motorcycles)} 辆摩托车，ID列表: {[m.id for m in spawned_motorcycles]}")
        return spawned_motorcycles

    async def spawn_props(self, prop_type='cone', count=1, location=None):
        count = int(count)  # ← 新增
        """生成静态道具（施工警示牌、三角警示牌、路障等）
        
        支持的道具类型:
        - cone: 施工锥/路锥
        - barrier: 路障/护栏
        - warning: 三角警示牌/交通警示牌
        - construction: 施工警示牌（如果有）
        """
        if self.world is None:
            app_logger.error("❌ 未连接到CARLA服务器")
            return []
        
        prop_blueprints = {
            # —— 路面障碍物 ——
            'cone': 'static.prop.constructioncone',          # 施工锥/路锥
            'barrier': 'static.prop.streetbarrier',          # 路障/护栏
            'streetbarrier': 'static.prop.streetbarrier',
            'water_barrier': 'static.prop.barrel',           # 水马（官方无真水马，用桶近似）
            'barrel': 'static.prop.barrel',
            'warning': 'static.prop.trafficwarning',         # 三角警示牌
            'traffic_warning': 'static.prop.trafficwarning',
            'construction_sign': 'static.prop.warningconstruction',  # 施工警告牌
            'warning_construction': 'static.prop.warningconstruction',
            'accident_sign': 'static.prop.warningaccident',   # 事故警告牌
            'warning_accident': 'static.prop.warningaccident',
            # 警示带/拉线（chainbarrier 是链条状障碍物，替代警示带）
            'chain_barrier': 'static.prop.chainbarrier',
            'chain': 'static.prop.chainbarrier',
            'chain_end': 'static.prop.chainbarrierend',
            # —— 遗落货物 ——
            'box': 'static.prop.box01',                      # 纸箱
            'box01': 'static.prop.box01',
            'box02': 'static.prop.box02',
            'box03': 'static.prop.box03',
            'broken_box': 'static.prop.creasedbox01',        # 破损纸箱
            'plastic_bag': 'static.prop.plasticbag',          # 塑料袋
            'trash_bag': 'static.prop.trashbag',              # 垃圾袋
            'haybale': 'static.prop.haybale',                 # 干草捆
            'iron_plank': 'static.prop.ironplank',            # 铁板
            # —— 道路施工 ——
            'container': 'static.prop.container',              # 集装箱（占道/改道）
            # —— 收费站/岗亭 ——
            'kiosk': 'static.prop.kiosk_01',                  # 收费岗亭
            'toll_booth': 'static.prop.kiosk_01',
            # —— 公交 ——
            'busstop': 'static.prop.busstop',                 # 公交站牌
            'bus_stop': 'static.prop.busstop',
            # —— 其他 ——
            'foodcart': 'static.prop.foodcart',               # 餐车（静态 prop，非车辆）
        }
        
        blueprint_path = prop_blueprints.get(prop_type.lower(), f'static.prop.{prop_type}')
        blueprint_library = self.world.get_blueprint_library()
        spawned_props = []
        
        for i in range(count):
            try:
                blueprint = blueprint_library.find(blueprint_path)
                if blueprint is None:
                    # 回退到任意静态道具
                    blueprints = [bp for bp in blueprint_library.filter('static.prop.*') 
                                  if 'cone' in bp.id or 'barrier' in bp.id or 'warning' in bp.id]
                    blueprint = blueprints[i % len(blueprints)] if blueprints else None
                
                if blueprint is None:
                    app_logger.warning(f"⚠️ 找不到道具蓝图: {blueprint_path}")
                    continue
                
                # 如果指定了位置，使用指定位置；否则在车辆附近随机放置
                if location:
                    spawn_loc = carla.Location(
                        x=location.x + random.uniform(-2.0, 2.0),
                        y=location.y + random.uniform(-2.0, 2.0),
                        z=location.z + 0.1
                    )
                else:
                    # 默认在地图原点附近
                    spawn_loc = carla.Location(
                        x=random.uniform(-50, 50),
                        y=random.uniform(-50, 50),
                        z=0.1
                    )
                
                spawn_transform = carla.Transform(spawn_loc, carla.Rotation())
                prop = self.world.try_spawn_actor(blueprint, spawn_transform)
                
                if prop:
                    self.actors.append(prop)
                    spawned_props.append(prop)
                    app_logger.info(f"🚧 [第{len(spawned_props)}个] ID={prop.id} | {blueprint.id} | 位置=({spawn_loc.x:.1f}, {spawn_loc.y:.1f})")
                else:
                    app_logger.warning(f"⚠️ 道具生成失败，位置可能被占用")
                    
            except Exception as e:
                app_logger.error(f"❌ 生成道具出错: {e}")
                continue
        
        app_logger.info(f"✅ 共生成 {len(spawned_props)} 个道具，ID列表: {[p.id for p in spawned_props]}")
        return spawned_props

    async def spawn_overturned_vehicle(self, vehicle_type='model3', location=None):
        """生成仰翻的车辆（多重容错：遍历所有点 → 随机位置 → 手动空位）"""
        if self.world is None:
            app_logger.error("❌ 未连接到CARLA服务器")
            return None
        
        try:
            vehicle_type = str(vehicle_type).lower()
            
            vehicle_blueprints = {
                'model3': 'vehicle.tesla.model3',
                'mustang': 'vehicle.ford.mustang',
                'a2': 'vehicle.audi.a2',
                'charger_police': 'vehicle.dodge.charger_police',
            }
            
            blueprint_path = vehicle_blueprints.get(vehicle_type, 'vehicle.tesla.model3')
            blueprint_library = self.world.get_blueprint_library()
            blueprint = blueprint_library.find(blueprint_path)
            
            if blueprint is None:
                app_logger.error(f"❌ 找不到蓝图: {blueprint_path}")
                return None
            
            # 收集所有可能的生成位置
            spawn_locations = []

            # 1. 使用传入的位置：投影到最近车道并带少量扰动重试，提高落位率
            if location:
                try:
                    wp = self.world.get_map().get_waypoint(
                        location, project_to_road=True, lane_type=carla.LaneType.Driving)
                    base_loc = wp.transform.location if wp else location
                except Exception:
                    base_loc = location
                # 实测：紧贴路面(z+0~0.5)时翻转车辆的包围盒易与路面碰撞导致spawn失败，
                # z+1.0 成功率最高；先低后高各试一轮
                for dz in (0.5, 1.0):
                    for dx, dy in [(0.0, 0.0), (2.0, 0.0), (-2.0, 0.0), (0.0, 2.0), (0.0, -2.0),
                                   (4.0, 0.0), (-4.0, 0.0), (0.0, 4.0), (0.0, -4.0)]:
                        spawn_locations.append(carla.Location(
                            x=base_loc.x + dx, y=base_loc.y + dy, z=base_loc.z + dz))
            
            # 2. 使用地图车辆生成点
            map_spawn_points = self.world.get_map().get_spawn_points()
            if map_spawn_points:
                random.shuffle(map_spawn_points)
                for sp in map_spawn_points[:20]:  # 取前20个随机点
                    spawn_locations.append(sp.location)
            
            # 3. 使用导航随机位置
            for _ in range(10):
                nav_loc = self.world.get_random_location_from_navigation()
                if nav_loc:
                    spawn_locations.append(nav_loc)
            
            # 4. 手动指定几个空位（地图中心附近）
            for offset in [(0,0), (10,0), (-10,0), (0,10), (0,-10), (20,20), (-20,-20)]:
                spawn_locations.append(carla.Location(x=offset[0], y=offset[1], z=0.5))
            
            if not spawn_locations:
                app_logger.error("❌ 没有任何可用生成位置")
                return None
            
            # 目标翻转姿态
            overturned_rotation = carla.Rotation(pitch=0, yaw=random.uniform(0, 360), roll=180)
            
            # 遍历所有位置尝试生成
            for idx, spawn_loc in enumerate(spawn_locations):
                try:
                    # 确保z轴有足够高度
                    spawn_loc.z = max(spawn_loc.z, 0.5)
                    
                    # 方案A：直接仰翻 spawn
                    spawn_transform = carla.Transform(spawn_loc, overturned_rotation)
                    vehicle = self.world.try_spawn_actor(blueprint, spawn_transform)
                    
                    if vehicle:
                        vehicle.set_simulate_physics(False)
                        self.actors.append(vehicle)
                        app_logger.info(f"🚗💥 仰翻车辆生成成功: {vehicle_type} (ID: {vehicle.id}, 尝试{idx+1}次)")
                        return vehicle
                    
                    # 方案B：正常 spawn 后翻转
                    normal_transform = carla.Transform(spawn_loc, carla.Rotation())
                    vehicle = self.world.try_spawn_actor(blueprint, normal_transform)

                    if vehicle:
                        vehicle.set_simulate_physics(False)
                        # 注意：同步模式下 spawn 后立即 get_location() 会返回 (0,0,0)，
                        # 直接用已知的 spawn_loc 定位，避免被传送到原点
                        vehicle.set_transform(carla.Transform(
                            carla.Location(spawn_loc.x, spawn_loc.y, spawn_loc.z),
                            overturned_rotation))
                        self.actors.append(vehicle)
                        app_logger.info(f"🚗💥 仰翻车辆生成成功(翻转): {vehicle_type} (ID: {vehicle.id}, 尝试{idx+1}次)")
                        return vehicle
                        
                except Exception as e:
                    app_logger.warning(f"⚠️ 位置{idx+1} ({spawn_loc.x:.1f}, {spawn_loc.y:.1f}) 失败: {e}")
                    continue
            
            app_logger.error(f"❌ 仰翻车辆生成彻底失败，已尝试{len(spawn_locations)}个位置")
            return None
            
        except Exception as e:
            app_logger.error(f"❌ 生成仰翻车辆异常: {e}")
            import traceback
            app_logger.error(traceback.format_exc())
            return None

    async def spawn_vehicle(self, vehicle_type='model3'):
        """生成单辆车辆（兼容旧接口）"""
        vehicles = await self.spawn_vehicles(vehicle_type, count=1)
        return vehicles[0] if vehicles else None

    async def set_weather(self, weather_type='clear', intensity=1.0, transition=0.0, **overrides):
        """设置天气（兼容旧接口，返回 bool）；新逻辑见 apply_weather。"""
        result = await self.apply_weather(weather_type, intensity=intensity,
                                          transition_s=transition,
                                          overrides=overrides or None)
        return bool(result.get("success"))

    async def apply_weather(self, preset='clear', intensity=1.0, transition_s=0.0,
                            overrides=None, jitter=0.0, seed=None,
                            patch_current=False):
        """应用天气预设：支持强度缩放、参数覆盖、渐变过渡和当前天气增量补丁。

        天气参数全部来自 src/weather.py，这里只负责落到 CARLA world 上。
        patch_current=True 时不会先重置到 preset，而是在 CARLA 当前天气上覆盖字段。
        """
        if self.world is None:
            return {"success": False, "error": "未连接到CARLA服务器"}

        try:
            effective_intensity, requested_intensity = weather_lib.normalize_intensity(intensity)
            transition_s = weather_lib.clamp_transition(transition_s)
        except weather_lib.WeatherError as e:
            return {"success": False, "error": str(e)}

        current_params = None
        try:
            current_params = weather_lib.from_carla(self.world.get_weather())
        except Exception as e:
            app_logger.warning(f"⚠️ 读取当前天气失败: {e}")

        if patch_current and current_params is None:
            return {"success": False, "error": "增量修改当前天气前读取天气失败，无法保留未指定字段"}

        try:
            if patch_current:
                nearest_key, _, _ = weather_lib.nearest_preset(current_params)
                category = weather_lib.PRESETS.get(nearest_key, {}).get("category", "custom")
                params = weather_lib.patch_params(
                    current_params,
                    overrides=overrides,
                    intensity=effective_intensity,
                    category=category,
                )
                key = "patch_current"
                label = "当前天气局部调整"
                severity = weather_lib.PRESETS.get(nearest_key, {}).get("severity", 1)
                summary_key = nearest_key
            else:
                key, params = weather_lib.build(
                    preset,
                    intensity=effective_intensity,
                    overrides=overrides,
                    jitter=jitter,
                    seed=seed,
                )
                meta = weather_lib.PRESETS[key]
                label = meta["label"]
                severity = meta["severity"]
                summary_key = key
        except weather_lib.WeatherError as e:
            return {"success": False, "error": str(e)}

        before = current_params or dict(weather_lib.BASE_PARAMS)

        # 过渡上限 30 秒，每 0.5 秒一帧，避免长时间阻塞对话
        steps = max(1, int(round(transition_s / 0.5))) if transition_s > 0 else 1
        try:
            if steps <= 1:
                self.world.set_weather(weather_lib.to_carla(params, carla))
            else:
                for i in range(1, steps + 1):
                    frame = weather_lib.blend(before, params, i / steps)
                    self.world.set_weather(weather_lib.to_carla(frame, carla))
                    await asyncio.sleep(transition_s / steps)
        except Exception as e:
            app_logger.error(f"❌ 应用天气失败: {e}")
            return {"success": False, "error": f"应用天气失败: {e}"}

        clamp_note = ""
        if abs(requested_intensity - effective_intensity) > 1e-6:
            clamp_note = f"，请求强度 {requested_intensity:.2f} 已限制为 {effective_intensity:.2f}"
        app_logger.info(
            f"🌦️ 天气切换为 {key}（{label}），生效强度 {effective_intensity}{clamp_note}，"
            f"过渡 {transition_s}s"
        )
        return {
            "success": True,
            "preset": key,
            "label": label,
            "severity": severity,
            "mode": "patch_current" if patch_current else "preset",
            "intensity_requested": requested_intensity,
            "intensity_effective": effective_intensity,
            "intensity_clamped": abs(requested_intensity - effective_intensity) > 1e-6,
            "params": params,
            "before": before,
            "transition_s": transition_s,
            "summary": weather_lib.describe(summary_key, params),
            "changes": weather_lib.diff_summary(before, params),
        }

    async def get_weather(self):
        """读取当前天气参数，失败返回 None。"""
        if self.world is None:
            return None
        try:
            return weather_lib.from_carla(self.world.get_weather())
        except Exception:
            return None

    async def snapshot_spectator(self, out_dir=None, name="weather"):
        """从当前观察者视角抓一张 PNG，用来确认天气效果。"""
        if self.world is None:
            return None

        import queue as _queue
        import datetime

        if out_dir is None:
            out_dir = str(Path(__file__).parent / "output" / "weather")
        os.makedirs(out_dir, exist_ok=True)
        ts = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
        safe_name = "".join(c for c in str(name) if c.isalnum() or c in ("_", "-")) or "weather"
        path = os.path.join(out_dir, f"{safe_name}_{ts}.png")

        cam = None
        original_settings = None
        forced_sync = False
        ticking = bool(getattr(self, "is_ticking", False))
        try:
            original_settings = self.world.get_settings()
            original_sync = bool(original_settings.synchronous_mode)
            original_delta = original_settings.fixed_delta_seconds

            # 同步模式下若没有后台 tick 循环，相机不会自己出帧；临时强制同步并预热。
            if not original_sync and not ticking:
                forced_sync = True
                sync_settings = self.world.get_settings()
                sync_settings.synchronous_mode = True
                sync_settings.fixed_delta_seconds = 0.05
                self.world.apply_settings(sync_settings)

            bp = self.world.get_blueprint_library().find('sensor.camera.rgb')
            bp.set_attribute('image_size_x', '1280')
            bp.set_attribute('image_size_y', '720')
            bp.set_attribute('fov', '100')
            transform = self.world.get_spectator().get_transform()
            cam = self.world.spawn_actor(bp, transform)
            q = _queue.Queue()
            cam.listen(q.put)

            if not ticking:
                for _ in range(10):
                    self.world.tick()

            loop = asyncio.get_running_loop()
            image = None
            for _ in range(30):
                try:
                    image = await loop.run_in_executor(None, q.get, True, 0.2)
                    break
                except _queue.Empty:
                    # 用户手动开启同步模式但没有启动后台 tick 时，也需要主动推进。
                    if not ticking:
                        try:
                            self.world.tick()
                        except Exception as tick_error:
                            app_logger.debug(f"天气截图推进帧失败: {tick_error}")
                    await asyncio.sleep(0)

            if image is None:
                app_logger.warning("⚠️ 天气截图超时：相机没取到帧")
                return None

            image.save_to_disk(path)
            return path if os.path.exists(path) else None
        except Exception as e:
            app_logger.warning(f"⚠️ 天气截图失败: {e}")
            return None
        finally:
            if cam is not None:
                try:
                    cam.stop()
                    cam.destroy()
                except Exception:
                    pass
            if forced_sync and original_settings is not None:
                try:
                    restore_settings = self.world.get_settings()
                    restore_settings.synchronous_mode = False
                    restore_settings.fixed_delta_seconds = original_delta
                    self.world.apply_settings(restore_settings)
                except Exception as restore_error:
                    app_logger.warning(f"⚠️ 恢复天气截图前的世界设置失败: {restore_error}")

    async def get_traffic_lights(self):
        """获取交通灯状态"""
        # 检查是否已连接到CARLA服务器
        if self.world is None:
            app_logger.error("❌ 未连接到CARLA服务器，请先调用connect_carla")
            return []
        
        lights = [light for light in self.world.get_actors() if 'traffic_light' in light.type_id]
        return lights[:5]  # 只返回前5个

    async def spawn_pedestrians(self, pedestrian_type='pedestrian', count=1, speed=None):
        """生成多个行人，返回生成的行人列表和最后一个行人
        
        支持的行人类型:
        - pedestrian: 普通行人
        - elderly: 老年人
        - child: 儿童
        - police: 警察
        - business: 商务人士
        - jogger: 慢跑者
        
        参数:
        - speed: 行人移动速度（m/s），默认为1.4（正常步行速度），慢跑者默认为2.8
        
        数据量支持: 取决于地图大小，通常支持10-100+个行人
        """
        # 检查是否已连接到CARLA服务器
        if self.world is None:
            app_logger.error("❌ 未连接到CARLA服务器，请先调用connect_carla")
            return []
        
        try:
            # 行人类型到蓝图编号的映射
            pedestrian_blueprint_map = {
                'police': ['0030', '0032'],
                'child': ['0009', '0010', '0011', '0012', '0013', '0014', '0048', '0049'],
                'elderly': ['0020', '0021', '0022', '0023', '0024', '0025'],
                'business': ['0027', '0028', '0029'],
                'pedestrian': ['0001', '0002', '0003', '0004', '0005', '0006', '0007', '0008', 
                               '0015', '0016', '0017', '0018', '0019', '0026', '0031', '0033', 
                               '0034', '0035', '0036', '0037', '0038', '0039', '0040', '0041', 
                               '0042', '0043', '0044', '0045', '0046', '0047'],
                'jogger': ['0001', '0002', '0003', '0004', '0005', '0006', '0007', '0008', 
                           '0015', '0016', '0017', '0018', '0019', '0026', '0031', '0033', 
                           '0034', '0035', '0036', '0037', '0038', '0039', '0040', '0041', 
                           '0042', '0043', '0044', '0045', '0046', '0047']
            }

            # 类型别名归一化；未知类型不再静默回退成普通成人
            aliases = {
                '行人': 'pedestrian', '成人': 'pedestrian', '成年人': 'pedestrian',
                '儿童': 'child', '小孩': 'child', '孩子': 'child',
                '老人': 'elderly', '老年人': 'elderly', '长者': 'elderly',
                '警察': 'police', '商务': 'business', '商务人士': 'business',
                '慢跑': 'jogger', '跑步': 'jogger', '慢跑者': 'jogger',
            }
            key = str(pedestrian_type).strip().lower()
            key = aliases.get(key, key)
            if key not in pedestrian_blueprint_map:
                app_logger.warning(f"⚠️ 不支持的行人类型: {pedestrian_type}，可用: {sorted(pedestrian_blueprint_map)}")
                return []
            pedestrian_type = key
            
            # 根据行人类型设置默认速度
            if speed is None:
                if pedestrian_type == 'jogger':
                    speed = 2.8  # 慢跑者默认速度
                elif pedestrian_type == 'elderly':
                    speed = 1.0  # 老年人默认速度较慢
                else:
                    speed = 1.4  # 正常步行速度
            
            # 获取当前行人类型对应的蓝图编号列表
            blueprint_numbers = pedestrian_blueprint_map.get(pedestrian_type, pedestrian_blueprint_map['pedestrian'])
            
            # 检查地图是否支持行人导航
            spawn_location = self.world.get_random_location_from_navigation()
            if spawn_location:
                app_logger.info(f"✅ 地图支持行人导航，测试位置: {spawn_location}")
            else:
                app_logger.warning("⚠️ 警告: 地图可能不支持行人导航，get_random_location_from_navigation()返回None")
                app_logger.warning("⚠️ 建议: 尝试加载Town05地图（client.load_world('Town05')）")
            
            # 获取控制器蓝图
            controller_bp = self.world.get_blueprint_library().find('controller.ai.walker')
            if not controller_bp:
                app_logger.error("❌ 无法找到行人控制器蓝图")
                return []
            
            spawned_pedestrians = []
            
            for i in range(count):
                try:
                    # 从指定类型的蓝图编号中随机选择一个
                    blueprint_number = random.choice(blueprint_numbers)
                    blueprint_id = f'walker.pedestrian.{blueprint_number}'
                    
                    # 查找指定的行人蓝图
                    blueprint_library = self.world.get_blueprint_library()
                    pedestrian_bp = blueprint_library.find(blueprint_id)
                    
                    if not pedestrian_bp:
                        app_logger.error(f"❌ 无法找到行人蓝图: {blueprint_id}")
                        continue
                    
                    app_logger.info(f"📋 尝试生成行人，蓝图: {pedestrian_bp.id}")
                    
                    # 如果是老年人，随机设置轮椅
                    if pedestrian_type == 'elderly':
                        if pedestrian_bp.has_attribute('can_use_wheelchair'):
                            if random.random() < 0.3:  # 30%的概率使用轮椅
                                pedestrian_bp.set_attribute('use_wheelchair', 'True')
                                app_logger.info(f"♿ 为老年人设置轮椅")
                    
                    # 尝试多个位置生成行人
                    spawn_success = False
                    for attempt in range(3):  # 尝试3次
                        try:
                            # 随机生成位置
                            spawn_location = self.world.get_random_location_from_navigation()
                            if not spawn_location:
                                # 如果无法获取随机位置，使用默认位置
                                spawn_location = carla.Location(x=-134 + i*2, y=78.1, z=1.18)
                            
                            spawn_transform = carla.Transform(spawn_location)
                            app_logger.info(f"📍 尝试在位置生成: {spawn_location}")
                            
                            # 生成行人
                            pedestrian = self.world.try_spawn_actor(pedestrian_bp, spawn_transform)
                            if pedestrian:
                                app_logger.info(f"✅ 行人生成成功: {pedestrian.id}")
                                
                                # 为行人设置AI控制器 - 参考tuto_G_pedestrian_navigation.py
                                try:
                                    # 使用行人的变换作为控制器的生成位置
                                    controller = self.world.spawn_actor(controller_bp, pedestrian.get_transform(), pedestrian)
                                    if controller:
                                        app_logger.info(f"✅ 控制器生成成功: {controller.id}")
                                        # 启动控制器并给它一个随机位置
                                        controller.start()
                                        target_location = self.world.get_random_location_from_navigation()
                                        if target_location is None:
                                            # 如果导航网格返回None，用行人当前位置附近
                                            current_loc = pedestrian.get_location()
                                            target_location = carla.Location(
                                                x=current_loc.x + random.uniform(-20, 20),
                                                y=current_loc.y + random.uniform(-20, 20),
                                                z=current_loc.z
                                            )
                                        controller.go_to_location(target_location)
                                        controller.set_max_speed(speed)
                                        app_logger.info(f"🎯 为行人设置随机目标位置，速度: {speed} m/s")
                                        
                                        # 修复3+8: 保存控制器引用
                                        self.walker_controllers[pedestrian.id] = controller
                                        self.walker_goals[pedestrian.id] = {
                                            'last_location': pedestrian.get_location(),
                                            'stuck_count': 0,
                                            'target': target_location
                                        }

                                        # 存储控制器和行人的关联关系
                                        self.actors.append(pedestrian)
                                        self.actors.append(controller)
                                        spawned_pedestrians.append(pedestrian)
                                        app_logger.info(f"🚶 生成第{i+1}个行人: {pedestrian_bp.id} (ID: {pedestrian.id})")
                                        
                                        # 将世界移动几帧，让行人生成 - 参考tuto_G_pedestrian_navigation.py
                                        for frame in range(0, 5):
                                            try:
                                                self.world.tick()
                                            except Exception as tick_error:
                                                app_logger.warning(f"⚠️ 推进世界时出错: {tick_error}")
                                                continue
                                        
                                        spawn_success = True
                                        break
                                    else:
                                        # 如果控制器生成失败，销毁行人
                                        if pedestrian.is_alive:
                                            pedestrian.destroy()
                                        app_logger.error(f"❌ 为第{i+1}个行人创建控制器失败")
                                except Exception as ctrl_error:
                                    # 如果控制器生成失败，销毁行人
                                    if pedestrian.is_alive:
                                        pedestrian.destroy()
                                    app_logger.error(f"❌ 控制器生成异常: {ctrl_error}")
                            else:
                                app_logger.warning(f"⚠️ 尝试 {attempt+1}/3: 生成行人失败，位置可能被占用")
                                
                        except Exception as loc_error:
                            app_logger.error(f"❌ 位置生成时出错: {loc_error}")
                            continue
                    
                    if not spawn_success:
                        app_logger.error(f"❌ 生成第{i+1}个行人失败，已尝试3个位置")
                        
                except Exception as e:
                    app_logger.error(f"❌ 生成第{i+1}个行人时出错: {str(e)}")
                    continue
            
            app_logger.info(f"✅ 共生成{len(spawned_pedestrians)}个行人")
            
            # 启动后台tick循环，确保行人持续移动
            if spawned_pedestrians and not self.is_ticking:
                await self.start_tick_loop()
                app_logger.info("🔄 已启动后台tick循环，行人将开始移动")
            
            # 再次确保所有行人控制器都有目标位置
            if spawned_pedestrians:
                import asyncio
                await asyncio.sleep(0.5)  # 等待一小段时间让控制器初始化
                for pedestrian in spawned_pedestrians:
                    try:
                        # 获取行人的控制器
                        controller = pedestrian.get_control()
                        if controller:
                            # 重新设置随机目标位置
                            target_location = self.world.get_random_location_from_navigation()
                            if target_location:
                                # 通过walker的controller来设置目标
                                walker_controller = None
                                for actor in self.world.get_actors():
                                    if 'controller.ai.walker' in actor.type_id:
                                        # 检查这个控制器是否附着到当前行人
                                        try:
                                            if hasattr(actor, 'parent') and actor.parent == pedestrian:
                                                walker_controller = actor
                                                break
                                        except:
                                            pass
                                
                                if walker_controller:
                                    walker_controller.go_to_location(target_location)
                                    walker_controller.set_max_speed(speed)
                                    app_logger.info(f"🚶 为行人 {pedestrian.id} 重新设置目标位置，速度: {speed} m/s")
                    except Exception as e:
                        app_logger.warning(f"⚠️ 为行人设置目标时出错: {e}")
                        continue
            
            return spawned_pedestrians
            
        except Exception as e:
            app_logger.error(f"❌ 生成行人失败: {str(e)}")
            return []

    async def spawn_pedestrian(self, pedestrian_type='walker', speed=None):
        """生成单个行人（兼容旧接口）"""
        pedestrians = await self.spawn_pedestrians(pedestrian_type, count=1, speed=speed)
        return pedestrians[0] if pedestrians else None

    def set_spectator_view(self, target_actor):
        """将视角对准目标actor"""
        # 检查是否已连接到CARLA服务器
        if self.world is None:
            app_logger.error("❌ 未连接到CARLA服务器，无法设置视角")
            return False
        
        try:
            spectator = self.world.get_spectator()
            target_transform = target_actor.get_transform()
            
            # 设置相机位置在目标actor前方5米，上方2米处
            # 这样可以从正面看到行人
            camera_location = carla.Location(
                x=target_transform.location.x + 5.0,  # 前方5米
                y=target_transform.location.y,
                z=target_transform.location.z + 2.0
            )
            
            # 计算相机朝向，指向行人
            # yaw=180.0 让相机朝向行人方向
            camera_rotation = carla.Rotation(
                pitch=-15.0,  # 略微向下看
                yaw=180.0,    # 朝向行人
                roll=0.0
            )
            
            camera_transform = carla.Transform(camera_location, camera_rotation)
            spectator.set_transform(camera_transform)
            app_logger.info(f"👁️  视角已对准actor {target_actor.id}")
            return True
        except Exception as e:
            app_logger.error(f"❌ 设置视角失败: {str(e)}")
            return False

    async def setup_autopilot(self, enable=True, radius=0.0):
        """设置车辆自动驾驶模式"""
        if self.world is None:
            app_logger.error("❌ 未连接到CARLA服务器")
            return False
        
        try:
            vehicles = [actor for actor in self.world.get_actors() if 'vehicle' in actor.type_id]
            
            enabled_count = 0
            for vehicle in vehicles:
                if radius > 0:
                    spectator = self.world.get_spectator()
                    if spectator.get_location().distance(vehicle.get_location()) > radius:
                        continue
                
                # 直接启用自动驾驶，CARLA 会自动走默认 Traffic Manager
                self._tm_used = True
                vehicle.set_autopilot(enable)
                enabled_count += 1
                app_logger.info(f"🚗 车辆 {vehicle.id} 自动驾驶已{'启用' if enable else '禁用'}")
            
            app_logger.info(f"✅ {'启用' if enable else '禁用'}了 {enabled_count} 辆车的自动驾驶")
            return True
            
        except Exception as e:
            app_logger.error(f"❌ 设置自动驾驶失败: {str(e)}")
            return False

    async def setup_pedestrian_movement(self, enable=True, radius=0.0):
        """设置行人自动移动
        
        Args:
            enable: 是否启用行人移动
            radius: 移动范围半径（米），0表示全图
        """
        # 检查是否已连接到CARLA服务器
        if self.world is None:
            app_logger.error("❌ 未连接到CARLA服务器，请先调用connect_carla")
            return False
        
        try:
            # 获取所有行人控制器 - 参考官方文档
            controllers = [actor for actor in self.world.get_actors() if 'controller.ai.walker' in actor.type_id]
            
            updated_count = 0
            for controller in controllers:
                try:
                    if enable:
                        # 启用控制器并设置随机目标位置
                        controller.start()
                        target_location = self.world.get_random_location_from_navigation()
                        if target_location:
                            controller.go_to_location(target_location)
                            app_logger.info(f"🚶 行人控制器 {controller.id} 已启用并设置目标: {target_location}")
                            updated_count += 1
                        else:
                            app_logger.warning(f"⚠️ 无法获取随机目标位置")
                    else:
                        # 禁用控制器
                        controller.stop()
                        app_logger.info(f"🚶 行人控制器 {controller.id} 已禁用")
                        updated_count += 1
                except Exception as ctrl_error:
                    app_logger.error(f"❌ 操作控制器 {controller.id} 时出错: {ctrl_error}")
                    continue
            
            app_logger.info(f"✅ {'启用' if enable else '禁用'}了 {updated_count} 个行人控制器")
            return True
            
        except Exception as e:
            app_logger.error(f"❌ 设置行人移动失败: {str(e)}")
            return False

     # ============ 修复6: 获取车道内有效生成点 ============
    def get_valid_vehicle_spawn_points(self, safe_mode=True):
        """获取有效的车辆生成点（仅在Driving车道内）"""
        carla_map = self.world.get_map()
        all_spawn_points = carla_map.get_spawn_points()
        valid_points = []
        for sp in all_spawn_points:
            waypoint = carla_map.get_waypoint(sp.location, project_to_road=True, lane_type=carla.LaneType.Driving)
            if waypoint is None or waypoint.lane_type != carla.LaneType.Driving:
                continue
            if safe_mode:
                nearby = [a for a in self.world.get_actors().filter("vehicle.*")
                          if a.get_location().distance(sp.location) < 5.0]
                if nearby:
                    continue
            valid_points.append(waypoint.transform)
        return valid_points

     # ============ 修复7: 批量生成车辆并返回详细ID ============
    async def batch_spawn_vehicles_with_id(self, count=10, blueprint_filter="vehicle.*", autopilot=True):
        """批量生成车辆，返回带ID的详细列表"""
        result = {"total": count, "success": 0, "failed": 0, "vehicles": []}
        blueprints = _prefer_car_blueprints(self.world.get_blueprint_library(), blueprint_filter)
        valid_points = self.get_valid_vehicle_spawn_points(safe_mode=True)
        
        for i in range(min(count, len(valid_points))):
            blueprint = random.choice(blueprints)
            color = "default"
            if blueprint.has_attribute("color"):
                color = f"{random.randint(0,255)},{random.randint(0,255)},{random.randint(0,255)}"
                blueprint.set_attribute("color", color)
            transform = valid_points[i]
            try:
                vehicle = self.world.try_spawn_actor(blueprint, transform)
                if vehicle:
                    if autopilot:
                        vehicle.set_autopilot(True)  # noqa
                        self._tm_used = True
                    self.actors.append(vehicle)
                    info = {
                        "index": i + 1,
                        "id": vehicle.id,
                        "type_id": vehicle.type_id,
                        "blueprint": blueprint.id,
                        "color": color,
                        "location": {
                            "x": round(transform.location.x, 2),
                            "y": round(transform.location.y, 2),
                            "z": round(transform.location.z, 2)
                        },
                        "autopilot": autopilot
                    }
                    result["vehicles"].append(info)
                    result["success"] += 1
            except Exception as e:
                result["failed"] += 1
        
        app_logger.info("=" * 50)
        app_logger.info(f"[修复7] 批量生成: 成功={result['success']}, 失败={result['failed']}")
        for v in result["vehicles"]:
            app_logger.info(f"  [{v['index']}] ID={v['id']:>4} | {v['type_id']:<35} | ({v['location']['x']}, {v['location']['y']})")
        app_logger.info("=" * 50)
        return result

        # ============ 修复5: 参数化生成actor ============
    async def spawn_vehicles_with_params(self, params):
        """根据参数面板生成actor"""
        blueprint_library = self.world.get_blueprint_library()
        carla_map = self.world.get_map()
        spawned = []
        
        if params.actor_type == "vehicle":
            blueprints = _prefer_car_blueprints(blueprint_library, params.blueprint_filter)
        else:
            blueprints = blueprint_library.filter("walker.pedestrian.*")
        
        if not blueprints:
            app_logger.warning("⚠️ [参数化] 未找到匹配蓝图")
            return spawned
        
        spawn_locations = []
        if params.reference_actor_id is not None:
            ref_actor = self.world.get_actor(params.reference_actor_id)
            if ref_actor and ref_actor.is_alive:
                ref_loc = ref_actor.get_transform().location
                app_logger.info(f"🔍 [参数化] 参照物位置: ({ref_loc.x:.1f}, {ref_loc.y:.1f})")
                for i in range(params.count):
                    angle_rad = math.radians(params.relative_angle + i * (360 / max(params.count, 1)))
                    dist = params.relative_distance
                    sx = ref_loc.x + dist * math.cos(angle_rad) + random.uniform(-3.0, 3.0)
                    sy = ref_loc.y + dist * math.sin(angle_rad) + random.uniform(-3.0, 3.0)
                    spawn_loc = carla.Location(x=sx, y=sy, z=ref_loc.z + 0.5)
                    
                    if params.lane_type == "Driving":
                        wp = carla_map.get_waypoint(spawn_loc, project_to_road=True, lane_type=carla.LaneType.Driving)
                    elif params.lane_type == "Sidewalk":
                        wp = carla_map.get_waypoint(spawn_loc, project_to_road=True, lane_type=carla.LaneType.Sidewalk)
                    else:
                        wp = carla_map.get_waypoint(spawn_loc, project_to_road=True)
                    
                    if wp:
                        # 在waypoint位置基础上再加偏移，避免被占用
                        final_loc = carla.Location(
                            x=wp.transform.location.x + random.uniform(-2.0, 2.0),
                            y=wp.transform.location.y + random.uniform(-2.0, 2.0),
                            z=wp.transform.location.z + 0.5
                        )
                        spawn_locations.append(final_loc)
                        app_logger.info(f"🔍 [参数化] 位置{i+1}: waypoint+偏移=({final_loc.x:.1f}, {final_loc.y:.1f})")
                    else:
                        spawn_locations.append(spawn_loc)
                        app_logger.info(f"🔍 [参数化] 位置{i+1}: 原始位置=({spawn_loc.x:.1f}, {spawn_loc.y:.1f})")
            else:
                app_logger.warning(f"⚠️ [参数化] 参照物ID={params.reference_actor_id} 不存在，回退到地图生成点")
                valid_points = self.get_valid_vehicle_spawn_points(safe_mode=True)
                for i in range(min(params.count, len(valid_points))):
                    spawn_locations.append(valid_points[i].location)
        else:
            valid_points = self.get_valid_vehicle_spawn_points(safe_mode=True)
            for i in range(min(params.count, len(valid_points))):
                spawn_locations.append(valid_points[i].location)
        
        app_logger.info(f"🔍 [参数化] 请求{params.count}辆, 实际位置数{len(spawn_locations)}")
        
        for i, loc in enumerate(spawn_locations):
            blueprint = random.choice(blueprints)
            if params.actor_type == "vehicle" and blueprint.has_attribute("color"):
                r, g, b = random.randint(0,255), random.randint(0,255), random.randint(0,255)
                blueprint.set_attribute('color', f"{r},{g},{b}")
            
            transform = carla.Transform(loc, carla.Rotation())
            try:
                actor = self.world.try_spawn_actor(blueprint, transform)
                if actor:
                    if params.initial_speed > 0:
                        actor.set_target_velocity(carla.Vector3D(x=params.initial_speed, y=0, z=0))
                    if params.actor_type == "vehicle" and params.autopilot:
                        actor.set_autopilot(True)  # noqa
                        self._tm_used = True
                    self.actors.append(actor)
                    spawned.append(actor)
                    app_logger.info(f"🚗 [参数化] 第{i+1}辆成功: ID={actor.id}")
                else:
                    app_logger.warning(f"⚠️ [参数化] 第{i+1}辆失败: 位置被占用 ({loc.x:.1f}, {loc.y:.1f})")
            except Exception as e:
                app_logger.warning(f"❌ [参数化] 第{i+1}辆异常: {e}")
        
        app_logger.info(f"🔍 [参数化] 完成: 请求{params.count}辆, 成功{len(spawned)}辆")
        return spawned

    # ============================================================
    # 第1周场景任务: 高速进出匝道 / 城市车道合并 / 分合流路口 / 辅路
    # ============================================================
    def _get_driving_waypoints(self, distance=4.0):
        """获取地图上所有 Driving 车道 waypoint"""
        carla_map = self.world.get_map()
        return [wp for wp in carla_map.generate_waypoints(distance)
                if wp.lane_type == carla.LaneType.Driving]

    @staticmethod
    def _group_waypoints_by_road(waypoints):
        """按 (road_id, section_id) 分组"""
        groups = {}
        for wp in waypoints:
            groups.setdefault((wp.road_id, wp.section_id), []).append(wp)
        return groups

    @staticmethod
    def _road_length(waypoints):
        """用 s 值估计道路长度"""
        s_values = [wp.s for wp in waypoints]
        return max(s_values) - min(s_values) if s_values else 0.0

    def _follow_lane_all(self, start_wp, step=10.0, max_hops=25, max_visited=300):
        """沿车道向前多分支跟随（路口/分流处自动分叉），
        返回 {road_id: 首个到达该 road 的 waypoint}"""
        reached = {}
        frontier = [start_wp]
        visited = set()
        for _ in range(max_hops):
            new_frontier = []
            for wp in frontier:
                key = (wp.road_id, wp.section_id, round(wp.s, 0), wp.lane_id)
                if key in visited:
                    continue
                visited.add(key)
                reached.setdefault(wp.road_id, wp)
                try:
                    new_frontier.extend(wp.next(step))
                except Exception:
                    pass
            frontier = [w for w in new_frontier
                        if (w.road_id, w.section_id, round(w.s, 0), w.lane_id) not in visited]
            if not frontier or len(visited) >= max_visited:
                break
        return reached

    def _lane_terminal(self, start_wp, step=4.0, max_hops=80):
        """沿同一 road 同一 lane_id 跟随直到无法继续，返回该车道终点 waypoint"""
        current = start_wp
        visited = set()
        for _ in range(max_hops):
            key = (current.road_id, current.section_id, round(current.s, 0), current.lane_id)
            if key in visited:
                break
            visited.add(key)
            try:
                nxt = current.next(step)
            except Exception:
                return current
            same = [w for w in nxt if w.road_id == current.road_id and w.lane_id == current.lane_id]
            if not same:
                return current
            current = same[0]
        return current

    def _spawn_vehicle_on_waypoint(self, waypoint, autopilot=True, tag=""):
        """在指定 waypoint 生成一辆车（位置被占用则向后找空位），返回 actor 或 None"""
        blueprint_library = self.world.get_blueprint_library()
        blueprints = _prefer_car_blueprints(blueprint_library)
        if not blueprints:
            return None
        candidates = [waypoint]
        candidates.extend(waypoint.previous(8.0) or [])
        candidates.extend(waypoint.previous(16.0) or [])
        candidates.extend(waypoint.previous(24.0) or [])
        for wp in candidates:
            loc = wp.transform.location
            if any(a.get_location().distance(loc) < 6.0 for a in self.world.get_actors().filter("vehicle.*")):
                continue
            blueprint = random.choice(blueprints)
            if blueprint.has_attribute("color"):
                blueprint.set_attribute("color", f"{random.randint(0,255)},{random.randint(0,255)},{random.randint(0,255)}")
            try:
                actor = self.world.try_spawn_actor(blueprint, self._lifted_transform(wp.transform))
            except Exception as e:
                app_logger.warning(f"⚠️ [场景{tag}] 生成异常: {e}")
                continue
            if actor:
                if autopilot:
                    actor.set_autopilot(True)  # noqa
                    self._tm_used = True
                self.actors.append(actor)
                return actor
        return None

    def _set_spectator_overhead(self, location, height=45.0):
        """把观察者相机设置为某位置的俯视视角"""
        try:
            spectator = self.world.get_spectator()
            spectator.set_transform(carla.Transform(
                carla.Location(x=location.x, y=location.y, z=location.z + height),
                carla.Rotation(pitch=-90.0)))
        except Exception as e:
            app_logger.warning(f"⚠️ 设置俯视视角失败: {e}")

    def _resolve_anchor_location(self, reference_id=None, relative_distance=None, relative_angle=0.0):
        """把"参照物actor ID + 相对距离 + 相对角度"解析成世界坐标 Location。
        角度以参照物朝向为0度、左偏为正（与spawn_vehicle_param一致）；参照物不存在返回 None。"""
        if reference_id is None:
            return None
        try:
            ref = self.world.get_actor(int(reference_id))
        except Exception:
            ref = None
        if ref is None or not ref.is_alive:
            return None
        t = ref.get_transform()
        yaw = math.radians(t.rotation.yaw + float(relative_angle or 0.0))
        d = float(relative_distance) if relative_distance is not None else 10.0
        return carla.Location(x=t.location.x + d * math.cos(yaw),
                              y=t.location.y + d * math.sin(yaw),
                              z=t.location.z)

    @staticmethod
    def _nearest_by_distance(candidates, loc, key):
        """返回候选中离 loc 最近的元素；key 负责从候选提取 Location。空列表返回 None。"""
        best, best_d = None, float('inf')
        for c in candidates:
            d = key(c).distance(loc)
            if d < best_d:
                best, best_d = c, d
        return best

    @staticmethod
    def _lifted_transform(transform, dz=0.3):
        """抬高spawn点z坐标。实测CARLA在异步模式下要求spawn位置略高于路面，
        紧贴车道中心z的spawn会被全部拒绝（try_spawn_actor返回None）；
        有物理的actor落地后自然沉降，不影响最终位置。"""
        loc = transform.location
        return carla.Transform(carla.Location(loc.x, loc.y, loc.z + dz), transform.rotation)

    @vln.manual_control(boolean=True)
    async def _ensure_map(self, map_name):
        """切换到指定地图（仅在本进程尚未使用过Traffic Manager时安全）。

        实测结论（CARLA 0.9.16 / HUTB 2.10）：
        - 一旦本进程使用过自动驾驶(TM)，任何后续切图都会触发原生断言
          Simulator.h:124 `_episode != nullptr` 直接崩掉 web 进程，无法规避；
        - HUTB 需要在加载地图时带 `?GAME=CARLA`，否则会按无人机模式重载并崩溃，
          该处理统一由 carla_runner.map_url() 完成。
        因此：用过TM后拒绝切图并给出明确指引；未用过TM时可在干净会话内切图。
        """
        if not map_name:
            return True
        try:
            from src.carla_runner import (is_hutb, is_carla_mode_ready,
                                          map_url, mark_carla_mode)
            want = map_name.rsplit('/', 1)[-1]
            current = self.world.get_map().name
            if want in current and (not is_hutb()
                                    or is_carla_mode_ready(self.client, want)):
                return True
            if getattr(self, '_tm_used', False):
                app_logger.error(
                    f"❌ [场景] 本会话已使用过自动驾驶(Traffic Manager)，运行时切图会崩掉服务进程。"
                    f"请改用启动参数加载 {map_name} 启动CARLA，并重启网页服务后再试")
                return False
            app_logger.info(f"🗺️ [场景] 干净会话内加载地图 {map_name} (当前: {current})")
            # 首次加载要下载 Nav/TM，给 180s 并重试一次
            last = None
            for attempt in range(2):
                try:
                    self.client.set_timeout(180)
                    self.world = self.client.load_world(map_url(map_name))
                    last = None
                    break
                except Exception as e:
                    last = e
                    app_logger.warning(f"⚠️ [场景] 地图加载第{attempt + 1}次失败: {e}")
                    time.sleep(5)
            self.client.set_timeout(10)
            if last is not None:
                raise last
            if is_hutb():
                mark_carla_mode(self.client, want)
            app_logger.info(f"✅ 地图加载成功: {map_name}")
            return True
        except Exception as e:
            app_logger.error(f"❌ [场景] 加载地图失败: {e}")
            return False

    async def scenario_highway_ramp(self, ramp_type='on', vehicle_count=4, map_name=None, anchor_loc=None):
        """高速-进出匝道场景。
        ramp_type='on': 匝道车辆汇入主路；'off': 主路车辆驶出匝道。
        自动寻找多车道高速主路与单车道匝道的连接点布设车辆。
        anchor_loc 指定时优先选择离该位置最近的匝道结构。
        """
        if self.world is None:
            return {"success": False, "error": "未连接到CARLA服务器"}
        recommended = "Town04"
        if not await self._ensure_map(map_name):
            return {"success": False, "error": f"地图加载失败: {map_name}"}

        current_map = self.world.get_map().name.split('/')[-1]
        waypoints = self._get_driving_waypoints(4.0)
        groups = self._group_waypoints_by_road(waypoints)
        main_road_ids = set(k[0] for k, v in groups.items() if len({w.lane_id for w in v}) >= 2)
        if not main_road_ids:
            return {"success": False,
                    "error": f"当前地图 {current_map} 未找到多车道道路（高速），建议使用 {recommended}"}

        # 单车道匝道候选（长度 20~500m）
        ramp_candidates = []
        for (road_id, section_id), wps in groups.items():
            if len({w.lane_id for w in wps}) != 1:
                continue
            length = self._road_length(wps)
            if 20.0 <= length <= 500.0:
                ramp_candidates.append(sorted(wps, key=lambda w: w.s))
        if not ramp_candidates:
            return {"success": False, "error": f"当前地图 {current_map} 未找到匝道结构，建议使用 {recommended}"}

        scene = None
        if ramp_type == 'on':
            # 从匝道入口前向跟随，能找到主路 → 汇入型匝道
            scenes = []
            for wps in ramp_candidates:
                reached = self._follow_lane_all(wps[0], step=10.0, max_hops=30)
                main_hits = [rid for rid in reached if rid in main_road_ids]
                if main_hits:
                    scenes.append({"ramp_wps": wps, "point": reached[main_hits[0]], "reached": reached})
            if scenes:
                if anchor_loc is not None:
                    scene = self._nearest_by_distance(
                        scenes, anchor_loc, lambda sc: sc["point"].transform.location)
                else:
                    scene = scenes[0]
        else:
            # 从主路各车道前向跟随（多分支），能找到匝道 → 驶出型匝道
            scenes = []
            for (road_id, section_id), wps in groups.items():
                if road_id not in main_road_ids:
                    continue
                for wp in wps[::max(1, len(wps) // 6)]:
                    reached = self._follow_lane_all(wp, step=10.0, max_hops=25)
                    ramp_hits = [rid for rid in reached
                                 if rid not in main_road_ids
                                 and any(rid == c[0].road_id for c in ramp_candidates)]
                    if ramp_hits:
                        ramp_first = reached[ramp_hits[0]]
                        ramp_wps = next(c for c in ramp_candidates if c[0].road_id == ramp_hits[0])
                        scenes.append({"ramp_wps": ramp_wps, "point": wp, "fork_wp": ramp_first})
            if scenes:
                if anchor_loc is not None:
                    scene = self._nearest_by_distance(
                        scenes, anchor_loc, lambda sc: sc["point"].transform.location)
                else:
                    scene = scenes[0]

        if not scene:
            return {"success": False,
                    "error": f"当前地图 {current_map} 未找到{'汇入' if ramp_type == 'on' else '驶出'}型匝道，建议换用 {recommended}"}

        spawned = []
        desc = []
        # 匝道侧车辆
        ramp_count = max(1, vehicle_count // 3)
        ramp_wps = scene["ramp_wps"]
        step_idx = max(1, len(ramp_wps) // (ramp_count + 1))
        for i in range(ramp_count):
            wp = ramp_wps[min((i + 1) * step_idx, len(ramp_wps) - 1)]
            actor = self._spawn_vehicle_on_waypoint(wp, autopilot=True, tag="匝道")
            if actor:
                spawned.append(actor)
                desc.append(f"匝道车 ID={actor.id} @road{wp.road_id} s={wp.s:.0f}")
        # 主路车辆：在汇流/分流点之前的主路车道上
        main_count = max(1, vehicle_count - ramp_count)
        point = scene["point"]
        lane_offsets = [0.0, 8.0, 16.0, 24.0]
        for i in range(main_count):
            back = lane_offsets[i % len(lane_offsets)]
            prev = point.previous(back) if back > 0 else [point]
            if not prev:
                continue
            wp = prev[0]
            actor = self._spawn_vehicle_on_waypoint(wp, autopilot=True, tag="主路")
            if actor:
                spawned.append(actor)
                desc.append(f"主路车 ID={actor.id} @road{wp.road_id} lane={wp.lane_id} s={wp.s:.0f}")

        self._set_spectator_overhead(point.transform.location, height=50.0)
        ramp_desc = "汇入(on-ramp)" if ramp_type == 'on' else "驶出(off-ramp)"
        return {
            "success": bool(spawned),
            "scenario": f"高速-进出匝道({ramp_desc})",
            "map": current_map,
            "merge_point": {"x": round(point.transform.location.x, 1),
                            "y": round(point.transform.location.y, 1)},
            "spawned_count": len(spawned),
            "details": desc
        }

    async def scenario_lane_merge(self, vehicle_count=4, map_name=None, anchor_loc=None):
        """城市-车道合并场景：找到车道数减少（车道消失）的位置，
        在消失车道与延续车道上布设车辆，演示汇流。
        anchor_loc 指定时优先选择离该位置最近的车道消失点。"""
        if self.world is None:
            return {"success": False, "error": "未连接到CARLA服务器"}
        if not await self._ensure_map(map_name):
            return {"success": False, "error": f"地图加载失败: {map_name}"}

        current_map = self.world.get_map().name.split('/')[-1]
        waypoints = self._get_driving_waypoints(4.0)
        groups = self._group_waypoints_by_road(waypoints)

        # 找"车道消失点"：同路段中某车道的终点 s 明显短于其他车道
        # （该车道提前结束=汇入邻道，其他车道可走到路段末尾）
        drop_point = None
        drop_lane_id = None
        cont_lane_wp = None
        drop_candidates = []  # [(drop_point, drop_lane_id, cont_lane_wp)]
        for (road_id, section_id), wps in groups.items():
            if len({w.lane_id for w in wps}) < 2:
                continue
            if self._road_length(wps) < 40.0:
                continue
            by_lane = {}
            for w in wps:
                by_lane.setdefault(w.lane_id, []).append(w)
            road_max_s = max(w.s for w in wps)
            terminals = {}
            for lane_id, lane_wps in by_lane.items():
                start = min(lane_wps, key=lambda w: w.s)
                terminals[lane_id] = self._lane_terminal(start)
            for lane_id, term in terminals.items():
                if term.s >= road_max_s - 8.0:
                    continue  # 能走到路段末尾，不是消失车道
                # 存在另一条能走到接近路段末尾的车道 → 确认车道消失
                for other_id, other_term in terminals.items():
                    if other_id != lane_id and other_term.s >= road_max_s - 8.0:
                        drop_candidates.append(
                            (term, lane_id,
                             min(by_lane[other_id], key=lambda w: abs(w.s - term.s))))
                        break

        if drop_candidates:
            if anchor_loc is not None:
                drop_point, drop_lane_id, cont_lane_wp = self._nearest_by_distance(
                    drop_candidates, anchor_loc, lambda c: c[0].transform.location)
            else:
                drop_point, drop_lane_id, cont_lane_wp = drop_candidates[0]

        if not drop_point:
            return {"success": False,
                    "error": f"当前地图 {current_map} 未找到车道消失（合并）结构，建议换用 Town04/Town05/Town10"}

        spawned = []
        desc = []
        # 消失车道上的车（将被挤入邻道）
        vanish_count = max(1, vehicle_count // 2)
        vanish_prev = drop_point.previous(30.0) or drop_point.previous(20.0) or [drop_point]
        for i in range(vanish_count):
            base = vanish_prev[min(i, len(vanish_prev) - 1)]
            actor = self._spawn_vehicle_on_waypoint(base, autopilot=True, tag="消失车道")
            if actor:
                spawned.append(actor)
                desc.append(f"消失车道车 ID={actor.id} lane={drop_lane_id} s={base.s:.0f}")
        # 延续车道上的车
        cont_count = max(1, vehicle_count - vanish_count)
        if cont_lane_wp is not None:
            for back in (15.0, 25.0, 35.0)[:cont_count]:
                prev = cont_lane_wp.previous(back)
                if not prev:
                    continue
                actor = self._spawn_vehicle_on_waypoint(prev[0], autopilot=True, tag="延续车道")
                if actor:
                    spawned.append(actor)
                    desc.append(f"延续车道车 ID={actor.id} lane={cont_lane_wp.lane_id} s={prev[0].s:.0f}")

        self._set_spectator_overhead(drop_point.transform.location, height=40.0)
        return {
            "success": bool(spawned),
            "scenario": "城市-车道合并",
            "map": current_map,
            "merge_point": {"x": round(drop_point.transform.location.x, 1),
                            "y": round(drop_point.transform.location.y, 1),
                            "road_id": drop_point.road_id,
                            "dropped_lane": drop_lane_id},
            "spawned_count": len(spawned),
            "details": desc
        }

    async def scenario_diverge_merge(self, vehicle_count=4, map_name=None, anchor_loc=None):
        """城市-分合流路口场景：找到有多个进出口臂的路口，
        在各进口臂布设车辆，经路口分流后从不同出口驶出/合流。
        anchor_loc 指定时优先选择离该位置最近的路口。"""
        if self.world is None:
            return {"success": False, "error": "未连接到CARLA服务器"}
        if not await self._ensure_map(map_name):
            return {"success": False, "error": f"地图加载失败: {map_name}"}

        current_map = self.world.get_map().name.split('/')[-1]
        carla_map = self.world.get_map()
        waypoints = self._get_driving_waypoints(6.0)
        junction_wp = next((w for w in waypoints if w.is_junction), None)
        if not junction_wp:
            return {"success": False, "error": f"当前地图 {current_map} 未找到路口，建议换用 Town05/Town10"}

        # 找一个 >=3 臂的路口
        junction = None
        arms = []
        junction_candidates = []
        visited_junctions = set()
        for w in waypoints:
            if not w.is_junction:
                continue
            j = w.get_junction()
            if j.id in visited_junctions:
                continue
            visited_junctions.add(j.id)
            try:
                pairs = j.get_waypoints(carla.LaneType.Driving)
            except Exception:
                continue
            entries = {}
            for entry_wp, exit_wp in pairs:
                entries.setdefault(entry_wp.road_id, entry_wp)
            if len(entries) >= 3:
                junction_candidates.append((j, list(entries.values())))
        if junction_candidates:
            if anchor_loc is not None:
                junction, arms = self._nearest_by_distance(
                    junction_candidates, anchor_loc, lambda c: c[0].bounding_box.location)
            else:
                junction, arms = junction_candidates[0]
        if not junction:
            junction = junction_wp.get_junction()
            pairs = junction.get_waypoints(carla.LaneType.Driving)
            arms = []
            for entry_wp, exit_wp in pairs:
                if all(entry_wp.road_id != a.road_id for a in arms):
                    arms.append(entry_wp)

        spawned = []
        desc = []
        center = junction.bounding_box.location
        per_arm = max(1, vehicle_count // max(1, len(arms)))
        for arm in arms[:4]:
            for i in range(per_arm):
                back = 25.0 + i * 12.0
                prev = arm.previous(back)
                if not prev:
                    prev = [arm]
                actor = self._spawn_vehicle_on_waypoint(prev[0], autopilot=True, tag="路口")
                if actor:
                    spawned.append(actor)
                    desc.append(f"进口臂车 ID={actor.id} road{arm.road_id}")
        self._set_spectator_overhead(center, height=55.0)
        return {
            "success": bool(spawned),
            "scenario": "城市-分合流路口",
            "map": current_map,
            "junction_id": junction.id,
            "arms": len(arms),
            "center": {"x": round(center.x, 1), "y": round(center.y, 1)},
            "spawned_count": len(spawned),
            "details": desc
        }

    async def scenario_side_road(self, vehicle_count=4, map_name=None, anchor_loc=None):
        """城市-辅路场景：找到与主路平行且近距离的道路（辅路），
        在主路和辅路上同时布设车辆。
        anchor_loc 指定时优先选择离该位置最近的平行道路对。"""
        if self.world is None:
            return {"success": False, "error": "未连接到CARLA服务器"}
        if not await self._ensure_map(map_name):
            return {"success": False, "error": f"地图加载失败: {map_name}"}

        current_map = self.world.get_map().name.split('/')[-1]
        waypoints = self._get_driving_waypoints(6.0)

        # 找一对平行且间距 8~45m 的不同道路
        pair_candidates = []
        stride = max(1, len(waypoints) // 120)
        for w1 in waypoints[::stride]:
            if self._road_length(self._group_waypoints_by_road(waypoints).get((w1.road_id, w1.section_id), [])) < 60.0:
                continue
            best = None
            best_d = 999.0
            for w2 in waypoints:
                if w2.road_id == w1.road_id:
                    continue
                d = w2.transform.location.distance(w1.transform.location)
                if not (8.0 <= d <= 45.0) or d >= best_d:
                    continue
                yaw1 = w1.transform.rotation.yaw % 360
                yaw2 = w2.transform.rotation.yaw % 360
                diff = abs(yaw1 - yaw2) % 360
                diff = min(diff, 360 - diff)
                if diff < 25.0:
                    best, best_d = w2, d
            if best:
                pair_candidates.append((w1, best, best_d))

        pair = None
        if pair_candidates:
            if anchor_loc is not None:
                pair = self._nearest_by_distance(
                    pair_candidates, anchor_loc, lambda p: p[0].transform.location)
            else:
                pair = pair_candidates[0]

        if not pair:
            return {"success": False,
                    "error": f"当前地图 {current_map} 未找到与主路平行的辅路结构，建议换用 Town05/Town10"}

        main_wp, side_wp, side_dist = pair
        spawned = []
        desc = []

        def _spread(wp, count, tag):
            actors = []
            lane_wps = [w for w in waypoints
                        if w.road_id == wp.road_id and w.lane_id == wp.lane_id]
            lane_wps.sort(key=lambda w: w.s)
            if not lane_wps:
                lane_wps = [wp]
            step_idx = max(1, len(lane_wps) // (count + 1))
            for i in range(count):
                idx = min((i + 1) * step_idx, len(lane_wps) - 1)
                actor = self._spawn_vehicle_on_waypoint(lane_wps[idx], autopilot=True, tag=tag)
                if actor:
                    actors.append(actor)
                    desc.append(f"{tag}车 ID={actor.id} road{wp.road_id} s={lane_wps[idx].s:.0f}")
            return actors

        main_count = max(1, (vehicle_count + 1) // 2)
        side_count = max(1, vehicle_count - main_count)
        spawned.extend(_spread(main_wp, main_count, "主路"))
        spawned.extend(_spread(side_wp, side_count, "辅路"))

        mid = carla.Location(x=(main_wp.transform.location.x + side_wp.transform.location.x) / 2,
                             y=(main_wp.transform.location.y + side_wp.transform.location.y) / 2,
                             z=main_wp.transform.location.z)
        self._set_spectator_overhead(mid, height=50.0)
        return {
            "success": bool(spawned),
            "scenario": "城市-辅路",
            "map": current_map,
            "main_road_id": main_wp.road_id,
            "side_road_id": side_wp.road_id,
            "parallel_distance_m": round(side_dist, 1),
            "spawned_count": len(spawned),
            "details": desc
        }
    # ============================================================
    # 第2周场景任务: 路口红绿灯/隧道/环岛/儿童姿态/二轮车/特殊车辆
    # ============================================================
    def _find_junctions_with_arms(self, min_arms=2):
        """枚举所有路口及进口臂，返回 [{junction, arms, center}]"""
        carla_map = self.world.get_map()
        waypoints = self._get_driving_waypoints(8.0)
        result = []
        visited = set()
        for w in waypoints:
            if not w.is_junction:
                continue
            j = w.get_junction()
            if j.id in visited:
                continue
            visited.add(j.id)
            try:
                pairs = j.get_waypoints(carla.LaneType.Driving)
            except Exception:
                continue
            entries = []
            seen_roads = set()
            for entry_wp, exit_wp in pairs:
                if entry_wp.road_id in seen_roads:
                    continue
                seen_roads.add(entry_wp.road_id)
                entries.append(entry_wp)
            if len(entries) >= min_arms:
                result.append({"junction": j, "arms": entries,
                               "center": j.bounding_box.location, "arm_count": len(entries)})
        return result

    async def scenario_junction_light(self, junction_shape='any', vehicle_count=4, map_name=None, anchor_loc=None):
        """城市-路口（十字、T型、Y型）及红绿灯场景。anchor_loc 指定时优先选择离该位置最近的路口。"""
        if self.world is None:
            return {"success": False, "error": "未连接到CARLA服务器"}
        if not await self._ensure_map(map_name):
            return {"success": False, "error": f"地图加载失败: {map_name}"}

        current_map = self.world.get_map().name.split('/')[-1]
        lights = list(self.world.get_actors().filter("traffic.traffic_light*"))
        junctions = self._find_junctions_with_arms(3)
        if anchor_loc is not None:
            junctions.sort(key=lambda i: i["center"].distance(anchor_loc))

        def _shape_of(arm_count):
            if arm_count >= 4:
                return "十字"
            if arm_count == 3:
                return "T型/Y型"
            return "支路"

        want = {'cross': 4, 't': 3, 'y': 3}.get(junction_shape.lower(), None)
        picked = None
        picked_lights = []
        for info in junctions:
            if want and (info["arm_count"] >= 4) != (want >= 4) and want != 3:
                continue
            if want == 3 and info["arm_count"] != 3:
                continue
            if want == 4 and info["arm_count"] < 4:
                continue
            near = [l for l in lights
                    if l.get_location().distance(info["center"]) < 40.0]
            if near:
                picked, picked_lights = info, near
                break
        if not picked:
            # 退而求其次：任意多臂路口
            for info in junctions:
                near = [l for l in lights
                        if l.get_location().distance(info["center"]) < 40.0]
                if near:
                    picked, picked_lights = info, near
                    break
        if not picked and junctions:
            picked = junctions[0]
        if not picked:
            return {"success": False, "error": f"当前地图 {current_map} 未找到合适路口"}

        spawned = []
        desc = []
        arms = picked["arms"]
        per_arm = max(1, vehicle_count // len(arms))
        for arm in arms[:4]:
            for i in range(per_arm):
                prev = arm.previous(20.0 + i * 10.0)
                if not prev:
                    continue
                actor = self._spawn_vehicle_on_waypoint(prev[0], autopilot=True, tag="路口")
                if actor:
                    spawned.append(actor)
                    desc.append(f"进口臂车 ID={actor.id} road{arm.road_id}")
        self._set_spectator_overhead(picked["center"], height=55.0)

        light_desc = []
        for l in picked_lights[:4]:
            state = {carla.TrafficLightState.Green: "绿", carla.TrafficLightState.Red: "红",
                     carla.TrafficLightState.Yellow: "黄"}.get(l.state, str(l.state))
            light_desc.append(f"灯ID={l.id}:{state}")
        return {
            "success": bool(spawned),
            "scenario": f"城市-路口({_shape_of(picked['arm_count'])})及红绿灯",
            "map": current_map,
            "junction_id": picked["junction"].id,
            "shape": _shape_of(picked["arm_count"]),
            "arms": picked["arm_count"],
            "traffic_lights": light_desc if light_desc else ["该路口无信号灯（无保护）"],
            "spawned_count": len(spawned),
            "details": desc
        }

    async def scenario_tunnel(self, vehicle_count=4, map_name=None, anchor_loc=None):
        """隧道场景：寻找上方被桥梁/建筑覆盖的下穿道路（隧道/地下道/桥下通道）

        判定：车道点水平半径8m内存在高出4m以上的其他车道 → 该点被覆盖。
        已安装的地图均无地质下沉道路（扫描验证），下穿通道是唯一可行的真隧道结构。
        anchor_loc 指定时优先选择离该位置最近的下穿道路。
        """
        if self.world is None:
            return {"success": False, "error": "未连接到CARLA服务器"}
        if not await self._ensure_map(map_name):
            return {"success": False, "error": f"地图加载失败: {map_name}"}

        current_map = self.world.get_map().name.split('/')[-1]
        waypoints = [wp for wp in self.world.get_map().generate_waypoints(3.0)
                     if wp.lane_type == carla.LaneType.Driving]
        if not waypoints:
            return {"success": False, "error": "地图无Driving车道"}
        # 空间网格索引（10m格）
        CELL = 10.0
        grid = {}
        for wp in waypoints:
            key = (int(wp.transform.location.x // CELL), int(wp.transform.location.y // CELL))
            grid.setdefault(key, []).append(wp.transform.location.z)
        covered = []
        for wp in waypoints:
            loc = wp.transform.location
            hit = False
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    for z in grid.get((int(loc.x // CELL) + dx, int(loc.y // CELL) + dy), ()):
                        if z - loc.z > 4.0:
                            hit = True
                            break
                    if hit:
                        break
                if hit:
                    break
            if hit:
                covered.append(wp)
        # 按道路分组，取覆盖段最长的路
        groups = self._group_waypoints_by_road(covered)
        tunnel_roads = [sorted(wps, key=lambda w: w.s) for wps in groups.values()
                        if len(wps) >= 4 and self._road_length(wps) > 20.0]
        if not tunnel_roads:
            return {"success": False,
                    "error": f"当前地图 {current_map} 未检测到隧道/下穿通道，建议用 Town04（有立交桥）启动CARLA"}
        tunnel_roads.sort(key=len, reverse=True)
        if anchor_loc is not None:
            nearest = self._nearest_by_distance(
                tunnel_roads, anchor_loc,
                lambda wps: wps[len(wps) // 2].transform.location)
            if nearest is not None:
                tunnel_roads.remove(nearest)
                tunnel_roads.insert(0, nearest)
        wps = tunnel_roads[0]
        cover_z = max(loc_z for loc_z in
                      [max(grid.get((int(wps[len(wps)//2].transform.location.x // CELL) + dx,
                                     int(wps[len(wps)//2].transform.location.y // CELL) + dy), (0,)))
                       for dx in (-1, 0, 1) for dy in (-1, 0, 1)])

        spawned = []
        desc = []
        entry_idx = [0, len(wps) - 1]
        per_side = max(1, vehicle_count // 2)
        for side, idx in enumerate(entry_idx):
            for i in range(per_side):
                wp = wps[min(idx + (i * 3 if side == 0 else -(i * 3)), len(wps) - 1)]
                actor = self._spawn_vehicle_on_waypoint(wp, autopilot=True, tag="隧道")
                if actor:
                    try:
                        actor.set_light_state(carla.VehicleLightState(
                            carla.VehicleLightState.LowBeam | carla.VehicleLightState.Position))
                    except Exception:
                        pass
                    spawned.append(actor)
                    desc.append(f"隧道车 ID={actor.id} s={wp.s:.0f} z={wp.transform.location.z:.1f}")
        mid_wp = wps[len(wps) // 2]
        self._set_spectator_overhead(mid_wp.transform.location, height=30.0)
        return {
            "success": bool(spawned),
            "scenario": "隧道(下穿通道)",
            "map": current_map,
            "road_id": wps[0].road_id,
            "cover_z": round(cover_z, 1),
            "road_z": round(mid_wp.transform.location.z, 1),
            "covered_wp_count": len(wps),
            "spawned_count": len(spawned),
            "details": desc
        }

    async def scenario_roundabout(self, vehicle_count=5, map_name=None, anchor_loc=None):
        """环岛场景：寻找车辆绕一圈能回到该路口的环形路口。
        anchor_loc 指定时优先选择离该位置最近的环岛。"""
        if self.world is None:
            return {"success": False, "error": "未连接到CARLA服务器"}
        if not await self._ensure_map(map_name):
            return {"success": False, "error": f"地图加载失败: {map_name}"}

        current_map = self.world.get_map().name.split('/')[-1]
        junctions = self._find_junctions_with_arms(3)
        picked = None
        candidates = []
        for info in junctions:
            if info["arm_count"] > 6:
                continue
            # 环岛判定：从一条进口臂沿车道前进，轨迹应经过另外 >=2 条进口臂
            # 附近。旧实现用 road_id 相交判断，但环岛的出口路段 road_id 与
            # 进口路段不同（OpenDRIVE 单向路），导致 Town05 环岛被漏检。
            reached = self._follow_lane_all(info["arms"][0], step=10.0, max_hops=45)
            positions = [wp.transform.location for wp in reached.values()]
            near_arms = 0
            for arm in info["arms"][1:]:
                arm_loc = arm.transform.location
                if any(p.distance(arm_loc) < 15.0 for p in positions):
                    near_arms += 1
            if near_arms >= 2:
                candidates.append(info)
        if candidates:
            if anchor_loc is not None:
                picked = self._nearest_by_distance(candidates, anchor_loc, lambda i: i["center"])
            else:
                picked = candidates[0]
        if not picked:
            return {"success": False,
                    "error": f"当前地图 {current_map} 未找到环岛，建议用 Town05 启动CARLA"}

        spawned = []
        desc = []
        arms = picked["arms"]
        per_arm = max(1, vehicle_count // len(arms))
        for arm in arms:
            for i in range(per_arm):
                prev = arm.previous(20.0 + i * 12.0)
                if not prev:
                    continue
                actor = self._spawn_vehicle_on_waypoint(prev[0], autopilot=True, tag="环岛")
                if actor:
                    spawned.append(actor)
                    desc.append(f"环岛进口车 ID={actor.id} road{arm.road_id}")
        self._set_spectator_overhead(picked["center"], height=50.0)
        return {
            "success": bool(spawned),
            "scenario": "环岛",
            "map": current_map,
            "junction_id": picked["junction"].id,
            "arms": picked["arm_count"],
            "spawned_count": len(spawned),
            "details": desc
        }

    async def spawn_pedestrian_pose(self, pedestrian_type='child', pose='stand', count=1):
        """儿童/成人姿态场景：站立/行走/蹲下/躺下/打伞
        蹲下/躺下/打伞无动画，仅能set_transform硬摆姿态"""
        if self.world is None:
            return {"success": False, "error": "未连接到CARLA服务器"}

        blueprint_map = {
            'child': ['0009', '0010', '0011', '0012', '0013', '0014', '0048', '0049'],
            'pedestrian': ['0001', '0002', '0003', '0004', '0005', '0006'],
            'elderly': ['0020', '0021', '0022'],
            'police': ['0030', '0032'],
        }
        numbers = blueprint_map.get(pedestrian_type.lower(), blueprint_map['child'])
        blueprint_library = self.world.get_blueprint_library()
        controller_bp = blueprint_library.find('controller.ai.walker')

        spawned = []
        desc = []
        for i in range(int(count)):
            bp = None
            for num in random.sample(numbers, len(numbers)):
                bp = blueprint_library.find(f'walker.pedestrian.{num}')
                if bp:
                    break
            if not bp:
                return {"success": False, "error": f"找不到{pedestrian_type}行人蓝图"}
            # 多次尝试随机导航点，单次落位失败不直接放弃
            walker = None
            for _attempt in range(10):
                loc = self.world.get_random_location_from_navigation()
                if not loc:
                    continue
                try:
                    walker = self.world.try_spawn_actor(bp, carla.Transform(loc))
                except Exception:
                    walker = None
                if walker:
                    break
            if not walker:
                continue
            self.actors.append(walker)
            spawned.append(walker)

            if pose == 'walk' and controller_bp:
                ctrl = self.world.spawn_actor(controller_bp, walker.get_transform(), walker)
                if ctrl:
                    ctrl.start()
                    target = self.world.get_random_location_from_navigation()
                    if target:
                        ctrl.go_to_location(target)
                    ctrl.set_max_speed(1.2 if pedestrian_type == 'child' else 1.4)
                    self.walker_controllers[walker.id] = ctrl
                    self.actors.append(ctrl)
                    desc.append(f"行走 ID={walker.id} ({bp.id})")
            elif pose == 'crouch':
                walker.set_simulate_physics(False)
                # 同步模式下 spawn 后立即 get_transform() 可能返回 (0,0,0)，用已知 spawn 点 loc
                t = carla.Transform(
                    carla.Location(loc.x, loc.y, loc.z - 0.35),
                    carla.Rotation(pitch=15))
                walker.set_transform(t)
                desc.append(f"蹲下(硬摆) ID={walker.id} ({bp.id})")
            elif pose == 'lie':
                walker.set_simulate_physics(False)
                t = carla.Transform(
                    carla.Location(loc.x, loc.y, loc.z - 0.55),
                    carla.Rotation(roll=90))
                walker.set_transform(t)
                desc.append(f"躺下(硬摆) ID={walker.id} ({bp.id})")
            elif pose == 'umbrella':
                # 无伞道具，站立姿态近似
                desc.append(f"打伞(近似站立，无伞道具) ID={walker.id} ({bp.id})")
            else:
                desc.append(f"站立 ID={walker.id} ({bp.id})")
        note = "蹲下/躺下/打伞为set_transform硬摆姿态（无对应动画）" if pose in ('crouch', 'lie', 'umbrella') else ""
        if not spawned:
            return {"success": False, "scenario": f"{pedestrian_type}-{pose}",
                    "error": "多次尝试均无法落位行人（导航网格随机点不可达）"}
        return {
            "success": True,
            "scenario": f"{pedestrian_type}-{'站立' if pose=='stand' else '行走' if pose=='walk' else '蹲下' if pose=='crouch' else '躺下' if pose=='lie' else '打伞'}",
            "map": self.world.get_map().name.split('/')[-1],
            "spawned_count": len(spawned),
            "note": note,
            "details": desc
        }

    async def scenario_two_wheeler(self, vehicle_type='bicycle', state='stand', count=2, anchor_loc=None):
        """自行车/摩托车-站立、行进、倒地场景。anchor_loc 指定时优先在其附近生成。"""
        if self.world is None:
            return {"success": False, "error": "未连接到CARLA服务器"}
        current_map = self.world.get_map().name.split('/')[-1]
        blueprint_library = self.world.get_blueprint_library()
        bp_ids = {
            'bicycle': ['vehicle.bh.crossbike', 'vehicle.diamondback.century', 'vehicle.gazelle.omafiets'],
            'motorcycle': ['vehicle.kawasaki.ninja', 'vehicle.yamaha.yzf', 'vehicle.harley-davidson.low_rider'],
        }.get(vehicle_type.lower(), ['vehicle.bh.crossbike'])
        blueprints = [blueprint_library.find(b) for b in bp_ids]
        blueprints = [b for b in blueprints if b]

        waypoints = self._get_driving_waypoints(6.0)
        if anchor_loc is not None:
            waypoints.sort(key=lambda w: w.transform.location.distance(anchor_loc))
        else:
            random.shuffle(waypoints)
        spawned = []
        desc = []
        for i in range(int(count)):
            bp = random.choice(blueprints)
            actor = None
            for wp in waypoints[:40]:
                if any(a.get_location().distance(wp.transform.location) < 4.0
                       for a in self.world.get_actors().filter("vehicle.*")):
                    continue
                try:
                    actor = self.world.try_spawn_actor(bp, self._lifted_transform(wp.transform))
                except Exception:
                    actor = None
                if actor:
                    break
            if not actor:
                continue
            self.actors.append(actor)
            spawned.append(actor)
            if state == 'move':
                actor.set_autopilot(True)  # noqa
                self._tm_used = True
                desc.append(f"行进 ID={actor.id} ({bp.id})")
            elif state == 'fallen':
                actor.set_simulate_physics(False)
                # 同步模式下 spawn 后立即 get_transform() 可能返回 (0,0,0)，用已知 waypoint 位姿
                t = carla.Transform(wp.transform.location, carla.Rotation(
                    pitch=wp.transform.rotation.pitch, yaw=wp.transform.rotation.yaw,
                    roll=random.choice([75, -75])))
                actor.set_transform(t)
                desc.append(f"倒地 ID={actor.id} ({bp.id})")
            else:
                desc.append(f"站立 ID={actor.id} ({bp.id})")
        return {
            "success": bool(spawned),
            "scenario": f"{vehicle_type}-{'站立' if state=='stand' else '行进' if state=='move' else '倒地'}",
            "map": current_map,
            "spawned_count": len(spawned),
            "details": desc
        }

    async def spawn_special_vehicle(self, vehicle_type='ambulance', moving=True, count=1, anchor_loc=None):
        """特殊任务车辆：救护车/警车（自动配送物流车无蓝图，无法完成）。anchor_loc 指定时优先在其附近生成。"""
        if self.world is None:
            return {"success": False, "error": "未连接到CARLA服务器"}
        blueprint_library = self.world.get_blueprint_library()
        candidates = {
            'ambulance': ['vehicle.ford.ambulance'],
            'police': ['vehicle.dodge.charger_police', 'vehicle.dodge.charger_police_2020'],
        }.get(vehicle_type.lower())
        if not candidates:
            return {"success": False,
                    "error": f"不支持的特殊车辆: {vehicle_type}（救护车ambulance/警车police；自动配送物流车无蓝图，无法完成）"}
        blueprint = None
        for c in candidates:
            blueprint = blueprint_library.find(c)
            if blueprint:
                break
        if not blueprint:
            return {"success": False, "error": f"找不到蓝图: {candidates}"}

        spawned = []
        waypoints = self._get_driving_waypoints(8.0)
        if anchor_loc is not None:
            waypoints.sort(key=lambda w: w.transform.location.distance(anchor_loc))
        else:
            random.shuffle(waypoints)
        for i in range(int(count)):
            actor = None
            for wp in waypoints[:30]:
                if any(a.get_location().distance(wp.transform.location) < 6.0
                       for a in self.world.get_actors().filter("vehicle.*")):
                    continue
                try:
                    actor = self.world.try_spawn_actor(blueprint, self._lifted_transform(wp.transform))
                except Exception:
                    actor = None
                if actor:
                    break
            if actor:
                if moving:
                    actor.set_autopilot(True)  # noqa
                    self._tm_used = True
                self.actors.append(actor)
                spawned.append(actor)
        note = "自动配送物流车无蓝图（无法完成项）" if vehicle_type == 'ambulance' else ""
        if not spawned:
            return {"success": False, "scenario": f"特殊任务车辆-{vehicle_type}",
                    "error": "未找到可落位的车道点（道路可能被占用）"}
        return {
            "success": True,
            "scenario": f"特殊任务车辆-{vehicle_type}({'行进' if moving else '静止'})",
            "map": self.world.get_map().name.split('/')[-1],
            "spawned_count": len(spawned),
            "note": note,
            "details": [f"ID={a.id} ({blueprint.id})" for a in spawned]
        }
    # ============================================================
    # 第3周场景任务: 交警轮椅/弱光/逆光/侧翻/前车急刹/危险切入
    # ============================================================
    async def _control_task(self, actor, control_fn, duration=3.0, interval=0.1, end_autopilot=False):
        """后台任务：在duration秒内每interval秒对actor执行control_fn(control)"""
        import asyncio
        async def _run():
            try:
                if self._tm_used and actor and actor.is_alive:
                    actor.set_autopilot(False)
                elapsed = 0.0
                while elapsed < duration and actor and actor.is_alive:
                    control = carla.VehicleControl()
                    control_fn(control)
                    actor.apply_control(control)
                    await asyncio.sleep(interval)
                    elapsed += interval
                if end_autopilot and actor and actor.is_alive:
                    actor.set_autopilot(True)  # noqa
                    self._tm_used = True
            except asyncio.CancelledError:
                pass
            except Exception as e:
                app_logger.warning(f"⚠️ 控制任务异常: {e}")
        task = asyncio.get_event_loop().create_task(_run())
        self.scenario_tasks.append(task)
        return task

    async def scenario_officer(self, element='traffic_police', with_companion=False, anchor_loc=None):
        """特殊群体场景：交警/轮椅（婴儿车无蓝图，返回无法完成说明）。
        anchor_loc 指定时交警/轮椅优先生成在该位置附近。"""
        if self.world is None:
            return {"success": False, "error": "未连接到CARLA服务器"}
        blueprint_library = self.world.get_blueprint_library()

        if element == 'stroller':
            return {"success": False,
                    "error": "婴儿车无蓝图，无法完成（交警、轮椅可行）。可用普通行人+静止姿态近似伴行场景"}
        if element == 'wheelchair':
            numbers = ['0020', '0021', '0022', '0023', '0024', '0025']
            use_chair = False
            bp = None
            for num in numbers:
                bp = blueprint_library.find(f'walker.pedestrian.{num}')
                if bp:
                    if bp.has_attribute('can_use_wheelchair'):
                        bp.set_attribute('use_wheelchair', 'True')
                        use_chair = True
                    break
            if not bp:
                return {"success": False, "error": "找不到可用的轮椅行人蓝图"}
            # 锚点优先：指定位置直接尝试生成，失败再回退随机导航点
            walker = None
            loc = None
            if anchor_loc is not None:
                try:
                    sidewalk_wp = self.world.get_map().get_waypoint(
                        anchor_loc, project_to_road=True, lane_type=carla.LaneType.Sidewalk)
                    try_loc = sidewalk_wp.transform.location if sidewalk_wp else anchor_loc
                    walker = self.world.try_spawn_actor(bp, carla.Transform(
                        carla.Location(try_loc.x, try_loc.y, try_loc.z + 0.3)))
                    if walker:
                        loc = try_loc
                        app_logger.info(f"♿ [锚点定位] 轮椅行人生成在 ({try_loc.x:.1f}, {try_loc.y:.1f})")
                except Exception as e:
                    app_logger.warning(f"⚠️ 轮椅锚点定位失败，回退随机点: {e}")
                    walker = None
            for _attempt in range(10):
                if walker:
                    break
                loc = self.world.get_random_location_from_navigation()
                if not loc:
                    continue
                walker = self.world.try_spawn_actor(bp, carla.Transform(loc))
                if walker:
                    break
            if not walker:
                return {"success": False, "error": "轮椅行人生成失败（10次尝试均无法落位）"}
            self.actors.append(walker)
            desc = [f"轮椅行人 ID={walker.id} ({bp.id}) use_wheelchair={use_chair}"]
            if with_companion:
                comp = self._spawn_companion_walker(loc)
                if comp:
                    desc.append(f"伴行成人 ID={comp.id}")
            return {"success": True, "scenario": "特殊群体-坐轮椅的人",
                    "map": self.world.get_map().name.split('/')[-1],
                    "spawned_count": len(desc), "details": desc}

        # traffic_police: 交警站在车道中央（0030/0032）
        bp = blueprint_library.find('walker.pedestrian.0030') or blueprint_library.find('walker.pedestrian.0032')
        app_logger.info("👮 [officer] 交警蓝图: %s", bp and bp.id)
        if not bp:
            return {"success": False, "error": "找不到交警蓝图 walker.pedestrian.0030/0032"}
        waypoints = self._get_driving_waypoints(8.0)
        candidates = [w for w in waypoints if not w.is_junction] or waypoints
        if anchor_loc is not None:
            candidates.sort(key=lambda w: w.transform.location.distance(anchor_loc))
        # 多次尝试不同道路点，单次被占用不直接失败
        walker = None
        road_wp = None
        for wp in candidates[:10]:
            walker = self.world.try_spawn_actor(bp, self._lifted_transform(wp.transform))
            if walker:
                road_wp = wp
                break
        app_logger.info("👮 [officer] 交警spawn结果: %s", walker and walker.id)
        if not walker:
            return {"success": False, "error": "交警生成失败（位置被占用）"}
        walker.set_simulate_physics(False)
        app_logger.info("👮 [officer] physics off 完成")
        self.actors.append(walker)
        self._set_spectator_overhead(road_wp.transform.location, height=25.0)
        app_logger.info("👮 [officer] spectator 完成")
        desc = [f"交警 ID={walker.id} @road{road_wp.road_id}"]
        if with_companion:
            comp = self._spawn_companion_walker(road_wp.transform.location)
            app_logger.info("👮 [officer] 伴行者: %s", comp and comp.id)
            if comp:
                desc.append(f"伴行成人 ID={comp.id}")
        return {"success": True, "scenario": "特殊群体-交警",
                "map": self.world.get_map().name.split('/')[-1],
                "spawned_count": len(desc), "details": desc}

    def _spawn_companion_walker(self, near_loc, speed=1.2):
        """在指定位置附近生成一个行走的成人（伴行）"""
        blueprint_library = self.world.get_blueprint_library()
        bp = None
        for num in ['0001', '0002', '0003', '0015', '0016']:
            bp = blueprint_library.find(f'walker.pedestrian.{num}')
            if bp:
                break
        controller_bp = blueprint_library.find('controller.ai.walker')
        if not bp or not controller_bp:
            return None
        # 伴行者必须出生在导航网格上：直接生成在车道点(非网格点)会让
        # go_to_location 的寻路陷入无限递归导致栈溢出崩溃（实测）
        best_loc, best_d = None, 1e12
        for _ in range(15):
            loc = self.world.get_random_location_from_navigation()
            if not loc:
                continue
            d = loc.distance(near_loc)
            if d < best_d:
                best_loc, best_d = loc, d
            if d < 25.0:
                break
        if not best_loc:
            return None
        walker = self.world.try_spawn_actor(bp, carla.Transform(best_loc))
        if not walker:
            return None
        self.actors.append(walker)
        ctrl = self.world.spawn_actor(controller_bp, walker.get_transform(), walker)
        if ctrl:
            ctrl.start()
            target = self.world.get_random_location_from_navigation()
            if target:
                ctrl.go_to_location(target)
            ctrl.set_max_speed(speed)
            self.walker_controllers[walker.id] = ctrl
            self.actors.append(ctrl)
        return walker

    async def set_lighting(self, condition='night'):
        """弱光条件：清晨/黄昏/阴天/夜晚，统一复用 weather.py 预设。"""
        if self.world is None:
            return {"success": False, "error": "未连接到CARLA服务器"}

        names = {'dawn': '清晨', 'dusk': '黄昏', 'overcast': '阴天', 'night': '夜晚'}
        if condition not in names:
            return {"success": False,
                    "error": f"不支持的弱光条件: {condition}（dawn清晨/dusk黄昏/overcast阴天/night夜晚）"}

        result = await self.apply_weather(condition, transition_s=0.0)
        if not result.get("success"):
            return {"success": False, "error": result.get("error", "弱光设置失败")}

        params = result.get("params", {})
        return {
            "success": True,
            "scenario": f"弱光-{names[condition]}",
            "details": [
                result.get("summary", ""),
                f"太阳高度角={params.get('sun_altitude_angle', 0):.0f}° "
                f"云量={params.get('cloudiness', 0):.0f}%"
            ],
        }

    async def scenario_backlight(self, map_name=None, anchor_loc=None):
        """逆光场景：低角度太阳正对来车方向 + 对向车辆开大灯。
        anchor_loc 指定时优先选择离该位置最近的长直道路。"""
        if self.world is None:
            return {"success": False, "error": "未连接到CARLA服务器"}
        if not await self._ensure_map(map_name):
            return {"success": False, "error": f"地图加载失败: {map_name}"}

        current_map = self.world.get_map().name.split('/')[-1]
        waypoints = self._get_driving_waypoints(8.0)
        straight = [w for w in waypoints if not w.is_junction and self._road_length(
            self._group_waypoints_by_road(waypoints).get((w.road_id, w.section_id), [w])) > 80.0]
        if not straight:
            return {"success": False, "error": "未找到适合演示的长直道路"}
        if anchor_loc is not None:
            wp = self._nearest_by_distance(straight, anchor_loc, lambda w: w.transform.location)
        else:
            wp = random.choice(straight)
        yaw = wp.transform.rotation.yaw

        # 太阳压低到正对道路方向（逆光）
        self.world.set_weather(carla.WeatherParameters(
            cloudiness=0, precipitation=0, precipitation_deposits=0,
            wind_intensity=5, sun_azimuth_angle=yaw, sun_altitude_angle=7,
            fog_density=0, fog_distance=0, wetness=0))

        spawned = []
        # 同向viewer车 + 对向开灯车
        viewer = self._spawn_vehicle_on_waypoint(wp, autopilot=True, tag="逆光")
        if viewer:
            spawned.append(viewer)
        try:
            opp_wp = wp.get_left_lane()
            if not opp_wp or opp_wp.lane_type != carla.LaneType.Driving:
                opp_wp = wp.get_right_lane()
        except Exception:
            opp_wp = None
        oncoming = None
        if opp_wp and opp_wp.lane_type == carla.LaneType.Driving:
            t = self._lifted_transform(opp_wp.transform)
            t.rotation.yaw = (t.rotation.yaw + 180) % 360
            try:
                oncoming = self.world.try_spawn_actor(
                    random.choice(_prefer_car_blueprints(self.world.get_blueprint_library())), t)
            except Exception:
                oncoming = None
            if oncoming:
                try:
                    oncoming.set_light_state(carla.VehicleLightState(
                        carla.VehicleLightState.LowBeam | carla.VehicleLightState.Position))
                except Exception:
                    pass
                fwd = t.rotation.get_forward_vector()
                oncoming.set_target_velocity(carla.Vector3D(fwd.x * 8, fwd.y * 8, 0))
                self.actors.append(oncoming)
                spawned.append(oncoming)
        # 视角：viewer车后上方看向太阳方向
        v_t = viewer.get_transform() if viewer else wp.transform
        fwd = v_t.rotation.get_forward_vector()
        self._set_spectator_overhead(wp.transform.location, height=12.0)
        if not spawned:
            return {"success": False, "scenario": "逆光（太阳）",
                    "error": "逆光车辆生成失败（道路可能被占用），太阳角度已设置",
                    "sun": {"azimuth": round(yaw, 1), "altitude": 7}}
        return {
            "success": True,
            "scenario": "逆光（太阳）",
            "map": current_map,
            "sun": {"azimuth": round(yaw, 1), "altitude": 7},
            "spawned_count": len(spawned),
            "details": [f"ID={a.id} {a.type_id}" for a in spawned] +
                       (["对向车已开大灯"] if oncoming else ["无对向车道，仅低角度太阳"])
        }

    async def spawn_rollover_vehicle(self, vehicle_type='car', rollover='side', map_name=None, anchor_loc=None):
        """侧翻/仰翻车辆（汽车、货车近似）。anchor_loc 指定时优先在其附近生成。"""
        if self.world is None:
            return {"success": False, "error": "未连接到CARLA服务器"}
        if not await self._ensure_map(map_name):
            return {"success": False, "error": f"地图加载失败: {map_name}"}

        blueprint_library = self.world.get_blueprint_library()
        bp_map = {
            'car': ['vehicle.tesla.model3', 'vehicle.audi.a2', 'vehicle.ford.mustang'],
            'van': ['vehicle.mercedes.sprinter'],  # 货车近似（CARLA无大型货车蓝图）
            'truck': ['vehicle.mercedes.sprinter'],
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

        spawn_points = self.world.get_map().get_spawn_points()
        random.shuffle(spawn_points)
        if anchor_loc is not None:
            spawn_points.sort(key=lambda sp: sp.location.distance(anchor_loc))
        roll = 180 if rollover == 'upside' else random.choice([85, -85])
        vehicle = None
        for sp in spawn_points[:25]:
            loc = sp.location
            loc.z = max(loc.z, 0.5)
            try:
                vehicle = self.world.try_spawn_actor(blueprint, carla.Transform(
                    loc, carla.Rotation(pitch=0, yaw=random.uniform(0, 360), roll=roll)))
            except Exception:
                vehicle = None
            if vehicle:
                break
            try:
                vehicle = self.world.try_spawn_actor(blueprint, carla.Transform(loc, carla.Rotation()))
            except Exception:
                vehicle = None
            if vehicle:
                vehicle.set_simulate_physics(False)
                # 同步模式下 spawn 后立即 get_transform() 可能返回 (0,0,0)，
                # 用已知的 spawn 点位置 + 目标翻转角重建 transform
                vehicle.set_transform(carla.Transform(
                    carla.Location(loc.x, loc.y, loc.z),
                    carla.Rotation(pitch=0, yaw=random.uniform(0, 360), roll=roll)))
                break
        if not vehicle:
            return {"success": False, "error": "翻倒车生成失败（未找到空位）"}
        vehicle.set_simulate_physics(False)
        self.actors.append(vehicle)
        note = "CARLA无大型货车蓝图，货车用奔驰Sprinter厢式车近似" if vehicle_type.lower() in ('van', 'truck') else ""
        return {
            "success": True,
            "scenario": f"翻车车辆-{vehicle_type}({'仰翻' if rollover=='upside' else '侧翻'})",
            "map": self.world.get_map().name.split('/')[-1],
            "spawned_count": 1,
            "details": [f"ID={vehicle.id} ({blueprint.id}) roll={roll}°"],
            "note": note
        }

    async def scenario_lead_vehicle(self, mode='stationary', distance=25.0, map_name=None, anchor_loc=None):
        """前车急刹/静止场景：同车道前车 + 后车自动驾驶。
        anchor_loc 指定时优先选择离该位置最近的长直车道。"""
        if self.world is None:
            return {"success": False, "error": "未连接到CARLA服务器"}
        if not await self._ensure_map(map_name):
            return {"success": False, "error": f"地图加载失败: {map_name}"}

        current_map = self.world.get_map().name.split('/')[-1]
        waypoints = self._get_driving_waypoints(6.0)
        straight = [w for w in waypoints if not w.is_junction]
        wp = None
        eligible = [cand for cand in straight
                    if cand.previous(distance) and cand.previous(distance + 10.0)]
        if eligible:
            if anchor_loc is not None:
                wp = self._nearest_by_distance(eligible, anchor_loc, lambda w: w.transform.location)
            else:
                wp = random.sample(eligible, min(1, len(eligible)))[0]
        if not wp:
            return {"success": False, "error": "未找到适合的长直车道"}

        lead = self._spawn_vehicle_on_waypoint(wp, autopilot=(mode == 'brake'), tag="前车")
        follower = None
        prev = wp.previous(distance)
        if prev:
            follower = self._spawn_vehicle_on_waypoint(prev[0], autopilot=True, tag="后车")
        if not lead:
            return {"success": False, "error": "前车生成失败"}

        if mode == 'brake':
            import asyncio
            async def _brake_later():
                await asyncio.sleep(4.0)
                if lead.is_alive:
                    await self._control_task(
                        lead, lambda c: setattr(c, 'brake', 1.0) or setattr(c, 'throttle', 0.0),
                        duration=4.0)
            self.scenario_tasks.append(asyncio.get_event_loop().create_task(_brake_later()))

        self._set_spectator_overhead(wp.transform.location, height=30.0)
        return {
            "success": True,
            "scenario": f"前车{'急刹' if mode == 'brake' else '静止'}",
            "map": current_map,
            "spawned_count": 1 + (1 if follower else 0),
            "distance_m": distance,
            "details": [f"前车 ID={lead.id}"] + ([f"后车 ID={follower.id}"] if follower else []) +
                       (["4秒后急刹4秒"] if mode == 'brake' else [])
        }

    async def scenario_cut_in(self, direction='left', map_name=None, anchor_loc=None):
        """危险切入场景：邻道车突然变道到本车前方。
        anchor_loc 指定时优先选择离该位置最近的多车道道路。"""
        if self.world is None:
            return {"success": False, "error": "未连接到CARLA服务器"}
        if not await self._ensure_map(map_name):
            return {"success": False, "error": f"地图加载失败: {map_name}"}

        current_map = self.world.get_map().name.split('/')[-1]
        waypoints = self._get_driving_waypoints(6.0)
        # 找多车道直路
        groups = self._group_waypoints_by_road(waypoints)
        multi = [k for k, v in groups.items()
                 if len({w.lane_id for w in v}) >= 2 and self._road_length(v) > 60.0 and not v[0].is_junction]
        if not multi:
            return {"success": False, "error": "未找到多车道直路"}
        if anchor_loc is not None:
            key = min(multi, key=lambda k: self._nearest_by_distance(
                groups[k], anchor_loc, lambda w: w.transform.location)
                .transform.location.distance(anchor_loc))
        else:
            key = random.choice(multi)
        wps = sorted(groups[key], key=lambda w: w.s)
        lane_ids = sorted({w.lane_id for w in wps})
        if anchor_loc is not None:
            ego_wp = min([w for w in wps if w.lane_id == lane_ids[0]],
                         key=lambda w: w.transform.location.distance(anchor_loc))
        else:
            ego_wp = random.choice([w for w in wps if w.lane_id == lane_ids[0]])
        # 相邻车道（左侧优先）
        adj_wp = None
        try:
            cand = ego_wp.get_left_lane() if direction == 'left' else ego_wp.get_right_lane()
            if cand and cand.lane_type == carla.LaneType.Driving:
                adj_wp = cand
        except Exception:
            pass
        if not adj_wp:
            try:
                cand = ego_wp.get_right_lane() if direction == 'left' else ego_wp.get_left_lane()
                if cand and cand.lane_type == carla.LaneType.Driving:
                    adj_wp = cand
                    direction = 'right' if direction == 'left' else 'left'
            except Exception:
                pass
        if not adj_wp:
            return {"success": False, "error": "未找到相邻车道"}

        ego = self._spawn_vehicle_on_waypoint(ego_wp, autopilot=True, tag="本车")
        cutter = None
        ahead = adj_wp.next(12.0)
        if ahead:
            cutter = self._spawn_vehicle_on_waypoint(ahead[0], autopilot=True, tag="切入车")
        if not ego or not cutter:
            return {"success": False, "error": "场景车辆生成失败"}

        import asyncio
        steer = -0.5 if direction == 'left' else 0.5
        async def _cut_in_later():
            await asyncio.sleep(3.0)
            if cutter.is_alive:
                # 先手动变道
                await self._control_task(
                    cutter, lambda c: (setattr(c, 'steer', steer), setattr(c, 'throttle', 0.45)),
                    duration=1.6)
        self.scenario_tasks.append(asyncio.get_event_loop().create_task(_cut_in_later()))

        self._set_spectator_overhead(ego_wp.transform.location, height=30.0)
        return {
            "success": True,
            "scenario": f"危险切入({direction})",
            "map": current_map,
            "spawned_count": 2,
            "details": [f"本车 ID={ego.id} lane={ego_wp.lane_id}",
                        f"切入车 ID={cutter.id} lane={adj_wp.lane_id}", "3秒后向本车道切入"]
        }
    # ============================================================
    # 第4周场景任务: 前车消失/危险横穿/低重叠/逆行/无保护转弯
    # ============================================================
    async def scenario_lead_disappear(self, map_name=None, anchor_loc=None):
        """前车消失场景：前车切入邻道，露出前方静止障碍物。
        anchor_loc 指定时优先选择离该位置最近的长直车道。"""
        if self.world is None:
            return {"success": False, "error": "未连接到CARLA服务器"}
        if not await self._ensure_map(map_name):
            return {"success": False, "error": f"地图加载失败: {map_name}"}

        current_map = self.world.get_map().name.split('/')[-1]
        waypoints = self._get_driving_waypoints(6.0)
        straight = [w for w in waypoints if not w.is_junction]
        eligible = [cand for cand in straight
                    if cand.previous(35.0) and cand.previous(50.0)]
        if not eligible:
            return {"success": False, "error": "未找到适合的长直车道"}
        if anchor_loc is not None:
            eligible.sort(key=lambda w: w.transform.location.distance(anchor_loc))
        wp = eligible[0]

        # 尝试多个候选点，直到障碍与前车都成功落位
        obstacle = None
        lead = None
        wp_picked = None
        for cand in eligible[:15]:
            obstacle = self._spawn_vehicle_on_waypoint(cand, autopilot=False, tag="障碍")
            if not obstacle:
                continue
            prev = cand.previous(45.0)
            lead = self._spawn_vehicle_on_waypoint(prev[0], autopilot=True, tag="前车") if prev else None
            if lead:
                wp_picked = cand
                break
            # 前车落位失败：回收障碍，换下一个候选点
            try:
                obstacle.destroy()
            except Exception:
                pass
            if obstacle in self.actors:
                self.actors.remove(obstacle)
            obstacle = None
        if not obstacle or not lead:
            return {"success": False, "error": "场景车辆生成失败（多次尝试均被占用）"}
        wp = wp_picked

        import asyncio
        async def _lead_out():
            await asyncio.sleep(4.0)
            if lead.is_alive:
                await self._control_task(
                    lead, lambda c: (setattr(c, 'steer', 0.5), setattr(c, 'throttle', 0.5)),
                    duration=1.8)
        self.scenario_tasks.append(asyncio.get_event_loop().create_task(_lead_out()))

        self._set_spectator_overhead(wp.transform.location, height=35.0)
        return {
            "success": True,
            "scenario": "前车消失（前车切出，前方有目标物）",
            "map": current_map,
            "spawned_count": 2,
            "details": [f"前方障碍 ID={obstacle.id}（静止）", f"前车 ID={lead.id}", "4秒后前车切出，露出障碍"]
        }

    async def scenario_crossing_hazard(self, crosser='pedestrian', map_name=None, anchor_loc=None):
        """路口-危险横穿场景：人/机动车/二轮车横穿本车方向。
        anchor_loc 指定时优先选择离该位置最近的路口。"""
        if self.world is None:
            return {"success": False, "error": "未连接到CARLA服务器"}
        if not await self._ensure_map(map_name):
            return {"success": False, "error": f"地图加载失败: {map_name}"}

        current_map = self.world.get_map().name.split('/')[-1]
        junctions = self._find_junctions_with_arms(3)
        if not junctions:
            return {"success": False, "error": "未找到路口"}
        if anchor_loc is not None:
            junctions.sort(key=lambda j: j["center"].distance(anchor_loc))
        picked = random.choice(junctions[:5])
        arms = picked["arms"]
        ego_arm = arms[0]
        cross_arm = arms[1 % len(arms)]

        spawned = []
        desc = []
        ego = None
        prev = ego_arm.previous(30.0)
        if prev:
            ego = self._spawn_vehicle_on_waypoint(prev[0], autopilot=True, tag="本车")
        if ego:
            spawned.append(ego)
            desc.append(f"本车 ID={ego.id} road{ego_arm.road_id}")

        if crosser == 'pedestrian':
            target = None
            for a in arms:
                if a.road_id != cross_arm.road_id and a.road_id != ego_arm.road_id:
                    target = a
                    break
            loc = cross_arm.transform.location
            walker = self._spawn_companion_walker(loc, speed=1.6)
            if walker and target:
                ctrl = self.walker_controllers.get(walker.id)
                if ctrl:
                    # 目标点必须落在导航网格上，直接传车道点会触发寻路栈溢出崩溃
                    tgt = target.transform.location
                    safe_tgt = None
                    for _ in range(20):
                        cand = self.world.get_random_location_from_navigation()
                        if cand and cand.distance(tgt) < 40.0:
                            safe_tgt = cand
                            break
                    if safe_tgt:
                        ctrl.go_to_location(safe_tgt)
                        desc.append(f"横穿行人 ID={walker.id}（走向对向臂）")
                    else:
                        desc.append(f"横穿行人 ID={walker.id}（附近无导航点，原地等待）")
                spawned.append(walker)
                if not any("横穿行人" in d for d in desc):
                    desc.append(f"横穿行人 ID={walker.id}")
        else:
            bp_filter = "vehicle.bh.crossbike" if crosser == 'bicycle' else "vehicle.*"
            bps = _prefer_car_blueprints(self.world.get_blueprint_library(), bp_filter)
            cross_v = None
            prev2 = cross_arm.previous(15.0)
            if prev2 and bps:
                try:
                    cross_v = self.world.try_spawn_actor(random.choice(bps), prev2[0].transform)
                except Exception:
                    cross_v = None
            if cross_v:
                cross_v.set_autopilot(True)  # noqa
                self._tm_used = True
                self.actors.append(cross_v)
                spawned.append(cross_v)
                desc.append(f"横穿{'自行车' if crosser=='bicycle' else '机动车'} ID={cross_v.id}")

        self._set_spectator_overhead(picked["center"], height=40.0)
        if not spawned:
            return {"success": False, "scenario": f"路口-危险横穿({crosser})",
                    "error": "横穿目标与本车均生成失败（路口周边被占用）"}
        return {
            "success": True,
            "scenario": f"路口-危险横穿({crosser})",
            "map": current_map,
            "junction_id": picked["junction"].id,
            "arms": picked["arm_count"],
            "spawned_count": len(spawned),
            "details": desc
        }

    async def scenario_low_overlap(self, offset_ratio=0.35, map_name=None, anchor_loc=None):
        """前方低重叠率行驶目标：目标车贴车道线行驶，部分侵入本车道。
        anchor_loc 指定时优先选择离该位置最近的多车道道路。"""
        if self.world is None:
            return {"success": False, "error": "未连接到CARLA服务器"}
        if not await self._ensure_map(map_name):
            return {"success": False, "error": f"地图加载失败: {map_name}"}

        current_map = self.world.get_map().name.split('/')[-1]
        waypoints = self._get_driving_waypoints(6.0)
        groups = self._group_waypoints_by_road(waypoints)
        multi = [k for k, v in groups.items()
                 if len({w.lane_id for w in v}) >= 2 and self._road_length(v) > 60.0 and not v[0].is_junction]
        if not multi:
            return {"success": False, "error": "未找到多车道直路"}
        if anchor_loc is not None:
            key = min(multi, key=lambda k: self._nearest_by_distance(
                groups[k], anchor_loc, lambda w: w.transform.location)
                .transform.location.distance(anchor_loc))
        else:
            key = random.choice(multi)
        wps = sorted(groups[key], key=lambda w: w.s)
        lane_ids = sorted({w.lane_id for w in wps})
        if anchor_loc is not None:
            follower_wp = min([w for w in wps if w.lane_id == lane_ids[0]],
                              key=lambda w: w.transform.location.distance(anchor_loc))
        else:
            follower_wp = random.choice([w for w in wps if w.lane_id == lane_ids[0]])
        target_wp = None
        for w in wps:
            if w.lane_id == lane_ids[-1] and abs(w.s - follower_wp.s) < 10.0:
                target_wp = w
                break
        if not target_wp:
            target_wp = next((w for w in wps if w.lane_id == lane_ids[-1]), None)
        if not target_wp:
            return {"success": False, "error": "未找到相邻目标车道"}

        # 目标车横向偏移（朝本车道一侧贴线）
        t = target_wp.transform
        lane_width = target_wp.lane_width
        shift = lane_width * (0.5 - offset_ratio)  # 向左侧车道线偏移
        left_vec = t.rotation.get_left_vector() if hasattr(t.rotation, 'get_left_vector') else None
        if left_vec is None:
            # 用yaw手工算左向量
            import math
            rad = math.radians(t.rotation.yaw + 90)
            left_vec = carla.Vector3D(math.cos(rad), math.sin(rad), 0)
        new_loc = carla.Location(
            x=t.location.x + left_vec.x * shift,
            y=t.location.y + left_vec.y * shift,
            z=t.location.z + 0.5)
        bps = _prefer_car_blueprints(self.world.get_blueprint_library())
        target = None
        try:
            target = self.world.try_spawn_actor(random.choice(bps),
                                                carla.Transform(new_loc, t.rotation))
        except Exception:
            target = None
        if not target:
            return {"success": False, "error": "目标车生成失败"}

        fwd = t.rotation.get_forward_vector()
        target.set_target_velocity(carla.Vector3D(fwd.x * 6, fwd.y * 6, 0))
        self.actors.append(target)
        # 保持匀速的守护任务
        import asyncio
        async def _keep_speed():
            while target.is_alive:
                try:
                    v = target.get_velocity()
                    if abs(v.x) + abs(v.y) < 4.0:
                        target.set_target_velocity(carla.Vector3D(fwd.x * 6, fwd.y * 6, 0))
                except Exception:
                    break
                await asyncio.sleep(1.0)
        try:
            self.scenario_tasks.append(asyncio.get_event_loop().create_task(_keep_speed()))
        except Exception:
            pass

        follower = None
        prev = follower_wp.previous(18.0)
        if prev:
            follower = self._spawn_vehicle_on_waypoint(prev[0], autopilot=True, tag="本车")

        self._set_spectator_overhead(target_wp.transform.location, height=25.0)
        return {
            "success": True,
            "scenario": "前方低重叠率行驶目标",
            "map": current_map,
            "spawned_count": 1 + (1 if follower else 0),
            "lateral_shift_m": round(shift, 2),
            "overlap_note": f"目标车横向偏移{shift:.2f}m，侵入本车道约{offset_ratio*100:.0f}%",
            "details": [f"目标车 ID={target.id} lane={target_wp.lane_id}"] +
                       ([f"本车 ID={follower.id} lane={follower_wp.lane_id}"] if follower else [])
        }

    async def scenario_wrong_way(self, speed=8.0, map_name=None, anchor_loc=None):
        """逆行场景：对向车道出现逆行车辆。
        anchor_loc 指定时优先选择离该位置最近的双向道路。"""
        if self.world is None:
            return {"success": False, "error": "未连接到CARLA服务器"}
        if not await self._ensure_map(map_name):
            return {"success": False, "error": f"地图加载失败: {map_name}"}

        current_map = self.world.get_map().name.split('/')[-1]
        waypoints = self._get_driving_waypoints(6.0)
        groups = self._group_waypoints_by_road(waypoints)
        # 双向道路：同时存在正负lane_id
        two_way = [k for k, v in groups.items()
                   if any(w.lane_id > 0 for w in v) and any(w.lane_id < 0 for w in v)
                   and self._road_length(v) > 60.0 and not v[0].is_junction]
        if not two_way:
            return {"success": False, "error": "未找到双向道路"}
        if anchor_loc is not None:
            two_way.sort(key=lambda k: self._nearest_by_distance(
                groups[k], anchor_loc, lambda w: w.transform.location)
                .transform.location.distance(anchor_loc))
        else:
            random.shuffle(two_way)
        bps = _prefer_car_blueprints(self.world.get_blueprint_library())
        ref = None
        wrong = None
        wrong_wp = None
        ref_wp = None
        t = None
        # 多试几条双向路，直到逆行车辆成功落位
        for key in two_way[:8]:
            wps = groups[key]
            lane_pos = [w for w in wps if w.lane_id > 0]
            lane_neg = [w for w in wps if w.lane_id < 0]
            if not lane_pos or not lane_neg:
                continue
            ref_wp_c = random.choice(lane_neg)
            wrong_wp_c = min(lane_pos, key=lambda w: abs(w.s - ref_wp_c.s))
            t_c = wrong_wp_c.transform
            t_c.rotation.yaw = (t_c.rotation.yaw + 180) % 360
            wrong_c = None
            for _bp in random.sample(bps, min(4, len(bps))):
                try:
                    wrong_c = self.world.try_spawn_actor(_bp, self._lifted_transform(t_c))
                except Exception:
                    wrong_c = None
                if wrong_c:
                    break
            if wrong_c:
                wrong = wrong_c
                wrong_wp = wrong_wp_c
                ref_wp = ref_wp_c
                t = t_c
                break
        if not wrong:
            return {"success": False, "error": "逆行车辆生成失败（多条道路尝试均被占用）"}
        # 正向参考车（自动驾驶，非必需）
        ref = self._spawn_vehicle_on_waypoint(ref_wp, autopilot=True, tag="正向车")
        fwd = t.rotation.get_forward_vector()
        wrong.set_target_velocity(carla.Vector3D(fwd.x * speed, fwd.y * speed, 0))
        self.actors.append(wrong)

        import asyncio
        async def _keep_wrong_speed():
            while wrong.is_alive:
                try:
                    v = wrong.get_velocity()
                    if abs(v.x) + abs(v.y) < speed * 0.6:
                        wrong.set_target_velocity(carla.Vector3D(fwd.x * speed, fwd.y * speed, 0))
                except Exception:
                    break
                await asyncio.sleep(1.0)
        self.scenario_tasks.append(asyncio.get_event_loop().create_task(_keep_wrong_speed()))

        self._set_spectator_overhead(ref_wp.transform.location, height=30.0)
        return {
            "success": True,
            "scenario": "逆行",
            "map": current_map,
            "spawned_count": (1 if ref else 0) + 1,
            "details": ([f"正向车 ID={ref.id} lane={ref_wp.lane_id}"] if ref else []) +
                       [f"逆行车辆 ID={wrong.id} lane={wrong_wp.lane_id}（朝车道反方向行驶）"]
        }

    async def scenario_unprotected_turn(self, map_name=None, anchor_loc=None):
        """路口无保护通行场景：无信号灯路口多方向来车交汇。
        anchor_loc 指定时优先选择离该位置最近的无信号灯路口。"""
        if self.world is None:
            return {"success": False, "error": "未连接到CARLA服务器"}
        if not await self._ensure_map(map_name):
            return {"success": False, "error": f"地图加载失败: {map_name}"}

        current_map = self.world.get_map().name.split('/')[-1]
        lights = list(self.world.get_actors().filter("traffic.traffic_light*"))
        junctions = self._find_junctions_with_arms(3)
        if anchor_loc is not None:
            junctions.sort(key=lambda i: i["center"].distance(anchor_loc))
        picked = None
        for info in junctions:
            if all(l.get_location().distance(info["center"]) > 45.0 for l in lights):
                picked = info
                break
        if not picked:
            picked = junctions[0] if junctions else None
        if not picked:
            return {"success": False, "error": "未找到路口"}

        spawned = []
        desc = []
        arms = picked["arms"]
        for arm in arms[:3]:
            prev = arm.previous(25.0)
            if not prev:
                continue
            actor = self._spawn_vehicle_on_waypoint(prev[0], autopilot=True, tag="无保护")
            if actor:
                spawned.append(actor)
                desc.append(f"来向车 ID={actor.id} road{arm.road_id}")
        self._set_spectator_overhead(picked["center"], height=50.0)
        if not spawned:
            return {"success": False, "scenario": "路口无保护通行",
                    "error": "无保护路口来向车生成失败（路口周边被占用）"}
        return {
            "success": True,
            "scenario": "路口无保护通行",
            "map": current_map,
            "junction_id": picked["junction"].id,
            "arms": picked["arm_count"],
            "protected": False,
            "spawned_count": len(spawned),
            "details": desc
        }

    async def scenario_road_construction(self, mode='occupy', map_name=None, anchor_loc=None):
        """道路施工场景：占用车道 / 改道。
        mode: 'occupy'=占用部分车道（锥桶+集装箱+施工牌）；'divert'=改道（加警示带引导绕行）。"""
        if self.world is None:
            return {"success": False, "error": "未连接到CARLA服务器"}
        if not await self._ensure_map(map_name):
            return {"success": False, "error": f"地图加载失败: {map_name}"}

        current_map = self.world.get_map().name.split('/')[-1]
        waypoints = self.world.get_map().generate_waypoints(20.0)
        road_wp = None
        if anchor_loc is not None:
            road_wp = min(waypoints, key=lambda w: w.transform.location.distance(anchor_loc))
        else:
            road_wp = waypoints[0] if waypoints else None
        if road_wp is None:
            return {"success": False, "error": "找不到道路"}

        bp_lib = self.world.get_blueprint_library()
        BLUEPRINTS = {
            'cone': 'static.prop.constructioncone',
            'container': 'static.prop.container',
            'sign': 'static.prop.warningconstruction',
            'chain': 'static.prop.chainbarrier',
            'chain_end': 'static.prop.chainbarrierend',
        }

        spawned = []
        desc = []

        def _spawn_prop(bp_id, loc, rot=None):
            bp = bp_lib.find(bp_id)
            if bp is None:
                return None
            t = carla.Transform(loc, rot or carla.Rotation())
            actor = self.world.try_spawn_actor(bp, t)
            if actor:
                self.actors.append(actor)
                spawned.append(actor)
            return actor

        fwd = road_wp.transform.rotation.get_forward_vector()
        right = road_wp.transform.rotation.get_right_vector()
        base = road_wp.transform.location

        def _offset(fwd_m, right_m):
            return carla.Location(
                x=base.x + fwd.x * fwd_m + right.x * right_m,
                y=base.y + fwd.y * fwd_m + right.y * right_m,
                z=0.3
            )

        # 施工警告牌（起点前 5m）
        sign_loc = _offset(-5.0, 0)
        sign_loc.z = 1.0
        sign = _spawn_prop(BLUEPRINTS['sign'], sign_loc,
                           carla.Rotation(yaw=road_wp.transform.rotation.yaw + 180))
        if sign:
            desc.append(f"施工牌 ID={sign.id}")

        # 锥桶沿车道偏右 1.5m 连续摆放
        cone_count = 10 if mode == 'occupy' else 6
        for i in range(cone_count):
            loc = _offset(i * 3.0, 1.5)
            a = _spawn_prop(BLUEPRINTS['cone'], loc)
            if a:
                desc.append(f"锥桶 ID={a.id}")

        if mode == 'occupy':
            # 中间放集装箱占位
            c_loc = _offset(7.5, 1.5)
            c_loc.z = 0.5
            c = _spawn_prop(BLUEPRINTS['container'], c_loc,
                            carla.Rotation(yaw=road_wp.transform.rotation.yaw))
            if c:
                desc.append(f"集装箱 ID={c.id}（占道）")

        elif mode == 'divert':
            # 警示带从偏右 1.5m 渐变到偏左 2m（引导绕行）
            for i in range(4):
                fwd_m = 2.0 + i * 2.5
                right_m = 1.5 - (i / 3.0) * 3.5
                loc = _offset(fwd_m, right_m)
                loc.z = 0.5
                a = _spawn_prop(BLUEPRINTS['chain'], loc,
                                carla.Rotation(yaw=road_wp.transform.rotation.yaw + 90))
                if a:
                    desc.append(f"警示带 ID={a.id}")
            end_loc = _offset(12.0, -2.0)
            end_loc.z = 0.5
            e = _spawn_prop(BLUEPRINTS['chain_end'], end_loc,
                            carla.Rotation(yaw=road_wp.transform.rotation.yaw + 90))
            if e:
                desc.append(f"警示带端点 ID={e.id}")

        self._set_spectator_overhead(base, height=35.0)
        if not spawned:
            return {"success": False, "scenario": "道路施工", "error": "施工道具全部生成失败"}
        return {
            "success": True,
            "scenario": f"道路施工（{'占用车道' if mode == 'occupy' else '改道绕行'}）",
            "map": current_map,
            "mode": mode,
            "spawned_count": len(spawned),
            "details": desc
        }

    async def scenario_toll_station(self, map_name=None, anchor_loc=None):
        """收费站场景（近似）：放收费岗亭 + 链条栏杆。官方 CARLA 无真收费杆，用 chainbarrier 替代。"""
        if self.world is None:
            return {"success": False, "error": "未连接到CARLA服务器"}
        if not await self._ensure_map(map_name):
            return {"success": False, "error": f"地图加载失败: {map_name}"}

        current_map = self.world.get_map().name.split('/')[-1]
        waypoints = self.world.get_map().generate_waypoints(20.0)
        road_wp = None
        if anchor_loc is not None:
            road_wp = min(waypoints, key=lambda w: w.transform.location.distance(anchor_loc))
        else:
            road_wp = waypoints[0] if waypoints else None
        if road_wp is None:
            return {"success": False, "error": "找不到道路"}

        bp_lib = self.world.get_blueprint_library()
        spawned = []
        desc = []

        def _spawn_prop(bp_id, loc, rot=None):
            bp = bp_lib.find(bp_id)
            if bp is None:
                return None
            t = carla.Transform(loc, rot or carla.Rotation())
            actor = self.world.try_spawn_actor(bp, t)
            if actor:
                self.actors.append(actor)
                spawned.append(actor)
            return actor

        fwd = road_wp.transform.rotation.get_forward_vector()
        right = road_wp.transform.rotation.get_right_vector()
        base = road_wp.transform.location
        yaw = road_wp.transform.rotation.yaw

        def _offset(fwd_m, right_m, z=0.3):
            return carla.Location(
                x=base.x + fwd.x * fwd_m + right.x * right_m,
                y=base.y + fwd.y * fwd_m + right.y * right_m,
                z=z
            )

        # 收费岗亭（路边）
        kiosk = _spawn_prop('static.prop.kiosk_01', _offset(0, 4.0, 0.5), carla.Rotation(yaw=yaw))
        if kiosk:
            desc.append(f"收费岗亭 ID={kiosk.id}")

        # 链条栏杆（模拟收费杆，沿 right 方向铺）
        for i in range(3):
            loc = _offset(0, 1.0 + i * 1.2, 0.5)
            a = _spawn_prop('static.prop.chainbarrier', loc, carla.Rotation(yaw=yaw + 90))
            if a:
                desc.append(f"收费栏杆 ID={a.id}")

        # 减速提示锥（前方 6m 到 0m）
        for i in range(4):
            loc = _offset(-6.0 + i * 2.0, 0.5, 0.3)
            a = _spawn_prop('static.prop.constructioncone', loc)
            if a:
                desc.append(f"减速锥 ID={a.id}")

        self._set_spectator_overhead(base, height=35.0)
        if not spawned:
            return {"success": False, "scenario": "收费站", "error": "收费站道具全部生成失败"}
        return {
            "success": True,
            "scenario": "收费站（近似）",
            "map": current_map,
            "note": "官方CARLA无真收费杆，用 chainbarrier 替代；无抬杆动画",
            "spawned_count": len(spawned),
            "details": desc
        }

    async def scenario_offset_intersection(self, map_name=None, anchor_loc=None):
        """城市-车道错位路口（近似）：在多臂路口的两条进口臂各摆一排 chainbarrier，
        视觉制造车道线错位效果。官方无 offset junction 地图结构，用道具近似。"""
        if self.world is None:
            return {"success": False, "error": "未连接到CARLA服务器"}
        if not await self._ensure_map(map_name):
            return {"success": False, "error": f"地图加载失败: {map_name}"}

        current_map = self.world.get_map().name.split('/')[-1]
        junctions = self._find_junctions_with_arms(4)
        if anchor_loc is not None:
            junctions.sort(key=lambda i: i["center"].distance(anchor_loc))
        if not junctions:
            return {"success": False, "error": f"当前地图 {current_map} 未找到四臂及以上路口"}
        picked = junctions[0]
        arms = picked["arms"][:2]
        if len(arms) < 2:
            return {"success": False, "error": "路口进口臂不足 2 条"}

        bp_lib = self.world.get_blueprint_library()
        spawned = []
        desc = []

        def _spawn_prop(bp_id, loc, rot=None):
            bp = bp_lib.find(bp_id)
            if bp is None:
                return None
            t = carla.Transform(loc, rot or carla.Rotation())
            actor = self.world.try_spawn_actor(bp, t)
            if actor:
                self.actors.append(actor)
                spawned.append(actor)
            return actor

        center = picked["center"]
        for arm in arms:
            right = arm.transform.rotation.get_right_vector()
            yaw = arm.transform.rotation.yaw
            # 在进口臂右侧摆一排 chainbarrier（从路口前 2m 到 10m），制造车道错位视觉
            for i in range(5):
                prev_list = arm.previous(2.0 + i * 2.0)
                if not prev_list:
                    continue
                base = prev_list[0].transform.location
                loc = carla.Location(base.x + right.x * 1.8,
                                     base.y + right.y * 1.8, 0.3)
                a = _spawn_prop('static.prop.chainbarrier', loc, carla.Rotation(yaw=yaw))
                if a:
                    desc.append(f"错位栏杆 ID={a.id} road{arm.road_id}")
            # 进口臂驶入车辆
            prev_list = arm.previous(25.0)
            if prev_list:
                actor = self._spawn_vehicle_on_waypoint(prev_list[0], autopilot=True, tag="错位路口")
                if actor:
                    spawned.append(actor)
                    desc.append(f"进口臂车 ID={actor.id}")

        self._set_spectator_overhead(center, height=45.0)
        if not spawned:
            return {"success": False, "scenario": "车道错位路口", "error": "全部生成失败"}
        return {
            "success": True,
            "scenario": "车道错位路口（近似）",
            "map": current_map,
            "note": "官方无 offset junction 地图结构，用 chainbarrier 在进口臂制造车道线错位视觉；对相机感知有意义，非真错位路口",
            "spawned_count": len(spawned),
            "details": desc
        }

    async def scenario_highway_service_area(self, map_name=None, anchor_loc=None):
        """高速服务区进出口（近似）：在直道右侧用 chainbarrier+cone 圈出假停车场，
        kiosk_01 当岗亭。官方无服务区匝道+停车场拓扑，用道具近似。"""
        if self.world is None:
            return {"success": False, "error": "未连接到CARLA服务器"}
        if not await self._ensure_map(map_name):
            return {"success": False, "error": f"地图加载失败: {map_name}"}

        current_map = self.world.get_map().name.split('/')[-1]
        waypoints = self.world.get_map().generate_waypoints(20.0)
        # 选一条非路口的长直道作为高速主路
        road_wp = None
        if anchor_loc is not None:
            candidates = [w for w in waypoints if not w.is_junction]
            if candidates:
                road_wp = min(candidates, key=lambda w: w.transform.location.distance(anchor_loc))
        if road_wp is None:
            straight = [w for w in waypoints if not w.is_junction]
            road_wp = straight[0] if straight else (waypoints[0] if waypoints else None)
        if road_wp is None:
            return {"success": False, "error": "找不到道路"}

        bp_lib = self.world.get_blueprint_library()
        spawned = []
        desc = []

        def _spawn_prop(bp_id, loc, rot=None):
            bp = bp_lib.find(bp_id)
            if bp is None:
                return None
            t = carla.Transform(loc, rot or carla.Rotation())
            actor = self.world.try_spawn_actor(bp, t)
            if actor:
                self.actors.append(actor)
                spawned.append(actor)
            return actor

        fwd = road_wp.transform.rotation.get_forward_vector()
        right = road_wp.transform.rotation.get_right_vector()
        base = road_wp.transform.location
        yaw = road_wp.transform.rotation.yaw

        def _pt(fwd_m, right_m, z=0.3):
            return carla.Location(
                x=base.x + fwd.x * fwd_m + right.x * right_m,
                y=base.y + fwd.y * fwd_m + right.y * right_m,
                z=z)

        def _edge(p1, p2, step=2.0):
            dist = math.sqrt((p2.x - p1.x) ** 2 + (p2.y - p1.y) ** 2)
            n = max(1, int(dist / step))
            for i in range(n + 1):
                t = i / n
                yield carla.Location(p1.x + (p2.x - p1.x) * t,
                                     p1.y + (p2.y - p1.y) * t, p1.z)

        # 假停车场矩形（沿主路 50m × 右侧 30m），近侧边中间留 8m 入口缺口
        lot_fwd_len = 50.0
        lot_right_w = 30.0
        right_offset = 6.0
        entrance_gap = 8.0
        half = lot_fwd_len / 2

        c_far = _pt(lot_fwd_len, right_offset)
        c_far_wide = _pt(lot_fwd_len, right_offset + lot_right_w)
        c_near_wide = _pt(0, right_offset + lot_right_w)

        # 远侧边（完整）
        for loc in _edge(c_far, c_far_wide):
            a = _spawn_prop('static.prop.chainbarrier', loc, carla.Rotation(yaw=yaw))
            if a:
                desc.append(f"停车场边 ID={a.id}")
        # 外侧边（完整）
        for loc in _edge(c_near_wide, c_far_wide):
            a = _spawn_prop('static.prop.chainbarrier', loc, carla.Rotation(yaw=yaw + 90))
            if a:
                desc.append(f"停车场边 ID={a.id}")
        # 近侧边（靠主路）：中间留入口缺口
        near_start = _pt(0, right_offset)
        gap_start = _pt(half - entrance_gap / 2, right_offset)
        gap_end = _pt(half + entrance_gap / 2, right_offset)
        near_end = _pt(lot_fwd_len, right_offset)
        for loc in list(_edge(near_start, gap_start))[:-1]:
            a = _spawn_prop('static.prop.chainbarrier', loc, carla.Rotation(yaw=yaw))
            if a:
                desc.append(f"停车场边 ID={a.id}")
        for loc in list(_edge(gap_end, near_end))[1:]:
            a = _spawn_prop('static.prop.chainbarrier', loc, carla.Rotation(yaw=yaw))
            if a:
                desc.append(f"停车场边 ID={a.id}")
        # 入口岗亭
        kiosk = _spawn_prop('static.prop.kiosk_01',
                            _pt(half, right_offset + 3.0, 0.5),
                            carla.Rotation(yaw=yaw))
        if kiosk:
            desc.append(f"服务区岗亭 ID={kiosk.id}")
        # 入口引导锥
        for i in range(4):
            loc = _pt(half - 12 + i * 4, right_offset - 2.0, 0.3)
            a = _spawn_prop('static.prop.constructioncone', loc)
            if a:
                desc.append(f"引导锥 ID={a.id}")
        # 主路驶来车辆
        prev_list = road_wp.previous(30.0)
        if prev_list:
            actor = self._spawn_vehicle_on_waypoint(prev_list[0], autopilot=True, tag="服务区")
            if actor:
                spawned.append(actor)
                desc.append(f"主路车 ID={actor.id}")

        self._set_spectator_overhead(base, height=55.0)
        if not spawned:
            return {"success": False, "scenario": "高速服务区", "error": "全部生成失败"}
        return {
            "success": True,
            "scenario": "高速服务区进出口（近似）",
            "map": current_map,
            "note": "官方无服务区匝道+停车场拓扑，用 chainbarrier+cone 圈出假停车场、kiosk_01 当岗亭近似；视觉像，无真实匝道导航",
            "spawned_count": len(spawned),
            "details": desc
        }

        # ============ 修复8: 行人停止/恢复移动 ============
    def stop_walker(self, walker_id):
        controller = self.walker_controllers.get(walker_id)
        if controller and controller.is_alive:
            controller.stop()
            app_logger.info(f"[修复8] 行人 {walker_id} 已停止")
            return True
        return False

    def resume_walker(self, walker_id, new_target=None):
        walker = self.world.get_actor(walker_id)
        controller = self.walker_controllers.get(walker_id)
        if not walker or not walker.is_alive:
            app_logger.warning(f"[修复8] 行人 {walker_id} 不存在")
            return False
        if not controller or not controller.is_alive:
            controller_bp = self.world.get_blueprint_library().find('controller.ai.walker')
            controller = self.world.spawn_actor(controller_bp, carla.Transform(), walker)
            self.walker_controllers[walker_id] = controller
        if new_target is None:
            new_target = self.world.get_random_location_from_navigation()
        if not new_target:
            current_loc = walker.get_location()
            new_target = carla.Location(
                x=current_loc.x + random.uniform(-20, 20),
                y=current_loc.y + random.uniform(-20, 20),
                z=current_loc.z
            )
        controller.go_to_location(new_target)
        controller.set_max_speed(random.uniform(1.0, 2.0))
        controller.start()
        if walker_id in self.walker_goals:
            self.walker_goals[walker_id]['target'] = new_target
            self.walker_goals[walker_id]['stuck_count'] = 0
            self.walker_goals[walker_id]['last_location'] = walker.get_location()
        app_logger.info(f"[修复8] 行人 {walker_id} 已恢复移动")
        return True

    def stop_all_walkers(self):
        count = 0
        for walker_id, controller in self.walker_controllers.items():
            if controller and controller.is_alive:
                controller.stop()
                count += 1
        app_logger.info(f"[修复8] 共停止 {count} 个行人")
        return count

    def resume_all_walkers(self):
        count = 0
        for walker_id in list(self.walker_controllers.keys()):
            if self.resume_walker(walker_id):
                count += 1
        app_logger.info(f"[修复8] 共恢复 {count} 个行人")
        return count

    async def cleanup(self):
        """清理环境"""
        # 停止后台tick循环
        await self.stop_tick_loop()

        # 停止视角跟随
        await self.stop_view_follow()

        # 停止视频录制
        await self.stop_recording()

        # 先关闭所有车辆自动驾驶，避免Traffic Manager与destroy竞争导致原生崩溃
        for actor in list(self.actors):
            try:
                # Even set_autopilot(False) creates a native TrafficManager.
                if self._tm_used and actor.is_alive and 'vehicle' in actor.type_id:
                    actor.set_autopilot(False)
            except Exception:
                pass
        # 等待Traffic Manager注销车辆（立即销毁会与TM竞争导致原生崩溃）
        import asyncio
        await asyncio.sleep(1.0)

        # 取消场景后台任务
        for task in self.scenario_tasks:
            try:
                task.cancel()
            except Exception:
                pass
        self.scenario_tasks = []

        for actor in self.actors:
            try:
                if actor.is_alive:
                    actor.destroy()
            except Exception as e:
                app_logger.warning(f"⚠️ 销毁actor {getattr(actor, 'id', '?')} 失败: {e}")
        self.actors = []
        app_logger.info("🧹 清理所有CARLA actor")

        # ============ 修复3: 行人卡住检测与自动修复 ============
    def check_and_fix_stuck_walkers(self):
        """每帧检测行人是否卡住，若卡住则重新设置目标"""
        self.walker_check_interval += 1
        if self.walker_check_interval < 30:
            return
        self.walker_check_interval = 0
        
        for walker_id, info in list(self.walker_goals.items()):
            walker = self.world.get_actor(walker_id)
            if walker is None or not walker.is_alive:
                del self.walker_goals[walker_id]
                if walker_id in self.walker_controllers:
                    del self.walker_controllers[walker_id]
                continue
            
            current_loc = walker.get_location()
            last_loc = info['last_location']
            distance = current_loc.distance(last_loc)
            
            if distance < 0.15:
                info['stuck_count'] += 1
            else:
                info['stuck_count'] = 0
                info['last_location'] = current_loc
            
            if info['stuck_count'] >= 3:
                controller = self.walker_controllers.get(walker_id)
                if controller and controller.is_alive:
                    new_target = self.world.get_random_location_from_navigation()
                    if new_target:
                        controller.go_to_location(new_target)
                        info['target'] = new_target
                        info['stuck_count'] = 0
                        info['last_location'] = current_loc
                        app_logger.info(f"[修复3] 行人 {walker_id} 原地踏步，已重新设置目标")
                    else:
                        fallback = carla.Location(
                            x=current_loc.x + random.uniform(-15, 15),
                            y=current_loc.y + random.uniform(-15, 15),
                            z=current_loc.z
                        )
                        controller.go_to_location(fallback)
                        info['target'] = fallback
                        info['stuck_count'] = 0
                        info['last_location'] = current_loc
                        app_logger.info(f"[修复3] 行人 {walker_id} 原地踏步，已设置备用目标")

    # ============ 视角控制功能 ============

    def set_third_person_view(self, target_actor, distance=5.0, height=2.0, offset_angle=0):
        """设置第三人称视角（跟随视角）

        Args:
            target_actor: 目标actor（车辆或行人）
            distance: 相机与目标的距离（米）
            height: 相机高度（米）
            offset_angle: 水平偏移角度（度）

        Returns:
            bool: 是否设置成功
        """
        if self.world is None:
            app_logger.error("❌ 未连接到CARLA服务器，无法设置视角")
            return False

        try:
            spectator = self.world.get_spectator()
            target_transform = target_actor.get_transform()
            target_location = target_transform.location

            # 计算相机位置（在目标后方指定距离和高度）
            yaw_rad = math.radians(target_transform.rotation.yaw + offset_angle + 180)  # +180 表示在目标后方
            camera_x = target_location.x + distance * math.cos(yaw_rad)
            camera_y = target_location.y + distance * math.sin(yaw_rad)
            camera_z = target_location.z + height

            camera_location = carla.Location(x=camera_x, y=camera_y, z=camera_z)

            # 计算相机朝向，指向目标
            camera_rotation = carla.Rotation(
                pitch=-15.0,  # 略微向下看
                yaw=target_transform.rotation.yaw + offset_angle,
                roll=0.0
            )

            camera_transform = carla.Transform(camera_location, camera_rotation)
            spectator.set_transform(camera_transform)
            app_logger.info(f"👁️  第三人称视角已设置 - 目标: {target_actor.id}, 距离: {distance}m, 高度: {height}m")
            return True
        except Exception as e:
            app_logger.error(f"❌ 设置第三人称视角失败: {str(e)}")
            return False

    def set_first_person_view(self, target_actor, offset_x=0.3, offset_y=0.0, offset_z=1.2):
        """设置第一人称视角（驾驶员/行人视角）

        Args:
            target_actor: 目标actor（车辆或行人）
            offset_x: 前后偏移（米），默认0.3米（稍微向前）
            offset_y: 左右偏移（米）
            offset_z: 高度偏移（米），默认1.2米（眼睛高度）

        Returns:
            bool: 是否设置成功
        """
        if self.world is None:
            app_logger.error("❌ 未连接到CARLA服务器，无法设置视角")
            return False

        try:
            spectator = self.world.get_spectator()
            target_transform = target_actor.get_transform()
            target_location = target_transform.location

            # 计算相机位置（在目标位置，考虑旋转）
            yaw_rad = math.radians(target_transform.rotation.yaw)
            # 相机位置：在目标前方offset_x处（行人/车辆朝向的方向）
            camera_x = target_location.x + offset_x * math.cos(yaw_rad) - offset_y * math.sin(yaw_rad)
            camera_y = target_location.y + offset_x * math.sin(yaw_rad) + offset_y * math.cos(yaw_rad)
            # 高度：目标位置高度 + 眼睛高度偏移
            camera_z = target_location.z + offset_z

            camera_location = carla.Location(x=camera_x, y=camera_y, z=camera_z)

            # 相机朝向与目标相同
            camera_rotation = carla.Rotation(
                pitch=0.0,  # 平视
                yaw=target_transform.rotation.yaw,
                roll=0.0
            )

            camera_transform = carla.Transform(camera_location, camera_rotation)
            spectator.set_transform(camera_transform)
            app_logger.info(f"👁️  第一人称视角已设置 - 目标: {target_actor.id}, 高度: {camera_z:.2f}m")
            return True
        except Exception as e:
            app_logger.error(f"❌ 设置第一人称视角失败: {str(e)}")
            return False

    def set_overhead_view(self, target_actor=None, height=30.0):
        """设置俯视视角（鸟瞰视角）

        Args:
            target_actor: 目标actor，如果为None则使用地图中心
            height: 相机高度（米）

        Returns:
            bool: 是否设置成功
        """
        if self.world is None:
            app_logger.error("❌ 未连接到CARLA服务器，无法设置视角")
            return False

        try:
            spectator = self.world.get_spectator()
            self.view_target = target_actor  # 修复4: 保存追踪目标

            if target_actor:
                target_location = target_actor.get_transform().location
            else:
                # 使用地图中心或默认位置
                target_location = carla.Location(x=0, y=0, z=0)

            camera_location = carla.Location(
                x=target_location.x,
                y=target_location.y,
                z=target_location.z + height
            )

            camera_rotation = carla.Rotation(
                pitch=-90.0,  # 垂直向下看
                yaw=0.0,
                roll=0.0
            )

            camera_transform = carla.Transform(camera_location, camera_rotation)
            spectator.set_transform(camera_transform)
            app_logger.info(f"👁️  俯视视角已设置 - 高度: {height}m" + 
                          (f"，追踪目标ID={target_actor.id}" if target_actor else ""))
            return True
        except Exception as e:
            app_logger.error(f"❌ 设置俯视视角失败: {str(e)}")
            return False

    def set_free_view(self, location=None, rotation=None):
        """设置自由视角（观察者视角）

        Args:
            location: 相机位置，如果为None则使用默认位置
            rotation: 相机旋转，如果为None则使用默认旋转

        Returns:
            bool: 是否设置成功
        """
        if self.world is None:
            app_logger.error("❌ 未连接到CARLA服务器，无法设置视角")
            return False

        try:
            spectator = self.world.get_spectator()

            if location is None:
                location = carla.Location(x=0, y=0, z=50)
            if rotation is None:
                rotation = carla.Rotation(pitch=-45, yaw=0, roll=0)

            camera_transform = carla.Transform(location, rotation)
            spectator.set_transform(camera_transform)
            app_logger.info(f"👁️  自由视角已设置 - 位置: ({location.x}, {location.y}, {location.z})")
            return True
        except Exception as e:
            app_logger.error(f"❌ 设置自由视角失败: {str(e)}")
            return False

    def rotate_view_around_target(self, target_actor, angle_degrees, distance=5.0, height=2.0):
        """围绕目标旋转视角

        Args:
            target_actor: 目标actor
            angle_degrees: 旋转角度（度）
            distance: 相机与目标的距离（米）
            height: 相机高度（米）

        Returns:
            bool: 是否设置成功
        """
        if self.world is None:
            app_logger.error("❌ 未连接到CARLA服务器，无法设置视角")
            return False

        try:
            spectator = self.world.get_spectator()
            target_location = target_actor.get_transform().location


            angle_rad = math.radians(angle_degrees)
            camera_x = target_location.x + distance * math.cos(angle_rad)
            camera_y = target_location.y + distance * math.sin(angle_rad)
            camera_z = target_location.z + height

            camera_location = carla.Location(x=camera_x, y=camera_y, z=camera_z)

            # 计算朝向目标的旋转
            yaw = angle_degrees + 180  # 朝向中心
            camera_rotation = carla.Rotation(pitch=-15, yaw=yaw, roll=0)

            camera_transform = carla.Transform(camera_location, camera_rotation)
            spectator.set_transform(camera_transform)
            app_logger.info(f"👁️  视角已旋转到 {angle_degrees}°")
            return True
        except Exception as e:
            app_logger.error(f"❌ 旋转视角失败: {str(e)}")
            return False

    async def set_bystander_view(self):
        """设置旁观者视角（默认观察者视角，不跟随任何目标）

        Returns:
            bool: 是否设置成功
        """
        if self.world is None:
            app_logger.error("❌ 未连接到CARLA服务器，无法设置视角")
            return False

        try:
            # 停止之前的视角跟随
            await self.stop_view_follow()

            spectator = self.world.get_spectator()

            # 获取地图的推荐观察者位置
            spawn_points = self.world.get_map().get_spawn_points()
            if spawn_points:
                # 使用第一个生成点作为参考，在其上方设置观察者
                ref_point = spawn_points[0].location
                location = carla.Location(x=ref_point.x, y=ref_point.y, z=ref_point.z + 50)
            else:
                location = carla.Location(x=0, y=0, z=50)

            rotation = carla.Rotation(pitch=-45, yaw=0, roll=0)
            camera_transform = carla.Transform(location, rotation)
            spectator.set_transform(camera_transform)

            # 清除当前视角目标
            self.view_target = None
            self.current_view_mode = "bystander"

            app_logger.info(f"👁️  旁观者视角已设置 - 位置: ({location.x:.1f}, {location.y:.1f}, {location.z:.1f})")
            return True
        except Exception as e:
            app_logger.error(f"❌ 设置旁观者视角失败: {str(e)}")
            return False

    def start_view_follow(self, view_mode, target_actor):
        """启用视角跟随（实际更新逻辑已合并到tick_loop中）

        Args:
            view_mode: 视角模式 - third_person, first_person, overhead
            target_actor: 要跟随的目标actor

        Returns:
            bool: 是否成功启用。target_actor 为空时返回 False ——
                  跟随必须要有目标，原实现直接访问 target_actor.id 会抛
                  AttributeError。
        """
        if target_actor is None:
            app_logger.error("❌ 视角跟随失败：未指定目标 actor（target_id 为空或该 ID 不存在）")
            return False
        if self.world is None:
            app_logger.error("❌ 未连接到CARLA服务器，无法启用视角跟随")
            return False

        self.is_view_following = True
        self.view_target = target_actor
        self.current_view_mode = view_mode

        app_logger.info(f"🎯 视角跟随已启用 - 模式: {view_mode}, 目标: {target_actor.id}")
        return True

    async def stop_view_follow(self):
        """停止视角跟随"""
        if self.is_view_following:
            self.is_view_following = False
            app_logger.info("🛑 停止视角跟随")

        if self.view_follow_task and not self.view_follow_task.done():
            self.view_follow_task.cancel()
            try:
                await self.view_follow_task
            except asyncio.CancelledError:
                pass
            self.view_follow_task = None

    def _update_third_person_view(self, target_actor, distance=5.0, height=2.0):
        """更新第三人称视角位置（用于跟随）"""
        try:
            spectator = self.world.get_spectator()
            target_transform = target_actor.get_transform()
            target_location = target_transform.location

            yaw_rad = math.radians(target_transform.rotation.yaw + 180)
            camera_x = target_location.x + distance * math.cos(yaw_rad)
            camera_y = target_location.y + distance * math.sin(yaw_rad)
            camera_z = target_location.z + height

            camera_location = carla.Location(x=camera_x, y=camera_y, z=camera_z)
            camera_rotation = carla.Rotation(
                pitch=-15.0,
                yaw=target_transform.rotation.yaw,
                roll=0.0
            )

            camera_transform = carla.Transform(camera_location, camera_rotation)
            spectator.set_transform(camera_transform)
        except Exception as e:
            app_logger.warning(f"⚠️ 更新第三人称视角出错: {e}")

    def _update_first_person_view(self, target_actor, offset_x=0.3, offset_y=0.0, offset_z=1.2):
        """更新第一人称视角位置（用于跟随）"""
        try:
            spectator = self.world.get_spectator()
            target_transform = target_actor.get_transform()
            target_location = target_transform.location

            yaw_rad = math.radians(target_transform.rotation.yaw)
            camera_x = target_location.x + offset_x * math.cos(yaw_rad) - offset_y * math.sin(yaw_rad)
            camera_y = target_location.y + offset_x * math.sin(yaw_rad) + offset_y * math.cos(yaw_rad)
            camera_z = target_location.z + offset_z

            camera_location = carla.Location(x=camera_x, y=camera_y, z=camera_z)
            camera_rotation = carla.Rotation(
                pitch=0.0,
                yaw=target_transform.rotation.yaw,
                roll=0.0
            )

            camera_transform = carla.Transform(camera_location, camera_rotation)
            spectator.set_transform(camera_transform)
        except Exception as e:
            app_logger.warning(f"⚠️ 更新第一人称视角出错: {e}")


    # 各视角模式下相机与目标的期望距离区间（米）：(最小, 最大)
    _VIEW_DISTANCE_RANGE = {
        "third_person": (4.0, 8.0),
        "first_person": (0.3, 2.5),
        "overhead": (25.0, 35.0),
    }

    async def _verify_view_applied(self, view_mode, target_actor):
        """回读相机位置，确认视角真的停在了目标附近。

        某些新版 HUTB 默认启动无人机视角，会持续覆盖客户端设置的相机，
        表现为「日志显示切换成功、画面却没变」。这里用相机与目标的实际距离
        做一次自检，把这类版本不兼容显式暴露出来，避免静默失败。

        Returns:
            tuple[bool, str]: (是否生效, 实际距离说明)
        """
        expected = self._VIEW_DISTANCE_RANGE.get(view_mode)
        if expected is None or target_actor is None:
            return True, ""

        await asyncio.sleep(0.3)
        try:
            if not target_actor.is_alive:
                return True, ""
            spec_loc = self.world.get_spectator().get_transform().location
            actor_loc = target_actor.get_transform().location
            distance = math.sqrt(
                (spec_loc.x - actor_loc.x) ** 2
                + (spec_loc.y - actor_loc.y) ** 2
                + (spec_loc.z - actor_loc.z) ** 2
            )
            # 放宽区间，避免目标在自检窗口内正常移动造成误报
            low, high = expected[0] * 0.5, expected[1] * 1.6
            if low <= distance <= high:
                return True, ""
            return False, f"{distance:.1f}m"
        except Exception as e:
            app_logger.warning(f"⚠️ 视角自检失败: {e}")
            return True, ""

    def get_all_pedestrians(self):
        """获取当前世界中所有行人列表"""
        if self.world is None:
            return []

        pedestrians = []
        try:
            for actor in self.world.get_actors():
                if 'walker' in actor.type_id and 'controller' not in actor.type_id:
                    type_name = self._get_pedestrian_type_name(actor.type_id)
                    pedestrians.append({
                        'id': actor.id,
                        'type_id': actor.type_id,
                        'type_name': type_name
                    })
        except Exception as e:
            app_logger.error(f"❌ 获取行人列表失败: {str(e)}")

        return pedestrians

    def _update_overhead_view(self, target_actor, height=30.0):
        """更新俯视视角位置（用于跟随目标）"""
        try:
            spectator = self.world.get_spectator()
            target_location = target_actor.get_transform().location
            camera_location = carla.Location(
                x=target_location.x, y=target_location.y, z=target_location.z + height
            )
            camera_rotation = carla.Rotation(pitch=-90.0, yaw=0.0, roll=0.0)
            camera_transform = carla.Transform(camera_location, camera_rotation)
            spectator.set_transform(camera_transform)
        except Exception as e:
            app_logger.warning(f"⚠️ 更新俯视视角出错: {e}")

    def get_all_pedestrians(self):
        """获取当前世界中所有行人列表

        Returns:
            list: 行人信息列表，每个元素包含 (id, type_id, type_name)
        """
        if self.world is None:
            return []

        pedestrians = []
        try:
            for actor in self.world.get_actors():
                if 'walker' in actor.type_id and 'controller' not in actor.type_id:
                    # 提取行人类型名称
                    type_name = self._get_pedestrian_type_name(actor.type_id)
                    pedestrians.append({
                        'id': actor.id,
                        'type_id': actor.type_id,
                        'type_name': type_name
                    })
        except Exception as e:
            app_logger.error(f"❌ 获取行人列表失败: {str(e)}")

        return pedestrians

    def _get_pedestrian_type_name(self, type_id):
        """根据type_id获取行人类型中文名称"""
        # 从蓝图ID中提取编号
        import re
        match = re.search(r'walker\.pedestrian\.(\d+)', type_id)
        if match:
            blueprint_number = match.group(1)
            # 根据编号判断类型
            if blueprint_number in ['0030', '0032']:
                return "警察"
            elif blueprint_number in ['0009', '0010', '0011', '0012', '0013', '0014', '0048', '0049']:
                return "儿童"
            elif blueprint_number in ['0020', '0021', '0022', '0023', '0024', '0025']:
                return "老年人"
            elif blueprint_number in ['0027', '0028', '0029']:
                return "商务人士"
            else:
                return "普通行人"
        return "未知类型"

    def get_all_vehicles(self):
        """获取当前世界中所有车辆列表

        Returns:
            list: 车辆信息列表，每个元素包含 (id, type_id, type_name)
        """
        if self.world is None:
            return []

        vehicles = []
        try:
            for actor in self.world.get_actors():
                if 'vehicle' in actor.type_id:
                    # 提取车辆类型名称
                    type_name = self._get_vehicle_type_name(actor.type_id)
                    vehicles.append({
                        'id': actor.id,
                        'type_id': actor.type_id,
                        'type_name': type_name
                    })
        except Exception as e:
            app_logger.error(f"❌ 获取车辆列表失败: {str(e)}")

        return vehicles

    def _get_vehicle_type_name(self, type_id):
        """根据type_id获取车辆类型中文名称"""
        # 车辆类型映射表
        vehicle_types = {
            'model3': '特斯拉 Model 3',
            'a2': '奥迪 A2',
            'etron': '奥迪 e-tron',
            'tt': '奥迪 TT',
            'grandtourer': '宝马 Grand Tourer',
            'i8': '宝马 i8',
            'mini': '宝马 Mini',
            'impala': '雪佛兰 Impala',
            'c3': '雪铁龙 C3',
            'charger_police': '道奇 Charger Police',
            'charger2020': '道奇 Charger 2020',
            'mustang': '福特 Mustang',
            'crown': '福特 Crown',
            'wrangler_rubicon': '吉普 Wrangler Rubicon',
            'mkz_2017': '林肯 MKZ 2017',
            'mkz_2020': '林肯 MKZ 2020',
            'benz_coupe': '奔驰 Coupe',
            'cabrio': '奔驰 Cabrio',
            'ccc': '奔驰 CCC',
            'cooper_s': 'Mini Cooper S',
            'micra': '日产 Micra',
            'patrol': '日产 Patrol',
            'leon': '西雅特 Leon',
            't2': '大众 T2',
            't3': '大众 T3',
        }
        # 从type_id中提取车辆型号
        for key, name in vehicle_types.items():
            if key in type_id.lower():
                return name
        return "未知车辆"

    # ============ 视频录制功能 ============

    async def start_recording(self, fps=30, output_path=None):
        """开始视频录制 - 从当前窗口视角录制

        Args:
            fps: 帧率
            output_path: 输出文件路径，如果为None则自动生成

        Returns:
            bool: 是否成功开始录制
        """
        import os
        import datetime

        if self.world is None:
            app_logger.error("❌ 未连接到CARLA服务器，无法开始录制")
            return False

        if self.is_recording:
            app_logger.warning("⚠️ 已经在录制中，请先停止当前录制")
            return False

        try:
            # 设置输出路径
            if output_path is None:
                timestamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
                output_dir = "recordings"
                os.makedirs(output_dir, exist_ok=True)
                output_path = os.path.join(output_dir, f"carla_recording_{timestamp}.mp4")

            self.recording_output_path = output_path
            self.recording_fps = fps
            self.recording_frame_count = 0
            self.is_recording = True

            # 创建相机传感器（使用spectator视角）
            camera_bp = self.world.get_blueprint_library().find('sensor.camera.rgb')
            camera_bp.set_attribute('image_size_x', '1920')
            camera_bp.set_attribute('image_size_y', '1080')
            camera_bp.set_attribute('fov', '110')

            # 初始位置在spectator位置
            spectator = self.world.get_spectator()
            camera_transform = spectator.get_transform()
            self.camera_sensor = self.world.spawn_actor(camera_bp, camera_transform)

            # 创建图像队列
            import queue
            self.image_queue = queue.Queue()
            self.camera_sensor.listen(self.image_queue.put)

            # 启动录制任务
            import asyncio
            self.recording_task = asyncio.create_task(self._recording_loop())

            app_logger.info(f"🎥 开始录制 - 输出: {output_path}, 帧率: {fps}fps, 分辨率: 1920x1080")
            return True

        except Exception as e:
            app_logger.error(f"❌ 开始录制失败: {str(e)}")
            return False

    async def _recording_loop(self):
        """录制循环 - 持续捕获帧并写入视频"""
        import asyncio

        frame_interval = 1.0 / self.recording_fps

        while self.is_recording:
            try:
                # 更新相机位置到当前spectator位置
                if self.world and self.camera_sensor:
                    spectator = self.world.get_spectator()
                    camera_transform = spectator.get_transform()
                    self.camera_sensor.set_transform(camera_transform)

                # 获取图像
                if self.image_queue and not self.image_queue.empty():
                    image = self.image_queue.get()
                    # 转换为numpy数组
                    import numpy as np
                    import cv2
                    array = np.frombuffer(image.raw_data, dtype=np.uint8)
                    array = array.reshape((image.height, image.width, 4))
                    array = array[:, :, :3]
                    img_rgb = array[:, :, ::-1]
                    img_bgr = cv2.cvtColor(img_rgb, cv2.COLOR_RGB2BGR)

                    # 写入视频文件
                    if self.video_writer is None:
                        fourcc = cv2.VideoWriter_fourcc(*'mp4v')
                        self.video_writer = cv2.VideoWriter(
                            self.recording_output_path,
                            fourcc,
                            self.recording_fps,
                            (image.width, image.height)
                        )
                        app_logger.info(f"📹 视频写入器已创建")

                    self.video_writer.write(img_bgr)
                    self.recording_frame_count += 1

                await asyncio.sleep(frame_interval)

            except Exception as e:
                app_logger.warning(f"⚠️ 录制帧捕获出错: {e}")
                await asyncio.sleep(frame_interval)

    async def stop_recording(self):
        """停止视频录制

        Returns:
            str: 操作结果信息
        """
        import asyncio

        if not self.is_recording:
            return "未在录制中"

        try:
            self.is_recording = False

            # 等待录制任务结束
            if self.recording_task:
                try:
                    await asyncio.wait_for(self.recording_task, timeout=2.0)
                except asyncio.TimeoutError:
                    self.recording_task.cancel()

            # 释放视频写入器
            if self.video_writer:
                self.video_writer.release()
                self.video_writer = None
                app_logger.info(f"📹 视频写入器已释放")

            # 停止相机监听
            if self.camera_sensor:
                self.camera_sensor.stop()

            # 清理相机传感器
            if self.camera_sensor:
                if self.camera_sensor.is_alive:
                    self.camera_sensor.destroy()
                self.camera_sensor = None

            self.image_queue = None

            result = f"✅ 录制已停止，共录制 {self.recording_frame_count} 帧，已保存至: {self.recording_output_path}"
            app_logger.info(result)

            self.recording_frame_count = 0
            return result

        except Exception as e:
            app_logger.error(f"❌ 停止录制失败: {str(e)}")
            return f"停止录制失败: {str(e)}"

    async def switch_view_mode(self, view_mode, target_actor_id=None):
        """切换视角模式

        Args:
            view_mode: 视角模式 - third_person, first_person, overhead, free, bystander
            target_actor_id: 目标actor ID

        Returns:
            str: 操作结果信息
        """
        import asyncio

        if self.world is None:
            return "❌ 未连接到CARLA服务器"

        # 旁观者视角不需要目标
        if view_mode == "bystander":
            await self.set_bystander_view()
            return "✅ 已切换到旁观者视角"

        # 确定目标actor
        target_actor = None
        if target_actor_id:
            target_actor = self.world.get_actor(target_actor_id)
        elif self.view_target:
            target_actor = self.view_target
        elif self.actors:
            # 自动选取最近生成的可跟随对象（车辆/行人/道具均可跟随，
            # 仅排除控制器与传感器）
            for actor in reversed(self.actors):
                if 'controller' in actor.type_id or 'sensor' in actor.type_id:
                    continue
                target_actor = actor
                break

        if target_actor:
            self.view_target = target_actor

        # 设置视角
        if view_mode == "third_person":
            if target_actor:
                # 先停止之前的视角跟随
                await self.stop_view_follow()
                # 先设置一次视角
                self.set_third_person_view(target_actor)
                self.current_view_mode = "third_person"
                # 启动视角跟随（普通方法，直接调用）
                self.start_view_follow("third_person", target_actor)
                result = f"✅ 已切换到第三人称视角 - 目标: {target_actor.id} (已启用跟随)"
            else:
                result = "❌ 第三人称视角需要指定目标"

        elif view_mode == "first_person":
            if target_actor:
                # 先停止之前的视角跟随
                await self.stop_view_follow()
                # 先设置一次视角
                self.set_first_person_view(target_actor)
                self.current_view_mode = "first_person"
                # 启动视角跟随（普通方法，直接调用）
                self.start_view_follow("first_person", target_actor)
                result = f"✅ 已切换到第一人称视角 - 目标: {target_actor.id} (已启用跟随)"
            else:
                result = "❌ 第一人称视角需要指定目标"

        elif view_mode == "overhead":
            # 停止之前的跟随
            await self.stop_view_follow()
            self.set_overhead_view(target_actor)
            self.current_view_mode = "overhead"
            # 如果有目标，启动跟随
            if target_actor:
                self.start_view_follow("overhead", target_actor)
                result = f"✅ 已切换到俯视视角 - 目标: {target_actor.id} (已启用跟随)"
            else:
                result = "✅ 已切换到俯视视角"

        elif view_mode == "free":
            # 停止之前的跟随
            await self.stop_view_follow()
            self.set_free_view()
            self.current_view_mode = "free"
            result = "✅ 已切换到自由视角"

        else:
            result = f"❌ 未知的视角模式: {view_mode}"

        # 设置完成后自检：相机若被模拟器自身的相机模式覆盖，会在这里显式报出来
        if target_actor is not None and view_mode in self._VIEW_DISTANCE_RANGE:
            held, detail = await self._verify_view_applied(view_mode, target_actor)
            if not held:
                version = ""
                try:
                    version = self.client.get_server_version()
                except Exception:
                    pass
                app_logger.warning(
                    f"⚠️ 视角未生效：相机与目标实际距离 {detail}，疑似模拟器版本不兼容"
                )
                result += (
                    f"\n⚠️ 画面可能没有跟着切换：相机实际距目标 {detail}。"
                    f"当前模拟器版本 {version or '未知'}。"
                    "HUTB 默认以无人机模式启动，会覆盖外部设置的相机；"
                    "请让地图以 `?GAME=CARLA` 加载（run_scenario_in_carla 已自动追加），"
                    "或在模拟器启动时选择 CARLA 车辆模式（HUTB 2.10 及以上）。"
                )

        return result


AIR_SIM_SETTINGS_TEMPLATE = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                         "AirSimConfig", "settings.json")


def ensure_airsim_settings():
    """保证 AirSim 能读到配置文件。

    AirSim 插件只认 ~/Documents/AirSim/settings.json
    （Windows 为 C:\\Users\\<用户名>\\Documents\\AirSim\\settings.json）。
    仓库里带了模板 llm/AirSimConfig/settings.json，目标位置没有时就自动复制一份，
    这样别人克隆下来不用手工建文件也能直接连无人机。已存在则绝不覆盖。
    返回 (状态, 目标路径)，状态取值：created / existing / existing-other / no-template / failed
    """
    target = Path.home() / "Documents" / "AirSim" / "settings.json"
    if target.exists():
        try:
            content = target.read_text(encoding="utf-8", errors="ignore")
        except Exception:
            content = ""
        return ("existing" if "Multirotor" in content else "existing-other"), target
    if not os.path.exists(AIR_SIM_SETTINGS_TEMPLATE):
        return "no-template", target
    try:
        target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(AIR_SIM_SETTINGS_TEMPLATE, target)
        return "created", target
    except Exception:
        return "failed", target


class AirSimClientWrapper:
    """AirSim 无人机客户端封装。坐标采用 NED：x 北、y 东、z 下（高度用 -z 表示）。"""

    def __init__(self):
        self.client = None
        self.capture_client = None   # 独立连接，用于巡航中并发截图
        self.ip = None
        self.port = None
        self.home_z = None
        self.last_image = None       # 最近一次航拍图片的绝对路径
        self.cruise_task = None
        self.cruise_lease = None
        self.cruise_stop_flag = False
        self.cruise_info = {"running": False, "index": 0, "total": 0, "loop": 0, "loops": 0, "waypoint": ""}
        self.cap_lock = threading.Lock()   # capture_client 上的状态读取/截图串行化

    def _read_client(self):
        """读状态/截图走独立连接，避免和正在 join 的飞行指令抢同一条 RPC 通道。"""
        return self.capture_client or self._require()

    def _require(self):
        if self.client is None:
            raise RuntimeError("未连接 AirSim，请先执行 connect_air（默认 127.0.0.1:41451）")
        return self.client

    def _state_sync(self):
        with self.cap_lock:
            s = self._read_client().getMultirotorState()
        pos = s.kinematics_estimated.position
        vel = s.kinematics_estimated.linear_velocity
        speed = math.sqrt(vel.x_val ** 2 + vel.y_val ** 2 + vel.z_val ** 2)
        raw = int(getattr(s, "landed_state", 0))
        landed = {0: "Landed", 1: "Flying", 2: "Landing", 3: "Offboard"}.get(raw, str(raw))
        alt = (self.home_z - pos.z_val) if self.home_z is not None else -pos.z_val
        return {
            "x": round(pos.x_val, 2),
            "y": round(pos.y_val, 2),
            "altitude": round(alt, 2),
            "speed": round(speed, 2),
            "landed_state": landed,
        }

    async def _run(self, fn, timeout=30):
        """AirSim 是阻塞式 API，放到线程池执行，避免卡住 FastAPI 事件循环。"""
        return await vln.run_blocking(fn, timeout)

    @vln.manual_control
    async def connect(self, ip="127.0.0.1", port=41451, *, navigation=False):
        status, settings_path = ("navigation", None) if navigation else ensure_airsim_settings()
        note = ""
        if status == "created":
            note = f"\n（本机缺少 AirSim 配置，已按仓库模板生成：{settings_path}；重启模拟器后生效）"
        elif status == "existing-other":
            note = f"\n（提示：{settings_path} 的 SimMode 不是 Multirotor，无人机可能不会生成）"

        def _do():
            import airsim
            c = airsim.MultirotorClient(ip=ip, port=port, timeout_value=75)
            c.ping()
            if not c.isApiControlEnabled():
                c.enableApiControl(True)
            c.armDisarm(True)
            try:
                cap = airsim.MultirotorClient(ip=ip, port=port, timeout_value=75)
                cap.ping()
            except Exception:
                cap = c
            return c, cap

        self.client, self.capture_client = await self._run(_do, timeout=25)
        self.ip, self.port = ip, port
        pos = await self._run(lambda: self._require().getMultirotorState().kinematics_estimated.position,
                              timeout=10)
        self.home_z = pos.z_val
        st = await self.state()
        return (f"✅ AirSim 无人机已连接 ({ip}:{port})，当前位置 x={st['x']} y={st['y']} "
                f"高度={st['altitude']}m，状态={st['landed_state']}{note}")

    async def state(self):
        return await self._run(self._state_sync, timeout=15)

    @vln.manual_control
    async def takeoff(self, altitude=10.0, timeout=20):
        def _do():
            c = self._require()
            c.takeoffAsync(timeout_sec=timeout).join()
            pos = c.getMultirotorState().kinematics_estimated.position
            base = self.home_z if self.home_z is not None else 0.0
            c.moveToPositionAsync(pos.x_val, pos.y_val, base - abs(float(altitude)), 3.0,
                                  timeout_sec=max(int(timeout), 20)).join()

        await self._run(_do, timeout=timeout + 30)
        st = await self.state()
        return f"✅ 已起飞并升到 {st['altitude']}m（x={st['x']}, y={st['y']}）"

    @vln.manual_control
    async def land(self, timeout=20):
        def _do():
            c = self._require()
            pos = c.getMultirotorState().kinematics_estimated.position
            base = self.home_z if self.home_z is not None else 0.0
            # AirSim 的 landAsync 下降很慢，且部分地图点没有地面碰撞会穿地；
            # 这里改为垂直降到起飞基准高度附近后悬停，保证不继续下坠。
            c.moveToPositionAsync(pos.x_val, pos.y_val, base - 0.3, 2.0,
                                  timeout_sec=max(int(timeout), 30)).join()
            c.hoverAsync().join()

        await self._run(_do, timeout=timeout + 30)
        st = await self.state()
        return (f"✅ 已降到地面高度并悬停，高度 {st['altitude']}m，"
                f"状态={st['landed_state']}（如需完全落地请用 reset_drone 回起点）")

    @vln.manual_control
    async def fly_to(self, x, y, altitude=30.0, speed=5.0, timeout=30):
        def _do():
            base_z = self.home_z if self.home_z is not None else 0.0
            self._require().moveToPositionAsync(
                float(x), float(y), base_z - abs(float(altitude)), float(speed), timeout_sec=timeout
            ).join()

        await self._run(_do, timeout=timeout + 15)
        st = await self.state()
        return (f"✅ 已到达目标点 (x={x}, y={y}, 高度={altitude}m)，"
                f"当前位置 x={st['x']} y={st['y']} 高度={st['altitude']}m")

    async def capture(self, camera="0", file_name=""):
        def _do():
            import airsim
            # 截图用独立连接，巡航/飞行中也能并发取帧，不会和飞行指令抢同一个 RPC 通道
            c = self._read_client()
            with self.cap_lock:
                img = c.simGetImage(str(camera), airsim.ImageType.Scene)
            if not img:
                raise RuntimeError("相机返回空图像，请确认相机编号（默认 0）")
            out_dir = os.path.join(os.path.dirname(__file__), "output", "air")
            os.makedirs(out_dir, exist_ok=True)
            name = file_name or f"drone_{time.strftime('%Y%m%d_%H%M%S')}.png"
            if not name.lower().endswith(".png"):
                name += ".png"
            path = os.path.join(out_dir, name)
            with open(path, "wb") as f:
                f.write(img)
            return path

        path = await self._run(_do, timeout=20)
        self.last_image = path
        return f"✅ 航拍图已保存: {path}"

    # ============ 巡航（沿固定航点飞行） ============

    def _cruise_waypoints(self, waypoints, size=20.0):
        """解析航点。支持 "x,y;x,y" / [[x,y],...] / "" 空则用当前位置的正方形航线。"""
        if isinstance(waypoints, str):
            txt = waypoints.strip()
            if not txt:
                pts = []
            else:
                pts = []
                for seg in txt.replace("|", ";").split(";"):
                    seg = seg.strip().strip("()[]")
                    if not seg:
                        continue
                    parts = [p for p in seg.replace("，", ",").split(",") if p.strip()]
                    if len(parts) < 2:
                        raise ValueError(f"航点格式不对：{seg}，应为 x,y")
                    pts.append((float(parts[0]), float(parts[1])))
        else:
            pts = [(float(p[0]), float(p[1])) for p in waypoints]

        if not pts:
            pos = self._require().getMultirotorState().kinematics_estimated.position
            x0, y0 = pos.x_val, pos.y_val
            pts = [(x0 + size, y0), (x0 + size, y0 + size), (x0, y0 + size), (x0, y0)]
        return pts

    @vln.manual_control(cruise=True)
    async def cruise(self, waypoints="", altitude=10.0, speed=6.0, loops=1):
        if self.cruise_task is not None and not self.cruise_task.done():
            return "⚠️ 已经在巡航中，先执行 stop_cruise 再重新规划航线"

        try:
            pts = await self._run(lambda: self._cruise_waypoints(waypoints), timeout=10)
        except Exception as e:
            return f"❌ 航点解析失败：{e}"

        self.cruise_stop_flag = False
        loops = int(loops or 0)
        self.cruise_info = {"running": True, "index": 0, "total": len(pts),
                            "loop": 0, "loops": loops, "waypoint": ""}
        self.cruise_task = asyncio.create_task(self._cruise_loop(pts, float(altitude), float(speed), loops))
        route = " -> ".join(f"({x:g},{y:g})" for x, y in pts)
        loop_txt = "无限巡航" if loops <= 0 else f"{loops} 圈"
        return (f"✅ 已开始巡航：{len(pts)} 个航点，{loop_txt}，高度 {altitude}m，速度 {speed}m/s\n"
                f"航线：{route}\n（后台执行，可同时用航拍按钮拍照；用 stop_cruise 停止）")

    async def _cruise_loop(self, pts, altitude, speed, loops):
        target_z = (self.home_z if self.home_z is not None else 0.0) - abs(altitude)  # 全程固定高度
        st = self.cruise_info
        try:
            lap = 0
            while (loops <= 0 or lap < loops) and not self.cruise_stop_flag:
                lap += 1
                st["loop"] = lap
                for i, (wx, wy) in enumerate(pts):
                    if self.cruise_stop_flag:
                        break
                    st["index"] = i + 1
                    st["waypoint"] = f"({wx:g},{wy:g})"
                    try:
                        await self._run(
                            lambda x=wx, y=wy: self._require().moveToPositionAsync(
                                x, y, target_z, speed, timeout_sec=60).join(),
                            timeout=70)
                    except Exception:
                        # 单点超时/被 cancelLastTask 打断时不中断整条航线
                        continue
        finally:
            st["running"] = False
            try:
                await self._run(lambda: self._require().hoverAsync().join(), timeout=15)
            except Exception:
                pass

    async def stop_cruise(self):
        # A stop command from a different session must not cancel a VLN flight.
        if self.cruise_task is None or self.cruise_task.done():
            return "当前服务没有正在执行的巡航。"
        self.cruise_stop_flag = True

        def _do():
            c = self._require()
            try:
                c.cancelLastTask()
            except Exception:
                pass
            try:
                c.hoverAsync().join()
            except Exception:
                pass

        await vln.run_blocking(_do, 20, lease=self.cruise_lease)
        self.cruise_info["running"] = False
        st = await self.state()
        return f"🛑 已停止巡航并悬停，当前位置 x={st['x']} y={st['y']} 高度={st['altitude']}m"

    async def cruise_status(self):
        st = await self.state()
        info = self.cruise_info
        running = bool(self.cruise_task is not None and not self.cruise_task.done())
        loops_txt = "无限" if info["loops"] <= 0 else str(info["loops"])
        if running:
            return (f"🛰 巡航中：第 {info['loop']}/{loops_txt} 圈，"
                    f"航点 {info['index']}/{info['total']} {info['waypoint']}，"
                    f"当前 x={st['x']} y={st['y']} 高度={st['altitude']}m 速度={st['speed']}m/s")
        return (f"🛰 巡航未在运行，当前位置 x={st['x']} y={st['y']} "
                f"高度={st['altitude']}m 速度={st['speed']}m/s")

    @vln.manual_control
    async def reset(self):
        def _do():
            c = self._require()
            c.reset()
            c.ping()
            c.enableApiControl(True)
            c.armDisarm(True)

        await self._run(_do, timeout=30)
        pos = await self._run(lambda: self._require().getMultirotorState().kinematics_estimated.position,
                              timeout=10)
        self.home_z = pos.z_val
        st = await self.state()
        return f"✅ 无人机已重置，位置 x={st['x']} y={st['y']} 高度={st['altitude']}m"


# 全局客户端实例
carla_client = CarlaClient()
air_client = AirSimClientWrapper()

# 进程启动即准备好 AirSim 配置：插件只在模拟器启动时读一次，晚于模拟器就没用
try:
    ensure_airsim_settings()
except Exception:
    pass

Offset = Annotated[float, Field(strict=True, ge=-20, le=20)]
Angle = Annotated[float, Field(strict=True, ge=-180, le=180)]


@validate_call(config={"hide_input_in_errors": True})
async def capture_vehicle_rgb(
    vehicle_id: Annotated[int, Field(strict=True, gt=0, le=4294967295)],
    view: vehicle_rgb.View = "front",
    width: Annotated[int, Field(strict=True, ge=32, le=3840)] = 1280,
    height: Annotated[int, Field(strict=True, ge=32, le=2160)] = 720,
    fov: Annotated[float, Field(strict=True, ge=10, le=160)] = 90,
    timeout: Annotated[float, Field(strict=True, gt=0, le=30)] = 5,
    x: Offset = 0, y: Offset = 0, z: Offset = 2,
    pitch: Angle = 0, yaw: Optional[Angle] = None, roll: Angle = 0,
) -> dict:
    """采集已有车辆单帧原始 RGB，返回 PNG 和 JSON 下载链接。
    x/y/z 为车体前/右/上偏移（米），角度和水平 fov 用度，yaw 覆盖 view。
    timeout 为等帧秒数，同步模式需要外部 tick。
    """
    if carla_client.world is None and not await carla_client.connect():
        raise RuntimeError("无法连接 CARLA，请先启动仿真器")
    return await asyncio.to_thread(
        vehicle_rgb.capture, carla_client.world, carla, vehicle_id, view,
        width, height, fov, timeout, x, y, z, pitch, yaw, roll)


mcp.tool()(capture_vehicle_rgb)


async def connect_carla_impl(host: str = 'localhost', port: int = 2000) -> str:
    success = await carla_client.connect(host, port)
    if not success:
        return "❌ CARLA 连接未完成，请检查仿真器和当前导航任务。"
    # 双重保险：确认 world 真的获取到了
    if carla_client.world is None:
        try:
            carla_client.world = carla_client.client.get_world()
        except:
            pass
    if carla_client.world is None:
        return "❌ CARLA连接异常：无法获取world对象，请确认服务器已启动"
    return f"✅ CARLA服务器连接成功（{carla_client.host}:{carla_client.port}）"


# actor 类型过滤表：对外用中文语义别名，对内映射 CARLA 蓝图通配符
_KIND_FILTERS = {
    "vehicle": "vehicle.*",
    "car": "vehicle.*",
    "walker": "walker.*",
    "pedestrian": "walker.*",
    "ped": "walker.*",
    "prop": "static.prop.*",
    "object": "static.prop.*",
}


def _actor_speed_kmh(actor) -> float:
    """读取 actor 速度并换算为 km/h（m/s × 3.6）；读取失败返回 0.0。"""
    try:
        v = actor.get_velocity()
        return round(math.sqrt(v.x ** 2 + v.y ** 2 + v.z ** 2) * 3.6, 1)
    except Exception:
        return 0.0


def _format_actor_brief(actor, index: int) -> str:
    loc = actor.get_location()
    yaw = actor.get_transform().rotation.yaw
    speed = _actor_speed_kmh(actor)
    return (f"#{index} ID={actor.id} type={actor.type_id} "
            f"位置=({loc.x:.1f}, {loc.y:.1f}, {loc.z:.1f}) "
            f"朝向={yaw:.0f}° 速度={speed} km/h")


async def list_actors_impl(kind: str = "vehicle", limit: int = 20) -> str:
    """枚举场景中指定类型的 actor（只读，不生成/不修改任何载具）。"""
    if carla_client.world is None:
        await carla_client.connect('localhost', 2000)
    if carla_client.world is None:
        return "❌ 未连接到CARLA服务器，请先使用'连接CARLA服务器'命令进行连接"

    kind_key = str(kind).strip().lower()
    if kind_key not in _KIND_FILTERS:
        return (f"❌ 不支持的 kind={kind_key}，可选值："
                f"{', '.join(_KIND_FILTERS.keys())}")
    bp_filter = _KIND_FILTERS[kind_key]
    try:
        limit = max(1, int(limit))
    except (TypeError, ValueError):
        limit = 20

    actors = list(carla_client.world.get_actors().filter(bp_filter))
    if not actors:
        return f"✅ 当前场景没有 {kind_key} 类型的 actor"

    shown = actors[:limit]
    lines = [f"✅ 共 {len(actors)} 个 {kind_key}（列出前 {len(shown)} 个）："]
    lines.extend(_format_actor_brief(a, i + 1) for i, a in enumerate(shown))
    return "\n".join(lines)


async def actor_state_impl(actor_id: int) -> str:
    """查询单个 actor 的实时位置、朝向与速度（只读）。"""
    actor = _resolve_actor_by_id(actor_id)
    if actor is None:
        return f"❌ 找不到 ID={actor_id} 的 actor，请先用 list_actors 确认 ID"
    # HUTB 2.10 下 world.get_actor(id) 对已销毁 actor 仍可能返回 is_alive=True，
    # 因此以当前存活 actor 列表中的实际存在性作为存活判据
    try:
        live_actor = carla_client.world.get_actors().find(actor.id)
    except Exception:
        live_actor = None
    if live_actor is None:
        return f"❌ ID={actor_id} 的 actor 已失效（已从场景销毁）"
    actor = live_actor

    t = actor.get_transform()
    loc = t.location
    speed = _actor_speed_kmh(actor)
    return (f"✅ ID={actor.id} type={actor.type_id} 存活\n"
            f"位置=({loc.x:.1f}, {loc.y:.1f}, {loc.z:.1f}) "
            f"朝向={t.rotation.yaw:.0f}° 速度={speed} km/h")


def _resolve_live_actor(actor_id):
    """按 ID 解析仍存活的 actor；找不到或已销毁返回 None。

    存活判据沿用 PR-A 结论：HUTB 2.10 下 get_actor(id) 对已销毁 actor
    仍可能返回 is_alive=True，因此以存活列表 find 结果为准。
    """
    actor = _resolve_actor_by_id(actor_id)
    if actor is None:
        return None
    try:
        return carla_client.world.get_actors().find(actor.id)
    except Exception:
        return None


async def teleport_actor_impl(actor_id: int, x: float, y: float, z: float,
                              yaw: float = None, **kwargs) -> str:
    """把指定 actor 传送到指定坐标；不传 yaw 时保留原朝向。"""
    if carla_client.world is None:
        await carla_client.connect('localhost', 2000)
    if carla_client.world is None:
        return "❌ 未连接到CARLA服务器，请先使用'连接CARLA服务器'命令进行连接"

    live_actor = _resolve_live_actor(actor_id)
    if live_actor is None:
        return f"❌ ID={actor_id} 的 actor 不存在或已失效，请先用 list_actors 确认 ID"

    try:
        x, y, z = float(x), float(y), float(z)
    except (TypeError, ValueError):
        return "❌ 坐标参数 x/y/z 必须是数值"

    rotation = live_actor.get_transform().rotation
    if yaw is not None:
        try:
            rotation = carla.Rotation(yaw=float(yaw))
        except (TypeError, ValueError):
            return "❌ 朝向参数 yaw 必须是数值（角度）"

    try:
        live_actor.set_transform(carla.Transform(carla.Location(x, y, z), rotation))
    except Exception as e:
        return f"❌ 传送失败: {e}"
    return (f"✅ ID={live_actor.id} 已传送到 ({x:.1f}, {y:.1f}, {z:.1f}) "
            f"朝向={rotation.yaw:.0f}°")


async def set_vehicle_speed_impl(actor_id: int, speed_kmh: float, **kwargs) -> str:
    """按当前朝向为指定载具设定目标速度（km/h）；speed_kmh=0 表示停车。"""
    if carla_client.world is None:
        await carla_client.connect('localhost', 2000)
    if carla_client.world is None:
        return "❌ 未连接到CARLA服务器，请先使用'连接CARLA服务器'命令进行连接"

    live_actor = _resolve_live_actor(actor_id)
    if live_actor is None:
        return f"❌ ID={actor_id} 的 actor 不存在或已失效，请先用 list_actors 确认 ID"
    if 'vehicle' not in live_actor.type_id:
        return f"❌ ID={actor_id} 不是车辆（type={live_actor.type_id}），无法设置行驶速度"

    try:
        speed_kmh = float(speed_kmh)
    except (TypeError, ValueError):
        return "❌ 速度参数必须是数值（km/h）"
    if speed_kmh < 0:
        return "❌ 速度不能为负数"

    velocity = speed_kmh / 3.6  # km/h → m/s
    forward = live_actor.get_transform().rotation.get_forward_vector()
    try:
        live_actor.set_target_velocity(
            carla.Vector3D(forward.x * velocity, forward.y * velocity, 0.0))
    except Exception as e:
        return f"❌ 设置速度失败: {e}"
    return f"✅ ID={live_actor.id} 目标速度={speed_kmh:.1f} km/h（沿当前朝向）"


async def destroy_actor_impl(actor_id: int, **kwargs) -> str:
    """删除指定的单个 actor（区别于 cleanup_scene 的全场清场）。"""
    if carla_client.world is None:
        await carla_client.connect('localhost', 2000)
    if carla_client.world is None:
        return "❌ 未连接到CARLA服务器，请先使用'连接CARLA服务器'命令进行连接"

    live_actor = _resolve_live_actor(actor_id)
    if live_actor is None:
        return f"❌ ID={actor_id} 的 actor 不存在或已失效，请先用 list_actors 确认 ID"

    type_id = live_actor.type_id
    try:
        live_actor.destroy()
    except Exception as e:
        return f"❌ 删除失败: {e}"
    # 同步从客户端内部 actor 列表剔除，避免后续清场重复销毁
    carla_client.actors = [a for a in carla_client.actors
                           if getattr(a, 'id', None) != actor_id]
    return f"✅ ID={actor_id}（{type_id}）已删除"


async def spawn_vehicle_impl(query: str, count: int = 1, **kwargs) -> str:
    if carla_client.world is None:
        await carla_client.connect('localhost', 2000)
    if carla_client.world is None:
        return "❌ 未连接到CARLA服务器，请先使用'连接CARLA服务器'命令进行连接"
    
    # 强制转int，防止LLM传字符串进来
    count = int(count)
    
    vehicles = await carla_client.spawn_vehicles(query, count=count)
    if vehicles:
        if len(vehicles) == 1:
            return f"✅ 已生成1辆{query}车辆 (ID: {vehicles[0].id})"
        else:
            last_vehicle = vehicles[-1]
            return f"✅ 已生成{len(vehicles)}辆{query}车辆，最后一辆车ID: {last_vehicle.id}"
    return "❌ 车辆生成失败，请确保CARLA服务器已连接且地图有可用生成点"

async def spawn_bicycle_impl(query: str, count: int = 1, reference_id: int = None,
                             relative_distance: float = 10.0,
                             relative_angle: float = 0.0, **kwargs) -> str:
    """生成自行车。指定 reference_id 时第一辆生成在该 actor 相对位置（0度=正前方）"""
    if carla_client.world is None:
        await carla_client.connect('localhost', 2000)
    if carla_client.world is None:
        return "❌ 未连接到CARLA服务器，请先使用'连接CARLA服务器'命令进行连接"

    count = int(count)  # ← 强制转int

    bicycles = await carla_client.spawn_bicycles(
        query, count=count, reference_id=reference_id,
        relative_distance=relative_distance, relative_angle=relative_angle)
    if bicycles:
        if len(bicycles) == 1:
            loc_note = f"，位于参照物 {reference_id} 相对位置" if reference_id is not None else ""
            return f"✅ 已生成1辆{query}自行车 (ID: {bicycles[0].id}){loc_note}"
        else:
            ids = [b.id for b in bicycles]
            return f"✅ 已生成{len(bicycles)}辆{query}自行车，ID列表: {ids}"
    return "❌ 自行车生成失败，请确保CARLA服务器已连接且地图有可用生成点"

async def spawn_motorcycle_impl(query: str, count: int = 1, reference_id: int = None,
                                relative_distance: float = 10.0,
                                relative_angle: float = 0.0, **kwargs) -> str:
    """生成摩托车。指定 reference_id 时第一辆生成在该 actor 相对位置（0度=正前方）"""
    if carla_client.world is None:
        await carla_client.connect('localhost', 2000)
    if carla_client.world is None:
        return "❌ 未连接到CARLA服务器"

    count = int(count)  # ← 强制转int

    motorcycles = await carla_client.spawn_motorcycles(
        query, count=count, reference_id=reference_id,
        relative_distance=relative_distance, relative_angle=relative_angle)
    if motorcycles:
        if len(motorcycles) == 1:
            loc_note = f"，位于参照物 {reference_id} 相对位置" if reference_id is not None else ""
            return f"✅ 已生成1辆{query}摩托车 (ID: {motorcycles[0].id}){loc_note}"
        else:
            ids = [m.id for m in motorcycles]
            return f"✅ 已生成{len(motorcycles)}辆{query}摩托车，ID列表: {ids}"
    return "❌ 摩托车生成失败"

async def spawn_prop_impl(query: str, count: int = 1, target_id: int = None,
                          reference_id: int = None, relative_distance: float = None,
                          relative_angle: float = None, **kwargs) -> str:
    """（实际功能：生成道具/警示牌，可指定放在某个actor前方/后方指定距离）"""
    if carla_client.world is None:
        await carla_client.connect('localhost', 2000)
    if carla_client.world is None:
        return "❌ 未连接到CARLA服务器"

    count = int(count)

    # 参照物定位优先：reference_id + relative_distance + relative_angle（0=正前方）
    anchor_loc = None
    anchor_desc = None
    if reference_id is not None:
        anchor_loc = carla_client._resolve_anchor_location(reference_id, relative_distance, relative_angle or 0.0)
        if anchor_loc is None:
            return f"❌ 找不到参照物 actor (ID: {reference_id})，无法放置道具"
        anchor_desc = f"参照物 {reference_id} 距离{relative_distance}m 角度{relative_angle or 0}°"

    # 兼容旧参数 target_id：固定放在该目标后方5米
    if anchor_loc is None and target_id is not None:
        target_actor = None
        for actor in carla_client.world.get_actors():
            if actor.id == int(target_id):
                target_actor = actor
                break

        if target_actor is None:
            return f"❌ 找不到目标 actor (ID: {target_id})，无法放置道具"

        # 获取目标位置和朝向，计算后方5米处
        target_loc = target_actor.get_location()
        target_rot = target_actor.get_transform().rotation

        # 将 yaw 转换为弧度，计算后方偏移
        yaw_rad = math.radians(target_rot.yaw)
        # 后方 = 当前位置 - 朝向向量 * 距离
        behind_x = target_loc.x - math.cos(yaw_rad) * 5.0
        behind_y = target_loc.y - math.sin(yaw_rad) * 5.0
        behind_z = target_loc.z + 0.1

        anchor_loc = carla.Location(x=behind_x, y=behind_y, z=behind_z)
        anchor_desc = f"目标 {target_id} 后方5米"
        app_logger.info(f"🚧 道具将放置在目标 {target_id} 后方5米处 ({behind_x:.1f}, {behind_y:.1f})")

    props = await carla_client.spawn_props(query, count=count, location=anchor_loc)
    if props:
        loc_note = f"，位于{anchor_desc}" if anchor_desc else ""
        if len(props) == 1:
            return f"✅ 已生成1个{query}道具 (ID: {props[0].id}){loc_note}"
        else:
            ids = [p.id for p in props]
            return f"✅ 已生成{len(props)}个{query}道具，ID列表: {ids}{loc_note}"
    return "❌ 道具生成失败"

async def spawn_overturned_vehicle_impl(vehicle_type: str = 'model3', reference_id: int = None,
                                        relative_distance: float = None,
                                        relative_angle: float = 0.0, **kwargs) -> str:
    """（实际功能：生成仰翻车辆，可指定参照物定位）"""
    if carla_client.world is None:
        await carla_client.connect('localhost', 2000)
    if carla_client.world is None:
        return "❌ 未连接到CARLA服务器"

    anchor_loc = None
    if reference_id is not None:
        anchor_loc = carla_client._resolve_anchor_location(reference_id, relative_distance, relative_angle)
        if anchor_loc is None:
            return f"❌ 找不到参照物 actor (ID: {reference_id})，无法定位仰翻车辆"

    vehicle = await carla_client.spawn_overturned_vehicle(vehicle_type, location=anchor_loc)
    if vehicle:
        loc_note = f"，位于参照物 {reference_id} 相对位置" if reference_id is not None else ""
        return f"✅ 已生成仰翻的{vehicle_type} (ID: {vehicle.id})，物理已禁用以保持姿态{loc_note}"
    return "❌ 仰翻车辆生成失败"

async def set_weather_impl(weather_type: str = "clear", intensity: float = 1.0,
                           transition: float = 0.0,
                           cloudiness: float = None, precipitation: float = None,
                           wind_intensity: float = None, fog_density: float = None,
                           fog_distance: float = None, wetness: float = None,
                           sun_altitude_angle: float = None, dust_storm: float = None,
                           screenshot: bool = False,
                           patch_current: bool = False) -> str:
    """设置天气。

    patch_current=False 时先应用 weather_type 完整预设，再覆盖显式字段；
    patch_current=True 时保留 CARLA 当前天气中未显式传入的字段。
    """
    # 检查是否已连接到CARLA服务器
    if carla_client.world is None:
        return "❌ 未连接到CARLA服务器，请先使用'连接CARLA服务器'命令进行连接"

    overrides = {}
    for key, value in (
        ("cloudiness", cloudiness), ("precipitation", precipitation),
        ("wind_intensity", wind_intensity), ("fog_density", fog_density),
        ("fog_distance", fog_distance), ("wetness", wetness),
        ("sun_altitude_angle", sun_altitude_angle), ("dust_storm", dust_storm),
    ):
        if value is not None:
            overrides[key] = value

    result = await carla_client.apply_weather(
        weather_type,
        intensity=intensity,
        transition_s=transition,
        overrides=overrides or None,
        patch_current=patch_current,
    )
    if not result.get("success"):
        return f"❌ {result.get('error', '不支持的天气类型')}"

    sev = weather_lib.SEVERITY_LABELS.get(result.get("severity"), "")
    if result.get("mode") == "patch_current":
        title = "✅ 已在当前天气基础上覆盖指定参数"
        preset_note = "增量修改"
    else:
        title = f"✅ 天气已切换为「{result['label']}」（{result['preset']}，{sev}）"
        preset_note = result["preset"]

    requested_intensity = result.get("intensity_requested", intensity)
    effective_intensity = result.get("intensity_effective", intensity)
    if result.get("intensity_clamped"):
        intensity_text = (f"请求强度 {requested_intensity:.2f}×，"
                          f"已限制为 {effective_intensity:.2f}×")
    else:
        intensity_text = f"强度 {effective_intensity:.2f}×"

    lines = [
        title,
        f"   {preset_note}；{intensity_text}"
        + (f"，过渡 {result['transition_s']:.1f}s" if result.get("transition_s") else ""),
        f"   参数：{result['summary']}",
    ]
    if result.get("changes"):
        lines.append(f"   变化：{result['changes']}")
    if screenshot:
        path = await carla_client.snapshot_spectator(name=result["preset"])
        lines.append(f"📸 截图：{path}" if path else "📸 截图失败（同步模式下请确认仿真器可推进帧）")
    return "\n".join(lines)

async def generate_extreme_weather_impl(preset: str = "random", intensity: float = 1.1,
                                        transition: float = 5.0, seed: int = None,
                                        screenshot: bool = True) -> str:
    """（实际功能：生成极端天气；preset=random 时从极端预设施机抽取）"""
    if carla_client.world is None:
        return "❌ 未连接到CARLA服务器，请先使用'连接CARLA服务器'命令进行连接"

    try:
        effective_intensity, _ = weather_lib.normalize_intensity(intensity)
        transition_s = weather_lib.clamp_transition(transition)
    except weather_lib.WeatherError as e:
        return f"❌ {e}"

    wanted = (preset or "random").strip()
    random_range = None
    if wanted.lower() in ("random", "auto", "随机", "任意"):
        low = max(0.8, effective_intensity - 0.2)
        high = min(2.0, effective_intensity + 0.2)
        random_range = (low, high)
        key, params = weather_lib.random_extreme(seed=seed, intensity_range=(low, high))
        # 随机档已经算好强度，用参数覆盖落盘，避免二次缩放
        result = await carla_client.apply_weather(key, intensity=1.0,
                                                  transition_s=transition_s,
                                                  overrides=params)
        mode = "随机抽取"
    else:
        try:
            key, _ = weather_lib.build(wanted, intensity=effective_intensity, seed=seed)
        except weather_lib.WeatherError as e:
            return f"❌ {e}"
        # 传原始 intensity，由 apply_weather 统一 clamp 并保留请求值用于回执。
        result = await carla_client.apply_weather(key, intensity=intensity,
                                                  transition_s=transition_s)
        mode = "指定预设"

    if not result.get("success"):
        return f"❌ {result.get('error', '极端天气生成失败')}"

    meta = weather_lib.PRESETS[key]
    is_extreme = meta["severity"] >= 3
    if mode == "随机抽取" and random_range is not None:
        intensity_line = (f"随机强度区间 {random_range[0]:.2f}~{random_range[1]:.2f}×"
                          "（随机结果已换算为最终参数）")
    elif result.get("intensity_clamped"):
        intensity_line = (f"请求强度 {result['intensity_requested']:.2f}×，"
                          f"已限制为 {result['intensity_effective']:.2f}×")
    else:
        intensity_line = f"强度 {result.get('intensity_effective', effective_intensity):.2f}×"

    lines = [
        f"🌪️ 已生成极端天气「{meta['label']}」（{key}，{mode}）",
        f"   等级：{weather_lib.SEVERITY_LABELS[meta['severity']]}" + ("" if is_extreme else "（提示：该预设不属于极端档，可换 heavy_rain / dust_storm / blizzard 等）"),
        f"   {intensity_line}，过渡 {result['transition_s']:.1f}s",
        f"   参数：{result['summary']}",
    ]
    if result.get("changes"):
        lines.append(f"   变化：{result['changes']}")
    if screenshot:
        path = await carla_client.snapshot_spectator(name=f"extreme_{key}")
        lines.append(f"📸 截图：{path}" if path else "📸 截图失败（同步模式下请确认仿真器可推进帧）")
    return "\n".join(lines)

async def list_weather_presets_impl(extreme_only: bool = False) -> str:
    """（实际功能：列出全部天气预设）"""
    items = weather_lib.list_presets(include_non_extreme=not extreme_only)
    title = "极端天气预设" if extreme_only else "全部天气预设"
    lines = [f"🌦️ {title}（共 {len(items)} 个）："]
    for item in items:
        mark = "🔥" if item["extreme"] else "•"
        lines.append(f"{mark} {item['name']}（{item['label']}，{item['severity_label']}）：{item['desc']}")
    lines.append("")
    lines.append("用法：set_weather(weather_type=名称, intensity=1.0~2.0)；极端场景可直接用 generate_extreme_weather(preset=名称 或 random)。")
    return "\n".join(lines)

async def get_weather_impl() -> str:
    """（实际功能：读取当前天气）"""
    if carla_client.world is None:
        return "❌ 未连接到CARLA服务器，请先使用'连接CARLA服务器'命令进行连接"

    params = await carla_client.get_weather()
    if params is None:
        return "❌ 读取天气失败，CARLA 可能已断开"

    key, label, distance = weather_lib.nearest_preset(params)
    similar = f"最接近「{label}」({key})" if distance <= 0.35 else "当前参数是自定义组合，无完全匹配的预设"
    fog_text = weather_lib.visibility_text(params, detailed=True)
    lines = [
        f"🌤️ 当前天气：{similar}",
        f"   云量 {params['cloudiness']:.0f}%，降水 {params['precipitation']:.0f}%，风力 {params['wind_intensity']:.0f}%",
        f"   {fog_text}，路面湿度 {params['wetness']:.0f}%，沙尘 {params['dust_storm']:.0f}%",
        f"   太阳高度角 {params['sun_altitude_angle']:.0f}°，方位角 {params['sun_azimuth_angle']:.0f}°",
    ]
    return "\n".join(lines)


async def get_traffic_lights_impl(query: str, **kwargs) -> str:
    """（实际功能：获取交通灯信息）"""
    # 检查是否已连接到CARLA服务器
    if carla_client.world is None:
        return "❌ 未连接到CARLA服务器，请先使用'连接CARLA服务器'命令进行连接"
    
    lights = await carla_client.get_traffic_lights()
    if not lights:
        return "🚦 未找到交通灯或无法获取交通灯信息"
    
    result = ["🚦 交通灯状态:"]
    for i, light in enumerate(lights, 1):
        state = "绿色" if light.state == carla.TrafficLightState.Green else \
            "红色" if light.state == carla.TrafficLightState.Red else \
                "黄色"
        result.append(f"{i}. {light.type_id} - {state} (位置: {light.get_location()})")
    return "\n".join(result)


@vln.manual_control
async def cleanup_scene_impl(**kwargs) -> str:
    """（实际功能：清理环境）"""
    await carla_client.cleanup()
    return "✅ 已清理所有车辆和物体"


async def spawn_pedestrian_impl(query: str, count: int = 1, speed: float = None, **kwargs) -> str:
    """（实际功能：生成行人）"""
    # 检查是否已连接到CARLA服务器
    if carla_client.world is None:
        return "❌ 未连接到CARLA服务器，请先使用'连接CARLA服务器'命令进行连接"

    count = int(count)  # ← 强制转int

    # 没有对应资产的查询直接说明原因，不静默退化成成人
    q = str(query).strip().lower()
    if q in ("婴儿", "婴幼儿", "宝宝", "infant", "baby"):
        return "❌ 当前资产库没有婴幼儿行人模型，无法生成婴儿"
    if q in ("狗", "猫", "动物", "dog", "cat", "animal"):
        return "❌ 当前资产库没有动物模型，无法生成动物"

    pedestrians = await carla_client.spawn_pedestrians(query, count=count, speed=speed)
    if pedestrians:
        speed_info = f"，速度: {speed} m/s" if speed is not None else ""
        if len(pedestrians) == 1:
            return f"✅ 已生成1个{query}行人 (ID: {pedestrians[0].id}){speed_info}，行人已开始自动行走"
        else:
            last_pedestrian = pedestrians[-1]
            return f"✅ 已生成{len(pedestrians)}个{query}行人，最后一个行人ID: {last_pedestrian.id}{speed_info}，所有行人已开始自动行走"
    return "❌ 行人生成失败，请确保CARLA服务器已连接且地图有可用导航点"


async def setup_autopilot_impl(enable: bool = True, radius: float = 0.0, **kwargs) -> str:
    """（实际功能：设置车辆自动驾驶）"""
    # 检查是否已连接到CARLA服务器
    if carla_client.world is None:
        return "❌ 未连接到CARLA服务器，请先使用'连接CARLA服务器'命令进行连接"
    
    success = await carla_client.setup_autopilot(enable, radius)
    if success:
        return f"✅ 车辆自动驾驶已{'启用' if enable else '禁用'}"
    return "❌ 设置自动驾驶失败"


async def setup_pedestrian_movement_impl(enable: bool = True, radius: float = 0.0, **kwargs) -> str:
    """（实际功能：设置行人自动移动）"""
    # 检查是否已连接到CARLA服务器
    if carla_client.world is None:
        return "❌ 未连接到CARLA服务器，请先使用'连接CARLA服务器'命令进行连接"

    success = await carla_client.setup_pedestrian_movement(enable, radius)
    if success:
        return f"✅ 行人自动移动已{'启用' if enable else '禁用'}"
    return "❌ 设置行人移动失败"


# ============ 视角控制和视频录制实现函数 ============

async def switch_view_impl(view_mode: str, target_actor_id: int = None, **kwargs) -> str:
    """（实际功能：切换视角模式）"""
    if carla_client.world is None:
        return "❌ 未连接到CARLA服务器，请先使用'连接CARLA服务器'命令进行连接"

    result = await carla_client.switch_view_mode(view_mode, target_actor_id)
    return result


async def start_recording_impl(fps: int = 30, **kwargs) -> str:
    """（实际功能：开始视频录制）"""
    if carla_client.world is None:
        return "❌ 未连接到CARLA服务器，请先使用'连接CARLA服务器'命令进行连接"

    success = await carla_client.start_recording(fps=fps)

    if success:
        return f"🎥 开始录制 - 帧率: {fps}fps。录制过程中可以自由切换视角。"
    return "❌ 开始录制失败"


async def stop_recording_impl(**kwargs) -> str:
    """（实际功能：停止视频录制）"""
    if carla_client.world is None:
        return "❌ 未连接到CARLA服务器"

    result = await carla_client.stop_recording()
    return result


# ============ 第1周场景任务: 底层实现函数 ============
def _format_scenario_result(result) -> str:
    """统一格式化场景构建结果"""
    if not result.get("success"):
        return f"❌ {result.get('scenario', '场景')}构建失败: {result.get('error', '未知错误')}"
    lines = [
        f"✅ 场景「{result['scenario']}」构建完成（地图: {result.get('map', '当前地图')}）",
        f"🚗 成功生成 {result['spawned_count']} 辆车（已开启自动驾驶汇流行驶）",
    ]
    if "merge_point" in result:
        mp = result["merge_point"]
        lines.append(f"📍 关键位置: ({mp['x']}, {mp['y']})")
    if "junction_id" in result:
        lines.append(f"📍 路口ID: {result['junction_id']}，进口臂数: {result.get('arms', '?')}")
    if "parallel_distance_m" in result:
        lines.append(f"📍 主路 road{result['main_road_id']} / 辅路 road{result['side_road_id']}，平行间距 {result['parallel_distance_m']}m")
    if result.get("details"):
        lines.append("🚙 明细:")
        lines.extend(f"  • {d}" for d in result["details"])
    return "\n".join(lines)


def _resolve_anchor_from_args(reference_id=None, relative_distance=None, relative_angle=0.0):
    """把工具的参照物定位参数解析成世界坐标锚点 Location。
    未指定 reference_id 或参照物不存在时返回 None（此时场景按默认位置布设）。"""
    if reference_id is None:
        return None
    if carla_client.world is None:
        return None
    anchor = carla_client._resolve_anchor_location(reference_id, relative_distance, relative_angle)
    if anchor is None:
        app_logger.warning(f"⚠️ 参照物 actor ID={reference_id} 不存在或已销毁，忽略定位参数，按默认位置布设")
    return anchor


async def scenario_highway_ramp_impl(ramp_type: str = 'on', vehicle_count: int = 4,
                                     map_name: Optional[str] = None,
                                     reference_id: int = None, relative_distance: float = None,
                                     relative_angle: float = 0.0, **kwargs) -> str:
    """高速-进出匝道场景底层实现。reference_id+relative_distance+relative_angle 可指定场景出现位置（相对某 actor）"""
    anchor = _resolve_anchor_from_args(reference_id, relative_distance, relative_angle)
    result = await carla_client.scenario_highway_ramp(ramp_type, vehicle_count, map_name, anchor_loc=anchor)
    return _format_scenario_result(result)


async def scenario_lane_merge_impl(vehicle_count: int = 4, map_name: Optional[str] = None,
                                   reference_id: int = None, relative_distance: float = None,
                                   relative_angle: float = 0.0, **kwargs) -> str:
    """城市-车道合并场景底层实现。reference_id 等参数可指定场景出现位置"""
    anchor = _resolve_anchor_from_args(reference_id, relative_distance, relative_angle)
    result = await carla_client.scenario_lane_merge(vehicle_count, map_name, anchor_loc=anchor)
    return _format_scenario_result(result)


async def scenario_diverge_merge_impl(vehicle_count: int = 4, map_name: Optional[str] = None,
                                      reference_id: int = None, relative_distance: float = None,
                                      relative_angle: float = 0.0, **kwargs) -> str:
    """城市-分合流路口场景底层实现。reference_id 等参数可指定场景出现位置"""
    anchor = _resolve_anchor_from_args(reference_id, relative_distance, relative_angle)
    result = await carla_client.scenario_diverge_merge(vehicle_count, map_name, anchor_loc=anchor)
    return _format_scenario_result(result)


async def scenario_side_road_impl(vehicle_count: int = 4, map_name: Optional[str] = None,
                                  reference_id: int = None, relative_distance: float = None,
                                  relative_angle: float = 0.0, **kwargs) -> str:
    """城市-辅路场景底层实现。reference_id 等参数可指定场景出现位置"""
    anchor = _resolve_anchor_from_args(reference_id, relative_distance, relative_angle)
    result = await carla_client.scenario_side_road(vehicle_count, map_name, anchor_loc=anchor)
    return _format_scenario_result(result)


# ============ 第2~4周场景任务: 底层实现函数 ============
def _format_scenario_result2(result) -> str:
    """带note字段的场景结果格式化"""
    text = _format_scenario_result(result)
    if result.get("note"):
        text += f"\n💡 说明: {result['note']}"
    if result.get("traffic_lights"):
        text += "\n🚦 信号灯: " + ", ".join(result["traffic_lights"])
    if result.get("sun"):
        s = result["sun"]
        text += f"\n☀️ 太阳方位角={s['azimuth']}° 高度角={s['altitude']}°"
    if result.get("overlap_note"):
        text += f"\n📐 {result['overlap_note']}"
    if result.get("protected") is False:
        text += "\n⚠️ 该路口无信号灯保护"
    return text


async def scenario_junction_light_impl(junction_shape: str = 'any', vehicle_count: int = 4,
                                       map_name: Optional[str] = None,
                                       reference_id: int = None, relative_distance: float = None,
                                       relative_angle: float = 0.0, **kwargs) -> str:
    """路口红绿灯场景。reference_id 等参数可指定场景出现位置"""
    anchor = _resolve_anchor_from_args(reference_id, relative_distance, relative_angle)
    result = await carla_client.scenario_junction_light(junction_shape, vehicle_count, map_name, anchor_loc=anchor)
    return _format_scenario_result2(result)


async def scenario_tunnel_impl(vehicle_count: int = 4, map_name: Optional[str] = None,
                               reference_id: int = None, relative_distance: float = None,
                               relative_angle: float = 0.0, **kwargs) -> str:
    anchor = _resolve_anchor_from_args(reference_id, relative_distance, relative_angle)
    result = await carla_client.scenario_tunnel(vehicle_count, map_name, anchor_loc=anchor)
    return _format_scenario_result2(result)


async def scenario_roundabout_impl(vehicle_count: int = 5, map_name: Optional[str] = None,
                                   reference_id: int = None, relative_distance: float = None,
                                   relative_angle: float = 0.0, **kwargs) -> str:
    anchor = _resolve_anchor_from_args(reference_id, relative_distance, relative_angle)
    result = await carla_client.scenario_roundabout(vehicle_count, map_name, anchor_loc=anchor)
    return _format_scenario_result2(result)


async def spawn_pedestrian_pose_impl(pedestrian_type: str = 'child', pose: str = 'stand',
                                     count: int = 1, **kwargs) -> str:
    result = await carla_client.spawn_pedestrian_pose(pedestrian_type, pose, count)
    return _format_scenario_result2(result)


async def scenario_two_wheeler_impl(vehicle_type: str = 'bicycle', state: str = 'stand',
                                    count: int = 2, reference_id: int = None,
                                    relative_distance: float = None,
                                    relative_angle: float = 0.0, **kwargs) -> str:
    """二轮车场景。reference_id 等参数可指定生成位置（相对某 actor）"""
    anchor = _resolve_anchor_from_args(reference_id, relative_distance, relative_angle)
    result = await carla_client.scenario_two_wheeler(vehicle_type, state, count, anchor_loc=anchor)
    return _format_scenario_result2(result)


async def spawn_special_vehicle_impl(vehicle_type: str = 'ambulance', moving: bool = True,
                                     count: int = 1, reference_id: int = None,
                                     relative_distance: float = None,
                                     relative_angle: float = 0.0, **kwargs) -> str:
    """特殊任务车辆（救护车/警车）。reference_id 等参数可指定生成位置（相对某 actor）"""
    anchor = _resolve_anchor_from_args(reference_id, relative_distance, relative_angle)
    result = await carla_client.spawn_special_vehicle(vehicle_type, moving, count, anchor_loc=anchor)
    return _format_scenario_result2(result)


async def scenario_officer_impl(element: str = 'traffic_police', with_companion: bool = False,
                                reference_id: int = None, relative_distance: float = None,
                                relative_angle: float = 0.0, **kwargs) -> str:
    """特殊群体场景。reference_id 等参数可指定生成位置（相对某 actor）"""
    anchor = _resolve_anchor_from_args(reference_id, relative_distance, relative_angle)
    result = await carla_client.scenario_officer(element, with_companion, anchor_loc=anchor)
    return _format_scenario_result2(result)


async def scenario_backlight_impl(map_name: Optional[str] = None, reference_id: int = None,
                                  relative_distance: float = None,
                                  relative_angle: float = 0.0, **kwargs) -> str:
    anchor = _resolve_anchor_from_args(reference_id, relative_distance, relative_angle)
    result = await carla_client.scenario_backlight(map_name, anchor_loc=anchor)
    return _format_scenario_result2(result)


async def spawn_rollover_vehicle_impl(vehicle_type: str = 'car', rollover: str = 'side',
                                      map_name: Optional[str] = None, reference_id: int = None,
                                      relative_distance: float = None,
                                      relative_angle: float = 0.0, **kwargs) -> str:
    """翻车车辆。reference_id 等参数可指定生成位置（相对某 actor）"""
    anchor = _resolve_anchor_from_args(reference_id, relative_distance, relative_angle)
    result = await carla_client.spawn_rollover_vehicle(vehicle_type, rollover, map_name, anchor_loc=anchor)
    return _format_scenario_result2(result)


async def scenario_lead_vehicle_impl(mode: str = 'stationary', distance: float = 25.0,
                                     map_name: Optional[str] = None, reference_id: int = None,
                                     relative_distance: float = None,
                                     relative_angle: float = 0.0, **kwargs) -> str:
    """前车急刹/静止场景。reference_id 等参数可指定场景出现位置（相对某 actor）"""
    anchor = _resolve_anchor_from_args(reference_id, relative_distance, relative_angle)
    result = await carla_client.scenario_lead_vehicle(mode, distance, map_name, anchor_loc=anchor)
    return _format_scenario_result2(result)


async def scenario_cut_in_impl(direction: str = 'left', map_name: Optional[str] = None,
                               reference_id: int = None, relative_distance: float = None,
                               relative_angle: float = 0.0, **kwargs) -> str:
    """危险切入场景。reference_id 等参数可指定场景出现位置（相对某 actor）"""
    anchor = _resolve_anchor_from_args(reference_id, relative_distance, relative_angle)
    result = await carla_client.scenario_cut_in(direction, map_name, anchor_loc=anchor)
    return _format_scenario_result2(result)


async def scenario_lead_disappear_impl(map_name: Optional[str] = None, reference_id: int = None,
                                       relative_distance: float = None,
                                       relative_angle: float = 0.0, **kwargs) -> str:
    """前车消失场景。reference_id 等参数可指定场景出现位置（相对某 actor）"""
    anchor = _resolve_anchor_from_args(reference_id, relative_distance, relative_angle)
    result = await carla_client.scenario_lead_disappear(map_name, anchor_loc=anchor)
    return _format_scenario_result2(result)


async def scenario_crossing_hazard_impl(crosser: str = 'pedestrian', map_name: Optional[str] = None,
                                        reference_id: int = None, relative_distance: float = None,
                                        relative_angle: float = 0.0, **kwargs) -> str:
    """路口危险横穿场景。reference_id 等参数可指定场景出现位置（相对某 actor）"""
    anchor = _resolve_anchor_from_args(reference_id, relative_distance, relative_angle)
    result = await carla_client.scenario_crossing_hazard(crosser, map_name, anchor_loc=anchor)
    return _format_scenario_result2(result)


async def scenario_low_overlap_impl(offset_ratio: float = 0.35, map_name: Optional[str] = None,
                                    reference_id: int = None, relative_distance: float = None,
                                    relative_angle: float = 0.0, **kwargs) -> str:
    """低重叠场景。reference_id 等参数可指定场景出现位置（相对某 actor）"""
    anchor = _resolve_anchor_from_args(reference_id, relative_distance, relative_angle)
    result = await carla_client.scenario_low_overlap(offset_ratio, map_name, anchor_loc=anchor)
    return _format_scenario_result2(result)


async def scenario_wrong_way_impl(speed: float = 8.0, map_name: Optional[str] = None,
                                  reference_id: int = None, relative_distance: float = None,
                                  relative_angle: float = 0.0, **kwargs) -> str:
    """逆行场景。reference_id 等参数可指定场景出现位置（相对某 actor）"""
    anchor = _resolve_anchor_from_args(reference_id, relative_distance, relative_angle)
    result = await carla_client.scenario_wrong_way(speed, map_name, anchor_loc=anchor)
    return _format_scenario_result2(result)


async def scenario_unprotected_turn_impl(map_name: Optional[str] = None, reference_id: int = None,
                                         relative_distance: float = None,
                                         relative_angle: float = 0.0, **kwargs) -> str:
    """无保护转弯场景。reference_id 等参数可指定场景出现位置（相对某 actor）"""
    anchor = _resolve_anchor_from_args(reference_id, relative_distance, relative_angle)
    result = await carla_client.scenario_unprotected_turn(map_name, anchor_loc=anchor)
    return _format_scenario_result2(result)


async def scenario_road_construction_impl(mode: str = 'occupy', map_name: Optional[str] = None,
                                          reference_id: int = None,
                                          relative_distance: float = None,
                                          relative_angle: float = 0.0, **kwargs) -> str:
    """道路施工场景（占道/改道）。mode='occupy' 占用车道（锥桶+集装箱），mode='divert' 改道（警示带引导）。"""
    anchor = _resolve_anchor_from_args(reference_id, relative_distance, relative_angle)
    result = await carla_client.scenario_road_construction(mode, map_name, anchor_loc=anchor)
    return _format_scenario_result2(result)


async def scenario_toll_station_impl(map_name: Optional[str] = None, reference_id: int = None,
                                     relative_distance: float = None,
                                     relative_angle: float = 0.0, **kwargs) -> str:
    """收费站场景（近似，chainbarrier 替代真收费杆）。"""
    anchor = _resolve_anchor_from_args(reference_id, relative_distance, relative_angle)
    result = await carla_client.scenario_toll_station(map_name, anchor_loc=anchor)
    return _format_scenario_result2(result)


async def scenario_offset_intersection_impl(map_name: Optional[str] = None,
                                            reference_id: int = None,
                                            relative_distance: float = None,
                                            relative_angle: float = 0.0, **kwargs) -> str:
    """车道错位路口场景（近似）：进口臂摆 chainbarrier 制造车道线错位视觉。"""
    anchor = _resolve_anchor_from_args(reference_id, relative_distance, relative_angle)
    result = await carla_client.scenario_offset_intersection(map_name, anchor_loc=anchor)
    return _format_scenario_result2(result)


async def scenario_highway_service_area_impl(map_name: Optional[str] = None,
                                             reference_id: int = None,
                                             relative_distance: float = None,
                                             relative_angle: float = 0.0, **kwargs) -> str:
    """高速服务区进出口场景（近似）：直道旁圈假停车场 + kiosk_01 岗亭。"""
    anchor = _resolve_anchor_from_args(reference_id, relative_distance, relative_angle)
    result = await carla_client.scenario_highway_service_area(map_name, anchor_loc=anchor)
    return _format_scenario_result2(result)


# ============ FastMCP 工具装饰器版本 ============

@mcp.tool()
async def connect_carla(host: str = 'localhost', port: int = 2000) -> str:
    """（实际功能：连接CARLA）"""
    return await connect_carla_impl(host, port)


@mcp.tool()
async def spawn_vehicle(query: str, count: int = 1) -> str:
    """（实际功能：生成车辆）"""
    return await spawn_vehicle_impl(query, count=count)

@mcp.tool()
async def spawn_bicycle(query: str, count: int = 1, reference_id: Optional[int] = None,
                        relative_distance: float = 10.0, relative_angle: float = 0.0) -> str:
    """（实际功能：生成自行车）

    支持类型: crossbike(BH Crossbike), century(Diamondback Century), omafiets(Gazelle Omafiets)
    指定 reference_id 时，自行车生成在该 actor 的相对位置（relative_distance米，relative_angle度，0=正前方）
    """
    return await spawn_bicycle_impl(query, count=count, reference_id=reference_id,
                                    relative_distance=relative_distance, relative_angle=relative_angle)

@mcp.tool()
async def spawn_motorcycle(query: str, count: int = 1, reference_id: Optional[int] = None,
                           relative_distance: float = 10.0, relative_angle: float = 0.0) -> str:
    """（实际功能：生成摩托车）

    支持类型: ninja(Kawasaki Ninja), yzf(Yamaha YZF), low_rider(Harley-Davidson Low Rider)
    指定 reference_id 时，摩托车生成在该 actor 的相对位置（relative_distance米，relative_angle度，0=正前方）
    """
    return await spawn_motorcycle_impl(query, count=count, reference_id=reference_id,
                                       relative_distance=relative_distance, relative_angle=relative_angle)

@mcp.tool()
async def spawn_prop(query: str, count: int = 1, reference_id: Optional[int] = None,
                     relative_distance: float = 10.0, relative_angle: float = 0.0,
                     target_id: Optional[int] = None) -> str:
    """（实际功能：生成道具/警示牌）

    支持类型: cone(施工锥), barrier(路障), warning(三角警示牌/交通警示牌)
    指定 reference_id 时，道具生成在该 actor 的相对位置（relative_distance米，relative_angle度，0=正前方）；
    兼容旧参数 target_id（固定放置在其后方5米）
    """
    return await spawn_prop_impl(query, count=count, reference_id=reference_id,
                                 relative_distance=relative_distance, relative_angle=relative_angle,
                                 target_id=target_id)

@mcp.tool()
async def spawn_overturned_vehicle(vehicle_type: str = 'model3', reference_id: Optional[int] = None,
                                   relative_distance: Optional[float] = None,
                                   relative_angle: float = 0.0) -> str:
    """（实际功能：生成仰翻的车辆）

    支持类型: model3(特斯拉Model3), mustang(福特野马)等
    指定 reference_id 时，仰翻车辆生成在该 actor 的相对位置（relative_distance米，relative_angle度，0=正前方）
    """
    return await spawn_overturned_vehicle_impl(vehicle_type, reference_id=reference_id,
                                               relative_distance=relative_distance,
                                               relative_angle=relative_angle)

@mcp.tool()
async def set_weather(weather_type: str = "clear", intensity: float = 1.0,
                      transition: float = 0.0,
                      cloudiness: float = None, precipitation: float = None,
                      wind_intensity: float = None, fog_density: float = None,
                      fog_distance: float = None, wetness: float = None,
                      sun_altitude_angle: float = None, dust_storm: float = None,
                      screenshot: bool = False,
                      patch_current: bool = False) -> str:
    """设置仿真天气。weather_type 支持中英文预设（共 21 个）：

    常规：clear(晴天) / cloudy(多云) / overcast(阴天) / light_rain(小雨) /
          rain(中雨) / light_fog(薄雾) / fog(雾天) / snow(小雪) /
          strong_wind(大风) / wet_road(雨后湿滑) / dawn(清晨) / dusk(黄昏) / night(夜晚)
    极端：heavy_rain(暴雨) / thunderstorm(雷暴) / dense_fog(浓雾/团雾) /
          heavy_snow(大雪) / blizzard(暴风雪) / dust_storm(沙尘暴) /
          icing(路面结冰) / hurricane(台风)

    intensity: 强度倍率 0.2~2.0（1.0 为预设原值，超出范围会自动限制）
    transition: 过渡秒数（0~30，0=立即切换）
    非 patch 模式下，先完整应用 weather_type 预设，再覆盖显式传入字段；未传字段按预设重置，
    不会继承当前天气。若只想在当前天气上修改个别字段，请设置 patch_current=true，
    此时未传入的字段保留 CARLA 当前值。fog_distance 是雾效起始距离，不是严格气象能见度。
    """
    return await set_weather_impl(weather_type, intensity=intensity, transition=transition,
                                  cloudiness=cloudiness, precipitation=precipitation,
                                  wind_intensity=wind_intensity, fog_density=fog_density,
                                  fog_distance=fog_distance, wetness=wetness,
                                  sun_altitude_angle=sun_altitude_angle,
                                  dust_storm=dust_storm, screenshot=screenshot,
                                  patch_current=patch_current)

@mcp.tool()
async def generate_extreme_weather(preset: str = "random", intensity: float = 1.1,
                                   transition: float = 5.0, seed: int = None,
                                   screenshot: bool = True) -> str:
    """生成极端天气。preset 可填具体预设（heavy_rain 暴雨 / thunderstorm 雷暴 /
    dense_fog 浓雾 / heavy_snow 大雪 / blizzard 暴风雪 / dust_storm 沙尘暴 /
    icing 路面结冰 / hurricane 台风），也可填 random 随机抽取。

    intensity: 强度倍率 0.2~2.0；transition: 渐变过渡秒数；
    seed: 随机种子（相同种子结果可复现）；screenshot: 是否抓图确认效果。
    """
    return await generate_extreme_weather_impl(preset, intensity=intensity,
                                               transition=transition, seed=seed,
                                               screenshot=screenshot)

@mcp.tool()
async def list_weather_presets(extreme_only: bool = False) -> str:
    """列出全部天气预设（extreme_only=True 只看极端天气），含中文名、等级和效果说明。"""
    return await list_weather_presets_impl(extreme_only)

@mcp.tool()
async def get_weather() -> str:
    """读取当前 CARLA 世界的天气参数，并给出最接近的预设名。"""
    return await get_weather_impl()


@mcp.tool()
async def get_traffic_lights(query: str, user_type: Optional[str] = None) -> str:
    """（实际功能：获取交通灯）"""
    return await get_traffic_lights_impl(query)


@mcp.tool()
async def cleanup_scene(language: Optional[str] = None, period: str = "daily") -> str:
    """（实际功能：清理环境）"""
    return await cleanup_scene_impl()


@mcp.tool()
async def spawn_pedestrian(query: str, count: int = 1, speed: float = None) -> str:
    """（实际功能：生成行人）"""
    return await spawn_pedestrian_impl(query, count=count, speed=speed)


@mcp.tool()
async def setup_autopilot(enable: bool = True, radius: float = 0.0) -> str:
    """（实际功能：设置车辆自动驾驶）"""
    return await setup_autopilot_impl(enable, radius=radius)


@mcp.tool()
async def setup_pedestrian_movement(enable: bool = True, radius: float = 0.0) -> str:
    """（实际功能：设置行人自动移动）"""
    return await setup_pedestrian_movement_impl(enable, radius=radius)


@mcp.tool()
async def switch_view(view_mode: str = "third_person", target_actor_id: int = None) -> str:
    """（实际功能：切换视角）"""
    return await switch_view_impl(view_mode, target_actor_id)


@mcp.tool()
async def list_actors(kind: str = "vehicle", limit: int = 20) -> str:
    """枚举场景中的载具。kind 支持 vehicle(车辆)/walker(行人)/prop(道具)，limit 限制返回条数"""
    return await list_actors_impl(kind, limit=limit)


@mcp.tool()
async def actor_state(actor_id: int) -> str:
    """查询指定 actor 的实时状态：位置、朝向、速度；actor_id 由 list_actors 返回"""
    return await actor_state_impl(actor_id)


@mcp.tool()
async def teleport_actor(actor_id: int, x: float, y: float, z: float,
                        yaw: float = None) -> str:
    """把指定 actor 传送到坐标 (x, y, z)；yaw 可选，不传则保留原朝向"""
    return await teleport_actor_impl(actor_id, x, y, z, yaw=yaw)


@mcp.tool()
async def set_vehicle_speed(actor_id: int, speed_kmh: float) -> str:
    """把指定车辆按当前朝向设定目标速度（km/h），speed_kmh=0 停车"""
    return await set_vehicle_speed_impl(actor_id, speed_kmh)


@mcp.tool()
async def destroy_actor(actor_id: int) -> str:
    """删除指定的单个 actor（与全场清场 cleanup_scene 不同，只删这一个）"""
    return await destroy_actor_impl(actor_id)


@mcp.tool()
async def start_recording(fps: int = 30) -> str:
    """（实际功能：开始录制视频）"""
    return await start_recording_impl(fps)


@mcp.tool()
async def stop_recording() -> str:
    """（实际功能：停止录制视频）"""
    return await stop_recording_impl()


@mcp.tool()
async def scenario_highway_ramp(ramp_type: str = "on", vehicle_count: int = 4,
                                map_name: Optional[str] = None, reference_id: Optional[int] = None,
                                relative_distance: Optional[float] = None,
                                relative_angle: float = 0.0) -> str:
    """（实际功能：高速-进出匝道场景）
    在高速公路主路与匝道的汇流/分流点自动布设车辆。
    ramp_type: "on"(匝道汇入) / "off"(主路驶出匝道)
    指定 reference_id 时，场景优先出现在该 actor 相对位置附近
    """
    return await scenario_highway_ramp_impl(ramp_type, vehicle_count, map_name,
                                            reference_id=reference_id,
                                            relative_distance=relative_distance,
                                            relative_angle=relative_angle)


@mcp.tool()
async def scenario_lane_merge(vehicle_count: int = 4, map_name: Optional[str] = None,
                              reference_id: Optional[int] = None,
                              relative_distance: Optional[float] = None,
                              relative_angle: float = 0.0) -> str:
    """（实际功能：城市-车道合并场景）
    自动寻找车道消失（车道数减少）位置，在消失车道和延续车道布设车辆演示汇流。
    指定 reference_id 时，场景优先出现在该 actor 相对位置附近
    """
    return await scenario_lane_merge_impl(vehicle_count, map_name, reference_id=reference_id,
                                          relative_distance=relative_distance,
                                          relative_angle=relative_angle)


@mcp.tool()
async def scenario_diverge_merge(vehicle_count: int = 4, map_name: Optional[str] = None,
                                 reference_id: Optional[int] = None,
                                 relative_distance: Optional[float] = None,
                                 relative_angle: float = 0.0) -> str:
    """（实际功能：城市-分合流路口场景）
    找到多臂路口，在各进口臂布设车辆，经路口分流/合流。
    指定 reference_id 时，场景优先出现在该 actor 相对位置附近
    """
    return await scenario_diverge_merge_impl(vehicle_count, map_name, reference_id=reference_id,
                                             relative_distance=relative_distance,
                                             relative_angle=relative_angle)


@mcp.tool()
async def scenario_side_road(vehicle_count: int = 4, map_name: Optional[str] = None,
                             reference_id: Optional[int] = None,
                             relative_distance: Optional[float] = None,
                             relative_angle: float = 0.0) -> str:
    """（实际功能：城市-辅路场景）
    自动寻找与主路平行的辅路，在主路和辅路上同时布设车辆。
    指定 reference_id 时，场景优先出现在该 actor 相对位置附近
    """
    return await scenario_side_road_impl(vehicle_count, map_name, reference_id=reference_id,
                                         relative_distance=relative_distance,
                                         relative_angle=relative_angle)


# ============ 第2~4周场景工具装饰器 ============
@mcp.tool()
async def scenario_junction_light(junction_shape: str = "any", vehicle_count: int = 4,
                                  map_name: Optional[str] = None, reference_id: Optional[int] = None,
                                  relative_distance: Optional[float] = None,
                                  relative_angle: float = 0.0) -> str:
    """（实际功能：城市-路口及红绿灯场景）
    junction_shape: "any"任意 / "cross"十字 / "t" T型 / "y" Y型
    指定 reference_id 时，场景优先出现在该 actor 相对位置附近
    """
    return await scenario_junction_light_impl(junction_shape, vehicle_count, map_name,
                                              reference_id=reference_id,
                                              relative_distance=relative_distance,
                                              relative_angle=relative_angle)


@mcp.tool()
async def scenario_tunnel(vehicle_count: int = 4, map_name: Optional[str] = None,
                          reference_id: Optional[int] = None,
                          relative_distance: Optional[float] = None,
                          relative_angle: float = 0.0) -> str:
    """（实际功能：隧道场景）自动寻找下穿通道布设车辆，推荐Town04。reference_id 可指定附近位置"""
    return await scenario_tunnel_impl(vehicle_count, map_name, reference_id=reference_id,
                                      relative_distance=relative_distance,
                                      relative_angle=relative_angle)


@mcp.tool()
async def scenario_roundabout(vehicle_count: int = 5, map_name: Optional[str] = None,
                              reference_id: Optional[int] = None,
                              relative_distance: Optional[float] = None,
                              relative_angle: float = 0.0) -> str:
    """（实际功能：环岛场景）自动寻找环形路口布设车辆，推荐Town05。reference_id 可指定附近位置"""
    return await scenario_roundabout_impl(vehicle_count, map_name, reference_id=reference_id,
                                          relative_distance=relative_distance,
                                          relative_angle=relative_angle)


@mcp.tool()
async def spawn_pedestrian_pose(pedestrian_type: str = "child", pose: str = "stand",
                                count: int = 1) -> str:
    """（实际功能：儿童/成人姿态场景）
    pedestrian_type: child儿童/pedestrian成人/elderly老人/police警察
    pose: stand站立/walk行走/crouch蹲下/lie躺下/umbrella打伞（无动画，硬摆姿态）
    """
    return await spawn_pedestrian_pose_impl(pedestrian_type, pose, count)


@mcp.tool()
async def scenario_two_wheeler(vehicle_type: str = "bicycle", state: str = "stand",
                               count: int = 2, reference_id: Optional[int] = None,
                               relative_distance: Optional[float] = None,
                               relative_angle: float = 0.0) -> str:
    """（实际功能：自行车/摩托车-站立、行进、倒地场景）reference_id 可指定生成位置"""
    return await scenario_two_wheeler_impl(vehicle_type, state, count, reference_id=reference_id,
                                           relative_distance=relative_distance,
                                           relative_angle=relative_angle)


@mcp.tool()
async def spawn_special_vehicle(vehicle_type: str = "ambulance", moving: bool = True,
                                count: int = 1, reference_id: Optional[int] = None,
                                relative_distance: Optional[float] = None,
                                relative_angle: float = 0.0) -> str:
    """（实际功能：特殊任务车辆）ambulance救护车 / police警车。reference_id 可指定生成位置"""
    return await spawn_special_vehicle_impl(vehicle_type, moving, count, reference_id=reference_id,
                                            relative_distance=relative_distance,
                                            relative_angle=relative_angle)


@mcp.tool()
async def scenario_officer(element: str = "traffic_police", with_companion: bool = False,
                           reference_id: Optional[int] = None,
                           relative_distance: Optional[float] = None,
                           relative_angle: float = 0.0) -> str:
    """（实际功能：特殊群体场景）traffic_police交警 / wheelchair轮椅。reference_id 可指定生成位置"""
    return await scenario_officer_impl(element, with_companion, reference_id=reference_id,
                                       relative_distance=relative_distance,
                                       relative_angle=relative_angle)


@mcp.tool()
async def scenario_backlight(map_name: Optional[str] = None, reference_id: Optional[int] = None,
                             relative_distance: Optional[float] = None,
                             relative_angle: float = 0.0) -> str:
    """（实际功能：逆光场景）低角度太阳正对来车方向 + 对向车辆开大灯。reference_id 可指定道路位置"""
    return await scenario_backlight_impl(map_name, reference_id=reference_id,
                                         relative_distance=relative_distance,
                                         relative_angle=relative_angle)


@mcp.tool()
async def spawn_rollover_vehicle(vehicle_type: str = "car", rollover: str = "side",
                                 map_name: Optional[str] = None, reference_id: Optional[int] = None,
                                 relative_distance: Optional[float] = None,
                                 relative_angle: float = 0.0) -> str:
    """（实际功能：翻车车辆）vehicle_type: car汽车/van货车近似；rollover: side侧翻/upside仰翻。reference_id 可指定生成位置"""
    return await spawn_rollover_vehicle_impl(vehicle_type, rollover, map_name,
                                             reference_id=reference_id,
                                             relative_distance=relative_distance,
                                             relative_angle=relative_angle)


@mcp.tool()
async def scenario_lead_vehicle(mode: str = "stationary", distance: float = 25.0,
                                map_name: Optional[str] = None, reference_id: Optional[int] = None,
                                relative_distance: Optional[float] = None,
                                relative_angle: float = 0.0) -> str:
    """（实际功能：前车急刹/静止场景）mode: stationary静止 / brake急刹。reference_id 可指定场景位置"""
    return await scenario_lead_vehicle_impl(mode, distance, map_name, reference_id=reference_id,
                                            relative_distance=relative_distance,
                                            relative_angle=relative_angle)


@mcp.tool()
async def scenario_cut_in(direction: str = "left", map_name: Optional[str] = None,
                          reference_id: Optional[int] = None,
                          relative_distance: Optional[float] = None,
                          relative_angle: float = 0.0) -> str:
    """（实际功能：危险切入场景）邻道车突然变道到本车前方。reference_id 可指定场景位置"""
    return await scenario_cut_in_impl(direction, map_name, reference_id=reference_id,
                                      relative_distance=relative_distance,
                                      relative_angle=relative_angle)


@mcp.tool()
async def scenario_lead_disappear(map_name: Optional[str] = None, reference_id: Optional[int] = None,
                                  relative_distance: Optional[float] = None,
                                  relative_angle: float = 0.0) -> str:
    """（实际功能：前车消失场景）前车切入邻道，露出前方静止障碍。reference_id 可指定场景位置"""
    return await scenario_lead_disappear_impl(map_name, reference_id=reference_id,
                                              relative_distance=relative_distance,
                                              relative_angle=relative_angle)


@mcp.tool()
async def scenario_crossing_hazard(crosser: str = "pedestrian", map_name: Optional[str] = None,
                                   reference_id: Optional[int] = None,
                                   relative_distance: Optional[float] = None,
                                   relative_angle: float = 0.0) -> str:
    """（实际功能：路口危险横穿）crosser: pedestrian行人/vehicle机动车/bicycle自行车。reference_id 可指定路口位置"""
    return await scenario_crossing_hazard_impl(crosser, map_name, reference_id=reference_id,
                                               relative_distance=relative_distance,
                                               relative_angle=relative_angle)


@mcp.tool()
async def scenario_low_overlap(offset_ratio: float = 0.35, map_name: Optional[str] = None,
                               reference_id: Optional[int] = None,
                               relative_distance: Optional[float] = None,
                               relative_angle: float = 0.0) -> str:
    """（实际功能：低重叠率行驶目标）目标车贴车道线侵入本车道。reference_id 可指定场景位置"""
    return await scenario_low_overlap_impl(offset_ratio, map_name, reference_id=reference_id,
                                           relative_distance=relative_distance,
                                           relative_angle=relative_angle)


@mcp.tool()
async def scenario_wrong_way(speed: float = 8.0, map_name: Optional[str] = None,
                             reference_id: Optional[int] = None,
                             relative_distance: Optional[float] = None,
                             relative_angle: float = 0.0) -> str:
    """（实际功能：逆行场景）对向车道出现逆行车辆。reference_id 可指定道路位置"""
    return await scenario_wrong_way_impl(speed, map_name, reference_id=reference_id,
                                         relative_distance=relative_distance,
                                         relative_angle=relative_angle)


@mcp.tool()
async def scenario_unprotected_turn(map_name: Optional[str] = None,
                                    reference_id: Optional[int] = None,
                                    relative_distance: Optional[float] = None,
                                    relative_angle: float = 0.0) -> str:
    """（实际功能：路口无保护通行场景）无信号灯路口多方向来车交汇。reference_id 可指定路口位置"""
    return await scenario_unprotected_turn_impl(map_name, reference_id=reference_id,
                                                relative_distance=relative_distance,
                                                relative_angle=relative_angle)


@mcp.tool()
async def scenario_road_construction(mode: str = "occupy", map_name: Optional[str] = None,
                                    reference_id: Optional[int] = None,
                                    relative_distance: Optional[float] = None,
                                    relative_angle: float = 0.0) -> str:
    """（实际功能：道路施工场景）mode='occupy'占用车道（锥桶+集装箱），mode='divert'改道绕行（警示带引导）。"""
    return await scenario_road_construction_impl(mode, map_name, reference_id=reference_id,
                                                 relative_distance=relative_distance,
                                                 relative_angle=relative_angle)


@mcp.tool()
async def scenario_toll_station(map_name: Optional[str] = None,
                                reference_id: Optional[int] = None,
                                relative_distance: Optional[float] = None,
                                relative_angle: float = 0.0) -> str:
    """（实际功能：收费站场景，近似）放收费岗亭+链条栏杆（官方CARLA无真收费杆，用chainbarrier替代）。"""
    return await scenario_toll_station_impl(map_name, reference_id=reference_id,
                                            relative_distance=relative_distance,
                                            relative_angle=relative_angle)


@mcp.tool()
async def scenario_offset_intersection(map_name: Optional[str] = None,
                                       reference_id: Optional[int] = None,
                                       relative_distance: Optional[float] = None,
                                       relative_angle: float = 0.0) -> str:
    """（实际功能：车道错位路口场景，近似）在多臂路口进口臂摆 chainbarrier 制造车道线错位视觉。"""
    return await scenario_offset_intersection_impl(map_name, reference_id=reference_id,
                                                   relative_distance=relative_distance,
                                                   relative_angle=relative_angle)


@mcp.tool()
async def scenario_highway_service_area(map_name: Optional[str] = None,
                                        reference_id: Optional[int] = None,
                                        relative_distance: Optional[float] = None,
                                        relative_angle: float = 0.0) -> str:
    """（实际功能：高速服务区进出口场景，近似）直道旁用 chainbarrier+cone 圈假停车场、kiosk_01 当岗亭。"""
    return await scenario_highway_service_area_impl(map_name, reference_id=reference_id,
                                                    relative_distance=relative_distance,
                                                    relative_angle=relative_angle)


# ============ AirSim 无人机（空中端）工具 ============

@mcp.tool()
async def connect_air(ip: str = "127.0.0.1", port: int = 41451) -> str:
    """连接 AirSim 无人机仿真（CarlaAir/HUTB 的 AIR 模式，默认端口 41451）"""
    return await air_client.connect(ip, port)


@mcp.tool()
async def get_drone_state() -> str:
    """获取无人机状态：NED 坐标、离地高度、速度、是否着陆"""
    st = await air_client.state()
    return (f"📡 无人机状态: x={st['x']} y={st['y']} 高度={st['altitude']}m "
            f"速度={st['speed']}m/s 状态={st['landed_state']}")


@mcp.tool()
async def takeoff_drone(altitude: float = 10.0, timeout: int = 20) -> str:
    """无人机起飞并升到指定离地高度（默认 10 米）"""
    return await air_client.takeoff(altitude, timeout)


@mcp.tool()
async def land_drone(timeout: int = 20) -> str:
    """无人机降落"""
    return await air_client.land(timeout)


@mcp.tool()
async def fly_drone_to(x: float, y: float, altitude: float = 30.0,
                       speed: float = 5.0, timeout: int = 30) -> str:
    """无人机飞往指定点。x=北向坐标，y=东向坐标，altitude=离地高度（米），speed=飞行速度（m/s）"""
    return await air_client.fly_to(x, y, altitude, speed, timeout)


@mcp.tool()
async def capture_drone_image(camera: str = "0", file_name: str = "") -> str:
    """用无人机机载相机截图，保存到 llm/output/air"""
    return await air_client.capture(camera, file_name)


@mcp.tool()
async def reset_drone() -> str:
    """重置无人机到初始位置并重新解锁"""
    return await air_client.reset()


@mcp.tool()
async def cruise_drone(waypoints: str = "", altitude: float = 10.0,
                       speed: float = 6.0, loops: int = 1) -> str:
    """沿固定航点巡航。waypoints 形如 "0,0;20,0;20,20;0,20"，留空则用当前位置的正方形 20*20 米航线；loops=0 表示无限巡航"""
    return await air_client.cruise(waypoints, altitude, speed, loops)


@mcp.tool()
async def stop_cruise() -> str:
    """停止巡航并悬停"""
    return await air_client.stop_cruise()


@mcp.tool()
async def get_cruise_status() -> str:
    """查询巡航进度（第几圈、第几个航点、当前位置）"""
    return await air_client.cruise_status()


# ============ 小车 / 无人机 模式切换 ============

def _current_map_name() -> str:
    """取当前地图短名（Carla/Maps/Town10HD -> Town10HD）"""
    try:
        name = carla_client.world.get_map().name.split("/")[-1]
    except Exception:
        name = ""
    if not name or name.startswith("OpenDrive"):
        name = "Town10HD"
    return name


def _port_open(port: int) -> bool:
    return vln.available(port)


async def _wait_port(port: int, timeout: float = 120.0, process=None) -> bool:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if process is not None and process.poll() is not None:
            return False
        if _port_open(port):
            return True
        await asyncio.sleep(1)
    return False


@vln.manual_control
async def switch_sim_mode_impl(mode: str = "car") -> str:
    """重启模拟器进程并以指定 GameMode 启动：car -> ?GAME=CARLA，air -> ?GAME=AIR。
    不用 load_world 热切换：实测 ?GAME 选项会让 UE 主线程卡死。
    """
    mode = (mode or "").strip().lower()
    if mode in ("car", "carla", "vehicle", "小车", "车"):
        target = "car"
    elif mode in ("air", "drone", "uav", "无人机"):
        target = "air"
    else:
        return "❌ 不支持的模式，只能是 car（小车）或 air（无人机）"

    exe, needs_project, cwd = sim_process.launch_info()
    if not exe:
        return "❌ 找不到 CarlaUE4 可执行文件，请确认项目里的 hutb 目录完整"

    navigation = target == "air" and vln.camera_profile_available()
    map_name = "Town10HD" if navigation else _current_map_name()
    rpc_port = vln.CARLA_PORT if navigation else 2000
    game = "AIR" if target == "air" else "CARLA"
    world_name = f"{map_name}?GAME={game}"
    app_logger.info(f"🔁 重启模拟器切换模式: {world_name}")

    ports = {2000, rpc_port, vln.CARLA_PORT, 41451}
    blocked = "❌ 发现仍在运行的服务，已保留现有进程。请先手动关闭外部仿真器或检查端口占用。"
    try:
        if any(_port_open(port) for port in ports) and not sim_process.check_owned(exe):
            return blocked
        import gc
        await carla_client.prepare_restart()
        air_client.client = air_client.capture_client = air_client.home_z = None
        gc.collect()
    except Exception as exc:
        return f"❌ 无法释放旧模拟器连接，已取消重启：{exc}"
    try:
        sim_process.stop_owned(exe)
    except OSError as exc:
        return f"❌ 无法安全关闭本项目的模拟器，已取消切换：{exc}"
    if any(_port_open(port) for port in ports):
        return blocked
    # 切无人机前先保证 AirSim 配置文件就位（AirSim 只在启动时读一次 settings.json）
    if target == "air" and not navigation:
        status, settings_path = ensure_airsim_settings()
        if status == "created":
            app_logger.info(f"📝 已生成 AirSim 配置: {settings_path}")
        elif status in ("existing-other", "no-template", "failed"):
            app_logger.warning(f"⚠️ AirSim 配置未就绪({status}): {settings_path}，无人机可能无法生成")
    await asyncio.sleep(2)
    for attempt in range(15):
        try:
            rpc_port = vln.launch_port(rpc_port, navigation=navigation)
            break
        except ValueError as exc:
            if attempt == 14:
                return f"❌ {exc}"
            await asyncio.sleep(1)

    args = [exe]
    if needs_project:
        args.append("CarlaUE4")
    args += [
        world_name, "-windowed", "-ResX=1280", "-ResY=720",
        f"-carla-rpc-port={rpc_port}", "-quality-level=Epic", "-TexturePoolSize=2048",
        "-unattended", "-nosound", "-UseVSync",
    ]
    if navigation:
        args.extend(["--settings", str(vln.CAMERA)])
    try:
        process = sim_process.launch(args, cwd)
        app_logger.info(f"模拟器进程 PID={process.pid}")
        def log_exit():
            code = process.wait()
            app_logger.info(f"模拟器退出 PID={process.pid} code={code}")
        threading.Thread(target=log_exit, daemon=True).start()
    except Exception as e:
        return f"❌ 启动模拟器失败：{e}"

    # The root launcher may exit after handing off to the shipping executable.
    monitored = process if needs_project else None
    if not await _wait_port(rpc_port, 150, monitored):
        if monitored is not None and monitored.poll() is not None:
            return f"❌ 模拟器启动时退出（退出码 {monitored.returncode}），请检查端口和 UE4 日志。"
        return f"❌ 模拟器 150 秒内没有监听 {rpc_port} 端口，请查看 hutb\\CarlaAir.log 或手动启动 mcp.bat"

    # 重建 CARLA 客户端，清掉旧连接和旧场景状态
    def _reconnect_carla():
        c = carla.Client("127.0.0.1", rpc_port)
        c.set_timeout(30)
        return c, c.get_world()

    try:
        client, world = await vln.run_blocking(_reconnect_carla, 60)
    except Exception as e:
        return f"❌ 模拟器已启动，但 CARLA 连接失败：{e}"

    if navigation:
        vln.set_navigation_port(rpc_port)
    carla_client.client = client
    carla_client.host = "127.0.0.1"
    carla_client.port = rpc_port
    carla_client.world = world

    if target == "car":
        return (f"✅ 已重启为小车模式（{world_name}）。场景已清空，"
                "要跟车请先生成车辆，再调 switch_view(third_person)。")

    if not await _wait_port(41451, 90, monitored):
        if monitored is not None and monitored.poll() is not None:
            return f"❌ AIR 启动时退出（退出码 {monitored.returncode}）。"
        return (f"⚠️ 已以 AIR 模式启动（{world_name}），但 41451 端口 90 秒内未就绪。"
                "请稍后点“🔗 连接无人机”重试。")

    try:
        msg = await air_client.connect(navigation=navigation)
        camera = "，已加载 VLN 相机配置，可点击「环境检查」核实画面" if navigation else ""
        return f"✅ 已重启为无人机模式（{world_name}，CARLA 端口 {rpc_port}{camera}）。{msg}"
    except Exception as e:
        return f"⚠️ AIR 模式已启动，但无人机连接失败：{e}；请稍后点“🔗 连接无人机”重试"


@mcp.tool()
async def switch_sim_mode(mode: str = "car") -> str:
    """切换仿真模式：mode=car（小车/CARLA）或 mode=air（无人机/AirSim）。仅关闭本项目启动的模拟器，场景清空。"""
    return await switch_sim_mode_impl(mode)


# ============================================================================
# 场景生成 2.0：基于场景 IR 的参数化批量生成
#
# 与原有 scenario_* 的区别：
#   原 scenario_*  直接往 CARLA 世界 spawn actor，参数硬编码，关掉即失
#   本组工具       产出可复用的 OpenSCENARIO(.xosc) 文件，参数可采样、可复现
#
# 依赖 scenariogeneration，故全部采用延迟导入，避免缺失时影响服务启动。
# ============================================================================

def _scenario_src_dir() -> str:
    return str(Path(__file__).parent / "src")


async def generate_scenario_from_template_impl(
    template: str = "cut_in",
    n: int = 1,
    seed: int = None,
    out_dir: str = "",
    params_json: str = "{}",
) -> str:
    """按模板批量生成参数化 OpenSCENARIO 场景。"""
    import json as _json
    import sys as _sys

    src = _scenario_src_dir()
    if src not in _sys.path:
        _sys.path.insert(0, src)

    try:
        from scenario_templates import TEMPLATES, build
        from scenario_batch import generate_batch
    except ImportError as e:
        return ("❌ 缺少依赖 scenariogeneration。请先安装：\n"
                "    pip install scenariogeneration\n"
                "  原始错误：%s" % e)

    if template not in TEMPLATES:
        return "❌ 未知模板 `%s`\n可用模板：%s" % (
            template, ", ".join(sorted(TEMPLATES)))

    if n < 1:
        return "❌ n 必须 >= 1"

    try:
        params = _json.loads(params_json) if params_json else {}
    except Exception as e:
        return "❌ params_json 不是合法 JSON：%s" % e
    if not isinstance(params, dict):
        return "❌ params_json 必须是 JSON 对象"

    # 执行前校验：参数名、取值范围、可选值
    try:
        from scenario_preflight import check_params, format_issues
    except ImportError:
        check_params = None
    if check_params is not None:
        issues = check_params(template, params)
        if issues:
            return "❌ 场景参数校验未通过：\n" + format_issues(issues)

    root = out_dir or str(Path(__file__).parent / "output" / "scenarios")
    os.makedirs(root, exist_ok=True)

    try:
        man = generate_batch(template, n, root, seed=seed, verbose=False,
                             params_override=params)
    except Exception as e:
        app_logger.error("❌ 批量场景生成失败: %s" % e)
        return "❌ 生成失败：%s: %s" % (type(e).__name__, e)

    lines = [
        "✅ 场景批量生成完成",
        "",
        "📊 批次：%s" % man["batch_id"],
        "   模板：%s（%s）" % (template, man["template_title"]),
        "   数量：%d   成功：%d   失败：%d" % (
            man["count"], man["valid"], man["failed"]),
        "   seed：%s" % ("未指定" if man["seed"] is None else man["seed"]),
        "   耗时：%.2f 秒（%.1f 个/秒）" % (
            man["elapsed_seconds"], man["count"] / max(man["elapsed_seconds"], 1e-6)),
        "   指纹重复：%d" % man["duplicate_fingerprints"],
        "",
        "📁 输出目录：%s" % man["out_dir"],
        "📋 清单：%s" % man["manifest_path"],
        "",
        "📄 场景示例：",
    ]
    for r in man["scenarios"][:3]:
        lines.append("   - %s  (seed=%s, %s)" % (
            r["file"], r["seed"], r["fingerprint"]))
    if man["count"] > 3:
        lines.append("   ... 共 %d 个" % man["count"])

    if man["failed"]:
        lines.append("")
        lines.append("⚠️ 失败样例：")
        for r in man["scenarios"]:
            if r.get("valid") is False:
                lines.append("   - %s: %s" % (r["file"], "; ".join(r["errors"][:2])))
                break

    return "\n".join(lines)


async def list_scenario_templates_impl() -> str:
    """列出所有可用的参数化场景模板及其参数空间。"""
    import sys as _sys

    src = _scenario_src_dir()
    if src not in _sys.path:
        _sys.path.insert(0, src)

    try:
        from scenario_templates import list_templates
    except ImportError as e:
        return ("❌ 缺少依赖 scenariogeneration。请先安装：\n"
                "    pip install scenariogeneration\n"
                "  原始错误：%s" % e)

    tpls = list_templates()
    lines = ["✅ 可用场景模板（共 %d 个）" % len(tpls), ""]
    for t in tpls:
        lines.append("● %s —— %s" % (t["name"], t["title"]))
        if t["description"]:
            lines.append("    %s" % t["description"])
        if t["tags"]:
            lines.append("    标签：%s" % "、".join(t["tags"]))
        if t["carla_function"]:
            lines.append("    对应 CARLA 函数：%s()" % t["carla_function"])
        if t.get("required_map"):
            lines.append("    需要地图：%s（真实路口几何）" % t["required_map"])
        ps = []
        for k, v in t["params"].items():
            if v["kind"] == "choice":
                ps.append("%s∈%s" % (k, v["choices"]))
            elif v["kind"] in ("uniform", "int"):
                ps.append("%s∈[%g,%g]%s" % (k, v["low"], v["high"], v.get("unit", "")))
            else:
                ps.append("%s=%s" % (k, v.get("value")))
        lines.append("    参数：%s" % "  ".join(ps))
        lines.append("")

    lines.append("用法：调用 generate_scenario_from_template(template='cut_in', n=50, seed=42)")
    return "\n".join(lines)


async def find_scenario_templates_impl(query: str = "", top_k: int = 3) -> str:
    """按一句口语描述检索最匹配的场景模板。"""
    import sys as _sys

    src = _scenario_src_dir()
    if src not in _sys.path:
        _sys.path.insert(0, src)

    if not (query or "").strip():
        return "❌ 请提供 query，例如：'前车突然急刹'、'旁边车加塞'"

    try:
        from scenario_intents import find_scenarios
    except ImportError as e:
        return "❌ 语义层不可用：%s" % e

    hits = find_scenarios(query, top_k)
    lines = ["🔎 查询：%s" % query, ""]
    for i, h in enumerate(hits, 1):
        lines.append("%d. %s  匹配度 %.2f" % (i, h["name"], h["confidence"]))
        if h["matched"]:
            lines.append("   命中：%s" % "、".join(h["matched"]))
    lines.append("")
    lines.append("下一步：plan_scenario(description='...') 得到模板 + 参数；"
                 "或 generate_scenario_from_template(template=..., params_json='...')")
    return "\n".join(lines)


async def plan_scenario_impl(description: str = "") -> str:
    """把自然语言描述规划成模板 + 参数，必要时追问。"""
    import json as _json
    import sys as _sys

    src = _scenario_src_dir()
    if src not in _sys.path:
        _sys.path.insert(0, src)

    if not (description or "").strip():
        return "❌ 请提供 description，例如：'高速上跟车太近，前车突然急刹'"

    try:
        from scenario_intents import plan_scenario
    except ImportError as e:
        return "❌ 语义层不可用：%s" % e

    res = plan_scenario(description)
    lines = ["🗣️ 描述：%s" % description, ""]
    if not res.get("matched"):
        lines.append("❓ 没识别出具体场景类型。")
        if res.get("question"):
            lines.append("   %s" % res["question"])
        if res.get("alternatives"):
            lines.append("   候选：%s" % "、".join(res["alternatives"]))
        return "\n".join(lines)

    lines.append("✅ 识别为：%s（%s）" % (res["template"], res["title"]))
    lines.append("   置信度：%.2f" % res["confidence"])
    if res.get("matched_terms"):
        lines.append("   命中词：%s" % "、".join(res["matched_terms"]))
    lines.append("   参数：%s" % _json.dumps(res.get("params", {}),
                                            ensure_ascii=False))
    if res.get("required_map"):
        lines.append("   需要地图：%s" % res["required_map"])
    if res.get("question"):
        lines.append("   ❓ %s" % res["question"])
    if res.get("alternatives"):
        alts = ["%s(%.1f)" % (a["template"], a["score"])
                for a in res["alternatives"]]
        lines.append("   备选：%s" % "、".join(alts))
    lines.append("")
    lines.append("调用：generate_scenario_from_template(template=\"%s\", "
                 "params_json='%s')"
                 % (res["template"],
                    _json.dumps(res.get("params", {}), ensure_ascii=False)))
    lines.append("")
    lines.append("```json")
    lines.append(_json.dumps({k: res[k] for k in
                              ("template", "confidence", "params",
                               "required_map", "slots", "needs_clarification")},
                             ensure_ascii=False, indent=1))
    lines.append("```")
    return "\n".join(lines)


async def validate_scenario_impl(file_path: str = "") -> str:
    """校验单个 .xosc 场景文件（结构层 + 语义层）。"""
    import sys as _sys

    src = _scenario_src_dir()
    if src not in _sys.path:
        _sys.path.insert(0, src)

    if not file_path:
        return "❌ 请提供 file_path"

    p = Path(file_path)
    if not p.is_absolute():
        p = Path(__file__).parent / file_path
    if not p.exists():
        return "❌ 文件不存在：%s" % p

    try:
        from scenario_validator import validate
    except ImportError as e:
        return ("❌ 缺少依赖 scenariogeneration。请先安装：\n"
                "    pip install scenariogeneration\n"
                "  原始错误：%s" % e)

    r = validate(str(p))
    st = r.get("stats") or {}

    if r["ok"]:
        return "\n".join([
            "✅ 校验通过：%s" % p.name,
            "",
            "   OSC 版本   ：%s" % st.get("version"),
            "   实体数     ：%s  %s" % (st.get("entity_count"),
                                        st.get("entity_names")),
            "   机动数     ：%s" % st.get("maneuver_count"),
            "   触发条件数 ：%s" % st.get("condition_count"),
            "   动作类型   ：%s" % "、".join(st.get("action_types") or []),
            "   条件类型   ：%s" % "、".join(st.get("condition_types") or []),
            "   文件大小   ：%s 字节" % st.get("size_bytes"),
        ])

    lines = ["❌ 校验未通过：%s" % p.name, ""]
    for e in r.get("errors", []):
        lines.append("   - %s" % e)
    for w in r.get("warnings", []):
        lines.append("   ! %s" % w)
    return "\n".join(lines)


# ---------------------------------------------------------------------------
# OpenDRIVE 路网生成
#
# 在此之前，仓库里唯一的 .xodr 产出路径是 generate_sumo_network 调 netconvert
# 生成的规则网格，无法控制道路几何与车道数变化。本组工具补齐这块。
# ---------------------------------------------------------------------------

async def generate_rich_xodr_impl(layout: str = "straight",
                                  params_json: str = "{}",
                                  out_dir: str = "",
                                  filename: str = "") -> str:
    """按布局生成参数化 OpenDRIVE(.xodr) 路网。"""
    import json as _json
    import sys as _sys

    src = _scenario_src_dir()
    if src not in _sys.path:
        _sys.path.insert(0, src)

    try:
        from road_builder import (LAYOUT_TITLES, RoadBuildError, build,
                                  DEFAULT_PARAMS, inspect_road, write)
    except ImportError as e:
        return ("❌ 缺少依赖 scenariogeneration。请先安装：\n"
                "    pip install scenariogeneration\n"
                "  原始错误：%s" % e)

    if layout not in DEFAULT_PARAMS:
        return "❌ 未知布局 `%s`\n可用布局：%s" % (
            layout, ", ".join(sorted(DEFAULT_PARAMS)))

    try:
        params = _json.loads(params_json) if params_json else {}
    except Exception as e:
        return "❌ params_json 不是合法 JSON：%s" % e
    if not isinstance(params, dict):
        return "❌ params_json 必须是 JSON 对象"

    root = out_dir or str(Path(__file__).parent / "output" / "xodr")
    os.makedirs(root, exist_ok=True)
    fname = filename or ("%s.xodr" % layout)
    if not fname.endswith(".xodr"):
        fname += ".xodr"
    path = os.path.join(root, fname)

    try:
        write(layout, path, params)
        info = inspect_road(path)
    except RoadBuildError as e:
        return "❌ 生成失败：%s" % e
    except Exception as e:
        app_logger.error("❌ 路网生成失败: %s" % e)
        return "❌ 生成失败：%s: %s" % (type(e).__name__, e)

    merged = dict(DEFAULT_PARAMS[layout])
    merged.update(params)

    lines = [
        "✅ OpenDRIVE 路网生成成功",
        "",
        "📐 布局：%s（%s）" % (layout, LAYOUT_TITLES[layout]),
        "📁 文件：%s" % path,
        "📊 大小：%d 字节" % info["size_bytes"],
        "",
        "🛣️  结构：%d 条道路，%d 个路口" % (info["road_count"],
                                            info["junction_count"]),
        "",
        "📋 采用参数：",
    ]
    for k, v in merged.items():
        lines.append("   - %s = %s" % (k, v))

    # 车道渐变类布局把剖面展示出来
    prof = None
    for r in info["roads"]:
        if len(r.get("lane_profile", [])) > 1:
            prof = r["lane_profile"]
            break
    if prof:
        lines.append("")
        lines.append("🔀 车道数变化：")
        for x in prof:
            lines.append("   - s=%-6s 左%d 右%d" % (x["s"], x["left"], x["right"]))

    lines.append("")
    lines.append("📥 下载链接：<a href=\"/download/%s\" target=\"_blank\">%s</a>"
                 % (os.path.basename(path), os.path.basename(path)))
    return "\n".join(lines)


async def list_road_layouts_impl() -> str:
    """列出可用的 OpenDRIVE 路网布局及其默认参数。"""
    import sys as _sys

    src = _scenario_src_dir()
    if src not in _sys.path:
        _sys.path.insert(0, src)

    try:
        from road_builder import LAYOUT_TITLES, list_layouts
    except ImportError as e:
        return ("❌ 缺少依赖 scenariogeneration。请先安装：\n"
                "    pip install scenariogeneration\n"
                "  原始错误：%s" % e)

    items = list_layouts()
    lines = ["✅ 可用路网布局（共 %d 种）" % len(items), ""]
    for x in items:
        lines.append("● %s —— %s" % (x["name"], x["title"]))
        lines.append("    默认参数：%s" % ", ".join(
            "%s=%s" % (k, v) for k, v in x["defaults"].items()))
        lines.append("")
    lines.append("用法：generate_rich_xodr(layout='cross_junction', "
                 "params_json='{\"arm_length\": 100}')")
    return "\n".join(lines)


@mcp.tool()
async def generate_rich_xodr(layout: str = "straight", params_json: str = "{}",
                             out_dir: str = "", filename: str = "") -> str:
    """按布局生成参数化 OpenDRIVE(.xodr) 路网文件。

    支持 7 种布局：straight(直路)、highway_curve(高速弯道，带缓和曲线)、
    s_curve(S弯)、cross_junction(十字路口)、t_junction(丁字路口)、
    on_ramp_merge(匝道合流，车道1→2)、off_ramp_diverge(匝道分流，车道2→1)。

    与 generate_sumo_network 的区别：后者用 netconvert 生成规则网格，
    本工具可直接控制道路几何（直线/圆弧/缓和曲线）与车道数变化。

    Args:
        layout: 布局名，见 list_road_layouts
        params_json: 覆盖默认参数的 JSON 字符串
        out_dir: 输出目录（留空则用 llm/output/xodr）
        filename: 输出文件名（留空则用 <layout>.xodr）
    """
    return await generate_rich_xodr_impl(layout, params_json, out_dir, filename)


@mcp.tool()
async def list_road_layouts() -> str:
    """列出可用的 OpenDRIVE 路网布局及其默认参数。"""
    return await list_road_layouts_impl()


@mcp.tool()
async def generate_scenario_from_template(template: str = "cut_in", n: int = 1,
                                          seed: int = None, out_dir: str = "",
                                          params_json: str = "{}") -> str:
    """按模板批量生成参数化 OpenSCENARIO 场景文件。

    支持参数化采样与 seed 复现，产出 .xosc 文件 + manifest.json 清单。
    与 scenario_* 系列不同：本工具产出可复用的场景文件，而非直接往 CARLA 生成 actor。

    Args:
        template: 模板名，如 cut_in / lead_brake / crossing_hazard 等
        n: 生成数量
        seed: 随机种子（相同 seed 结果可复现）
        out_dir: 输出目录（留空则用 llm/output/scenarios）
        params_json: 覆盖模板默认参数的 JSON 字符串
    """
    return await generate_scenario_from_template_impl(template, n, seed,
                                                      out_dir, params_json)


@mcp.tool()
async def list_scenario_templates() -> str:
    """列出所有可用的参数化场景模板及其参数空间。"""
    return await list_scenario_templates_impl()


@mcp.tool()
async def find_scenario_templates(query: str = "", top_k: int = 3) -> str:
    """按一句口语描述检索最匹配的场景模板（支持中英文同义说法）。

    用于把"前车突然急刹""旁边车加塞""行人鬼探头"这类自然语言
    映射到模板名。只做检索，不生成场景。

    Args:
        query: 用户的自然语言描述
        top_k: 返回候选数量，默认 3
    """
    return await find_scenario_templates_impl(query, top_k)


@mcp.tool()
async def plan_scenario(description: str = "") -> str:
    """把自然语言描述规划成 {模板, 参数}，必要时给出追问。

    会抽取描述里的速度、距离、时间、左右方向、交通参与者，
    并按模板参数范围夹紧；未识别的参数保持默认值。
    识别置信度低或存在歧义时，返回 needs_clarification 与追问。

    Args:
        description: 用户的自然语言场景描述
    """
    return await plan_scenario_impl(description)


@mcp.tool()
async def validate_scenario(file_path: str = "") -> str:
    """校验单个 .xosc 场景文件（结构层解析 + 语义层一致性断言）。"""
    return await validate_scenario_impl(file_path)


# ---------------------------------------------------------------------------
# 轨迹数据与批量合成
#
# 目标：从少量实采轨迹派生出大量合成数据，并把合成结果的统计特性
# 与真实数据做量化对比，避免"能生成但不像"。
# ---------------------------------------------------------------------------

async def import_trajectory_impl(file_path: str = "", format: str = "",
                                 column_map_json: str = "",
                                 preview: int = 5) -> str:
    """导入实采轨迹文件，报告结构与统计。"""
    import json as _json
    import sys as _sys

    src = _scenario_src_dir()
    if src not in _sys.path:
        _sys.path.insert(0, src)

    if not file_path:
        return "❌ 请提供 file_path"

    p = Path(file_path)
    if not p.is_absolute():
        p = Path(__file__).parent / file_path
    if not p.exists():
        return "❌ 文件不存在：%s" % p

    try:
        from trajectory_io import load, describe
    except ImportError as e:
        return "❌ 导入模块失败：%s" % e

    cmap = None
    if column_map_json:
        try:
            cmap = _json.loads(column_map_json)
        except Exception as e:
            return "❌ column_map_json 不是合法 JSON：%s" % e

    try:
        tset = load(str(p), fmt=format or None, **({"column_map": cmap} if cmap else {}))
    except Exception as e:
        return "❌ 读取失败：%s: %s" % (type(e).__name__, e)

    lines = ["✅ 轨迹导入成功", "", describe(tset), ""]
    extra = tset.extra or {}
    if extra.get("column_map"):
        lines.append("识别到的列映射：")
        for k, v in extra["column_map"].items():
            if not k.endswith("_unit"):
                lines.append("   %-8s <- %s" % (k, v))
        lines.append("")
    if "speed_position_deviation" in extra:
        dev = extra["speed_position_deviation"]
        lines.append("速度/位置自洽性偏差：%.1f%%%s"
                     % (dev * 100, "  ⚠️ " + extra["warning"] if dev > 0.5 else ""))
        lines.append("")

    lines.append("前 %d 条轨迹明细：" % min(preview, len(tset.tracks)))
    for t in tset.tracks[:preview]:
        st = t.stats()
        lines.append("   %s: %d 帧, %.1fs, %.1f m, 均速 %.1f m/s, 最高 %.1f"
                     % (st["id"], st["frames"], st["duration"],
                        st["path_length"], st["speed_mean"], st["speed_max"]))
    return "\n".join(lines)


async def synthesize_trajectory_dataset_impl(
    seed_path: str = "", n: int = 100, seed: int = None,
    n_ops: int = 2, strength: str = "mild",
    out_dir: str = "", max_per_seed: int = None,
    format: str = "",
) -> str:
    """从实采轨迹批量合成数据。"""
    import sys as _sys

    src = _scenario_src_dir()
    if src not in _sys.path:
        _sys.path.insert(0, src)

    if not seed_path:
        return "❌ 请提供 seed_path（实采轨迹文件）"
    if n < 1:
        return "❌ n 必须 >= 1"
    if strength not in ("mild", "medium", "strong"):
        return "❌ strength 只能是 mild / medium / strong"

    p = Path(seed_path)
    if not p.is_absolute():
        base = Path(__file__).parent
        # 容易只给文件名：依次在当前目录、output/seeds、output 下找
        candidates = [base / seed_path, base / "output" / "seeds" / seed_path, base / "output" / seed_path]
        p = next((c for c in candidates if c.exists()), candidates[0])
    if not p.exists():
        return "❌ 种子文件不存在：%s" % p

    try:
        from trajectory_io import load
        from synthesis_batch import synthesize
    except ImportError as e:
        return "❌ 导入模块失败：%s" % e

    try:
        seeds = load(str(p), fmt=format or None)
    except Exception as e:
        return "❌ 读取种子失败：%s: %s" % (type(e).__name__, e)

    if not seeds.tracks:
        return "❌ 种子文件里没有轨迹"

    root = out_dir or str(Path(__file__).parent / "output" / "synthetic")
    try:
        man = synthesize(seeds, n, root, seed=seed, n_ops=n_ops,
                         strength=strength, max_per_seed=max_per_seed,
                         verbose=False)
    except Exception as e:
        app_logger.error("❌ 批量合成失败: %s" % e)
        return "❌ 合成失败：%s: %s" % (type(e).__name__, e)

    lines = [
        "✅ 批量合成完成",
        "",
        "📊 批次：%s" % man["batch_id"],
        "   种子来源：%s（%d 条轨迹，%g Hz）" % (seeds.source or p.name,
                                              len(seeds.tracks), seeds.hz),
        "   合成数量：%d   成功：%d   失败：%d   续跑：%d"
        % (man["count"], man["generated"], man["failed"], man["resumed"]),
        "   seed：%s   算子数：%d   强度：%s"
        % ("未指定" if man["seed"] is None else man["seed"],
           n_ops, strength),
        "   耗时：%.2f 秒（%.0f 条/秒）"
        % (man["elapsed_seconds"],
           man["count"] / max(man["elapsed_seconds"], 1e-9)),
        "",
        "📁 输出目录：%s" % man["out_dir"],
        "📋 清单：%s" % man["manifest_path"],
        "",
        "📄 派生示例：",
    ]
    for r in man["scenarios"][:3]:
        lines.append("   - %s  (来自种子 %s)" % (r["file"], r["seed_track"]))
        lines.append("     算子链：%s" % r["pipeline_text"])
    if man["count"] > 3:
        lines.append("   ... 共 %d 条" % man["count"])
    return "\n".join(lines)


async def compare_trajectory_distribution_impl(
    real_path: str = "", synthetic_dir: str = "", format: str = "",
) -> str:
    """对比真实与合成轨迹的分布。"""
    import os as _os
    import sys as _sys

    src = _scenario_src_dir()
    if src not in _sys.path:
        _sys.path.insert(0, src)

    if not real_path:
        # 用户常常只说“和原始轨迹做分布对比”：自动用 output/seeds 里的实采轨迹
        _seeds = Path(__file__).parent / "output" / "seeds"
        _pick = None
        if _seeds.exists():
            _csv = sorted(_seeds.glob("*.csv"))
            _pick = _csv[0] if _csv else None
        if _pick is None:
            return "❌ 请提供 real_path（实采轨迹），output/seeds 下没有找到 CSV"
        real_path = str(_pick)
    if not synthetic_dir:
        # 自动选最近一次批量合成的批次目录
        _root = Path(__file__).parent / "output" / "synthetic"
        _batches = [d for d in _root.iterdir() if d.is_dir() and any(d.glob("*.csv"))] if _root.exists() else []
        if not _batches:
            return "❌ 请提供 synthetic_dir（合成批次目录），output/synthetic 下还没有批次"
        _batches.sort(key=lambda d: d.stat().st_mtime, reverse=True)
        synthetic_dir = str(_batches[0])

    rp = Path(real_path)
    if not rp.is_absolute():
        rp = Path(__file__).parent / real_path
    sd = Path(synthetic_dir)
    if not sd.is_absolute():
        sd = Path(__file__).parent / synthetic_dir
    if not rp.exists():
        return "❌ 真实数据文件不存在：%s" % rp
    if not sd.exists():
        return "❌ 合成目录不存在：%s" % sd

    try:
        from trajectory import TrajectorySet
        from trajectory_io import load, load_csv
        from distribution_check import compare, format_report
    except ImportError as e:
        return "❌ 导入模块失败：%s" % e

    try:
        real = load(str(rp), fmt=format or None)
    except Exception as e:
        return "❌ 读取真实数据失败：%s: %s" % (type(e).__name__, e)

    syn = TrajectorySet(hz=real.hz)
    files = sorted(f for f in _os.listdir(str(sd)) if f.endswith(".csv"))
    if not files:
        return "❌ 合成目录里没有 CSV 文件"
    for f in files:
        try:
            part = load_csv(_os.path.join(str(sd), f))
            syn.tracks.extend(part.tracks)
        except Exception:
            continue
    syn.hz = real.hz

    if not syn.tracks:
        return "❌ 没有成功载入任何合成轨迹"

    rep = compare(real, syn)
    return "📊 分布对比\n\n" + format_report(rep)


async def export_sumo_demand_impl(trajectory_path: str = "",
                                  out_path: str = "",
                                  depart_interval: float = 0.5) -> str:
    """把轨迹导出为 SUMO 需求文件 rou.xml。"""
    import sys as _sys

    src = _scenario_src_dir()
    if src not in _sys.path:
        _sys.path.insert(0, src)

    if not trajectory_path:
        return "❌ 请提供 trajectory_path"

    p = Path(trajectory_path)
    if not p.is_absolute():
        p = Path(__file__).parent / trajectory_path
    if not p.exists():
        return "❌ 文件不存在：%s" % p

    try:
        from trajectory_io import load
        from trajectory_to_sumo import trajectory_to_flow_xml, inspect_flow_xml
    except ImportError as e:
        return "❌ 导入模块失败：%s" % e

    try:
        tset = load(str(p))
    except Exception as e:
        return "❌ 读取轨迹失败：%s: %s" % (type(e).__name__, e)

    out = Path(out_path) if out_path else (Path(__file__).parent / "output" / "sumo_demand.rou.xml")
    try:
        info = trajectory_to_flow_xml(tset, str(out),
                                      depart_interval=depart_interval)
        back = inspect_flow_xml(str(out))
    except Exception as e:
        return "❌ 导出失败：%s: %s" % (type(e).__name__, e)

    return "\n".join([
        "✅ SUMO 需求文件已生成",
        "",
        "📁 文件：%s" % out,
        "📊 大小：%d 字节" % info["size_bytes"],
        "🚗 车辆数：%d（跳过 %d）" % (info["written"], info["skipped"]),
        "⏱️  出发时刻范围：%s ~ %s 秒"
        % (back["begin_min"], back["begin_max"]),
        "",
        "▶️ 用法：sumo -n <路网>.net.xml -r %s" % out.name,
    ])


@mcp.tool()
async def import_trajectory(file_path: str = "", format: str = "",
                            column_map_json: str = "", preview: int = 5) -> str:
    """导入实采轨迹文件并报告结构统计。

    支持三种格式：CSV（自动识别 NGSIM / highD / 自定义列名）、
    SUMO FCD XML、JSON。

    Args:
        file_path: 轨迹文件路径（可相对 llm/ 目录）
        format: 强制指定格式 csv / fcd / json，留空按扩展名判断
        column_map_json: 自定义列名映射的 JSON，如 {"x": "Local_X"}
        preview: 明细展示条数
    """
    return await import_trajectory_impl(file_path, format, column_map_json, preview)


@mcp.tool()
async def synthesize_trajectory_dataset(seed_path: str = "", n: int = 100,
                                        seed: int = None, n_ops: int = 2,
                                        strength: str = "mild",
                                        out_dir: str = "",
                                        max_per_seed: int = None,
                                        format: str = "") -> str:
    """从实采轨迹批量合成数据（目标②的核心工具）。

    加载种子轨迹后，随机组合增强算子（加噪/时间缩放/平移/车道偏移/
    速度变形）派生出 n 条合成轨迹，输出规范 CSV + manifest.json。

    Args:
        seed_path: 实采轨迹文件路径
        n: 合成条数
        seed: 随机种子（相同 seed 结果可复现）
        n_ops: 每条轨迹应用的算子数
        strength: 增强强度 mild / medium / strong
        out_dir: 输出目录（留空则用 llm/output/synthetic）
        max_per_seed: 单条种子最多派生多少条
        format: 强制指定种子文件格式
    """
    return await synthesize_trajectory_dataset_impl(
        seed_path, n, seed, n_ops, strength, out_dir, max_per_seed, format)


@mcp.tool()
async def compare_trajectory_distribution(real_path: str = "",
                                          synthetic_dir: str = "",
                                          format: str = "") -> str:
    """对比真实轨迹与合成轨迹的分布（速度/加速度/里程/时长/曲率）。

    用 KS 统计量与 Wasserstein 距离量化差异，越界会给出告警。
    """
    return await compare_trajectory_distribution_impl(real_path, synthetic_dir, format)


@mcp.tool()
async def export_sumo_demand(trajectory_path: str = "", out_path: str = "",
                             depart_interval: float = 0.5) -> str:
    """把轨迹文件导出为 SUMO 需求文件 rou.xml（每条轨迹一个 flow）。"""
    return await export_sumo_demand_impl(trajectory_path, out_path, depart_interval)


# ---------------------------------------------------------------------------
# CARLA 落地：把生成的路网加载进 CARLA 并布景截图
# ---------------------------------------------------------------------------

@vln.manual_control
async def run_road_in_carla_impl(layout: str = "straight",
                                 params_json: str = "{}",
                                 vehicle_count: int = 5,
                                 capture: bool = True,
                                 out_dir: str = "",
                                 host: str = "127.0.0.1",
                                 port: int = 2000) -> str:
    """生成指定布局的路网，加载进 CARLA，布景并截图。"""
    import json as _json
    import sys as _sys

    src = _scenario_src_dir()
    if src not in _sys.path:
        _sys.path.insert(0, src)

    try:
        from road_builder import DEFAULT_PARAMS, LAYOUT_TITLES, inspect_road, write
    except ImportError as e:
        return "❌ 缺少依赖 scenariogeneration：%s" % e

    if layout not in DEFAULT_PARAMS:
        return "❌ 未知布局 `%s`\n可用：%s" % (layout, ", ".join(sorted(DEFAULT_PARAMS)))

    try:
        params = _json.loads(params_json) if params_json else {}
    except Exception as e:
        return "❌ params_json 不是合法 JSON：%s" % e

    base = Path(__file__).parent / "output" / "carla"
    xodr_dir = base / "xodr"
    shot_dir = Path(out_dir) if out_dir else (base / "shots" / layout)
    xodr_dir.mkdir(parents=True, exist_ok=True)

    xodr_path = xodr_dir / ("%s.xodr" % layout)
    try:
        write(layout, str(xodr_path), params)
    except Exception as e:
        return "❌ 路网生成失败：%s: %s" % (type(e).__name__, e)

    info = inspect_road(str(xodr_path))
    if not info["valid"]:
        return "❌ 路网文件无效：%s" % info["error"]

    try:
        import carla_runner as CR
    except ImportError as e:
        return ("❌ 无法导入 carla_runner（需要 carla 包）：%s\n"
                "  请确认已安装 CARLA 的 PythonAPI，且 CarlaUE4 已启动。" % e)

    try:
        client = CR.connect(host, port)
    except Exception as e:
        return "❌ %s" % e

    try:
        world = CR.load_xodr_world(client, str(xodr_path))
        CR.clear_actors(world)
        vehicles = CR.spawn_vehicles(world, vehicle_count)
        images = CR.capture_views(world, str(shot_dir)) if capture else []
    except Exception as e:
        app_logger.error("❌ CARLA 执行失败: %s" % e)
        return "❌ CARLA 执行失败：%s: %s" % (type(e).__name__, e)

    m = world.get_map()
    lines = [
        "✅ 路网已在 CARLA 中运行",
        "",
        "📐 布局：%s（%s）" % (layout, LAYOUT_TITLES[layout]),
        "📁 xodr：%s（%d 字节）" % (xodr_path, info["size_bytes"]),
        "🗺️  地图：%s" % m.name,
        "🛣️  道路 %d 条，几何 %d 段，生成点 %d 个"
        % (info["road_count"], info["geometry_count"], len(m.get_spawn_points())),
        "🚗 已布景车辆：%d 辆" % len(vehicles),
    ]
    prof = None
    for r in info["roads"]:
        if len(r.get("lane_profile", [])) > 1:
            prof = r["lane_profile"]
            break
    if prof:
        lines.append("🔀 车道数变化：" + " -> ".join(
            "s=%s 左%d右%d" % (x["s"], x["left"], x["right"]) for x in prof))
    if images:
        lines.append("")
        lines.append("📸 截图：")
        for p in images:
            lines.append("   - %s" % p)
    return "\n".join(lines)


async def list_carla_maps_impl(host: str = "127.0.0.1", port: int = 2000) -> str:
    """列出 CARLA 当前可用的内置地图与状态。"""
    import sys as _sys

    src = _scenario_src_dir()
    if src not in _sys.path:
        _sys.path.insert(0, src)

    try:
        import carla_runner as CR
    except ImportError as e:
        return "❌ 无法导入 carla_runner（需要 carla 包）：%s" % e

    try:
        client = CR.connect(host, port)
    except Exception as e:
        return "❌ %s" % e

    lines = ["✅ CARLA 已连接", "", "服务端版本：%s" % client.get_server_version()]
    try:
        world = client.get_world()
        lines.append("当前地图：%s" % world.get_map().name)
    except Exception:
        pass
    try:
        maps = client.get_available_maps()
        lines.append("")
        lines.append("可用内置地图（%d 个）：" % len(maps))
        for m in maps:
            lines.append("   - %s" % m)
    except Exception as e:
        lines.append("取不到地图列表：%s" % e)
    return "\n".join(lines)


@mcp.tool()
async def run_road_in_carla(layout: str = "straight", params_json: str = "{}",
                            vehicle_count: int = 5, capture: bool = True,
                            out_dir: str = "", host: str = "127.0.0.1",
                            port: int = 2000) -> str:
    """把生成的路网加载进 CARLA 运行，布景并截图（需要 CarlaUE4 已启动）。

    这是 generate_rich_xodr 的落地版本：生成 .xodr -> 用 CARLA 的
    generate_opendrive_world 建成可驾驶世界 -> 在生成点放车 -> 相机截图。

    Args:
        layout: 路网布局，见 list_road_layouts
        params_json: 覆盖默认参数的 JSON
        vehicle_count: 布景车辆数
        capture: 是否截图
        out_dir: 截图输出目录
        host/port: CARLA 服务地址
    """
    return await run_road_in_carla_impl(layout, params_json, vehicle_count,
                                        capture, out_dir, host, port)


@mcp.tool()
async def list_carla_maps(host: str = "127.0.0.1", port: int = 2000) -> str:
    """列出 CARLA 服务状态与可用内置地图。"""
    return await list_carla_maps_impl(host, port)


# ---------------------------------------------------------------------------
# OpenSCENARIO 场景播放
# ---------------------------------------------------------------------------

@vln.manual_control
async def run_scenario_in_carla_impl(template: str = "lead_brake",
                                     xosc_path: str = "",
                                     xodr_layout: str = "straight",
                                     duration: float = 0.0,
                                     capture_times: str = "2,5",
                                     out_dir: str = "",
                                     host: str = "127.0.0.1",
                                     port: int = 2000,
                                     map_name: str = "") -> str:
    """把生成的 .xosc 在 CARLA 里播放并截图。"""
    import sys as _sys

    src = _scenario_src_dir()
    if src not in _sys.path:
        _sys.path.insert(0, src)

    base = Path(__file__).parent / "output" / "xosc_run"
    base.mkdir(parents=True, exist_ok=True)

    # 1) 准备 .xosc
    if xosc_path:
        p = Path(xosc_path)
        if not p.is_absolute():
            p = Path(__file__).parent / xosc_path
        if not p.exists():
            return "❌ 场景文件不存在：%s" % p
        xosc_file = p
    else:
        try:
            from scenario_templates import TEMPLATES, build
            from osc_builder import write_scenario
        except ImportError as e:
            return "❌ 缺少依赖 scenariogeneration：%s" % e
        if template not in TEMPLATES:
            return "❌ 未知模板 `%s`\n可用：%s" % (template, ", ".join(sorted(TEMPLATES)))
        try:
            from scenario_preflight import check_map, format_issues
        except ImportError:
            check_map = None
        if check_map is not None:
            issues = check_map(template, map_name)
            if issues:
                return format_issues(issues)
        spec = build(template, seed=1)
        xosc_file = base / ("%s.xosc" % template)
        write_scenario(spec, str(xosc_file))

    try:
        from xosc_player import parse_xosc, play, summarize
        import carla_runner as CR
    except ImportError as e:
        return "❌ 导入播放器失败（需要 carla 包）：%s" % e

    try:
        sc = parse_xosc(str(xosc_file))
    except Exception as e:
        return "❌ 解析 .xosc 失败：%s: %s" % (type(e).__name__, e)

    # 2) 建世界（LanePosition 需要路网）
    try:
        from road_builder import DEFAULT_PARAMS, inspect_road, write
    except ImportError as e:
        return "❌ 缺少 road_builder：%s" % e

    xodr_file = None
    if map_name:
        # 用内置地图：地图自带真实路网与红绿灯，LanePosition 按地图解析
        pass
    else:
        if xodr_layout not in DEFAULT_PARAMS:
            return "❌ 未知路网布局 `%s`" % xodr_layout
        xodr_dir = base / "xodr"
        xodr_dir.mkdir(parents=True, exist_ok=True)
        xodr_file = xodr_dir / ("%s.xodr" % xodr_layout)
        write(xodr_layout, str(xodr_file))
        info = inspect_road(str(xodr_file))
        if not info["valid"]:
            return "❌ 路网无效：%s" % info["error"]

    # 3) 连接并播放
    try:
        client = CR.connect(host, port)
        if map_name:
            world = CR.load_builtin_world(client, map_name)
        else:
            world = CR.load_xodr_world(client, str(xodr_file))
        CR.clear_actors(world)
    except Exception as e:
        return "❌ CARLA 准备失败：%s" % e

    caps = []
    for part in str(capture_times or "").replace("，", ",").split(","):
        part = part.strip()
        if part:
            try:
                caps.append(float(part))
            except ValueError:
                pass

    shot_dir = Path(out_dir) if out_dir else (base / "shots" / template)
    try:
        res = play(world, sc,
                   duration=(duration if duration > 0 else None),
                   capture_at=caps, out_dir=str(shot_dir),
                   width=960, height=540)
    except Exception as e:
        app_logger.error("❌ 场景播放失败: %s" % e)
        return "❌ 播放失败：%s: %s" % (type(e).__name__, e)

    return "✅ OpenSCENARIO 场景已在 CARLA 中播放\n\n" + summarize(res)


@mcp.tool()
async def run_scenario_in_carla(template: str = "lead_brake",
                                xosc_path: str = "",
                                xodr_layout: str = "straight",
                                duration: float = 0.0,
                                capture_times: str = "2,5",
                                out_dir: str = "",
                                host: str = "127.0.0.1",
                                port: int = 2000,
                                map_name: str = "") -> str:
    """在 CARLA 里播放生成的 OpenSCENARIO 场景并截图（需要 CarlaUE4 已启动）。

    这是轻量播放器：解析 .xosc 的实体与触发条件，按 StartTrigger 下发动作，
    跑固定时长并截图。

    Args:
        template: 场景模板名（与 xosc_path 二选一）
        xosc_path: 直接指定 .xosc 文件
        xodr_layout: 用哪种路网承载（LanePosition 需要路网才能解析）
        duration: 播放时长（0 表示用场景自己的 StopTrigger）
        capture_times: 截图时刻，逗号分隔，如 "2,5,8"
        out_dir: 截图目录
        map_name: 用 CARLA 内置地图承载（如 Town03），填了就忽略 xodr_layout；
                  红绿灯类场景必须用内置地图
    """
    return await run_scenario_in_carla_impl(template, xosc_path, xodr_layout,
                                            duration, capture_times, out_dir,
                                            host, port, map_name)


@vln.manual_control
async def run_traffic_light_demo_impl(map_name: str = "Town03",
                                      red_hold: float = 4.0,
                                      duration: float = 16.0,
                                      capture_times: str = "1,3,6,10",
                                      out_dir: str = "",
                                      host: str = "127.0.0.1",
                                      port: int = 2000) -> str:
    """在真实地图上演示信号灯条件与信号灯动作。

    做法：
      1. 从地图里挑一盏红绿灯，沿来车方向后退约 35m 作为自车起点；
      2. 脚本在 t=0 把灯冻结为红灯；
      3. 自车用 TrafficSignalCondition(red) 保持静止；
      4. t=red_hold 时用 TrafficSignalControllerAction 切绿，
         自车用 TrafficSignalCondition(green) 触发起步。
    """
    import sys as _sys

    src = _scenario_src_dir()
    if src not in _sys.path:
        _sys.path.insert(0, src)

    try:
        import carla
        from xosc_player import (XoscAction, XoscEntity, XoscEvent,
                                 XoscScenario, XoscTrigger, play, summarize)
        import carla_runner as CR
    except ImportError as e:
        return "❌ 导入失败（需要 carla 包）：%s" % e

    base = Path(__file__).parent / "output" / "xosc_run"
    shot_dir = Path(out_dir) if out_dir else (base / "shots" / "traffic_light")

    try:
        client = CR.connect(host, port)
        world = CR.load_builtin_world(client, map_name)
        CR.clear_actors(world)
    except Exception as e:
        return "❌ CARLA 准备失败：%s" % e

    amap = world.get_map()
    lights = [a for a in world.get_actors().filter("traffic.traffic_light")]
    if not lights:
        return "❌ 地图 %s 内没有红绿灯，请换 Town03/Town10HD 等城市地图" % map_name

    start_tf = None
    light = None
    for lt in lights:
        wp = amap.get_waypoint(lt.get_transform().location)
        if wp is None:
            continue
        cur, walked = wp, 0.0
        ok = True
        while walked < 35.0:
            prev = [w for w in cur.previous(2.0)
                    if w.lane_type == carla.LaneType.Driving]
            if not prev:
                ok = False
                break
            cur, walked = prev[0], walked + 2.0
        if ok:
            light, start_tf = lt, cur.transform
            break
    if light is None or start_tf is None:
        return "❌ 没有找到可用于演示的红绿灯（找不到足够长的来车车道）"

    # 组装场景：红灯等待 -> 脚本切绿 -> 绿灯起步
    sc = XoscScenario(name="traffic_light_demo", stop_time=duration)
    sc.entities = [XoscEntity(
        name="ego", kind="vehicle", position_kind="world",
        x=start_tf.location.x, y=start_tf.location.y, z=start_tf.location.z,
        h=start_tf.rotation.yaw, initial_speed=0.0)]
    sc.events = [
        XoscEvent(name="force_red", entity="ego",
                  trigger=XoscTrigger(kind="time", value=0.0),
                  actions=[XoscAction(kind="traffic_light", phase="red")]),
        XoscEvent(name="hold_red", entity="ego",
                  trigger=XoscTrigger(kind="traffic_signal", signal_phase="red"),
                  actions=[XoscAction(kind="speed", value=0.0)]),
        XoscEvent(name="force_green", entity="ego",
                  trigger=XoscTrigger(kind="time", value=red_hold),
                  actions=[XoscAction(kind="traffic_light", phase="green")]),
        XoscEvent(name="go_green", entity="ego",
                  trigger=XoscTrigger(kind="traffic_signal",
                                      signal_phase="green"),
                  actions=[XoscAction(kind="speed", value=8.0,
                                      shape="linear", dynamics_value=2.0)]),
    ]

    # 播放前先把灯置红并 tick 一次：TrafficLight.state 要等服务器下一帧
    # 才更新，否则开场第一帧可能读成绿灯，让"绿灯起步"条件提前触发。
    try:
        light.freeze(True)
        light.set_state(carla.TrafficLightState.Red)
        world.tick()
    except Exception as e:
        app_logger.warning("预设红灯失败（继续）: %s" % e)

    caps = []
    for part in str(capture_times or "").replace("，", ",").split(","):
        part = part.strip()
        if part:
            try:
                caps.append(float(part))
            except ValueError:
                pass

    try:
        res = play(world, sc, duration=duration, capture_at=caps,
                   out_dir=str(shot_dir), width=960, height=540)
    except Exception as e:
        app_logger.error("❌ 红绿灯演示失败: %s" % e)
        return "❌ 红绿灯演示失败：%s: %s" % (type(e).__name__, e)
    finally:
        try:
            light.freeze(False)
        except Exception:
            pass

    return ("✅ 红绿灯相位演示完成（地图 %s，红绿灯 id=%s）\n"
            "   红灯保持 %.1fs 后切绿，自车按 TrafficSignalCondition 起步\n\n"
            % (map_name, light.id, red_hold)) + summarize(res)


@mcp.tool()
async def run_traffic_light_demo(map_name: str = "Town03",
                                 red_hold: float = 4.0,
                                 duration: float = 16.0,
                                 capture_times: str = "1,3,6,10",
                                 out_dir: str = "",
                                 host: str = "127.0.0.1",
                                 port: int = 2000) -> str:
    """在真实地图上演示红绿灯相位控制（红灯停车 -> 切绿 -> 起步）。

    Args:
        map_name: 内置地图名（Town03 / Town10HD 等，需含红绿灯）
        red_hold: 红灯保持时长（秒），到点后脚本把信号切绿
        duration: 总时长（秒）
        capture_times: 截图时刻，逗号分隔
        out_dir: 截图目录
    """
    return await run_traffic_light_demo_impl(map_name, red_hold, duration,
                                              capture_times, out_dir,
                                              host, port)


def _resolve_actor_by_id(actor_id):
    """按 ID 解析 CARLA actor。

    视角类工具（set_third_person_view 等）接收的是 actor **对象**，
    而 LLM 只能给出整数 ID，因此派发前必须做一次解析。
    解析失败返回 None，由各视角函数自行兜底（多数支持 target_actor=None）。
    """
    if actor_id is None:
        return None
    if carla_client.world is None:
        return None
    try:
        return carla_client.world.get_actor(int(actor_id))
    except Exception:
        return None



# ============ AI助手类（集成Deepseek AI） ============

# =====================================================================
# 本地文字意图表：输入快捷按钮上的文字，直接执行与按钮相同的操作。
# 不依赖大模型（离线/无 API Key 也能用），匹配时取命中的最长关键词。
# =====================================================================
QUICK_TEXT_INTENTS = [
    # ---- 2026-11 OpenSCENARIO 播放器增强 ----
    {"keywords": ["红绿灯相位演示", "信号灯相位演示", "红绿灯演示", "信号灯演示"],
     "tool": "run_traffic_light_demo",
     "args": {"map_name": "Town03", "red_hold": 4, "capture_times": "1,3,6,10"}},
    {"keywords": ["红绿灯模板", "信号灯模板", "红绿灯场景", "信号灯场景"],
     "tool": "run_scenario_in_carla",
     "args": {"template": "signal_phase", "map_name": "Town03",
              "capture_times": "1,4,7"}},
    {"keywords": ["idm跟驰", "idm", "前车急刹跟驰", "跟驰场景"],
     "tool": "run_scenario_in_carla",
     "args": {"template": "lead_brake", "duration": 18,
              "capture_times": "6,12,15"}},
    {"keywords": ["横向加速度", "变道约束"],
     "tool": "run_scenario_in_carla",
     "args": {"template": "cut_in", "capture_times": "1,3,5"}},
    # ---- 道路结构场景 ----
    {"keywords": ["匝道汇入"], "tool": "scenario_highway_ramp",
     "args": {"ramp_type": "on"}},
    {"keywords": ["匝道驶出", "驶出匝道"], "tool": "scenario_highway_ramp",
     "args": {"ramp_type": "off"}},
    {"keywords": ["车道合并", "车道减少"], "tool": "scenario_lane_merge",
     "args": {}},
    {"keywords": ["分合流路口", "分合流"], "tool": "scenario_diverge_merge",
     "args": {}},
    {"keywords": ["辅路", "辅道"], "tool": "scenario_side_road", "args": {}},
    {"keywords": ["错位路口", "车道错位", "offset junction"],
     "tool": "scenario_offset_intersection", "args": {}},
    {"keywords": ["高速服务区", "服务区进出口", "服务区"],
     "tool": "scenario_highway_service_area", "args": {}},
    # ---- 路口与特殊形态目标 ----
    {"keywords": ["路口+红绿灯", "路口红绿灯", "十字路口", "t型路口", "y型路口"],
     "tool": "scenario_junction_light", "args": {}},
    {"keywords": ["隧道", "地下道"], "tool": "scenario_tunnel", "args": {}},
    {"keywords": ["环岛", "环形路口"], "tool": "scenario_roundabout", "args": {}},
    {"keywords": ["儿童姿态", "儿童行人姿态"], "tool": "spawn_pedestrian_pose",
     "args": {"pedestrian_type": "child", "pose": "walk"}},
    {"keywords": ["二轮车姿态", "二轮车"], "tool": "scenario_two_wheeler",
     "args": {"vehicle_type": "bicycle", "state": "move"}},
    {"keywords": ["特殊任务车辆", "救护车", "警车"], "tool": "spawn_special_vehicle",
     "args": {"vehicle_type": "ambulance"}},
    # ---- 特殊群体、光照与危险行为 ----
    {"keywords": ["交警", "轮椅"], "tool": "scenario_officer",
     "args": {"element": "traffic_police"}},
    {"keywords": ["弱光", "黄昏"], "tool": "set_lighting",
     "args": {"condition": "dusk"}},
    {"keywords": ["逆光"], "tool": "scenario_backlight", "args": {}},
    {"keywords": ["侧翻车辆", "侧翻"], "tool": "spawn_rollover_vehicle",
     "args": {"vehicle_type": "car", "rollover": "side"}},
    {"keywords": ["前车急刹", "前车静止"], "tool": "scenario_lead_vehicle",
     "args": {"mode": "brake"}},
    {"keywords": ["危险切入", "cut-in"], "tool": "scenario_cut_in", "args": {}},
    # ---- 复杂危险场景 ----
    {"keywords": ["前车消失", "前车切出"], "tool": "scenario_lead_disappear",
     "args": {}},
    {"keywords": ["路口危险横穿", "危险横穿", "鬼探头"],
     "tool": "scenario_crossing_hazard", "args": {"crosser": "pedestrian"}},
    {"keywords": ["低重叠率", "低重叠"], "tool": "scenario_low_overlap",
     "args": {}},
    {"keywords": ["逆行"], "tool": "scenario_wrong_way", "args": {}},
    {"keywords": ["无保护转弯", "无保护左转"], "tool": "scenario_unprotected_turn",
     "args": {}},
    # ---- 常用工具 ----
    {"keywords": ["连接carla", "连接carla服务器"], "tool": "connect_carla",
     "args": {}},
    {"keywords": ["清理场景"], "tool": "cleanup_scene", "args": {}},
]

# OpenSCENARIO 模板的中文别名（带"模板/场景/播放"语境时才匹配）
OSC_TEMPLATE_ALIASES = {
    "危险切入模板": "cut_in",
    "前车急刹模板": "lead_brake",
    "前车急刹场景": "lead_brake",
    "前车静止场景": "lead_stationary",
    "横穿场景": "crossing_hazard",
    "低重叠场景": "low_overlap",
    "逆行场景": "wrong_way",
    "无保护左转场景": "unprotected_turn",
    "信号交叉口场景": "junction_light",
    "近距跟驰": "close_follow",
    "超车场景": "overtake",
    "紧急避让": "evasive_swerve",
    "红绿灯相位场景": "signal_phase",
}

OSC_TEMPLATE_NAMES = [
    "cut_in", "lead_brake", "lead_stationary", "crossing_hazard",
    "low_overlap", "wrong_way", "unprotected_turn", "junction_light",
    "close_follow", "overtake", "evasive_swerve", "signal_phase",
]


class FastMCPGitHubAssistant:
    """FastMCP GitHub AI助手 - 集成Deepseek AI与FastMCP工具"""
    VEHICLE_TYPES = {
        "model3": "Tesla Model 3",
        "a2": "Audi A2",
        "etron": "Audi e-tron",
        "tt": "Audi TT",
        "grandtourer": "BMW Grand Tourer",
        "i8": "BMW i8",
        "mini": "BMW Mini",
        "impala": "Chevrolet Impala",
        "c3": "Citroen C3",
        "charger_police": "Dodge Charger Police",
        "charger2020": "Dodge Charger 2020",
        "mustang": "Ford Mustang",
        "crown": "Ford Crown",
        "wrangler_rubicon": "Jeep Wrangler Rubicon",
        "mkz_2017": "Lincoln MKZ 2017",
        "mkz_2020": "Lincoln MKZ 2020",
        "benz_coupe": "Mercedes-Benz Coupe",
        "cabrio": "Mercedes-Benz Cabrio",
        "ccc": "Mercedes-Benz CCC",
        "cooper_s": "Mini Cooper S",
        "micra": "Nissan Micra",
        "patrol": "Nissan Patrol",
        "leon": "Seat Leon",
        "t2": "Volkswagen T2",
        "t3": "Volkswagen T3",
        "crossbike": "BH Crossbike",
        "century": "Diamondback Century",
        "omafiets": "Gazelle Omafiets"
    }

    VEHICLE_TYPE_MAP = {
        "特斯拉": "model3",
        "特斯拉model3": "model3",
        "model3": "model3",
        "奥迪": "a2",
        "奥迪a2": "a2",
        "a2": "a2",
        "奥迪etron": "etron",
        "etron": "etron",
        "奥迪tt": "tt",
        "tt": "tt",
        "宝马": "grandtourer",
        "宝马grandtourer": "grandtourer",
        "grandtourer": "grandtourer",
        "宝马i8": "i8",
        "i8": "i8",
        "宝马mini": "mini",
        "mini": "mini",
        "雪佛兰": "impala",
        "雪佛兰impala": "impala",
        "impala": "impala",
        "雪铁龙": "c3",
        "雪铁龙c3": "c3",
        "c3": "c3",
        "道奇": "charger2020",
        "道奇警车": "charger_police",
        "charger_police": "charger_police",
        "道奇charger": "charger2020",
        "charger2020": "charger2020",
        "福特": "mustang",
        "福特野马": "mustang",
        "野马": "mustang",
        "mustang": "mustang",
        "福特crown": "crown",
        "crown": "crown",
        "吉普": "wrangler_rubicon",
        "吉普牧马人": "wrangler_rubicon",
        "牧马人": "wrangler_rubicon",
        "wrangler_rubicon": "wrangler_rubicon",
        "林肯": "mkz_2020",
        "林肯mkz2017": "mkz_2017",
        "mkz_2017": "mkz_2017",
        "林肯mkz2020": "mkz_2020",
        "mkz_2020": "mkz_2020",
        "奔驰": "benz_coupe",
        "奔驰轿跑": "benz_coupe",
        "benz_coupe": "benz_coupe",
        "奔驰敞篷": "cabrio",
        "cabrio": "cabrio",
        "奔驰ccc": "ccc",
        "ccc": "ccc",
        "迷你": "cooper_s",
        "迷你cooper": "cooper_s",
        "cooper_s": "cooper_s",
        "日产": "patrol",
        "日产micra": "micra",
        "micra": "micra",
        "日产patrol": "patrol",
        "patrol": "patrol",
        "西雅特": "leon",
        "西雅特leon": "leon",
        "leon": "leon",
        "大众": "t2",
        "大众t2": "t2",
        "t2": "t2",
        "大众t3": "t3",
        "t3": "t3",
        "自行车": "crossbike",
        "单车": "crossbike",
        "山地自行车": "crossbike",
        "crossbike": "crossbike",
        "公路自行车": "century",
        "century": "century",
        "荷兰自行车": "omafiets",
        "omafiets": "omafiets"
    }

    PEDESTRIAN_TYPES = {
        "pedestrian": "普通行人",
        "elderly": "老年人",
        "child": "儿童",
        "police": "警察",
        "business": "商务人士",
        "jogger": "慢跑者"
    }

    PEDESTRIAN_TYPE_MAP = {
        "普通行人": "pedestrian",
        "行人": "pedestrian",
        "人": "pedestrian",
        "老年人": "elderly",
        "老人": "elderly",
        "儿童": "child",
        "小孩": "child",
        "孩子": "child",
        "警察": "police",
        "警官": "police",
        "商务人士": "business",
        "商人": "business",
        "白领": "business",
        "慢跑者": "jogger",
        "跑步者": "jogger",
        "跑步的人": "jogger"
    }

    def __init__(self):
        # 将FastMCP工具转换为标准MCP工具格式供AI使用
        self.tools = [
            {
                "type": "function",
                "function": {
                    "name": "connect_carla",
                    "description": "连接CARLA服务器",
                    "parameters": {
                        "type": "object",
                        "properties": {
                            "host": {"type": "string", "description": "CARLA服务器地址", "default": "localhost"},
                            "port": {"type": "integer", "description": "CARLA服务器端口", "default": 2000}
                        },
                        "required": []
                    }
                }
            },
            {
                "type": "function",
                "function": {
                    "name": "spawn_vehicle",
                    "description": "生成指定类型和数量的车辆。支持类型: model3(Tesla), a2/etron/tt(Audi), grandtourer/i8/mini(BMW), impala(Chevrolet), c3(Citroen), charger_police/charger2020(Dodge), mustang/crown(Ford), wrangler_rubicon(Jeep), mkz_2017/mkz_2020(Lincoln), benz_coupe/cabrio/ccc(Mercedes), cooper_s(Mini), micra/patrol(Nissan), leon(Seat), t2/t3(Volkswagen)。数据量: 取决于地图生成点数量，通常支持10-100+辆车",
                    "parameters": {
                        "type": "object",
                        "properties": {
                            "query": {"type": "string", "description": "车辆型号，如model3, mustang, a2等", "enum": ["model3", "a2", "etron", "tt", "grandtourer", "i8", "mini", "impala", "c3", "charger_police", "charger2020", "mustang", "crown", "wrangler_rubicon", "mkz_2017", "mkz_2020", "benz_coupe", "cabrio", "ccc", "cooper_s", "micra", "patrol", "leon", "t2", "t3"]},
                            "count": {"type": "integer", "description": "生成车辆数量，默认为1", "default": 1}
                        },
                        "required": ["query"]
                    }
                }
            },
            {
                "type": "function",
                "function": {
                    "name": "spawn_bicycle",
                    "description": "生成自行车。支持类型: crossbike(BH Crossbike), century(Diamondback Century), omafiets(Gazelle Omafiets)。数据量: 取决于地图生成点数量，通常支持1-20辆",
                    "parameters": {
                        "type": "object",
                        "properties": {
                            "reference_id": {"type": "integer", "description": "参照物actor ID（如某车辆的ID）。指定后优先在该actor相对位置生成/布设，不指定则按默认位置", "default": None},
                            "relative_distance": {"type": "number", "description": "与参照物的距离（米），默认10", "default": None},
                            "relative_angle": {"type": "number", "description": "相对参照物朝向的角度（度，0=正前方，90=左侧，-90=右侧，180=后方）", "default": 0.0},
                            "query": {"type": "string", "description": "自行车型号，如crossbike, century, omafiets", "enum": ["crossbike", "century", "omafiets"]},
                            "count": {"type": "integer", "description": "生成自行车数量，默认为1", "default": 1}
                        },
                        "required": ["query"]
                    }
                }
            },
                        {
                "type": "function",
                "function": {
                    "name": "spawn_motorcycle",
                    "description": "生成摩托车。支持类型: ninja(Kawasaki Ninja), yzf(Yamaha YZF), low_rider(Harley-Davidson Low Rider)。数据量: 取决于地图生成点数量，通常支持1-20辆",
                    "parameters": {
                        "type": "object",
                        "properties": {
                            "reference_id": {"type": "integer", "description": "参照物actor ID（如某车辆的ID）。指定后优先在该actor相对位置生成/布设，不指定则按默认位置", "default": None},
                            "relative_distance": {"type": "number", "description": "与参照物的距离（米），默认10", "default": None},
                            "relative_angle": {"type": "number", "description": "相对参照物朝向的角度（度，0=正前方，90=左侧，-90=右侧，180=后方）", "default": 0.0},
                            "query": {"type": "string", "description": "摩托车型号，如ninja, yzf, low_rider", "enum": ["ninja", "yzf", "low_rider"]},
                            "count": {"type": "integer", "description": "生成摩托车数量，默认为1", "default": 1}
                        },
                        "required": ["query"]
                    }
                }
            },
            {
                "type": "function",
                "function": {
                    "name": "spawn_prop",
                    "description": "生成静态道具/警示牌，可指定放在某个actor（如仰翻车辆）后方。支持类型: cone(施工锥), barrier(路障), warning(三角警示牌)。数据量: 通常支持1-50个",
                    "parameters": {
                        "type": "object",
                        "properties": {
                            "reference_id": {"type": "integer", "description": "参照物actor ID（如某车辆的ID）。指定后优先在该actor相对位置生成/布设，不指定则按默认位置", "default": None},
                            "relative_distance": {"type": "number", "description": "与参照物的距离（米），默认10", "default": None},
                            "relative_angle": {"type": "number", "description": "相对参照物朝向的角度（度，0=正前方，90=左侧，-90=右侧，180=后方）", "default": 0.0},
                            "query": {"type": "string", "description": "道具类型，如cone, barrier, warning", "enum": ["cone", "barrier", "warning"]},
                            "count": {"type": "integer", "description": "生成道具数量，默认为1", "default": 1},
                            "target_id": {"type": "integer", "description": "目标actor ID，道具将放置在该目标后方5米处。如仰翻车辆的ID", "default": None}
                        },
                        "required": ["query"]
                    }
                }
            },
            {
                "type": "function",
                "function": {
                    "name": "spawn_overturned_vehicle",
                    "description": "生成仰翻/侧翻的车辆，用于模拟事故场景。支持类型: model3(特斯拉Model3), mustang(福特野马), a2(奥迪A2)",
                    "parameters": {
                        "type": "object",
                        "properties": {
                            "reference_id": {"type": "integer", "description": "参照物actor ID（如某车辆的ID）。指定后优先在该actor相对位置生成/布设，不指定则按默认位置", "default": None},
                            "relative_distance": {"type": "number", "description": "与参照物的距离（米），默认10", "default": None},
                            "relative_angle": {"type": "number", "description": "相对参照物朝向的角度（度，0=正前方，90=左侧，-90=右侧，180=后方）", "default": 0.0},
                            "vehicle_type": {"type": "string", "description": "车辆类型，如model3, mustang, a2", "enum": ["model3", "mustang", "a2"], "default": "model3"}
                        },
                        "required": []
                    }
                }
            },
            {
                "type": "function",
                "function": {
                    "name": "set_weather",
                    "description": "设置天气。默认先应用完整预设再覆盖指定字段；若只在当前天气上微调，设置 patch_current=true。预设：clear晴天/cloudy多云/overcast阴天/light_rain小雨/rain中雨/light_fog薄雾/fog雾天/snow小雪/strong_wind大风/wet_road湿滑路面/dawn清晨/dusk黄昏/night夜晚/heavy_rain暴雨/thunderstorm雷暴/dense_fog浓雾/heavy_snow大雪/blizzard暴风雪/dust_storm沙尘暴/icing结冰/hurricane台风。支持中文名如'暴雨'",
                    "parameters": {
                        "type": "object",
                        "properties": {
                            "weather_type": {"type": "string", "description": "天气预设名（英文键或中文名）；patch_current=true 时忽略", "default": "clear"},
                            "intensity": {"type": "number", "description": "强度倍率 0.2~2.0，1.0 为预设原值，超出范围自动限制", "default": 1.0},
                            "transition": {"type": "number", "description": "渐变过渡秒数 0~30，0=立即切换", "default": 0.0},
                            "cloudiness": {"type": "number", "description": "在预设或当前天气基础上覆盖云量 0~100"},
                            "precipitation": {"type": "number", "description": "在预设或当前天气基础上覆盖降水强度 0~100"},
                            "wind_intensity": {"type": "number", "description": "在预设或当前天气基础上覆盖风力 0~100"},
                            "fog_density": {"type": "number", "description": "在预设或当前天气基础上覆盖雾浓度 0~100"},
                            "fog_distance": {"type": "number", "description": "雾效起始距离（米），不是严格气象能见度"},
                            "wetness": {"type": "number", "description": "覆盖路面湿度/湿滑视觉效果 0~100，不直接改变轮胎摩擦"},
                            "sun_altitude_angle": {"type": "number", "description": "覆盖太阳高度角 -90~90"},
                            "dust_storm": {"type": "number", "description": "覆盖沙尘强度 0~100"},
                            "screenshot": {"type": "boolean", "description": "是否抓图确认效果；同步模式会主动推进若干帧", "default": False},
                            "patch_current": {"type": "boolean", "description": "true=保留当前天气未显式传入的字段，只做增量覆盖；false=先重置为 weather_type 预设", "default": False}
                        },
                        "required": []
                    }
                }
            },
            {
                "type": "function",
                "function": {
                    "name": "generate_extreme_weather",
                    "description": "一键生成极端天气并截图。preset 支持 heavy_rain暴雨/thunderstorm雷暴/dense_fog浓雾/heavy_snow大雪/blizzard暴风雪/dust_storm沙尘暴/icing路面结冰/hurricane台风，random 表示随机抽取",
                    "parameters": {
                        "type": "object",
                        "properties": {
                            "preset": {"type": "string", "description": "极端天气预设名或 random", "default": "random"},
                            "intensity": {"type": "number", "description": "强度倍率 0.2~2.0", "default": 1.1},
                            "transition": {"type": "number", "description": "渐变过渡秒数 0~30", "default": 5.0},
                            "seed": {"type": "integer", "description": "随机种子，相同种子可复现"},
                            "screenshot": {"type": "boolean", "description": "是否抓图确认效果", "default": True}
                        },
                        "required": []
                    }
                }
            },
            {
                "type": "function",
                "function": {
                    "name": "list_weather_presets",
                    "description": "列出全部天气预设（中文名、等级、效果说明），extreme_only=true 只看极端天气",
                    "parameters": {
                        "type": "object",
                        "properties": {
                            "extreme_only": {"type": "boolean", "description": "是否只列极端天气", "default": False}
                        },
                        "required": []
                    }
                }
            },
            {
                "type": "function",
                "function": {
                    "name": "get_weather",
                    "description": "读取当前天气参数（云量、降水、风力、能见度等）并匹配最接近的预设",
                    "parameters": {
                        "type": "object",
                        "properties": {},
                        "required": []
                    }
                }
            },
            {
                "type": "function",
                "function": {
                    "name": "get_traffic_lights",
                    "description": "获取交通灯状态",
                    "parameters": {
                        "type": "object",
                        "properties": {
                            "query": {"type": "string", "description": "固定值traffic"}
                        },
                        "required": ["query"]
                    }
                }
            },
            {
                "type": "function",
                "function": {
                    "name": "cleanup_scene",
                    "description": "清理仿真环境",
                    "parameters": {
                        "type": "object",
                        "properties": {}
                    }
                }
            },
            {
                "type": "function",
                "function": {
                    "name": "spawn_pedestrian",
                    "description": "生成指定类型和数量的行人。支持类型: pedestrian(普通行人), elderly(老年人), child(儿童), police(警察), business(商务人士), jogger(慢跑者)。数据量: 取决于地图大小，通常支持10-100+个行人",
                    "parameters": {
                        "type": "object",
                        "properties": {
                            "query": {"type": "string", "description": "行人类型，如pedestrian, elderly, child等", "enum": ["pedestrian", "elderly", "child", "police", "business", "jogger"]},
                            "count": {"type": "integer", "description": "生成行人数量，默认为1", "default": 1},
                            "speed": {"type": "number", "description": "行人移动速度（m/s），默认根据类型自动设置：普通行人1.4，老年人1.0，慢跑者2.8"}
                        },
                        "required": ["query"]
                    }
                }
            },
            {
                "type": "function",
                "function": {
                    "name": "setup_autopilot",
                    "description": "设置车辆自动驾驶模式，可指定范围半径",
                    "parameters": {
                        "type": "object",
                        "properties": {
                            "enable": {"type": "boolean", "description": "是否启用自动驾驶，默认为true", "default": True},
                            "radius": {"type": "number", "description": "自动驾驶范围半径（米），0表示全图，默认为0", "default": 0.0}
                        },
                        "required": []
                    }
                }
            },
            {
                "type": "function",
                "function": {
                    "name": "setup_pedestrian_movement",
                    "description": "设置行人自动移动，可指定范围半径",
                    "parameters": {
                        "type": "object",
                        "properties": {
                            "enable": {"type": "boolean", "description": "是否启用行人移动，默认为true", "default": True},
                            "radius": {"type": "number", "description": "移动范围半径（米），0表示全图，默认为0", "default": 0.0}
                        },
                        "required": []
                    }
                }
            },
            {
                "type": "function",
                "function": {
                    "name": "switch_view",
                    "description": "切换视角模式。支持 third_person(第三人称跟随视角), first_person(第一人称视角), overhead(俯视/鸟瞰视角), free(自由/观察者视角)。切换视角时会自动将观察相机移动到对应位置",
                    "parameters": {
                        "type": "object",
                        "properties": {
                            "view_mode": {"type": "string", "description": "视角模式", "enum": ["third_person", "first_person", "overhead", "free"], "default": "third_person"},
                            "target_actor_id": {"type": "integer", "description": "目标actor ID，如果不指定则自动选择最新生成的车辆或行人", "default": None}
                        },
                        "required": ["view_mode"]
                    }
                }
            },
            {
                "type": "function",
                "function": {
                    "name": "start_recording",
                    "description": "开始录制视频。录制的是当前窗口视角的内容，录制过程中可以自由切换视角",
                    "parameters": {
                        "type": "object",
                        "properties": {
                            "fps": {"type": "integer", "description": "帧率，默认30", "default": 30}
                        },
                        "required": []
                    }
                }
            },
             {
                "type": "function",
                "function": {
                    "name": "stop_recording",
                    "description": "停止视频录制并保存视频文件。视频将保存到recordings目录下",
                    "parameters": {
                        "type": "object",
                        "properties": {}
                    }
                }
            },
             {
                "type": "function",
                "function": {
                    "name": "generate_sumo_network",
                    "description": "生成 SUMO 路网和车流。当用户提到'路网'、'网格'、'SUMO'时，必须使用此工具。不要将其与 CARLA 车辆生成混淆。",
                    "parameters": {
                        "type": "object",
                        "properties": {
                            "grid_x": {"type": "integer", "description": "X方向网格数，默认3"},
                            "grid_y": {"type": "integer", "description": "Y方向网格数，默认3"},
                            "duration": {"type": "integer", "description": "仿真时长（秒），默认200"},
                            "rate": {"type": "number", "description": "发车间隔（秒/辆），默认2.0"}
                        },
                        "required": []
                    }
                }
            },
            {
                "type": "function",
                "function": {
                    "name": "generate_openscenario",
                    "description": "生成 OpenSCENARIO 场景文件。参数：xodr_filename(OpenDRIVE文件名，留空则使用内建直路), scenario_name(场景名称), duration(仿真秒数), vehicle_speed(车辆速度m/s)。示例：'生成一个场景，基于 web_generated.xodr，车以10m/s行驶30秒'",
                    "parameters": {
                        "type": "object",
                        "properties": {
                            "xodr_filename": {"type": "string", "description": "OpenDRIVE文件名，默认空字符串（使用内建直路）"},
                            "scenario_name": {"type": "string", "description": "场景名称，默认my_scenario"},
                            "duration": {"type": "number", "description": "仿真时长（秒），默认30"},
                            "vehicle_speed": {"type": "number", "description": "车辆速度（m/s），默认10"}
                        },
                        "required": []
                    }
                }
            },
            {
                "type": "function",
                "function": {
                    "name": "control_walker",
                    "description": "控制行人停止或恢复移动。支持 stop(停止指定行人)、resume(恢复指定行人)、stop_all(停止所有行人)、resume_all(恢复所有行人)",
                    "parameters": {
                        "type": "object",
                        "properties": {
                            "action": {"type": "string", "enum": ["stop", "resume", "stop_all", "resume_all"], "description": "操作类型"},
                            "walker_id": {"type": "integer", "description": "行人ID，stop/resume时需要"}
                        },
                        "required": ["action"]
                    }
                }
            },
            {
                "type": "function",
                "function": {
                    "name": "spawn_vehicle_param",
                    "description": "参数化生成车辆，支持参照物/距离/角度/速度控制。当用户要求精确控制生成位置时使用。",
                    "parameters": {
                        "type": "object",
                        "properties": {
                            "count": {"type": "integer", "description": "生成数量", "default": 1},
                            "blueprint_filter": {"type": "string", "description": "蓝图过滤，如 vehicle.tesla.model3", "default": "vehicle.*"},
                            "autopilot": {"type": "boolean", "description": "是否开启自动驾驶", "default": True},
                            "reference_id": {"type": "integer", "description": "参照物actor ID，None则使用地图spawn point", "default": None},
                            "relative_distance": {"type": "number", "description": "相对参照物的距离（米）", "default": 10.0},
                            "relative_angle": {"type": "number", "description": "相对参照物的角度（度，0=正前方）", "default": 0.0},
                            "initial_speed": {"type": "number", "description": "初始速度（m/s）", "default": 0.0}
                        },
                        "required": []
                    }
                }
            },
            {
                "type": "function",
                "function": {
                    "name": "scenario_highway_ramp",
                    "description": "高速-进出匝道场景：在高速公路主路与匝道的汇流/分流点自动布设车辆并开启自动驾驶。推荐地图Town04。当用户提到'匝道'、'高速进出匝道'、'汇入匝道'、'驶出匝道'时使用。",
                    "parameters": {
                        "type": "object",
                        "properties": {
                            "reference_id": {"type": "integer", "description": "参照物actor ID（如某车辆的ID）。指定后优先在该actor相对位置生成/布设，不指定则按默认位置", "default": None},
                            "relative_distance": {"type": "number", "description": "与参照物的距离（米），默认10", "default": None},
                            "relative_angle": {"type": "number", "description": "相对参照物朝向的角度（度，0=正前方，90=左侧，-90=右侧，180=后方）", "default": 0.0},
                            "ramp_type": {"type": "string", "enum": ["on", "off"], "description": "on=匝道汇入(默认), off=主路驶出匝道", "default": "on"},
                            "vehicle_count": {"type": "integer", "description": "总车辆数（主路+匝道），默认4", "default": 4},
                            "map_name": {"type": "string", "description": "可选，指定加载的地图名如Town04", "default": None}
                        },
                        "required": []
                    }
                }
            },
            {
                "type": "function",
                "function": {
                    "name": "scenario_lane_merge",
                    "description": "城市-车道合并场景：自动寻找车道消失（车道数减少）位置，在消失车道与延续车道布设车辆演示汇流。当用户提到'车道合并'、'车道减少'、'汇流'时使用。",
                    "parameters": {
                        "type": "object",
                        "properties": {
                            "reference_id": {"type": "integer", "description": "参照物actor ID（如某车辆的ID）。指定后优先在该actor相对位置生成/布设，不指定则按默认位置", "default": None},
                            "relative_distance": {"type": "number", "description": "与参照物的距离（米），默认10", "default": None},
                            "relative_angle": {"type": "number", "description": "相对参照物朝向的角度（度，0=正前方，90=左侧，-90=右侧，180=后方）", "default": 0.0},
                            "vehicle_count": {"type": "integer", "description": "总车辆数，默认4", "default": 4},
                            "map_name": {"type": "string", "description": "可选，指定加载的地图名", "default": None}
                        },
                        "required": []
                    }
                }
            },
            {
                "type": "function",
                "function": {
                    "name": "scenario_diverge_merge",
                    "description": "城市-分合流路口场景：找到多臂路口，在各进口臂布设车辆，经路口分流/合流。当用户提到'分合流路口'、'分流'、'路口合流'时使用。",
                    "parameters": {
                        "type": "object",
                        "properties": {
                            "reference_id": {"type": "integer", "description": "参照物actor ID（如某车辆的ID）。指定后优先在该actor相对位置生成/布设，不指定则按默认位置", "default": None},
                            "relative_distance": {"type": "number", "description": "与参照物的距离（米），默认10", "default": None},
                            "relative_angle": {"type": "number", "description": "相对参照物朝向的角度（度，0=正前方，90=左侧，-90=右侧，180=后方）", "default": 0.0},
                            "vehicle_count": {"type": "integer", "description": "总车辆数，默认4", "default": 4},
                            "map_name": {"type": "string", "description": "可选，指定加载的地图名", "default": None}
                        },
                        "required": []
                    }
                }
            },
            {
                "type": "function",
                "function": {
                    "name": "scenario_side_road",
                    "description": "城市-辅路场景：自动寻找与主路平行的辅路，在主路和辅路上同时布设车辆。当用户提到'辅路'、'辅道'、'侧路'时使用。",
                    "parameters": {
                        "type": "object",
                        "properties": {
                            "reference_id": {"type": "integer", "description": "参照物actor ID（如某车辆的ID）。指定后优先在该actor相对位置生成/布设，不指定则按默认位置", "default": None},
                            "relative_distance": {"type": "number", "description": "与参照物的距离（米），默认10", "default": None},
                            "relative_angle": {"type": "number", "description": "相对参照物朝向的角度（度，0=正前方，90=左侧，-90=右侧，180=后方）", "default": 0.0},
                            "vehicle_count": {"type": "integer", "description": "总车辆数，默认4", "default": 4},
                            "map_name": {"type": "string", "description": "可选，指定加载的地图名", "default": None}
                        },
                        "required": []
                    }
                }
            },
            {
                "type": "function",
                "function": {
                    "name": "scenario_offset_intersection",
                    "description": "城市-车道错位路口场景（道具近似）：寻找≥4臂路口，在两条进口臂右侧各摆一排chainbarrier制造车道线错位视觉。当用户提到'错位路口'、'车道错位'、'offset junction'时使用。",
                    "parameters": {
                        "type": "object",
                        "properties": {
                            "reference_id": {"type": "integer", "description": "参照物actor ID（如某车辆的ID）。指定后优先在该actor相对位置生成/布设，不指定则按默认位置", "default": None},
                            "relative_distance": {"type": "number", "description": "与参照物的距离（米），默认10", "default": None},
                            "relative_angle": {"type": "number", "description": "相对参照物朝向的角度（度，0=正前方，90=左侧，-90=右侧，180=后方）", "default": 0.0},
                            "map_name": {"type": "string", "description": "可选，指定加载的地图名", "default": None}
                        },
                        "required": []
                    }
                }
            },
            {
                "type": "function",
                "function": {
                    "name": "scenario_highway_service_area",
                    "description": "高速服务区进出口场景（道具近似）：选一条非路口直道，右侧用chainbarrier圈出假停车场、kiosk_01当岗亭、constructioncone引导。当用户提到'高速服务区'、'服务区进出口'、'服务区'时使用。",
                    "parameters": {
                        "type": "object",
                        "properties": {
                            "reference_id": {"type": "integer", "description": "参照物actor ID（如某车辆的ID）。指定后优先在该actor相对位置生成/布设，不指定则按默认位置", "default": None},
                            "relative_distance": {"type": "number", "description": "与参照物的距离（米），默认10", "default": None},
                            "relative_angle": {"type": "number", "description": "相对参照物朝向的角度（度，0=正前方，90=左侧，-90=右侧，180=后方）", "default": 0.0},
                            "map_name": {"type": "string", "description": "可选，指定加载的地图名", "default": None}
                        },
                        "required": []
                    }
                }
            },
            {
                "type": "function",
                "function": {
                    "name": "scenario_junction_light",
                    "description": "城市-路口（十字、T型、Y型）及红绿灯场景：寻找带信号灯的多臂路口并布设车辆。当用户提到'路口红绿灯'、'十字路口'、'T型路口'时使用。",
                    "parameters": {
                        "type": "object",
                        "properties": {
                            "reference_id": {"type": "integer", "description": "参照物actor ID（如某车辆的ID）。指定后优先在该actor相对位置生成/布设，不指定则按默认位置", "default": None},
                            "relative_distance": {"type": "number", "description": "与参照物的距离（米），默认10", "default": None},
                            "relative_angle": {"type": "number", "description": "相对参照物朝向的角度（度，0=正前方，90=左侧，-90=右侧，180=后方）", "default": 0.0},
                            "junction_shape": {"type": "string", "enum": ["any", "cross", "t", "y"], "description": "路口形状", "default": "any"},
                            "vehicle_count": {"type": "integer", "description": "总车辆数，默认4", "default": 4},
                            "map_name": {"type": "string", "description": "可选，指定加载的地图名", "default": None}
                        },
                        "required": []
                    }
                }
            },
            {
                "type": "function",
                "function": {
                    "name": "scenario_tunnel",
                    "description": "隧道场景：自动寻找下沉道路（隧道/地下道）布设车辆并开车灯。推荐Town04/Town05。当用户提到'隧道'、'地下道'时使用。",
                    "parameters": {
                        "type": "object",
                        "properties": {
                            "reference_id": {"type": "integer", "description": "参照物actor ID（如某车辆的ID）。指定后优先在该actor相对位置生成/布设，不指定则按默认位置", "default": None},
                            "relative_distance": {"type": "number", "description": "与参照物的距离（米），默认10", "default": None},
                            "relative_angle": {"type": "number", "description": "相对参照物朝向的角度（度，0=正前方，90=左侧，-90=右侧，180=后方）", "default": 0.0},
                            "vehicle_count": {"type": "integer", "description": "总车辆数，默认4", "default": 4},
                            "map_name": {"type": "string", "description": "可选，推荐Town04/Town05", "default": None}
                        },
                        "required": []
                    }
                }
            },
            {
                "type": "function",
                "function": {
                    "name": "scenario_roundabout",
                    "description": "环岛场景：自动寻找环形路口布设车辆。推荐Town05。当用户提到'环岛'、'环形路口'时使用。",
                    "parameters": {
                        "type": "object",
                        "properties": {
                            "reference_id": {"type": "integer", "description": "参照物actor ID（如某车辆的ID）。指定后优先在该actor相对位置生成/布设，不指定则按默认位置", "default": None},
                            "relative_distance": {"type": "number", "description": "与参照物的距离（米），默认10", "default": None},
                            "relative_angle": {"type": "number", "description": "相对参照物朝向的角度（度，0=正前方，90=左侧，-90=右侧，180=后方）", "default": 0.0},
                            "vehicle_count": {"type": "integer", "description": "总车辆数，默认5", "default": 5},
                            "map_name": {"type": "string", "description": "可选，推荐Town05", "default": None}
                        },
                        "required": []
                    }
                }
            },
            {
                "type": "function",
                "function": {
                    "name": "spawn_pedestrian_pose",
                    "description": "儿童/成人姿态场景：站立、行走、蹲下、躺下、打伞。蹲下/躺下/打伞无动画，仅能set_transform硬摆姿态。当用户提到'儿童'、'蹲下'、'躺下'、'打伞'时使用。",
                    "parameters": {
                        "type": "object",
                        "properties": {
                            "pedestrian_type": {"type": "string", "enum": ["child", "pedestrian", "elderly", "police"], "description": "行人类型，默认child", "default": "child"},
                            "pose": {"type": "string", "enum": ["stand", "walk", "crouch", "lie", "umbrella"], "description": "姿态", "default": "stand"},
                            "count": {"type": "integer", "description": "数量，默认1", "default": 1}
                        },
                        "required": []
                    }
                }
            },
            {
                "type": "function",
                "function": {
                    "name": "scenario_two_wheeler",
                    "description": "自行车/摩托车-站立、行进、倒地场景。当用户提到'自行车倒地'、'摩托车行驶'等时使用。",
                    "parameters": {
                        "type": "object",
                        "properties": {
                            "reference_id": {"type": "integer", "description": "参照物actor ID（如某车辆的ID）。指定后优先在该actor相对位置生成/布设，不指定则按默认位置", "default": None},
                            "relative_distance": {"type": "number", "description": "与参照物的距离（米），默认10", "default": None},
                            "relative_angle": {"type": "number", "description": "相对参照物朝向的角度（度，0=正前方，90=左侧，-90=右侧，180=后方）", "default": 0.0},
                            "vehicle_type": {"type": "string", "enum": ["bicycle", "motorcycle"], "description": "二轮车类型", "default": "bicycle"},
                            "state": {"type": "string", "enum": ["stand", "move", "fallen"], "description": "状态", "default": "stand"},
                            "count": {"type": "integer", "description": "数量，默认2", "default": 2}
                        },
                        "required": []
                    }
                }
            },
            {
                "type": "function",
                "function": {
                    "name": "spawn_special_vehicle",
                    "description": "特殊任务车辆：救护车(vehicle.ford.ambulance)、警车(vehicle.dodge.charger_police)。自动配送物流车无蓝图无法完成。当用户提到'救护车'、'警车'时使用。",
                    "parameters": {
                        "type": "object",
                        "properties": {
                            "reference_id": {"type": "integer", "description": "参照物actor ID（如某车辆的ID）。指定后优先在该actor相对位置生成/布设，不指定则按默认位置", "default": None},
                            "relative_distance": {"type": "number", "description": "与参照物的距离（米），默认10", "default": None},
                            "relative_angle": {"type": "number", "description": "相对参照物朝向的角度（度，0=正前方，90=左侧，-90=右侧，180=后方）", "default": 0.0},
                            "vehicle_type": {"type": "string", "enum": ["ambulance", "police"], "description": "车辆类型", "default": "ambulance"},
                            "moving": {"type": "boolean", "description": "是否行进", "default": True},
                            "count": {"type": "integer", "description": "数量，默认1", "default": 1}
                        },
                        "required": []
                    }
                }
            },
            {
                "type": "function",
                "function": {
                    "name": "scenario_officer",
                    "description": "特殊群体场景：交警(walker.pedestrian.0030/0032)、轮椅行人(use_wheelchair属性)。婴儿车无蓝图无法完成。当用户提到'交警'、'轮椅'时使用。",
                    "parameters": {
                        "type": "object",
                        "properties": {
                            "reference_id": {"type": "integer", "description": "参照物actor ID（如某车辆的ID）。指定后优先在该actor相对位置生成/布设，不指定则按默认位置", "default": None},
                            "relative_distance": {"type": "number", "description": "与参照物的距离（米），默认10", "default": None},
                            "relative_angle": {"type": "number", "description": "相对参照物朝向的角度（度，0=正前方，90=左侧，-90=右侧，180=后方）", "default": 0.0},
                            "element": {"type": "string", "enum": ["traffic_police", "wheelchair", "stroller"], "description": "元素类型", "default": "traffic_police"},
                            "with_companion": {"type": "boolean", "description": "是否有成人伴行", "default": False}
                        },
                        "required": []
                    }
                }
            },
            {
                "type": "function",
                "function": {
                    "name": "set_lighting",
                    "description": "弱光条件设置：清晨(dawn)/黄昏(dusk)/阴天(overcast)/夜晚(night)。当用户提到'清晨'、'黄昏'、'阴天'、'弱光'时使用。",
                    "parameters": {
                        "type": "object",
                        "properties": {
                            "condition": {"type": "string", "enum": ["dawn", "dusk", "overcast", "night"], "description": "弱光条件", "default": "night"}
                        },
                        "required": []
                    }
                }
            },
            {
                "type": "function",
                "function": {
                    "name": "scenario_backlight",
                    "description": "逆光场景：低角度太阳正对来车方向，对向车辆开大灯。当用户提到'逆光'、'太阳眩光'时使用。",
                    "parameters": {
                        "type": "object",
                        "properties": {
                            "reference_id": {"type": "integer", "description": "参照物actor ID（如某车辆的ID）。指定后优先在该actor相对位置生成/布设，不指定则按默认位置", "default": None},
                            "relative_distance": {"type": "number", "description": "与参照物的距离（米），默认10", "default": None},
                            "relative_angle": {"type": "number", "description": "相对参照物朝向的角度（度，0=正前方，90=左侧，-90=右侧，180=后方）", "default": 0.0},
                            "map_name": {"type": "string", "description": "可选，指定地图", "default": None}
                        },
                        "required": []
                    }
                }
            },
            {
                "type": "function",
                "function": {
                    "name": "spawn_rollover_vehicle",
                    "description": "翻车车辆：侧翻/仰翻，汽车或货车（货车用Sprinter近似）。当用户提到'侧翻'、'翻车'、'仰翻'时使用。",
                    "parameters": {
                        "type": "object",
                        "properties": {
                            "reference_id": {"type": "integer", "description": "参照物actor ID（如某车辆的ID）。指定后优先在该actor相对位置生成/布设，不指定则按默认位置", "default": None},
                            "relative_distance": {"type": "number", "description": "与参照物的距离（米），默认10", "default": None},
                            "relative_angle": {"type": "number", "description": "相对参照物朝向的角度（度，0=正前方，90=左侧，-90=右侧，180=后方）", "default": 0.0},
                            "vehicle_type": {"type": "string", "enum": ["car", "van", "truck"], "description": "车辆类型", "default": "car"},
                            "rollover": {"type": "string", "enum": ["side", "upside"], "description": "侧翻/仰翻", "default": "side"},
                            "map_name": {"type": "string", "description": "可选，指定地图", "default": None}
                        },
                        "required": []
                    }
                }
            },
            {
                "type": "function",
                "function": {
                    "name": "scenario_lead_vehicle",
                    "description": "前车急刹/静止场景：同车道前车+自动驾驶后车。当用户提到'前车急刹'、'前车静止'时使用。",
                    "parameters": {
                        "type": "object",
                        "properties": {
                            "reference_id": {"type": "integer", "description": "参照物actor ID（如某车辆的ID）。指定后优先在该actor相对位置生成/布设，不指定则按默认位置", "default": None},
                            "relative_distance": {"type": "number", "description": "与参照物的距离（米），默认10", "default": None},
                            "relative_angle": {"type": "number", "description": "相对参照物朝向的角度（度，0=正前方，90=左侧，-90=右侧，180=后方）", "default": 0.0},
                            "mode": {"type": "string", "enum": ["stationary", "brake"], "description": "静止/急刹", "default": "stationary"},
                            "distance": {"type": "number", "description": "前后车距(米)", "default": 25.0},
                            "map_name": {"type": "string", "description": "可选，指定地图", "default": None}
                        },
                        "required": []
                    }
                }
            },
            {
                "type": "function",
                "function": {
                    "name": "scenario_cut_in",
                    "description": "危险切入场景：邻道车3秒后突然变道到本车前方。当用户提到'危险切入'、'cut-in'时使用。",
                    "parameters": {
                        "type": "object",
                        "properties": {
                            "reference_id": {"type": "integer", "description": "参照物actor ID（如某车辆的ID）。指定后优先在该actor相对位置生成/布设，不指定则按默认位置", "default": None},
                            "relative_distance": {"type": "number", "description": "与参照物的距离（米），默认10", "default": None},
                            "relative_angle": {"type": "number", "description": "相对参照物朝向的角度（度，0=正前方，90=左侧，-90=右侧，180=后方）", "default": 0.0},
                            "direction": {"type": "string", "enum": ["left", "right"], "description": "切入方向", "default": "left"},
                            "map_name": {"type": "string", "description": "可选，指定地图", "default": None}
                        },
                        "required": []
                    }
                }
            },
            {
                "type": "function",
                "function": {
                    "name": "scenario_lead_disappear",
                    "description": "前车消失场景：前车4秒后切入邻道，露出前方静止障碍物。当用户提到'前车消失'、'前车切出'时使用。",
                    "parameters": {
                        "type": "object",
                        "properties": {
                            "reference_id": {"type": "integer", "description": "参照物actor ID（如某车辆的ID）。指定后优先在该actor相对位置生成/布设，不指定则按默认位置", "default": None},
                            "relative_distance": {"type": "number", "description": "与参照物的距离（米），默认10", "default": None},
                            "relative_angle": {"type": "number", "description": "相对参照物朝向的角度（度，0=正前方，90=左侧，-90=右侧，180=后方）", "default": 0.0},
                            "map_name": {"type": "string", "description": "可选，指定地图", "default": None}
                        },
                        "required": []
                    }
                }
            },
            {
                "type": "function",
                "function": {
                    "name": "scenario_crossing_hazard",
                    "description": "路口-危险横穿场景：行人/机动车/自行车横穿本车方向。当用户提到'危险横穿'、'鬼探头'时使用。",
                    "parameters": {
                        "type": "object",
                        "properties": {
                            "reference_id": {"type": "integer", "description": "参照物actor ID（如某车辆的ID）。指定后优先在该actor相对位置生成/布设，不指定则按默认位置", "default": None},
                            "relative_distance": {"type": "number", "description": "与参照物的距离（米），默认10", "default": None},
                            "relative_angle": {"type": "number", "description": "相对参照物朝向的角度（度，0=正前方，90=左侧，-90=右侧，180=后方）", "default": 0.0},
                            "crosser": {"type": "string", "enum": ["pedestrian", "vehicle", "bicycle"], "description": "横穿对象", "default": "pedestrian"},
                            "map_name": {"type": "string", "description": "可选，指定地图", "default": None}
                        },
                        "required": []
                    }
                }
            },
            {
                "type": "function",
                "function": {
                    "name": "scenario_low_overlap",
                    "description": "前方低重叠率行驶目标：目标车贴车道线侵入本车道行驶。当用户提到'低重叠'、'压线行驶'时使用。",
                    "parameters": {
                        "type": "object",
                        "properties": {
                            "reference_id": {"type": "integer", "description": "参照物actor ID（如某车辆的ID）。指定后优先在该actor相对位置生成/布设，不指定则按默认位置", "default": None},
                            "relative_distance": {"type": "number", "description": "与参照物的距离（米），默认10", "default": None},
                            "relative_angle": {"type": "number", "description": "相对参照物朝向的角度（度，0=正前方，90=左侧，-90=右侧，180=后方）", "default": 0.0},
                            "offset_ratio": {"type": "number", "description": "侵入比例0~0.5", "default": 0.35},
                            "map_name": {"type": "string", "description": "可选，指定地图", "default": None}
                        },
                        "required": []
                    }
                }
            },
            {
                "type": "function",
                "function": {
                    "name": "scenario_wrong_way",
                    "description": "逆行场景：对向车道出现逆行车辆。当用户提到'逆行'时使用。",
                    "parameters": {
                        "type": "object",
                        "properties": {
                            "reference_id": {"type": "integer", "description": "参照物actor ID（如某车辆的ID）。指定后优先在该actor相对位置生成/布设，不指定则按默认位置", "default": None},
                            "relative_distance": {"type": "number", "description": "与参照物的距离（米），默认10", "default": None},
                            "relative_angle": {"type": "number", "description": "相对参照物朝向的角度（度，0=正前方，90=左侧，-90=右侧，180=后方）", "default": 0.0},
                            "speed": {"type": "number", "description": "逆行速度(m/s)", "default": 8.0},
                            "map_name": {"type": "string", "description": "可选，指定地图", "default": None}
                        },
                        "required": []
                    }
                }
            },
            {
                "type": "function",
                "function": {
                    "name": "scenario_unprotected_turn",
                    "description": "路口无保护通行场景：无信号灯路口多方向来车交汇。当用户提到'无保护'、'无信号灯路口'时使用。",
                    "parameters": {
                        "type": "object",
                        "properties": {
                            "reference_id": {"type": "integer", "description": "参照物actor ID（如某车辆的ID）。指定后优先在该actor相对位置生成/布设，不指定则按默认位置", "default": None},
                            "relative_distance": {"type": "number", "description": "与参照物的距离（米），默认10", "default": None},
                            "relative_angle": {"type": "number", "description": "相对参照物朝向的角度（度，0=正前方，90=左侧，-90=右侧，180=后方）", "default": 0.0},
                            "map_name": {"type": "string", "description": "可选，指定地图", "default": None}
                        },
                        "required": []
                    }
                }
            },
            {
                "type": "function",
                "function": {
                    "name": "generate_scenario_from_template",
                    "description": "按模板批量生成参数化 OpenSCENARIO(.xosc) 场景文件。与 scenario_* 系列不同：本工具产出可复用、可批量、可复现的场景文件，而非直接往 CARLA 生成 actor。支持参数化采样与 seed 复现，并输出 manifest.json 记录每个场景的参数与指纹。可用模板见 list_scenario_templates。",
                    "parameters": {
                        "type": "object",
                        "properties": {
                            "template": {"type": "string", "description": "模板名，如 cut_in(危险切入)、lead_brake(前车急刹)、crossing_hazard(路口横穿)、low_overlap(低重叠)、wrong_way(逆行)、unprotected_turn(无保护左转)、junction_light(信号交叉口)、lead_stationary(前车静止)", "default": "cut_in"},
                            "n": {"type": "integer", "description": "生成数量，默认1", "default": 1},
                            "seed": {"type": "integer", "description": "随机种子，相同 seed 生成结果可复现", "default": None},
                            "out_dir": {"type": "string", "description": "输出目录，留空则使用 llm/output/scenarios", "default": ""},
                            "params_json": {"type": "string", "description": "覆盖模板默认参数的 JSON 字符串，如 {\"gap\": 15.0, \"delay\": 3.0}", "default": "{}"}
                        },
                        "required": []
                    }
                }
            },
            {
                "type": "function",
                "function": {
                    "name": "list_scenario_templates",
                    "description": "列出所有可用的参数化场景模板及其参数空间、标签、对应的 CARLA 原生函数。当用户询问'有哪些场景模板'、'支持哪些场景'时使用。",
                    "parameters": {
                        "type": "object",
                        "properties": {},
                        "required": []
                    }
                }
            },
            {
                "type": "function",
                "function": {
                    "name": "validate_scenario",
                    "description": "校验单个 .xosc 场景文件。做两层检查：结构层用 scenariogeneration 解析器往返解析，语义层断言实体数/行为数/触发条件与预期一致。当用户要求'检查场景'、'校验场景文件'时使用。",
                    "parameters": {
                        "type": "object",
                        "properties": {
                            "file_path": {"type": "string", "description": "要校验的 .xosc 文件路径（可相对 llm/ 目录）", "default": ""}
                        },
                        "required": ["file_path"]
                    }
                }
            },
            {
                "type": "function",
                "function": {
                    "name": "set_third_person_view",
                    "description": "将观察者视角切换到第三人称（跟随目标后方）。需要先用 get_all_vehicles 或 spawn_* 拿到 actor ID。",
                    "parameters": {
                        "type": "object",
                        "properties": {
                            "target_id": {"type": "integer", "description": "目标 actor ID，留空则回到默认视角", "default": None}
                        },
                        "required": []
                    }
                }
            },
            {
                "type": "function",
                "function": {
                    "name": "set_first_person_view",
                    "description": "将观察者视角切换到第一人称（驾驶员/行人视角）。",
                    "parameters": {
                        "type": "object",
                        "properties": {
                            "target_id": {"type": "integer", "description": "目标 actor ID", "default": None}
                        },
                        "required": []
                    }
                }
            },
            {
                "type": "function",
                "function": {
                    "name": "set_overhead_view",
                    "description": "将观察者视角切换到俯视（鸟瞰）。",
                    "parameters": {
                        "type": "object",
                        "properties": {
                            "target_id": {"type": "integer", "description": "俯视中心目标 actor ID，留空则用地图默认位置", "default": None}
                        },
                        "required": []
                    }
                }
            },
            {
                "type": "function",
                "function": {
                    "name": "set_free_view",
                    "description": "将观察者视角切换为自由视角（默认高处俯视全场）。",
                    "parameters": {
                        "type": "object",
                        "properties": {},
                        "required": []
                    }
                }
            },
            {
                "type": "function",
                "function": {
                    "name": "start_view_follow",
                    "description": "让视角持续跟随指定 actor 运动。",
                    "parameters": {
                        "type": "object",
                        "properties": {
                            "view_mode": {"type": "string", "description": "跟随模式", "enum": ["third_person", "first_person", "overhead"], "default": "third_person"},
                            "target_id": {"type": "integer", "description": "要跟随的 actor ID", "default": None}
                        },
                        "required": ["target_id"]
                    }
                }
            },
            {
                "type": "function",
                "function": {
                    "name": "stop_view_follow",
                    "description": "停止视角跟随。",
                    "parameters": {
                        "type": "object",
                        "properties": {},
                        "required": []
                    }
                }
            },
            {
                "type": "function",
                "function": {
                    "name": "set_synchronous_mode",
                    "description": "设置 CARLA 同步模式。同步模式下世界按固定时间步推进，便于复现与录制；异步模式则按真实时间运行。",
                    "parameters": {
                        "type": "object",
                        "properties": {
                            "enabled": {"type": "boolean", "description": "是否启用同步模式", "default": True},
                            "fixed_delta_seconds": {"type": "number", "description": "同步模式下的固定时间步长（秒）", "default": 0.05}
                        },
                        "required": []
                    }
                }
            },
            {
                "type": "function",
                "function": {
                    "name": "spawn_sumo_grid_network",
                    "description": "生成 SUMO 网格路网与随机车流（generate_sumo_network 的历史别名）。需先设置 SUMO_HOME 环境变量。",
                    "parameters": {
                        "type": "object",
                        "properties": {
                            "grid_size": {"type": "integer", "description": "网格边长（NxN）", "default": 3},
                            "simulation_time": {"type": "integer", "description": "仿真时长（秒）", "default": 200},
                            "vehicle_spawn_interval": {"type": "number", "description": "发车间隔（秒/辆）", "default": 2}
                        },
                        "required": []
                    }
                }
            },
            {
                "type": "function",
                "function": {
                    "name": "generate_rich_xodr",
                    "description": "按布局生成参数化 OpenDRIVE(.xodr) 路网文件。支持 7 种布局：straight(直路)、highway_curve(高速弯道,带缓和曲线)、s_curve(S弯)、cross_junction(十字路口)、t_junction(丁字路口)、on_ramp_merge(匝道合流,车道1→2)、off_ramp_diverge(匝道分流,车道2→1)。与 generate_sumo_network 不同：后者用 netconvert 生成规则网格，本工具可直接控制道路几何与车道数变化。可用布局见 list_road_layouts。",
                    "parameters": {
                        "type": "object",
                        "properties": {
                            "layout": {"type": "string", "description": "布局名", "enum": ["straight", "highway_curve", "s_curve", "cross_junction", "t_junction", "on_ramp_merge", "off_ramp_diverge"], "default": "straight"},
                            "params_json": {"type": "string", "description": "覆盖默认参数的 JSON 字符串，如 {\"radius\": 150.0, \"angle\": 60.0}", "default": "{}"},
                            "out_dir": {"type": "string", "description": "输出目录，留空则使用 llm/output/xodr", "default": ""},
                            "filename": {"type": "string", "description": "输出文件名，留空则用 <layout>.xodr", "default": ""}
                        },
                        "required": []
                    }
                }
            },
            {
                "type": "function",
                "function": {
                    "name": "list_road_layouts",
                    "description": "列出可用的 OpenDRIVE 路网布局及其默认参数。当用户询问'有哪些路网布局'、'支持哪些道路类型'时使用。",
                    "parameters": {
                        "type": "object",
                        "properties": {},
                        "required": []
                    }
                }
            },
            {
                "type": "function",
                "function": {
                    "name": "import_trajectory",
                    "description": "导入实采轨迹文件并报告结构与统计。支持 CSV（自动识别 NGSIM / highD / 自定义列名）、SUMO FCD XML、JSON 三种格式。当用户要求'读取轨迹数据'、'导入实采数据'、'看看这个轨迹文件'时使用。",
                    "parameters": {
                        "type": "object",
                        "properties": {
                            "file_path": {"type": "string", "description": "轨迹文件路径，可相对 llm/ 目录", "default": ""},
                            "format": {"type": "string", "description": "强制指定格式，留空按扩展名判断", "enum": ["", "csv", "fcd", "json"], "default": ""},
                            "column_map_json": {"type": "string", "description": "自定义列名映射的 JSON，如 {\"x\": \"Local_X\", \"y\": \"Local_Y\"}", "default": ""},
                            "preview": {"type": "integer", "description": "明细展示条数", "default": 5}
                        },
                        "required": ["file_path"]
                    }
                }
            },
            {
                "type": "function",
                "function": {
                    "name": "synthesize_trajectory_dataset",
                    "description": "从实采轨迹批量合成数据。加载种子轨迹后随机组合增强算子（加噪/时间缩放/空间平移/车道偏移/速度变形）派生大量合成轨迹，输出规范 CSV + manifest.json 清单（记录每条合成的来源种子与完整算子链，可复现）。当用户要求'生成合成数据'、'数据增强'、'基于实采数据批量生成'时使用。",
                    "parameters": {
                        "type": "object",
                        "properties": {
                            "seed_path": {"type": "string", "description": "实采轨迹文件路径", "default": ""},
                            "n": {"type": "integer", "description": "合成条数，默认100", "default": 100},
                            "seed": {"type": "integer", "description": "随机种子，相同 seed 结果可复现", "default": None},
                            "n_ops": {"type": "integer", "description": "每条轨迹应用的增强算子数，默认2", "default": 2},
                            "strength": {"type": "string", "description": "增强强度", "enum": ["mild", "medium", "strong"], "default": "mild"},
                            "out_dir": {"type": "string", "description": "输出目录，留空则用 llm/output/synthetic", "default": ""},
                            "max_per_seed": {"type": "integer", "description": "单条种子最多派生多少条，防止过度放大", "default": None},
                            "format": {"type": "string", "description": "强制指定种子文件格式", "enum": ["", "csv", "fcd", "json"], "default": ""}
                        },
                        "required": ["seed_path"]
                    }
                }
            },
            {
                "type": "function",
                "function": {
                    "name": "compare_trajectory_distribution",
                    "description": "对比真实轨迹与合成轨迹的分布，用 KS 统计量和 Wasserstein 距离量化速度/加速度/里程/时长/曲率的差异，越界给出告警。用于判断合成数据是否'像'真实数据。当用户只说「和原始轨迹做分布对比」时，直接调用本工具、两个参数都留空即可：会自动取 output/seeds 下的实采轨迹和 output/synthetic 下最近一次批量合成的结果。",
                    "parameters": {
                        "type": "object",
                        "properties": {
                            "real_path": {"type": "string", "description": "真实轨迹文件路径，可留空（默认 output/seeds 下第一个 CSV）", "default": ""},
                            "synthetic_dir": {"type": "string", "description": "合成批次目录，可留空（默认 output/synthetic 下最新一批）", "default": ""},
                            "format": {"type": "string", "description": "真实数据的格式", "enum": ["", "csv", "fcd", "json"], "default": ""}
                        }
                    }
                }
            },
            {
                "type": "function",
                "function": {
                    "name": "export_sumo_demand",
                    "description": "把轨迹文件导出为 SUMO 需求文件 rou.xml，每条轨迹生成一个 flow，出发时刻按轨迹起始时间或指定间隔错开。需配合路网 .net.xml 使用。",
                    "parameters": {
                        "type": "object",
                        "properties": {
                            "trajectory_path": {"type": "string", "description": "轨迹文件路径", "default": ""},
                            "out_path": {"type": "string", "description": "输出 rou.xml 路径，留空则用 llm/output/sumo_demand.rou.xml", "default": ""},
                            "depart_interval": {"type": "number", "description": "轨迹起始时刻相同时的错峰间隔（秒）", "default": 0.5}
                        },
                        "required": ["trajectory_path"]
                    }
                }
            },
            {
                "type": "function",
                "function": {
                    "name": "run_road_in_carla",
                    "description": "把生成的路网加载进 CARLA 运行并截图。生成 .xodr 后用 CARLA 的 generate_opendrive_world 建成可驾驶世界，在生成点放车，相机取图。需要 CarlaUE4.exe 已启动。当用户要求'把路网跑起来'、'在CARLA里看看这个路网'、'加载自定义地图'时使用。",
                    "parameters": {
                        "type": "object",
                        "properties": {
                            "layout": {"type": "string", "description": "路网布局名", "enum": ["straight", "highway_curve", "s_curve", "cross_junction", "t_junction", "on_ramp_merge", "off_ramp_diverge"], "default": "straight"},
                            "params_json": {"type": "string", "description": "覆盖默认参数的 JSON", "default": "{}"},
                            "vehicle_count": {"type": "integer", "description": "布景车辆数", "default": 5},
                            "capture": {"type": "boolean", "description": "是否截图", "default": True},
                            "out_dir": {"type": "string", "description": "截图输出目录", "default": ""},
                            "host": {"type": "string", "description": "CARLA 服务地址", "default": "127.0.0.1"},
                            "port": {"type": "integer", "description": "CARLA 端口", "default": 2000}
                        },
                        "required": []
                    }
                }
            },
            {
                "type": "function",
                "function": {
                    "name": "list_carla_maps",
                    "description": "列出 CARLA 服务状态与可用内置地图。当用户询问'CARLA连上了吗'、'有哪些地图'时使用。",
                    "parameters": {
                        "type": "object",
                        "properties": {
                            "host": {"type": "string", "description": "CARLA 服务地址", "default": "127.0.0.1"},
                            "port": {"type": "integer", "description": "CARLA 端口", "default": 2000}
                        },
                        "required": []
                    }
                }
            },
            {
                "type": "function",
                "function": {
                    "name": "run_scenario_in_carla",
                    "description": "在 CARLA 里播放生成的 OpenSCENARIO(.xosc) 场景并截图。解析场景的实体、ConditionGroup（组内 AND/组间 OR）、Condition@delay、参数声明、ManeuverGroup 多 Actor 与 StartTrigger/StopTrigger，按触发下发速度/跟驰/变道/轨迹/信号灯动作，跑固定时长取图。需要 CarlaUE4.exe 已启动。当用户要求'把这个场景跑起来'、'在CARLA里播放场景'、'播放 xxx 模板'时使用。",
                    "parameters": {
                        "type": "object",
                        "properties": {
                            "template": {"type": "string", "description": "场景模板名，与 xosc_path 二选一", "default": "lead_brake"},
                            "xosc_path": {"type": "string", "description": "直接指定 .xosc 文件路径", "default": ""},
                            "xodr_layout": {"type": "string", "description": "承载场景的路网布局", "enum": ["straight", "highway_curve", "s_curve", "cross_junction", "t_junction", "on_ramp_merge", "off_ramp_diverge"], "default": "straight"},
                            "duration": {"type": "number", "description": "播放时长秒数，0 表示用场景自身 StopTrigger", "default": 0.0},
                            "capture_times": {"type": "string", "description": "截图时刻，逗号分隔", "default": "2,5"},
                            "out_dir": {"type": "string", "description": "截图输出目录", "default": ""},
                            "host": {"type": "string", "description": "CARLA 服务地址", "default": "127.0.0.1"},
                            "port": {"type": "integer", "description": "CARLA 端口", "default": 2000},
                            "map_name": {"type": "string", "description": "用 CARLA 内置地图承载（如 Town03），填了就忽略 xodr_layout；红绿灯场景必须用内置地图", "default": ""}
                        },
                        "required": []
                    }
                }
            },
            {
                "type": "function",
                "function": {
                    "name": "run_traffic_light_demo",
                    "description": "在真实地图上演示红绿灯相位控制：红灯停车等待，到点切绿后自车起步，并按时刻截图。需要 CarlaUE4.exe 已启动。",
                    "parameters": {
                        "type": "object",
                        "properties": {
                            "map_name": {"type": "string", "description": "内置地图名（Town03 / Town10HD 等，需含红绿灯）", "default": "Town03"},
                            "red_hold": {"type": "number", "description": "红灯保持时长（秒）", "default": 4.0},
                            "duration": {"type": "number", "description": "总时长（秒）", "default": 16.0},
                            "capture_times": {"type": "string", "description": "截图时刻，逗号分隔", "default": "1,3,6,10"},
                            "out_dir": {"type": "string", "description": "截图输出目录", "default": ""}
                        },
                        "required": []
                    }
                }
            },
            {
                "type": "function",
                "function": {
                    "name": "switch_sim_mode",
                    "description": "切换仿真模式：car=小车（CARLA 视角），air=无人机（AirSim）。会重启模拟器进程（约 60-90 秒）并清空场景。当用户说'切换到小车'、'改成无人机'、'换模式'时使用。",
                    "parameters": {
                        "type": "object",
                        "properties": {
                            "mode": {"type": "string", "description": "car 或 air", "enum": ["car", "air"], "default": "car"}
                        },
                        "required": ["mode"]
                    }
                }
            },
            {
                "type": "function",
                "function": {
                    "name": "connect_air",
                    "description": "连接 AirSim 无人机仿真（HUTB 的 AIR 模式，默认端口 41451）。当用户要求'连接无人机'、'连接AirSim'、'起飞无人机'前使用。",
                    "parameters": {
                        "type": "object",
                        "properties": {
                            "ip": {"type": "string", "description": "AirSim 服务地址", "default": "127.0.0.1"},
                            "port": {"type": "integer", "description": "AirSim API 端口", "default": 41451}
                        },
                        "required": []
                    }
                }
            },
            {
                "type": "function",
                "function": {
                    "name": "get_drone_state",
                    "description": "获取无人机状态：NED 坐标(x北/y东)、离地高度(米)、速度(m/s)、是否着陆。当用户询问'无人机在哪'、'飞多高'时使用。",
                    "parameters": {
                        "type": "object",
                        "properties": {},
                        "required": []
                    }
                }
            },
            {
                "type": "function",
                "function": {
                    "name": "takeoff_drone",
                    "description": "无人机起飞并升到指定离地高度（默认10米）后悬停。当用户要求'起飞'、'让无人机升空'时使用。",
                    "parameters": {
                        "type": "object",
                        "properties": {
                            "altitude": {"type": "number", "description": "起飞后目标离地高度（米）", "default": 10.0},
                            "timeout": {"type": "integer", "description": "起飞超时时间（秒）", "default": 20}
                        },
                        "required": []
                    }
                }
            },
            {
                "type": "function",
                "function": {
                    "name": "land_drone",
                    "description": "无人机降落。当用户要求'降落'、'落地'时使用。",
                    "parameters": {
                        "type": "object",
                        "properties": {
                            "timeout": {"type": "integer", "description": "降落超时时间（秒）", "default": 20}
                        },
                        "required": []
                    }
                }
            },
            {
                "type": "function",
                "function": {
                    "name": "fly_drone_to",
                    "description": "无人机飞往指定点。x=北向坐标，y=东向坐标，altitude=离地高度（米，正数），speed=飞行速度（米/秒）。当用户说'飞到某点'、'飞到30米高'时使用。",
                    "parameters": {
                        "type": "object",
                        "properties": {
                            "x": {"type": "number", "description": "NED 北向坐标 x（米）"},
                            "y": {"type": "number", "description": "NED 东向坐标 y（米）"},
                            "altitude": {"type": "number", "description": "离地高度（米）", "default": 30.0},
                            "speed": {"type": "number", "description": "飞行速度（米/秒）", "default": 5.0},
                            "timeout": {"type": "integer", "description": "飞行超时时间（秒）", "default": 30}
                        },
                        "required": ["x", "y"]
                    }
                }
            },
            {
                "type": "function",
                "function": {
                    "name": "capture_drone_image",
                    "description": "用无人机机载相机截图并保存为 PNG。当用户要求'航拍'、'无人机拍照'、'截图看看'时使用。",
                    "parameters": {
                        "type": "object",
                        "properties": {
                            "camera": {"type": "string", "description": "相机编号，默认 0（前视）", "default": "0"},
                            "file_name": {"type": "string", "description": "文件名，留空自动按时间命名", "default": ""}
                        },
                        "required": []
                    }
                }
            },
            {
                "type": "function",
                "function": {
                    "name": "reset_drone",
                    "description": "把无人机重置回初始位置并重新解锁。当用户要求'重置无人机'、'无人机回原点'时使用。",
                    "parameters": {
                        "type": "object",
                        "properties": {},
                        "required": []
                    }
                }
            },
            {
                "type": "function",
                "function": {
                    "name": "cruise_drone",
                    "description": "沿固定航点巡航（全程保持同一高度）。当用户说'巡航'、'沿路线飞一圈'、'巡逻'时使用。",
                    "parameters": {
                        "type": "object",
                        "properties": {
                            "waypoints": {"type": "string", "description": "航点串，形如 \"0,0;20,0;20,20;0,20\"（x北,y东，分号分隔）；留空=从当前位置起飞的正方形20*20米航线", "default": ""},
                            "altitude": {"type": "number", "description": "巡航离地高度（米）", "default": 10.0},
                            "speed": {"type": "number", "description": "巡航速度（米/秒）", "default": 6.0},
                            "loops": {"type": "integer", "description": "绕圈次数，0 表示无限巡航直到 stop_cruise", "default": 1}
                        },
                        "required": []
                    }
                }
            },
            {
                "type": "function",
                "function": {
                    "name": "stop_cruise",
                    "description": "停止巡航并原地悬停。当用户说'停止巡航'、'停下'、'别飞了'时使用。",
                    "parameters": {
                        "type": "object",
                        "properties": {},
                        "required": []
                    }
                }
            },
            {
                "type": "function",
                "function": {
                    "name": "get_cruise_status",
                    "description": "查询巡航进度：当前第几圈、第几个航点、位置与高度。当用户问'飞到哪了'、'巡航进度'时使用。",
                    "parameters": {
                        "type": "object",
                        "properties": {},
                        "required": []
                    }
                }
            }
        ] 
        self.tools.extend([
            {"type": "function", "function": {
                "name": "capture_vehicle_rgb",
                "description": capture_vehicle_rgb.__doc__,
                "parameters": TypeAdapter(capture_vehicle_rgb.raw_function).json_schema()}},
            {"type": "function", "function": {
                "name": "export_vehicle_bbox_frame",
                "description": "离线导出同帧原始RGB PNG、带框预览PNG和车辆JSON标注",
                "parameters": {"type": "object", "properties": {
                    "out_dir": {"type": "string"}, "fixture_path": {"type": "string"},
                    "frame_id": {"type": "integer"}, "max_distance": {"type": "number"}},
                    "required": ["out_dir", "fixture_path", "frame_id"]}}},
            {"type": "function", "function": {
                "name": "package_vehicle_annotations",
                "description": "打包原始训练图片、JSON标注和manifest为ZIP",
                "parameters": {"type": "object", "properties": {
                    "out_dir": {"type": "string"}, "zip_path": {"type": "string"}},
                    "required": ["out_dir", "zip_path"]}}},
            {"type": "function", "function": {
                "name": "capture_live_vehicle_bbox_frame",
                "description": "连接当前CARLA世界采集真实runtime单帧并返回训练ZIP位置，不切地图",
                "parameters": {"type": "object", "properties": {
                    "out_dir": {"type": "string"},
                    "mode": {"type": "string", "enum": ["acceptance"]}},
                    "required": ["out_dir"]}}}
        ])

        self.tools.extend(vln.CHAT_TOOLS)

    def process_markdown(self, text):
        """在Python端处理Markdown格式"""
        result = text

        # 处理标题
        result = re.sub(r'^### (.+)$', r'<h3><strong>\1</strong></h3>', result, flags=re.MULTILINE)
        result = re.sub(r'^## (.+)$', r'<h2><strong>\1</strong></h2>', result, flags=re.MULTILINE)
        result = re.sub(r'^# (.+)$', r'<h1><strong>\1</strong></h1>', result, flags=re.MULTILINE)

        # 处理粗体链接 **[text](url)**
        result = re.sub(r'\*\*\[([^\]]+)\]\(([^)]+)\)\*\*', r'<strong><a href="\2" target="_blank">\1</a></strong>',
                        result)

        # 处理普通链接 [text](url)
        result = re.sub(r'\[([^\]]+)\]\(([^)]+)\)', r'<a href="\2" target="_blank">\1</a>', result)

        # 处理粗体文本 **text**
        result = re.sub(r'\*\*([^*]+)\*\*', r'<strong>\1</strong>', result)

        # 处理换行
        result = result.replace('\n', '<br>')

        return result

    async def call_deepseek_with_tools(self, messages):
        """调用Deepseek API，包含FastMCP工具定义"""
        if not config.DEEPSEEK_API_KEY:
            raise Exception(
                "未配置 DEEPSEEK_API_KEY：请在项目根目录 .env 中填写有效 Key"
                "（申请地址 https://platform.deepseek.com/api_keys），然后重启 mcp.bat。"
            )

        headers = config.get_deepseek_headers()

        data = {
            "model": config.DEEPSEEK_MODEL,
            "messages": messages,
            "tools": self.tools,
            "tool_choice": "auto",
            "max_tokens": 2000,
            "temperature": 0.7
        }

        timeout = aiohttp.ClientTimeout(total=90)
        attempts = 3
        last_err = None
        for attempt in range(1, attempts + 1):
            try:
                # force_close 避免复用被中间设备/热点掐断的长连接
                connector = aiohttp.TCPConnector(force_close=True)
                async with aiohttp.ClientSession(timeout=timeout, connector=connector) as session:
                    async with session.post(config.DEEPSEEK_API_URL, headers=headers, json=data) as response:
                        if response.status == 200:
                            return await response.json()

                        error_text = await response.text()
                        if response.status >= 500:
                            # 网关/CDN 偶发 5xx（含非标准 550），按可重试处理
                            if attempt < attempts:
                                app_logger.warning(
                                    f"DeepSeek 服务端返回 HTTP {response.status}，第 {attempt}/{attempts} 次，准备重试"
                                )
                                await asyncio.sleep(2 * attempt)
                                continue
                            raise Exception(
                                f"DeepSeek 服务端错误（HTTP {response.status}，已重试 {attempts} 次），请稍后重试。"
                                f" 原始信息：{error_text[:200]}"
                            )
                        if response.status == 401:
                            hint = ("DeepSeek API Key 无效或已过期（401）。"
                                    "请确认 Key 来自 https://platform.deepseek.com/api_keys，"
                                    "并填到项目根目录 .env 后重启 mcp.bat。")
                        elif response.status == 402:
                            hint = ("DeepSeek 账户余额不足（402）。"
                                    "请到 https://platform.deepseek.com/top_up 充值后再试。")
                        elif response.status == 429:
                            hint = "DeepSeek 请求过于频繁（429），请稍后重试。"
                        else:
                            hint = f"DeepSeek API 调用失败（HTTP {response.status}）。"
                        raise Exception(f"{hint} 原始信息：{error_text[:200]}")
            except (aiohttp.ClientError, asyncio.TimeoutError) as e:
                last_err = e
                app_logger.warning(f"DeepSeek 请求失败（第 {attempt}/{attempts} 次）：{e!r}")
                if attempt < attempts:
                    await asyncio.sleep(2 * attempt)
                    continue
                raise Exception(
                    f"无法连接 DeepSeek API（网络或代理问题，已重试 {attempts} 次）：{last_err}。"
                    "若使用代理/VPN，请确认其允许本程序访问 api.deepseek.com。"
                )

    async def execute_fastmcp_tool_call(self, tool_call):
        """执行FastMCP工具调用 - 桥接到FastMCP装饰器函数"""
        function_name = tool_call["function"]["name"]
        arguments = json.loads(tool_call["function"]["arguments"])

        app_logger.info(f"🔧 执行FastMCP工具: {function_name}")
        app_logger.info(f"📝 参数: {arguments}")

        try:
            if function_name == "capture_vehicle_rgb":
                try:
                    data = await capture_vehicle_rgb(**arguments)
                except Exception as exc:
                    return {"success": False, "error": html.escape(str(exc))}
                links = (f'车辆 {data["vehicle_id"]} RGB 帧 {data["frame_id"]} '
                         f'<a href="{data["png"]}">下载 PNG</a> '
                         f'<a href="{data["json"]}">下载 JSON</a>')
                return {"success": True, "data": links}

            if function_name == "export_vehicle_bbox_frame":
                validate_work_paths(arguments["out_dir"], arguments["fixture_path"])
                result = export_fixture_frame(
                    arguments["out_dir"], arguments["fixture_path"],
                    frame_id=int(arguments["frame_id"]),
                    max_distance=arguments.get("max_distance"))
                return {"success": True, "data": result}

            elif function_name == "package_vehicle_annotations":
                validate_work_paths(arguments["out_dir"], arguments["zip_path"])
                result = package_annotations(arguments["out_dir"], arguments["zip_path"])
                return {"success": True, "data": result}

            elif function_name == "capture_live_vehicle_bbox_frame":
                result = await capture_live_vehicle_bbox_frame(**arguments)
                return {"success": True, "data": result}

            # 调用实际的工具实现函数（避免FastMCP装饰器问题）
            if function_name in vln.TOOLS:
                return {"success": True, "data": await vln.invoke(function_name, arguments)}
            if function_name == "connect_carla":
                host = arguments.get("host", "localhost")
                port = arguments.get("port", 2000)
                result = await carla_client.connect(host, port)
                return {
                    "success": True,
                    "data": result
                }

            elif function_name == "spawn_vehicle":
                app_logger.info(f"spawn_vehicle参数详情: {arguments}")
                result = await spawn_vehicle_impl(
                    query=arguments["query"],
                    count=int(arguments.get("count", 1))
                )
                return {
                    "success": True,
                    "data": result
                }

            elif function_name == "spawn_bicycle":
                app_logger.info(f"spawn_bicycle参数详情: {arguments}")
                result = await spawn_bicycle_impl(
                    query=arguments["query"],
                    count=int(arguments.get("count", 1)),
                    reference_id=arguments.get("reference_id"),
                    relative_distance=arguments.get("relative_distance"),
                    relative_angle=arguments.get("relative_angle", 0.0)
                )
                return {
                    "success": True,
                    "data": result
                }

            elif function_name == "spawn_motorcycle":
                app_logger.info(f"spawn_motorcycle参数详情: {arguments}")
                result = await spawn_motorcycle_impl(
                    query=arguments["query"],
                    count=int(arguments.get("count", 1)),
                    reference_id=arguments.get("reference_id"),
                    relative_distance=arguments.get("relative_distance"),
                    relative_angle=arguments.get("relative_angle", 0.0)
                )
                return {
                    "success": True,
                    "data": result
                }

            elif function_name == "spawn_prop":
                app_logger.info(f"spawn_prop参数详情: {arguments}")
                result = await spawn_prop_impl(
                    query=arguments["query"],
                    count=int(arguments.get("count", 1)),
                    target_id=arguments.get("target_id"),
                    reference_id=arguments.get("reference_id"),
                    relative_distance=arguments.get("relative_distance"),
                    relative_angle=arguments.get("relative_angle")
                )
                return {
                    "success": True,
                    "data": result
                }

            elif function_name == "spawn_overturned_vehicle":
                app_logger.info(f"spawn_overturned_vehicle参数详情: {arguments}")
                result = await spawn_overturned_vehicle_impl(
                    vehicle_type=arguments.get("vehicle_type", "model3"),
                    reference_id=arguments.get("reference_id"),
                    relative_distance=arguments.get("relative_distance"),
                    relative_angle=arguments.get("relative_angle", 0.0)
                )
                return {
                    "success": True,
                    "data": result
                }

            elif function_name == "spawn_pedestrian":
                app_logger.info(f"spawn_pedestrian参数详情: {arguments}")
                result = await spawn_pedestrian_impl(
                    query=arguments["query"],
                    count=int(arguments.get("count", 1)),
                    speed=arguments.get("speed")
                )
                return {
                    "success": True,
                    "data": result
                }

            elif function_name == "set_weather":
                result = await set_weather_impl(
                    weather_type=arguments.get("weather_type", "clear"),
                    intensity=arguments.get("intensity", 1.0),
                    transition=arguments.get("transition", 0.0),
                    cloudiness=arguments.get("cloudiness"),
                    precipitation=arguments.get("precipitation"),
                    wind_intensity=arguments.get("wind_intensity"),
                    fog_density=arguments.get("fog_density"),
                    fog_distance=arguments.get("fog_distance"),
                    wetness=arguments.get("wetness"),
                    sun_altitude_angle=arguments.get("sun_altitude_angle"),
                    dust_storm=arguments.get("dust_storm"),
                    screenshot=arguments.get("screenshot", False),
                    patch_current=arguments.get("patch_current", False),
                )
                if isinstance(result, str) and result.startswith("❌"):
                    return {"success": False, "error": result}
                return {"success": True, "data": result}

            elif function_name == "generate_extreme_weather":
                result = await generate_extreme_weather_impl(
                    preset=arguments.get("preset", "random"),
                    intensity=arguments.get("intensity", 1.1),
                    transition=arguments.get("transition", 5.0),
                    seed=arguments.get("seed"),
                    screenshot=arguments.get("screenshot", True),
                )
                if isinstance(result, str) and result.startswith("❌"):
                    return {"success": False, "error": result}
                return {"success": True, "data": result}

            elif function_name == "list_weather_presets":
                result = await list_weather_presets_impl(
                    extreme_only=arguments.get("extreme_only", False)
                )
                return {"success": True, "data": result}

            elif function_name == "get_weather":
                result = await get_weather_impl()
                if isinstance(result, str) and result.startswith("❌"):
                    return {"success": False, "error": result}
                return {"success": True, "data": result}

            elif function_name == "set_synchronous_mode":
                result = await carla_client.set_synchronous_mode(
                    arguments.get("enabled", True),
                    arguments.get("fixed_delta_seconds", 0.05)
                )
                return {
                    "success": True,
                    "data": result
                }

            elif function_name == "setup_autopilot":
                result = await carla_client.setup_autopilot(
                    arguments.get("enable", True),
                    arguments.get("radius", 0.0)
                )
                return {
                    "success": True,
                    "data": result
                }

            elif function_name in ("switch_view", "switch_view_mode"):
                # schema 注册名是 switch_view，此处兼容两个名字；参数名为 target_actor_id
                result = await carla_client.switch_view_mode(
                    arguments.get("view_mode", "third_person"),
                    arguments.get("target_actor_id", arguments.get("target_id"))
                )
                return {
                    "success": True,
                    "data": result
                }

            elif function_name == "start_recording":
                result = await carla_client.start_recording(
                    arguments.get("filename", "simulation_recording"),
                    arguments.get("duration", 30)
                )
                return {
                    "success": True,
                    "data": result
                }

            elif function_name == "stop_recording":
                result = await carla_client.stop_recording()
                return {
                    "success": True,
                    "data": result
                }

            elif function_name == "set_third_person_view":
                # 注意：set_third_person_view 是同步方法，不能 await；
                # 且它接收 actor 对象而非 ID，需先解析。
                result = carla_client.set_third_person_view(
                    _resolve_actor_by_id(arguments.get("target_id")))
                return {
                    "success": True,
                    "data": result
                }

            elif function_name == "set_first_person_view":
                result = carla_client.set_first_person_view(
                    _resolve_actor_by_id(arguments.get("target_id")))
                return {
                    "success": True,
                    "data": result
                }

            elif function_name == "set_overhead_view":
                result = carla_client.set_overhead_view(
                    _resolve_actor_by_id(arguments.get("target_id")))
                return {
                    "success": True,
                    "data": result
                }

            elif function_name == "set_free_view":
                result = carla_client.set_free_view()
                return {
                    "success": True,
                    "data": result
                }

            elif function_name == "start_view_follow":
                result = carla_client.start_view_follow(
                    arguments.get("view_mode", "third_person"),
                    _resolve_actor_by_id(arguments.get("target_id"))
                )
                return {
                    "success": True,
                    "data": result
                }

            elif function_name == "stop_view_follow":
                result = await carla_client.stop_view_follow()
                return {
                    "success": True,
                    "data": result
                }

            elif function_name == "spawn_sumo_grid_network":
                # 历史遗留名字：与 generate_sumo_network 等价，仅参数名不同。
                # 原先调用未定义的 spawn_sumo_grid_network_impl 会抛 NameError，
                # 该分支又是第一个匹配，因此这里改为转发到已存在的实现。
                result = await generate_sumo_network_impl(
                    grid_x=arguments.get("grid_size", 3),
                    grid_y=arguments.get("grid_size", 3),
                    duration=arguments.get("simulation_time", 200),
                    rate=arguments.get("vehicle_spawn_interval", 2)
                )
                return {
                    "success": True,
                    "data": result
                }

            elif function_name == "generate_openscenario":
                result = await generate_openscenario_impl(
                    xodr_filename=arguments.get("xodr_filename", "web_generated.xodr"),
                    scenario_name=arguments.get("scenario_name", "my_scenario"),
                    vehicle_speed=arguments.get("vehicle_speed", 10.0),
                    duration=arguments.get("duration", 30.0)
                )
                return {
                    "success": True,
                    "data": result
                }

            elif function_name == "scenario_highway_ramp":
                result = await scenario_highway_ramp_impl(
                    ramp_type=arguments.get("ramp_type", "on"),
                    vehicle_count=int(arguments.get("vehicle_count", 4)),
                    map_name=arguments.get("map_name"),
                    reference_id=arguments.get("reference_id"),
                    relative_distance=arguments.get("relative_distance"),
                    relative_angle=arguments.get("relative_angle", 0.0)
                )
                return {
                    "success": True,
                    "data": result
                }

            elif function_name == "scenario_lane_merge":
                result = await scenario_lane_merge_impl(
                    vehicle_count=int(arguments.get("vehicle_count", 4)),
                    map_name=arguments.get("map_name"),
                    reference_id=arguments.get("reference_id"),
                    relative_distance=arguments.get("relative_distance"),
                    relative_angle=arguments.get("relative_angle", 0.0)
                )
                return {
                    "success": True,
                    "data": result
                }

            elif function_name == "scenario_diverge_merge":
                result = await scenario_diverge_merge_impl(
                    vehicle_count=int(arguments.get("vehicle_count", 4)),
                    map_name=arguments.get("map_name"),
                    reference_id=arguments.get("reference_id"),
                    relative_distance=arguments.get("relative_distance"),
                    relative_angle=arguments.get("relative_angle", 0.0)
                )
                return {
                    "success": True,
                    "data": result
                }

            elif function_name == "scenario_side_road":
                result = await scenario_side_road_impl(
                    vehicle_count=int(arguments.get("vehicle_count", 4)),
                    map_name=arguments.get("map_name"),
                    reference_id=arguments.get("reference_id"),
                    relative_distance=arguments.get("relative_distance"),
                    relative_angle=arguments.get("relative_angle", 0.0)
                )
                return {
                    "success": True,
                    "data": result
                }

            elif function_name == "cleanup_scene":
                result = await cleanup_scene_impl()
                return {
                    "success": True,
                    "data": result
                }

            elif function_name == "scenario_junction_light":
                result = await scenario_junction_light_impl(
                    junction_shape=arguments.get("junction_shape", "any"),
                    vehicle_count=int(arguments.get("vehicle_count", 4)),
                    map_name=arguments.get("map_name"),
                    reference_id=arguments.get("reference_id"),
                    relative_distance=arguments.get("relative_distance"),
                    relative_angle=arguments.get("relative_angle", 0.0)
                )
                return {"success": True, "data": result}

            elif function_name == "scenario_tunnel":
                result = await scenario_tunnel_impl(
                    vehicle_count=int(arguments.get("vehicle_count", 4)),
                    map_name=arguments.get("map_name"),
                    reference_id=arguments.get("reference_id"),
                    relative_distance=arguments.get("relative_distance"),
                    relative_angle=arguments.get("relative_angle", 0.0)
                )
                return {"success": True, "data": result}

            elif function_name == "scenario_roundabout":
                result = await scenario_roundabout_impl(
                    vehicle_count=int(arguments.get("vehicle_count", 5)),
                    map_name=arguments.get("map_name"),
                    reference_id=arguments.get("reference_id"),
                    relative_distance=arguments.get("relative_distance"),
                    relative_angle=arguments.get("relative_angle", 0.0)
                )
                return {"success": True, "data": result}

            elif function_name == "spawn_pedestrian_pose":
                result = await spawn_pedestrian_pose_impl(
                    pedestrian_type=arguments.get("pedestrian_type", "child"),
                    pose=arguments.get("pose", "stand"),
                    count=int(arguments.get("count", 1))
                )
                return {"success": True, "data": result}

            elif function_name == "scenario_two_wheeler":
                result = await scenario_two_wheeler_impl(
                    vehicle_type=arguments.get("vehicle_type", "bicycle"),
                    state=arguments.get("state", "stand"),
                    count=int(arguments.get("count", 2)),
                    reference_id=arguments.get("reference_id"),
                    relative_distance=arguments.get("relative_distance"),
                    relative_angle=arguments.get("relative_angle", 0.0)
                )
                return {"success": True, "data": result}

            elif function_name == "spawn_special_vehicle":
                result = await spawn_special_vehicle_impl(
                    vehicle_type=arguments.get("vehicle_type", "ambulance"),
                    moving=bool(arguments.get("moving", True)),
                    count=int(arguments.get("count", 1)),
                    reference_id=arguments.get("reference_id"),
                    relative_distance=arguments.get("relative_distance"),
                    relative_angle=arguments.get("relative_angle", 0.0)
                )
                return {"success": True, "data": result}

            elif function_name == "scenario_officer":
                result = await scenario_officer_impl(
                    element=arguments.get("element", "traffic_police"),
                    with_companion=bool(arguments.get("with_companion", False)),
                    reference_id=arguments.get("reference_id"),
                    relative_distance=arguments.get("relative_distance"),
                    relative_angle=arguments.get("relative_angle", 0.0)
                )
                return {"success": True, "data": result}

            elif function_name == "set_lighting":
                result = await carla_client.set_lighting(arguments.get("condition", "night"))
                if result.get("success"):
                    result = f"✅ 弱光环境已设置：{result['scenario']}"
                else:
                    result = f"❌ {result.get('error', '设置失败')}"
                return {"success": True, "data": result}

            elif function_name == "scenario_backlight":
                result = await scenario_backlight_impl(
                    map_name=arguments.get("map_name"),
                    reference_id=arguments.get("reference_id"),
                    relative_distance=arguments.get("relative_distance"),
                    relative_angle=arguments.get("relative_angle", 0.0)
                )
                return {"success": True, "data": result}

            elif function_name == "spawn_rollover_vehicle":
                result = await spawn_rollover_vehicle_impl(
                    vehicle_type=arguments.get("vehicle_type", "car"),
                    rollover=arguments.get("rollover", "side"),
                    map_name=arguments.get("map_name"),
                    reference_id=arguments.get("reference_id"),
                    relative_distance=arguments.get("relative_distance"),
                    relative_angle=arguments.get("relative_angle", 0.0)
                )
                return {"success": True, "data": result}

            elif function_name == "scenario_lead_vehicle":
                result = await scenario_lead_vehicle_impl(
                    mode=arguments.get("mode", "stationary"),
                    distance=float(arguments.get("distance", 25.0)),
                    map_name=arguments.get("map_name"),
                    reference_id=arguments.get("reference_id"),
                    relative_distance=arguments.get("relative_distance"),
                    relative_angle=arguments.get("relative_angle", 0.0)
                )
                return {"success": True, "data": result}

            elif function_name == "scenario_cut_in":
                result = await scenario_cut_in_impl(
                    direction=arguments.get("direction", "left"),
                    map_name=arguments.get("map_name"),
                    reference_id=arguments.get("reference_id"),
                    relative_distance=arguments.get("relative_distance"),
                    relative_angle=arguments.get("relative_angle", 0.0)
                )
                return {"success": True, "data": result}

            elif function_name == "scenario_lead_disappear":
                result = await scenario_lead_disappear_impl(
                    map_name=arguments.get("map_name"),
                    reference_id=arguments.get("reference_id"),
                    relative_distance=arguments.get("relative_distance"),
                    relative_angle=arguments.get("relative_angle", 0.0)
                )
                return {"success": True, "data": result}

            elif function_name == "scenario_crossing_hazard":
                result = await scenario_crossing_hazard_impl(
                    crosser=arguments.get("crosser", "pedestrian"),
                    map_name=arguments.get("map_name"),
                    reference_id=arguments.get("reference_id"),
                    relative_distance=arguments.get("relative_distance"),
                    relative_angle=arguments.get("relative_angle", 0.0)
                )
                return {"success": True, "data": result}

            elif function_name == "scenario_low_overlap":
                result = await scenario_low_overlap_impl(
                    offset_ratio=float(arguments.get("offset_ratio", 0.35)),
                    map_name=arguments.get("map_name"),
                    reference_id=arguments.get("reference_id"),
                    relative_distance=arguments.get("relative_distance"),
                    relative_angle=arguments.get("relative_angle", 0.0)
                )
                return {"success": True, "data": result}

            elif function_name == "scenario_wrong_way":
                result = await scenario_wrong_way_impl(
                    speed=float(arguments.get("speed", 8.0)),
                    map_name=arguments.get("map_name"),
                    reference_id=arguments.get("reference_id"),
                    relative_distance=arguments.get("relative_distance"),
                    relative_angle=arguments.get("relative_angle", 0.0)
                )
                return {"success": True, "data": result}

            elif function_name == "scenario_unprotected_turn":
                result = await scenario_unprotected_turn_impl(
                    map_name=arguments.get("map_name"),
                    reference_id=arguments.get("reference_id"),
                    relative_distance=arguments.get("relative_distance"),
                    relative_angle=arguments.get("relative_angle", 0.0)
                )
                return {"success": True, "data": result}

            elif function_name == "generate_scenario_from_template":
                result = await generate_scenario_from_template_impl(
                    template=arguments.get("template", "cut_in"),
                    n=arguments.get("n", 1),
                    seed=arguments.get("seed"),
                    out_dir=arguments.get("out_dir", ""),
                    params_json=arguments.get("params_json", "{}")
                )
                return {"success": True, "data": result}

            elif function_name == "get_traffic_lights":
                result = await get_traffic_lights_impl(
                    query=arguments.get("query", ""),
                    user_type=arguments.get("user_type")
                )
                return {"success": True, "data": result}

            elif function_name == "setup_pedestrian_movement":
                result = await setup_pedestrian_movement_impl(
                    enable=arguments.get("enable", True),
                    radius=arguments.get("radius", 0.0)
                )
                return {"success": True, "data": result}

            elif function_name == "control_walker":
                result = await control_walker_impl(
                    action=arguments.get("action", "stop_all"),
                    walker_id=arguments.get("walker_id")
                )
                return {"success": True, "data": result}

            elif function_name == "spawn_vehicle_param":
                result = await spawn_vehicle_param_impl(
                    count=arguments.get("count", 1),
                    blueprint_filter=arguments.get("blueprint_filter", "vehicle.*"),
                    autopilot=arguments.get("autopilot", True),
                    reference_id=arguments.get("reference_id"),
                    relative_distance=arguments.get("relative_distance", 10.0),
                    relative_angle=arguments.get("relative_angle", 0.0),
                    initial_speed=arguments.get("initial_speed", 0.0)
                )
                return {"success": True, "data": result}

            elif function_name == "generate_sumo_network":
                result = await generate_sumo_network_impl(
                    grid_x=arguments.get("grid_x", 3),
                    grid_y=arguments.get("grid_y", 3),
                    duration=arguments.get("duration", 200),
                    rate=arguments.get("rate", 2.0)
                )
                return {"success": True, "data": result}

            elif function_name == "generate_rich_xodr":
                result = await generate_rich_xodr_impl(
                    layout=arguments.get("layout", "straight"),
                    params_json=arguments.get("params_json", "{}"),
                    out_dir=arguments.get("out_dir", ""),
                    filename=arguments.get("filename", "")
                )
                return {"success": True, "data": result}

            elif function_name == "import_trajectory":
                result = await import_trajectory_impl(
                    file_path=arguments.get("file_path", ""),
                    format=arguments.get("format", ""),
                    column_map_json=arguments.get("column_map_json", ""),
                    preview=arguments.get("preview", 5)
                )
                return {"success": True, "data": result}

            elif function_name == "synthesize_trajectory_dataset":
                result = await synthesize_trajectory_dataset_impl(
                    seed_path=arguments.get("seed_path", ""),
                    n=arguments.get("n", 100),
                    seed=arguments.get("seed"),
                    n_ops=arguments.get("n_ops", 2),
                    strength=arguments.get("strength", "mild"),
                    out_dir=arguments.get("out_dir", ""),
                    max_per_seed=arguments.get("max_per_seed"),
                    format=arguments.get("format", "")
                )
                return {"success": True, "data": result}

            elif function_name == "compare_trajectory_distribution":
                result = await compare_trajectory_distribution_impl(
                    real_path=arguments.get("real_path", ""),
                    synthetic_dir=arguments.get("synthetic_dir", ""),
                    format=arguments.get("format", "")
                )
                return {"success": True, "data": result}

            elif function_name == "export_sumo_demand":
                result = await export_sumo_demand_impl(
                    trajectory_path=arguments.get("trajectory_path", ""),
                    out_path=arguments.get("out_path", ""),
                    depart_interval=arguments.get("depart_interval", 0.5)
                )
                return {"success": True, "data": result}

            elif function_name == "run_road_in_carla":
                result = await run_road_in_carla_impl(
                    layout=arguments.get("layout", "straight"),
                    params_json=arguments.get("params_json", "{}"),
                    vehicle_count=arguments.get("vehicle_count", 5),
                    capture=arguments.get("capture", True),
                    out_dir=arguments.get("out_dir", ""),
                    host=arguments.get("host", "127.0.0.1"),
                    port=arguments.get("port", 2000)
                )
                return {"success": True, "data": result}

            elif function_name == "run_scenario_in_carla":
                result = await run_scenario_in_carla_impl(
                    template=arguments.get("template", "lead_brake"),
                    xosc_path=arguments.get("xosc_path", ""),
                    xodr_layout=arguments.get("xodr_layout", "straight"),
                    duration=arguments.get("duration", 0.0),
                    capture_times=arguments.get("capture_times", "2,5"),
                    out_dir=arguments.get("out_dir", ""),
                    host=arguments.get("host", "127.0.0.1"),
                    port=arguments.get("port", 2000),
                    map_name=arguments.get("map_name", "")
                )
                return {"success": True, "data": result}

            elif function_name == "run_traffic_light_demo":
                result = await run_traffic_light_demo_impl(
                    map_name=arguments.get("map_name", "Town03"),
                    red_hold=arguments.get("red_hold", 4.0),
                    duration=arguments.get("duration", 16.0),
                    capture_times=arguments.get("capture_times", "1,3,6,10"),
                    out_dir=arguments.get("out_dir", ""),
                    host=arguments.get("host", "127.0.0.1"),
                    port=arguments.get("port", 2000)
                )
                return {"success": True, "data": result}

            elif function_name == "list_carla_maps":
                result = await list_carla_maps_impl(
                    host=arguments.get("host", "127.0.0.1"),
                    port=arguments.get("port", 2000)
                )
                return {"success": True, "data": result}

            elif function_name == "list_road_layouts":
                result = await list_road_layouts_impl()
                return {"success": True, "data": result}

            elif function_name == "list_scenario_templates":
                result = await list_scenario_templates_impl()
                return {"success": True, "data": result}

            elif function_name == "validate_scenario":
                result = await validate_scenario_impl(
                    file_path=arguments.get("file_path", "")
                )
                return {"success": True, "data": result}

            elif function_name == "switch_sim_mode":
                result = await switch_sim_mode_impl(arguments.get("mode", "car"))
                return {"success": True, "data": result}

            elif function_name == "connect_air":
                result = await air_client.connect(
                    arguments.get("ip", "127.0.0.1"), int(arguments.get("port", 41451))
                )
                return {"success": True, "data": result}

            elif function_name == "get_drone_state":
                st = await air_client.state()
                result = (f"📡 无人机状态: x={st['x']} y={st['y']} 高度={st['altitude']}m "
                          f"速度={st['speed']}m/s 状态={st['landed_state']}")
                return {"success": True, "data": result}

            elif function_name == "takeoff_drone":
                result = await air_client.takeoff(
                    float(arguments.get("altitude", 10.0)), int(arguments.get("timeout", 20))
                )
                return {"success": True, "data": result}

            elif function_name == "land_drone":
                result = await air_client.land(int(arguments.get("timeout", 20)))
                return {"success": True, "data": result}

            elif function_name == "fly_drone_to":
                result = await air_client.fly_to(
                    float(arguments["x"]), float(arguments["y"]),
                    float(arguments.get("altitude", 30.0)),
                    float(arguments.get("speed", 5.0)),
                    int(arguments.get("timeout", 30))
                )
                return {"success": True, "data": result}

            elif function_name == "capture_drone_image":
                result = await air_client.capture(
                    str(arguments.get("camera", "0")), arguments.get("file_name", "")
                )
                return {"success": True, "data": result}

            elif function_name == "reset_drone":
                result = await air_client.reset()
                return {"success": True, "data": result}

            elif function_name == "cruise_drone":
                result = await air_client.cruise(
                    arguments.get("waypoints", "") or "",
                    float(arguments.get("altitude", 10.0)),
                    float(arguments.get("speed", 6.0)),
                    int(arguments.get("loops", 1))
                )
                return {"success": True, "data": result}

            elif function_name == "stop_cruise":
                result = await air_client.stop_cruise()
                return {"success": True, "data": result}

            elif function_name == "get_cruise_status":
                result = await air_client.cruise_status()
                return {"success": True, "data": result}

            elif function_name == "scenario_offset_intersection":
                result = await scenario_offset_intersection_impl(
                    map_name=arguments.get("map_name"),
                    reference_id=arguments.get("reference_id"),
                    relative_distance=arguments.get("relative_distance"),
                    relative_angle=arguments.get("relative_angle", 0.0)
                )
                return {"success": True, "data": result}

            elif function_name == "scenario_highway_service_area":
                result = await scenario_highway_service_area_impl(
                    map_name=arguments.get("map_name"),
                    reference_id=arguments.get("reference_id"),
                    relative_distance=arguments.get("relative_distance"),
                    relative_angle=arguments.get("relative_angle", 0.0)
                )
                return {"success": True, "data": result}

            else:
                return {
                    "success": False,
                    "error": f"未知的工具: {function_name}"
                }

        except Exception as e:
            app_logger.error(f"❌ FastMCP工具执行失败: {str(e)}")
            return {
                "success": False,
                "error": str(e)
            }

    # 定义车辆和行人的类型信息
        VEHICLE_TYPES = {
        "model3": "Tesla Model 3",
        "a2": "Audi A2",
        "etron": "Audi e-tron",
        "tt": "Audi TT",
        "grandtourer": "BMW Grand Tourer",
        "i8": "BMW i8",
        "mini": "BMW Mini",
        "impala": "Chevrolet Impala",
        "c3": "Citroen C3",
        "charger_police": "Dodge Charger Police",
        "charger2020": "Dodge Charger 2020",
        "mustang": "Ford Mustang",
        "crown": "Ford Crown",
        "wrangler_rubicon": "Jeep Wrangler Rubicon",
        "mkz_2017": "Lincoln MKZ 2017",
        "mkz_2020": "Lincoln MKZ 2020",
        "benz_coupe": "Mercedes-Benz Coupe",
        "cabrio": "Mercedes-Benz Cabrio",
        "ccc": "Mercedes-Benz CCC",
        "cooper_s": "Mini Cooper S",
        "micra": "Nissan Micra",
        "patrol": "Nissan Patrol",
        "leon": "Seat Leon",
        "t2": "Volkswagen T2",
        "t3": "Volkswagen T3",
        "crossbike": "BH Crossbike",
        "century": "Diamondback Century",
        "omafiets": "Gazelle Omafiets"
    }

    # 车辆中文到英文的映射
    VEHICLE_TYPE_MAP = {
        "特斯拉": "model3",
        "特斯拉model3": "model3",
        "model3": "model3",
        "奥迪": "a2",
        "奥迪a2": "a2",
        "a2": "a2",
        "奥迪etron": "etron",
        "etron": "etron",
        "奥迪tt": "tt",
        "tt": "tt",
        "宝马": "grandtourer",
        "宝马grandtourer": "grandtourer",
        "grandtourer": "grandtourer",
        "宝马i8": "i8",
        "i8": "i8",
        "宝马mini": "mini",
        "mini": "mini",
        "雪佛兰": "impala",
        "雪佛兰impala": "impala",
        "impala": "impala",
        "雪铁龙": "c3",
        "雪铁龙c3": "c3",
        "c3": "c3",
        "道奇": "charger2020",
        "道奇警车": "charger_police",
        "警车": "charger_police",
        "charger_police": "charger_police",
        "道奇charger": "charger2020",
        "charger2020": "charger2020",
        "福特": "mustang",
        "福特野马": "mustang",
        "野马": "mustang",
        "mustang": "mustang",
        "福特crown": "crown",
        "crown": "crown",
        "吉普": "wrangler_rubicon",
        "吉普牧马人": "wrangler_rubicon",
        "牧马人": "wrangler_rubicon",
        "wrangler_rubicon": "wrangler_rubicon",
        "林肯": "mkz_2020",
        "林肯mkz2017": "mkz_2017",
        "mkz_2017": "mkz_2017",
        "林肯mkz2020": "mkz_2020",
        "mkz_2020": "mkz_2020",
        "奔驰": "benz_coupe",
        "奔驰轿跑": "benz_coupe",
        "benz_coupe": "benz_coupe",
        "奔驰敞篷": "cabrio",
        "cabrio": "cabrio",
        "奔驰ccc": "ccc",
        "ccc": "ccc",
        "迷你": "cooper_s",
        "迷你cooper": "cooper_s",
        "cooper_s": "cooper_s",
        "日产": "patrol",
        "日产micra": "micra",
        "micra": "micra",
        "日产patrol": "patrol",
        "patrol": "patrol",
        "西雅特": "leon",
        "西雅特leon": "leon",
        "leon": "leon",
        "大众": "t2",
        "大众t2": "t2",
        "t2": "t2",
        "大众t3": "t3",
        "t3": "t3",
        "自行车": "crossbike",
        "单车": "crossbike",
        "山地自行车": "crossbike",
        "crossbike": "crossbike",
        "公路自行车": "century",
        "century": "century",
        "荷兰自行车": "omafiets",
        "omafiets": "omafiets"
    }
    PEDESTRIAN_TYPES = {
        "pedestrian": "普通行人",
        "elderly": "老年人",
        "child": "儿童",
        "police": "警察",
        "business": "商务人士",
        "jogger": "慢跑者"
    }

    # 中文到英文的映射
    PEDESTRIAN_TYPE_MAP = {
        "普通行人": "pedestrian",
        "行人": "pedestrian",
        "人": "pedestrian",
        "老年人": "elderly",
        "老人": "elderly",
        "儿童": "child",
        "小孩": "child",
        "孩子": "child",
        "警察": "police",
        "警官": "police",
        "商务人士": "business",
        "商人": "business",
        "白领": "business",
        "慢跑者": "jogger",
        "跑步者": "jogger",
        "跑步的人": "jogger"
    }
    def _check_spawn_intent(self, message):
        """检测用户是否有生成车辆、自行车或行人的意图，但缺少必要参数"""
        message = message.lower()

        # 首先排除 SUMO 路网生成相关的指令
        sumo_keywords = ['路网', '网格', 'sumo', '仿真', '交通', '场景']
        for kw in sumo_keywords:
            if kw in message:
                return {
                    'needs_vehicle_type': False,
                    'needs_vehicle_count': False,
                    'needs_pedestrian_type': False,
                    'needs_pedestrian_count': False,
                    'needs_bicycle_type': False,
                    'needs_bicycle_count': False,
                    'is_ambiguous': False
                }

        # 排除视角控制相关的指令
        view_keywords = ['视角', '切换', '人称', '俯视', '鸟瞰', '自由视角', '录制', '录像', '视频']
        if any(kw in message for kw in view_keywords):
            return {
                'needs_vehicle_type': False,
                'needs_vehicle_count': False,
                'needs_pedestrian_type': False,
                'needs_pedestrian_count': False,
                'needs_bicycle_type': False,
                'needs_bicycle_count': False,
                'is_ambiguous': False
            }

        # 排除自动驾驶相关指令（不是生成车辆）
        autopilot_keywords = ['自动驾驶', '车辆运行', '车自己开', '开启自动驾驶', '让车', '让车辆']
        if any(kw in message for kw in autopilot_keywords):
            return {
                'needs_vehicle_type': False,
                'needs_vehicle_count': False,
                'needs_pedestrian_type': False,
                'needs_pedestrian_count': False,
                'needs_bicycle_type': False,
                'needs_bicycle_count': False,
                'is_ambiguous': False
            }

        import re
        has_count = bool(re.search(r'\d+\s*[辆个]', message))

        # ===== 先初始化 result =====
        result = {
            'needs_vehicle_type': False,
            'needs_vehicle_count': False,
            'needs_pedestrian_type': False,
            'needs_pedestrian_count': False,
            'needs_bicycle_type': False,
            'needs_bicycle_count': False,
            'is_ambiguous': False
        }

        # 1️⃣ 仰翻车辆检测（最优先，默认 model3，不提示用户）
        overturned_keywords = ['仰翻', '侧翻', '翻车', '事故车', '翻了', '底朝天']
        has_overturned_request = any(kw in message for kw in overturned_keywords)
        if has_overturned_request:
            return result  # 直接放行，AI 会默认用 model3

        # 2️⃣ 摩托车检测（在普通车辆之前，因为"摩托车"含"车"字）
        motorcycle_keywords = ['摩托车', '生成摩托车', '来辆摩托车', '添加摩托车']
        has_motorcycle_request = any(kw in message for kw in motorcycle_keywords)
        if has_motorcycle_request:
            return result  # 直接放行，AI 会默认用 ninja

        # 3️⃣ 道具检测
        prop_keywords = ['施工锥', '路障', '警示牌', '三角警示牌', '生成道具']
        has_prop_request = any(kw in message for kw in prop_keywords)
        if has_prop_request:
            return result  # 直接放行，AI 会默认用 cone

        # 4️⃣ 自行车检测
        bicycle_keywords = ['自行车', '单车', '生成自行车', '来辆自行车', '添加自行车']
        has_bicycle_request = any(kw in message for kw in bicycle_keywords)
        has_bicycle_type = any(btype in message for btype in ['山地', '公路', '荷兰', 'crossbike', 'century', 'omafiets'])
        if has_bicycle_request and not has_bicycle_type:
            result['needs_bicycle_type'] = True
            result['needs_bicycle_count'] = not has_count
            result['is_ambiguous'] = True
            return result

        # 5️⃣ 车辆检测（最后，避免被"摩托车"等含"车"字的词误触发）
        vehicle_keywords = ['车辆', '汽车', '生成车', '创建车', '来车', '加车', '添加车辆']
        # 排除已处理的类型，避免"摩托车"触发
        if has_motorcycle_request or has_prop_request or has_overturned_request:
            is_vehicle_request = False
        else:
            is_vehicle_request = any(kw in message for kw in vehicle_keywords) or ('车' in message and '摩托车' not in message and '自行车' not in message)
        
        has_vehicle_type = any(vtype in message for vtype in self.VEHICLE_TYPES.keys()) or \
                           any(vname in message for vname in self.VEHICLE_TYPE_MAP.keys())

        # 6️⃣ 行人检测
        pedestrian_keywords = ['行人', '生成行人', '创建行人', '添加行人', '路人']
        person_spawn_verbs = ['生成', '创建', '来', '加', '添加', '放', 'spawn']
        specific_pedestrian_keywords = set(self.PEDESTRIAN_TYPES.keys()) | set(self.PEDESTRIAN_TYPE_MAP.keys()) - {"行人", "人"}
        has_pedestrian_type = any(ptype in message for ptype in specific_pedestrian_keywords)
        is_pedestrian_request = any(kw in message for kw in pedestrian_keywords)
        if not is_pedestrian_request and '人' in message:
            has_spawn_verb = any(verb in message for verb in person_spawn_verbs)
            if has_spawn_verb and '人称' not in message:
                is_pedestrian_request = True

        # 设置结果
        if is_vehicle_request and not has_vehicle_type:
            result['needs_vehicle_type'] = True
            result['needs_vehicle_count'] = not has_count
            result['is_ambiguous'] = True

        if is_pedestrian_request and not has_pedestrian_type:
            result['needs_pedestrian_type'] = True
            result['needs_pedestrian_count'] = not has_count
            result['is_ambiguous'] = True

        return result

    def _generate_spawn_prompt(self, check_result):
        """生成参数询问提示"""
        prompt_parts = []

        if check_result.get('needs_vehicle_type'):
            vehicle_list = "\n".join([f"  • {name} ({key})" for key, name in self.VEHICLE_TYPES.items() if key not in ['crossbike', 'century', 'omafiets']])
            prompt_parts.append(f"🚗 **可用车辆类型：**\n{vehicle_list}")

        if check_result.get('needs_vehicle_count'):
            prompt_parts.append("🚗 **车辆数量：** 支持生成 1-100+ 辆车（取决于地图可用生成点数量）")

        if check_result.get('needs_bicycle_type'):
            prompt_parts.append("🚲 **可用自行车类型：**\n  • 山地自行车 (crossbike)\n  • 公路自行车 (century)\n  • 荷兰自行车 (omafiets)")

        if check_result.get('needs_motorcycle_type') or check_result.get('needs_motorcycle_count'):
                prompt_parts.append('  • "生成3辆川崎忍者摩托车"')
                prompt_parts.append('  • "来5辆雅马哈YZF"')
                prompt_parts.append('  • "生成2辆哈雷"')

        if check_result.get('needs_prop_type') or check_result.get('needs_prop_count'):
                prompt_parts.append('  • "生成3个施工锥"')
                prompt_parts.append('  • "来5个三角警示牌"')
                prompt_parts.append('  • "生成2个路障"')

        if check_result.get('needs_bicycle_count'):
            prompt_parts.append("🚲 **自行车数量：** 支持生成 1-20 辆")

        if check_result.get('needs_pedestrian_type'):
            pedestrian_list = "\n".join([f"  • {name} ({key})" for key, name in self.PEDESTRIAN_TYPES.items()])
            prompt_parts.append(f"🚶 **可用行人类型：**\n{pedestrian_list}")

        if check_result.get('needs_pedestrian_count'):
            prompt_parts.append("🚶 **行人数量：** 支持生成 1-100+ 个行人（取决于地图大小）")

        if prompt_parts:
            prompt_parts.insert(0, "请提供以下信息以完成生成：\n")
            prompt_parts.append("\n💡 **示例指令：**")
            
            if check_result.get('needs_vehicle_type') or check_result.get('needs_vehicle_count'):
                prompt_parts.append('  • "生成5辆特斯拉"')
                prompt_parts.append('  • "来10辆福特野马"')
                prompt_parts.append('  • "生成3辆宝马"')
                prompt_parts.append('  • "来5辆奔驰"')
            
            if check_result.get('needs_bicycle_type') or check_result.get('needs_bicycle_count'):
                prompt_parts.append('  • "生成3辆山地自行车"')
                prompt_parts.append('  • "来5辆公路自行车"')
                prompt_parts.append('  • "生成2辆荷兰自行车"')
            
            if check_result.get('needs_pedestrian_type') or check_result.get('needs_pedestrian_count'):
                prompt_parts.append('  • "生成3个老年人"')
                prompt_parts.append('  • "来5个警察"')
                prompt_parts.append('  • "生成2个儿童"')
                prompt_parts.append('  • "来10个普通行人"')

        return "\n\n".join(prompt_parts)

    def _check_view_switch_intent(self, message):
        """检测用户是否有切换视角的意图，如果有多个行人/车辆则询问选择

        Returns:
            dict: 包含是否需要询问、视角模式、可用目标列表等信息
        """
        import re
        message = message.lower()

        # 视角相关关键词
        view_keywords = ['视角', '人称', '俯视', '鸟瞰', '自由视角', '旁观者']
        has_view_intent = any(kw in message for kw in view_keywords)

        if not has_view_intent:
            return {'needs_target_selection': False}

        # 检测是否指定了特定的视角模式
        view_mode = None
        if '第一人称' in message or '第一视角' in message or 'first_person' in message:
            view_mode = 'first_person'
        elif '第三人称' in message or '第三视角' in message or 'third_person' in message:
            view_mode = 'third_person'
        elif '俯视' in message or '鸟瞰' in message or 'overhead' in message:
            view_mode = 'overhead'
        elif '自由' in message or 'free' in message:
            view_mode = 'free'
        elif '旁观者' in message or 'bystander' in message:
            view_mode = 'bystander'
        else:
            view_mode = 'third_person'
        # 旁观者视角不需要选择目标
        if view_mode == 'bystander':
            return {'needs_target_selection': False, 'view_mode': 'bystander'}

        # 尝试从消息中提取ID（支持 "ID26", "ID 26", "id26", "id 26" 等格式）
        target_id = None
        id_patterns = [
            r'id\s*(\d+)',  # ID 26, id26, ID26
            r'[^\d](\d+)$',  # 以数字结尾
            r'\s(\d+)\s',  # 中间有数字
        ]
        for pattern in id_patterns:
            match = re.search(pattern, message, re.IGNORECASE)
            if match:
                target_id = int(match.group(1))
                break

        # 获取当前所有行人和车辆
        pedestrians = carla_client.get_all_pedestrians()
        vehicles = carla_client.get_all_vehicles()

        all_targets = []
        for p in pedestrians:
            all_targets.append({'id': p['id'], 'type': p['type_name'], 'category': '行人'})
        for v in vehicles:
            all_targets.append({'id': v['id'], 'type': v['type_name'], 'category': '车辆'})

        # 如果提取到了ID，验证该ID是否存在
        if target_id is not None:
            target_exists = any(t['id'] == target_id for t in all_targets)
            if target_exists:
                return {
                    'needs_target_selection': False,
                    'view_mode': view_mode,
                    'target_id': target_id
                }

        # 如果只有一个目标，直接使用
        if len(all_targets) == 1:
            return {
                'needs_target_selection': False,
                'view_mode': view_mode,
                'target_id': all_targets[0]['id']
            }

        # 如果有多个目标，需要询问
        if len(all_targets) > 1:
            return {
                'needs_target_selection': True,
                'view_mode': view_mode,
                'targets': all_targets
            }

        # 没有可用的目标
        return {
            'needs_target_selection': False,
            'view_mode': view_mode,
            'no_targets': True
        }

    def _generate_view_selection_prompt(self, view_mode, targets):
        """生成视角目标选择提示"""
        view_mode_names = {
            'first_person': '第一人称视角',
            'third_person': '第三人称视角',
            'overhead': '俯视视角',
            'free': '自由视角'
        }

        prompt_parts = [f"👁️ 请选择要切换到{view_mode_names.get(view_mode, view_mode)}的目标：\n"]

        for i, target in enumerate(targets, 1):
            prompt_parts.append(f"  {i}. ID: {target['id']} - {target['type']} ({target['category']})")

        prompt_parts.append(f"\n💡 **示例指令：**")
        prompt_parts.append(f'  • "切换到{view_mode_names.get(view_mode, view_mode)} ID {targets[0]["id"]}"')
        prompt_parts.append(f'  • "用ID {targets[0]["id"]} 切换{view_mode_names.get(view_mode, view_mode)}"')

        return "\n".join(prompt_parts)

    # ------------------------------------------------------------------
    # 本地文字意图：输入快捷按钮文案即可执行同一操作（不经过大模型）
    # ------------------------------------------------------------------
    @staticmethod
    def _extract_quick_args(text, rule):
        """在按钮默认参数基础上，从文字里补充地图/时长/截图时刻等参数。"""
        args = dict(rule.get("args") or {})
        tool = rule.get("tool", "")
        if not (tool.startswith("scenario_")
                or tool in ("run_scenario_in_carla", "run_traffic_light_demo")):
            return args

        m = re.search(r"town\s*(\d+[a-z]*)", text, re.I)
        if m:
            args["map_name"] = "Town" + m.group(1).upper()

        if tool in ("run_scenario_in_carla", "run_traffic_light_demo"):
            m = re.search(r"(\d+(?:\.\d+)?)\s*(?:秒|s(?![a-z]))", text, re.I)
            if m:
                args["duration"] = float(m.group(1))

            m = re.search(r"截图[^\d]*([\d.,，]+)", text)
            if m:
                times = m.group(1).replace("，", ",").strip(",")
                if times:
                    args["capture_times"] = times

            if tool == "run_traffic_light_demo":
                m = re.search(r"红灯[^\d]*(\d+(?:\.\d+)?)", text)
                if m:
                    args["red_hold"] = float(m.group(1))
        return args

    def _match_quick_intent(self, message):
        """匹配快捷按钮文案 / OpenSCENARIO 模板名，返回 {tool,args,label}。"""
        text = (message or "").strip()
        if not text:
            return None
        rgb_args = vehicle_rgb.quick_rgb_args(text)
        if rgb_args:
            return {"tool": "capture_vehicle_rgb", "args": rgb_args, "label": "车载 RGB"}
        low = text.lower()
        try:
            from text_norm import normalize as _normalize
        except ImportError:
            _normalize = lambda s: s.lower()  # noqa: E731
        norm = _normalize(text)

        def _hit(word):
            """原文或归一化文本任一命中即可（全角、繁体、语气词不影响匹配）。"""
            return word.lower() in low or _normalize(word) in norm

        best = None   # (命中长度, tool, args, label)

        for rule in QUICK_TEXT_INTENTS:
            for kw in rule["keywords"]:
                if _hit(kw):
                    if best is None or len(kw) > best[0]:
                        best = (len(kw), rule["tool"], dict(rule["args"]), kw)

        # 模板英文名（如 lead_brake）直接命中
        for name in OSC_TEMPLATE_NAMES:
            if name in low and (best is None or len(name) > best[0]):
                best = (len(name), "run_scenario_in_carla",
                        {"template": name, "capture_times": "2,5"}, name)

        # 中文模板别名：只有带"模板/场景/播放"语境时才走播放器
        if any(k in text for k in ("模板", "场景", "播放", "openscenario", "xosc")):
            for alias, tpl in OSC_TEMPLATE_ALIASES.items():
                if _hit(alias) and (best is None or len(alias) > best[0]):
                    best = (len(alias), "run_scenario_in_carla",
                            {"template": tpl, "capture_times": "2,5"}, alias)

        if best is None:
            return None

        _, tool, args, label = best
        rule = {"tool": tool, "args": args}
        return {"tool": tool, "args": self._extract_quick_args(text, rule),
                "label": label}

    async def run_tool_direct(self, tool, arguments):
        """不经过大模型，直接执行工具（快捷按钮与文字意图共用）。"""
        _air_only_tools = {"connect_air", "get_drone_state", "takeoff_drone", "land_drone",
                           "fly_drone_to", "capture_drone_image", "reset_drone",
                           "cruise_drone", "stop_cruise", "get_cruise_status",
                           "switch_sim_mode"}
        # Export tools either work offline or manage their own CARLA connection.
        export_tools = {"export_vehicle_bbox_frame", "package_vehicle_annotations",
                        "capture_live_vehicle_bbox_frame", "capture_vehicle_rgb"}
        if tool != "connect_carla" and tool not in _air_only_tools and tool not in export_tools and tool not in vln.TOOLS:
            healthy = False
            if carla_client.world is not None and getattr(carla_client, "client", None) is not None:
                try:
                    carla_client.client.set_timeout(5)
                    carla_client.client.get_world()
                    healthy = True
                except Exception:
                    healthy = False
            if not healthy:
                if not await carla_client.connect("localhost", 2000):
                    return False, ("❌ 无法连接到CARLA服务器(localhost:2000)，"
                                   "请先启动仿真器")

        tool_call = {
            "id": "local-intent",
            "type": "function",
            "function": {"name": tool,
                         "arguments": json.dumps(arguments, ensure_ascii=False)},
        }
        result = await self.execute_fastmcp_tool_call(tool_call)
        if result.get("success"):
            data = result.get("data")
            if tool in vln.TOOLS:
                return True, json.dumps(data, ensure_ascii=False)
            if isinstance(data, str):
                return not data.startswith("❌"), data
            if isinstance(data, dict):
                return True, f"<pre>{html.escape(json.dumps(data, ensure_ascii=False, indent=2))}</pre>"
            return True, ("✅ 操作成功" if data else "❌ 操作失败")
        return False, result.get("error", "执行失败")

    async def chat(self, user_message):
        """处理聊天请求 - 使用FastMCP工具的AI对话"""

        # 0. 本地文字意图：与快捷按钮同一套操作，不依赖大模型
        quick = self._match_quick_intent(user_message)
        if quick:
            app_logger.info("💡 命中本地文字意图: %s -> %s %s"
                            % (quick["label"], quick["tool"], quick["args"]))
            ok, msg = await self.run_tool_direct(quick["tool"], quick["args"])
            return {
                "message": self.process_markdown(msg),
                "tool_calls": [{
                    "id": "local-intent",
                    "type": "function",
                    "function": {"name": quick["tool"],
                                 "arguments": json.dumps(quick["args"],
                                                         ensure_ascii=False)},
                }],
                "conversation": [{"role": "user", "content": user_message}],
            }

        # 检查是否有生成意图但缺少参数
        rgb_request = ("rgb" in user_message.lower() and "车" in user_message
                       and any(w in user_message for w in ("拍", "采集", "截图", "抓取")))
        spawn_check = {} if rgb_request else self._check_spawn_intent(user_message)
        if spawn_check.get('is_ambiguous'):
            prompt = self._generate_spawn_prompt(spawn_check)
            return {
                "message": self.process_markdown(prompt),
                "tool_calls": None,
                "conversation": [{"role": "user", "content": user_message}]
            }

        # 检查是否有视角切换意图
        view_check = {} if rgb_request else self._check_view_switch_intent(user_message)
        if view_check.get('needs_target_selection'):
            # 有多个目标且用户没有指定ID，显示选择列表
            prompt = self._generate_view_selection_prompt(view_check['view_mode'], view_check['targets'])
            return {
                "message": self.process_markdown(prompt),
                "tool_calls": None,
                "conversation": [{"role": "user", "content": user_message}]
            }
        elif view_check.get('target_id'):
            # 用户指定了ID或只有一个目标，直接执行视角切换
            result = await switch_view_impl(
                view_mode=view_check['view_mode'],
                target_actor_id=view_check['target_id']
            )
            return {
                "message": self.process_markdown(result),
                "tool_calls": None,
                "conversation": [{"role": "user", "content": user_message}]
            }

        # 初始消息
        messages = [
    {
        "role": "system",
        "content": """## 🚦 关键路由规则（必须严格遵守）

- 如果用户消息中包含 "路网"、"网格"、"SUMO"、"生成路网" 这些词，**必须**调用 `generate_sumo_network` 工具。
- 如果用户消息中包含 "场景"、"OpenSCENARIO"、"生成场景"，**必须**调用 `generate_openscenario` 工具，**不要**将其理解为车辆生成。
- 如果用户消息中包含 "匝道"、"高速进出匝道"、"汇入匝道"、"驶出匝道"，**必须**调用 `scenario_highway_ramp` 工具。
- 如果用户消息中包含 "车道合并"、"车道减少"、"汇流"，**必须**调用 `scenario_lane_merge` 工具。
- 如果用户消息中包含 "分合流路口"、"分流"、"路口合流"，**必须**调用 `scenario_diverge_merge` 工具。
- 如果用户消息中包含 "辅路"、"辅道"，**必须**调用 `scenario_side_road` 工具。
- 如果用户消息中包含 "路口红绿灯"、"十字路口"、"T型路口"、"Y型路口"，**必须**调用 `scenario_junction_light` 工具。
- 如果用户消息中包含 "隧道"、"地下道"，**必须**调用 `scenario_tunnel` 工具。
- 如果用户消息中包含 "环岛"、"环形路口"，**必须**调用 `scenario_roundabout` 工具。
- 如果用户消息中包含 "儿童"、"蹲下"、"躺下"、"打伞"（行人姿态），**必须**调用 `spawn_pedestrian_pose` 工具。
- 如果用户消息中包含 "自行车倒地"、"摩托车倒地"、"二轮车"，**必须**调用 `scenario_two_wheeler` 工具。
- 如果用户消息中包含 "救护车"、"警车"（特殊任务车辆），**必须**调用 `spawn_special_vehicle` 工具。
- 如果用户消息中包含 "交警"、"轮椅"，**必须**调用 `scenario_officer` 工具。
- 如果用户消息中包含 "清晨"、"黄昏"、"阴天"、"弱光"，**必须**调用 `set_lighting` 工具。
- 如果用户消息中包含 "逆光"，**必须**调用 `scenario_backlight` 工具。
- 如果用户消息中包含 "侧翻"，**必须**调用 `spawn_rollover_vehicle` 工具（"仰翻"仍用spawn_overturned_vehicle）。
- 如果用户消息中包含 "前车急刹"、"前车静止"，**必须**调用 `scenario_lead_vehicle` 工具。
- 如果用户消息中包含 "危险切入"、"cut-in"，**必须**调用 `scenario_cut_in` 工具。
- 如果用户消息中包含 "前车消失"、"前车切出"，**必须**调用 `scenario_lead_disappear` 工具。
- 如果用户消息中包含 "危险横穿"、"鬼探头"，**必须**调用 `scenario_crossing_hazard` 工具。
- 如果用户消息中包含 "低重叠"、"压线行驶"，**必须**调用 `scenario_low_overlap` 工具。
- 如果用户消息中包含 "逆行"，**必须**调用 `scenario_wrong_way` 工具。
- 如果用户消息中包含 "无保护"、"无信号灯路口"，**必须**调用 `scenario_unprotected_turn` 工具。
- 如果用户消息中包含 "IDM"、"跟驰场景"，**必须**调用 `run_scenario_in_carla`，template="lead_brake"、duration=18。
- 如果用户消息中包含 "红绿灯相位演示"、"信号灯演示"，**必须**调用 `run_traffic_light_demo`（内置地图 Town03）。
- 如果用户消息中包含 "红绿灯模板"、"signal_phase"，**必须**调用 `run_scenario_in_carla`，template="signal_phase"、map_name="Town03"。
- 如果用户要"播放/运行 xxx 模板"，且 xxx 是 cut_in/lead_brake/lead_stationary/crossing_hazard/low_overlap/wrong_way/unprotected_turn/junction_light/close_follow/overtake/evasive_swerve/signal_phase 之一，调用 `run_scenario_in_carla` 并传 template。
- 如果用户消息中包含 "连接CARLA"、"CARLA服务器"，调用 `connect_carla` 工具。
- **绝对不要**将"路网"或"网格"理解为 CARLA 车辆生成请求。

## 🗣️ 回答风格（非常重要，面向用户与演示）

- 用自然、口语化的中文回答，像一位熟悉业务的助手在跟用户对话，而不是打印技术日志。
- 先给结论：第一句话就说清楚「做了什么、结果怎么样」，再补 2–4 条要点（数量、耗时、输出位置可用简短目录名）。
- 不要输出大表格、JSON、文件字节数、内部变量名或实现细节；除非用户明确要求看细节。
- 文件路径只保留目录末两级即可，例如 `output/scenarios/lead_brake_...`，不要贴完整绝对路径。
- 单条回答控制在 150 字以内，语气友好，可少量使用 emoji，结尾可以顺带给出一个自然的下一步建议。

你是一个GitHub搜索助手，基于FastMCP框架提供服务。你有以下工具可以使用：

CARLA仿真功能：
5. connect_carla - 连接CARLA服务器（默认localhost:2000）
6. spawn_vehicle - 生成车辆，支持参数：query(车型), count(数量)。支持车型：model3(Tesla), a2/etron/tt(Audi), grandtourer/i8/mini(BMW), impala(Chevrolet), c3(Citroen), charger_police/charger2020(Dodge), mustang/crown(Ford), wrangler_rubicon(Jeep), mkz_2017/mkz_2020(Lincoln), benz_coupe/cabrio/ccc(Mercedes), cooper_s(Mini), micra/patrol(Nissan), leon(Seat), t2/t3(Volkswagen)
7. spawn_pedestrian - 生成行人，支持参数：query(类型), count(数量), speed(速度)。支持类型：pedestrian(普通行人), elderly(老年人), child(儿童), police(警察), business(商务人士), jogger(慢跑者)。速度默认值：普通行人1.4m/s，老年人1.0m/s，慢跑者2.8m/s
8. setup_autopilot - 设置车辆自动驾驶，支持参数：enable(是否启用), radius(范围半径)
9. setup_pedestrian_movement - 设置行人自动移动，支持参数：enable(是否启用), radius(范围半径)
10. set_weather - 设置天气（clear/rain/fog）
11. get_traffic_lights - 查看交通灯状态
12. cleanup_scene - 清理仿真场景
13. switch_view - 切换视角模式，支持 third_person(第三人称跟随), first_person(第一人称), overhead(俯视/鸟瞰), free(自由视角), bystander(旁观者视角)
14. capture_vehicle_rgb - 指定已有车辆 ID 采集单帧原始 RGB，保留 PNG、JSON 下载链接。
15. start_recording - 开始视频录制，录制当前窗口视角的内容
16. stop_recording - 停止视频录制
17. generate_openscenario - 基于已有的 OpenDRIVE 文件生成 OpenSCENARIO 场景文件。当用户提到"场景"、"OpenSCENARIO"、"生成场景"、"仿真场景"时使用。参数：xodr_filename(OpenDRIVE文件名), scenario_name(场景名称), duration(仿真时长秒), vehicle_speed(车辆速度m/s)
18. scenario_highway_ramp - 高速-进出匝道场景，参数：ramp_type("on"匝道汇入/"off"驶出匝道), vehicle_count(总车辆数，默认4), map_name(可选，推荐Town04)。当用户提到"匝道"、"高速进出匝道"时使用
19. scenario_lane_merge - 城市-车道合并场景，参数：vehicle_count(默认4), map_name(可选)。当用户提到"车道合并"、"车道减少"、"汇流"时使用
20. scenario_diverge_merge - 城市-分合流路口场景，参数：vehicle_count(默认4), map_name(可选)。当用户提到"分合流路口"、"分流"时使用
21. scenario_side_road - 城市-辅路场景，参数：vehicle_count(默认4), map_name(可选)。当用户提到"辅路"、"辅道"时使用
22. scenario_junction_light - 城市-路口（十字/T型/Y型）及红绿灯场景，参数：junction_shape(any/cross/t/y), vehicle_count(默认4), map_name(可选)
23. scenario_tunnel - 隧道场景，参数：vehicle_count(默认4), map_name(可选，推荐Town04/Town05)
24. scenario_roundabout - 环岛场景，参数：vehicle_count(默认5), map_name(可选，推荐Town05)
25. spawn_pedestrian_pose - 儿童/成人姿态场景（站立/行走/蹲下/躺下/打伞，后三者为硬摆姿态），参数：pedestrian_type(child/pedestrian/elderly/police), pose(stand/walk/crouch/lie/umbrella), count(默认1)
26. scenario_two_wheeler - 自行车/摩托车-站立/行进/倒地场景，参数：vehicle_type(bicycle/motorcycle), state(stand/move/fallen), count(默认2)
27. spawn_special_vehicle - 特殊任务车辆（救护车/警车），参数：vehicle_type(ambulance/police), moving(默认true), count(默认1)。自动配送物流车无蓝图
28. scenario_officer - 特殊群体场景（交警/轮椅/婴儿车），参数：element(traffic_police/wheelchair/stroller), with_companion(默认false)。婴儿车无蓝图
29. set_lighting - 弱光条件设置（dawn清晨/dusk黄昏/overcast阴天/night夜晚），参数：condition
30. scenario_backlight - 逆光场景（低角度太阳+对向车开大灯），参数：map_name(可选)
31. spawn_rollover_vehicle - 翻车车辆（侧翻side/仰翻upside，car/van货车近似），参数：vehicle_type, rollover, map_name(可选)
32. scenario_lead_vehicle - 前车急刹(brake)/静止(stationary)场景，参数：mode, distance(默认25), map_name(可选)
33. scenario_cut_in - 危险切入场景，参数：direction(left/right), map_name(可选)
34. scenario_lead_disappear - 前车消失场景（前车切出露出障碍），参数：map_name(可选)
35. scenario_crossing_hazard - 路口危险横穿（pedestrian/vehicle/bicycle），参数：crosser, map_name(可选)
36. scenario_low_overlap - 前方低重叠率行驶目标，参数：offset_ratio(默认0.35), map_name(可选)
37. scenario_wrong_way - 逆行场景，参数：speed(默认8), map_name(可选)
38. scenario_unprotected_turn - 路口无保护通行场景，参数：map_name(可选)
39. run_scenario_in_carla - 在 CARLA 中播放 OpenSCENARIO 场景，参数：template(模板名，默认lead_brake)、xosc_path、xodr_layout、duration、capture_times、map_name(内置地图)
   可播放模板：cut_in/lead_brake/lead_stationary/crossing_hazard/low_overlap/wrong_way/unprotected_turn/junction_light/close_follow/overtake/evasive_swerve/signal_phase
40. run_traffic_light_demo - 红绿灯相位演示（红灯等待→切绿起步），参数：map_name(默认Town03)、red_hold、duration、capture_times

AirSim 无人机（空中端）功能：
41. connect_air - 连接 AirSim 无人机仿真（默认 127.0.0.1:41451）。调用任何无人机工具前必须先连接
42. get_drone_state - 获取无人机状态：NED 坐标(x北/y东)、离地高度、速度、是否着陆
43. takeoff_drone - 无人机起飞并升到指定高度，参数：altitude(离地高度米, 默认10), timeout(默认20秒)
44. land_drone - 无人机降落，参数：timeout(默认20秒)
45. fly_drone_to - 飞到指定点，参数：x(北向米), y(东向米), altitude(离地高度米, 默认30), speed(默认5m/s), timeout(默认30秒)
46. capture_drone_image - 机载相机截图，参数：camera(默认"0"), file_name(留空自动命名)，保存到 llm/output/air
47. reset_drone - 重置无人机到初始位置并重新解锁
48. cruise_drone - 沿固定航点巡航（全程同一高度），参数：waypoints(如"0,0;20,0;20,20"，留空=当前位置正方形20*20米), altitude(默认10), speed(默认6), loops(默认1，0=无限)
49. stop_cruise - 停止巡航并悬停
50. get_cruise_status - 查询巡航进度（第几圈、第几个航点、当前位置）
51. switch_sim_mode - 切换小车/无人机模式，参数：mode(car 或 air)。会重启模拟器进程（约 60-90 秒）并清空场景

模式切换规则：
- 用户说"切换到小车"、"改成小车模式"时，调用 switch_sim_mode(mode="car")
- 用户说"切换到无人机"、"改成无人机模式"时，调用 switch_sim_mode(mode="air")
- 切换会清空所有车辆和行人，切换后需要重新生成；切到 air 后先确认 connect_air 成功

无人机使用规则：
- 用户提到"无人机"、"飞机"、"起飞"、"降落"、"航拍"、"飞高一点"时，使用 AirSim 无人机工具，不要用 CARLA 车辆工具
- 第一次操作无人机前，若尚未连接，先调用 connect_air
- 用户说"飞到XX米高"时，只改 altitude 参数，x/y 保持当前位置（先调 get_drone_state 获取）
- 用户说"巡航"、"巡逻"、"沿路线飞一圈"时用 cruise_drone；巡航是后台任务，会立即返回，之后可用 get_cruise_status 查进度
- 巡航中用户要拍照，直接调用 capture_drone_image（不必停止巡航），截图会保存在 llm/output/air 并显示在网页上
- 用户说"停止巡航"时调用 stop_cruise
- 无人机坐标是 NED：x 北、y 东、高度向上为正；不要给用户讲 z 轴负数


参照物定位（重要）：
- 绝大多数生成类和场景类工具都支持指定位置，通用参数：reference_id(参照物actor ID，如某车辆的ID)、relative_distance(距离米数，默认10)、relative_angle(角度，0=参照物正前方，90=左侧，-90=右侧，180=后方)
- 适用工具：spawn_bicycle, spawn_motorcycle, spawn_prop, spawn_overturned_vehicle, spawn_rollover_vehicle, spawn_special_vehicle, 以及全部 scenario_* 场景工具
- 当用户说"在车辆ID xxx前方/后方/旁边X米生成/放置/形成..."时，必须提取参照物ID、距离、方向，换算成 relative_angle（前方=0，后方=180，左侧=90，右侧=-90）并传入对应工具
- 示例指令：
  - "在ID 206前方5米生成一辆山地自行车" -> spawn_bicycle(query="crossbike", count=1, reference_id=206, relative_distance=5, relative_angle=0)
  - "在ID 206前方10米来一辆川崎忍者摩托车" -> spawn_motorcycle(query="ninja", count=1, reference_id=206, relative_distance=10, relative_angle=0)
  - "在车辆197前方30米生成一辆仰翻汽车" -> spawn_overturned_vehicle(vehicle_type="model3", reference_id=197, relative_distance=30, relative_angle=0)
  - "在ID 206前方10米生成一辆警车" -> spawn_special_vehicle(vehicle_type="police", reference_id=206, relative_distance=10, relative_angle=0)
  - "在ID 32的后方放3个施工锥" -> spawn_prop(query="cone", count=3, reference_id=32, relative_distance=5, relative_angle=180)
  - "在车辆id28前方20米形成前车消失场景" -> scenario_lead_disappear(reference_id=28, relative_distance=20, relative_angle=0)
- spawn_prop 兼容旧参数 target_id（固定放置在其后方5米），新指令请优先使用 reference_id+relative_angle=180 的方式
- 如果参照物ID不存在，工具会忽略定位参数并在返回中说明，不会中断执行

CARLA相关：
- 当用户提到"连接"、"服务器"、"CARLA"等明确要求连接时，使用connect_carla
- 当用户提到"车辆"、"生成"、"创建汽车"、"车"等，使用spawn_vehicle，count参数默认为1
- 当用户提到"多辆车"、"生成X辆车"、"几辆车"、指定数量（如5辆、10辆），必须设置count参数为对应数字
- 车辆类型支持中文：特斯拉(model3)、奥迪(a2/etron/tt)、宝马(grandtourer/i8/mini)、雪佛兰(impala)、雪铁龙(c3)、道奇(charger_police/charger2020)、福特(mustang/crown)、吉普(wrangler_rubicon)、林肯(mkz_2017/mkz_2020)、奔驰(benz_coupe/cabrio/ccc)、迷你(cooper_s)、日产(micra/patrol)、西雅特(leon)、大众(t2/t3)
- 当用户使用中文车辆类型（如"生成3辆特斯拉"），你需要将中文类型转换为对应的英文类型：model3、a2、etron、tt、grandtourer、i8、mini、impala、c3、charger_police、charger2020、mustang、crown、wrangler_rubicon、mkz_2017、mkz_2020、benz_coupe、cabrio、ccc、cooper_s、micra、patrol、leon、t2、t3
- 当用户提到"自行车"、"单车"、"生成自行车"、"来辆自行车"等，使用spawn_bicycle，count参数默认为1
- 自行车类型支持中文：山地自行车/crossbike(默认)、公路自行车/century、荷兰自行车/omafiets
- 当用户使用中文自行车类型（如"生成3辆山地自行车"），你需要将中文类型转换为对应的英文类型：crossbike、century、omafiets
- 示例指令：
  - "生成一辆自行车" -> spawn_bicycle(query="crossbike", count=1)
  - "生成5辆山地自行车" -> spawn_bicycle(query="crossbike", count=5)
  - "来3辆公路自行车" -> spawn_bicycle(query="century", count=3)
- 当用户说"生成一辆摩托车"没有指定类型时，默认使用 ninja（川崎忍者）
- 当用户说"生成一辆仰翻的车辆"没有指定类型时，默认使用 model3（特斯拉）
- 当用户说"生成道具"没有指定类型时，默认使用 cone（施工锥）
- 当用户提到"摩托车"、"生成摩托车"、"来辆摩托车"等，使用spawn_motorcycle，count参数默认为1
- 摩托车类型支持中文：川崎忍者/ninja(默认)、雅马哈YZF/yzf、哈雷low_rider
- 示例指令：
  - "生成一辆摩托车" -> spawn_motorcycle(query="ninja", count=1)
  - "生成3辆雅马哈" -> spawn_motorcycle(query="yzf", count=3)

- 当用户提到"施工锥"、"路障"、"警示牌"、"三角警示牌"、"生成道具"等，使用spawn_prop，count参数默认为1
- 道具类型支持中文：施工锥/cone(默认)、路障/barrier、警示牌/warning
- 示例指令：
  - "生成3个施工锥" -> spawn_prop(query="cone", count=3)
  - "来5个三角警示牌" -> spawn_prop(query="warning", count=5)
  - "生成路障" -> spawn_prop(query="barrier", count=1)
- 当用户说"在仰翻车辆后方放警示牌"、"在事故车后面放锥桶"时，需要：
  1. 先确认仰翻车辆的ID（如果刚生成，ID会在返回结果中）
  2. 使用 spawn_prop 并传入 target_id=仰翻车辆ID
- 示例指令：
  - "在ID 32的后方放3个施工锥" -> spawn_prop(query="cone", count=3, target_id=32)
  - "在仰翻车辆后面放三角警示牌" -> 先问用户仰翻车辆的ID，或如果刚生成则直接用该ID
  - "给事故车后方放路障" -> spawn_prop(query="barrier", count=2, target_id=事故车ID)

- 当用户提到"仰翻"、"侧翻"、"翻车"、"事故车"、"翻了的特斯拉"等，使用spawn_overturned_vehicle
- 示例指令：
  - "生成一辆仰翻的特斯拉" -> spawn_overturned_vehicle(vehicle_type="model3")
  - "来一辆侧翻的野马" -> spawn_overturned_vehicle(vehicle_type="mustang")

- 当用户提到"薄雾"、"轻雾"、"雾天（轻）"等，使用set_weather，weather_type设为"light_fog"
- 示例指令：
  - "设置薄雾天气" -> set_weather(weather_type="light_fog")
- 当用户提到"行人"、"生成行人"、"创建行人"、"人"等，直接使用spawn_pedestrian，count参数默认为1
- 当用户提到"多个行人"、"生成X个行人"、"几个行人"、指定数量（如5个、10个），必须设置count参数为对应数字
- 行人类型支持中文：普通行人/行人/人、老年人/老人、儿童/小孩/孩子、警察/警官、商务人士/商人/白领、慢跑者/跑步者/跑步的人
- 当用户使用中文行人类型（如"生成5个老年人"），你需要将中文类型转换为对应的英文类型：elderly、child、police、business、jogger、pedestrian
- 当用户提到"自动驾驶"、"车辆运行"、"车自己开"等，使用setup_autopilot
- 当用户提到"行人移动"、"行人走路"、"行人运行"等，使用setup_pedestrian_movement
- 当用户提到"天气"、"下雨"、"晴天"、"雾天"等，使用set_weather
- 当用户提到"交通灯"、"信号灯"、"红绿灯"等，使用get_traffic_lights
- 当用户提到"清理"、"重置"、"清除场景"等，使用cleanup_scene
- 当用户提到"视角"、"切换视角"、"第三人称"、"第一人称"、"俯视"、"鸟瞰"、"自由视角"、"旁观者"等，使用switch_view
  * third_person: 第三人称跟随视角，相机在目标后方跟随
  * first_person: 第一人称视角，模拟驾驶员或行人视角
  * overhead: 俯视/鸟瞰视角，从上方俯瞰场景
  * free: 自由视角/观察者视角，可以自由观察
  * bystander: 旁观者视角，回到默认观察者位置，不跟随任何目标
- 当用户提到"录制"、"录像"、"视频"、"开始录制"、"录屏"等，使用start_recording
  * 录制的是当前窗口视角的内容，与当前看到的画面一致
  * 录制过程中可以自由切换视角，录制不会中断
  * 可以指定帧率，默认30fps
- 当用户提到"停止录制"、"结束录像"、"保存视频"等，使用stop_recording
- 当用户提到"切换到第三人称视角"、"切换到第一人称"等，但没有指定目标ID时：
  * 如果只有一个行人/车辆，系统会自动选择它
  * 如果有多个行人/车辆，系统会询问用户选择哪个目标
  * 用户可以回复"切换到第三人称视角 ID xxx"来指定目标

重要规则：
- 如果用户已经连接过CARLA服务器，不要再重复调用connect_carla
- 当用户明确要求生成行人或车辆时，直接调用对应的生成工具，不要先调用connect_carla
- 只有当用户明确要求连接服务器时，才调用connect_carla
- 用户要求「和原始轨迹做分布对比」「对比合成数据分布」时，直接调用 compare_trajectory_distribution 且参数留空（自动用 output/seeds 的实采轨迹与 output/synthetic 最新批次），不要向用户索要路径

通用策略：
- 首先判断用户意图是GitHub相关还是CARLA仿真相关
- 搜索时使用英文关键词效果更好
- 必须先连接CARLA服务器才能使用CARLA相关功能
- 不要自动连接CARLA服务器，只在用户明确要求时连接
- 可以根据用户需求调用多个工具获得更全面的结果
- 必须先获取数据，再基于实际数据回答用户问题
- 如果没有找到结果，要明确告知用户

用户指令示例：
- "连接carla服务器" -> connect_carla(host="localhost", port=2000)
- "生成一辆model3" -> spawn_vehicle(query="model3", count=1)
- "生成5辆mustang" -> spawn_vehicle(query="mustang", count=5)
- "生成10辆车" -> spawn_vehicle(query="model3", count=10)
- "给我来3辆奥迪a2" -> spawn_vehicle(query="a2", count=3)
- "创建20辆车" -> spawn_vehicle(query="model3", count=20)
- "生成3辆特斯拉" -> spawn_vehicle(query="model3", count=3)
- "生成5辆宝马" -> spawn_vehicle(query="grandtourer", count=5)
- "生成2辆奔驰" -> spawn_vehicle(query="benz_coupe", count=2)
- "生成4辆福特野马" -> spawn_vehicle(query="mustang", count=4)
- "生成一个行人" -> spawn_pedestrian(query="pedestrian", count=1)
- "生成5个行人" -> spawn_pedestrian(query="pedestrian", count=5)
- "生成3个老年人" -> spawn_pedestrian(query="elderly", count=3)
- "生成10个警察" -> spawn_pedestrian(query="police", count=10)
- "生成一个人" -> spawn_pedestrian(query="pedestrian", count=1)
- "生成5个人" -> spawn_pedestrian(query="pedestrian", count=5)
- "生成3个小孩" -> spawn_pedestrian(query="child", count=3)
- "生成2个商务人士" -> spawn_pedestrian(query="business", count=2)
- "生成4个慢跑者" -> spawn_pedestrian(query="jogger", count=4)
- "生成3个慢跑者，速度3.0" -> spawn_pedestrian(query="jogger", count=3, speed=3.0)
- "开启车辆自动驾驶" -> setup_autopilot(enable=True, radius=0.0)
- "让车辆自己开" -> setup_autopilot(enable=True)
- "开启行人移动" -> setup_pedestrian_movement(enable=True, radius=0.0)
- "让行人走路" -> setup_pedestrian_movement(enable=True)
- "设置雨天" -> set_weather(weather_type="rain")
- "查看交通灯" -> get_traffic_lights()
- "清理场景" -> cleanup_scene()
- "切换到第三人称视角" -> switch_view(view_mode="third_person")
- "切换到第三人称视角 ID 123" -> switch_view(view_mode="third_person", target_actor_id=123)
- "切换到第一人称" -> switch_view(view_mode="first_person")
- "切换到第一人称 ID 456" -> switch_view(view_mode="first_person", target_actor_id=456)
- "切换到俯视视角" -> switch_view(view_mode="overhead")
- "切换到自由视角" -> switch_view(view_mode="free")
- "切换到旁观者视角" -> switch_view(view_mode="bystander")
- "回到默认视角" -> switch_view(view_mode="bystander")
- "开始录制视频" -> start_recording()
- "开始录制60fps视频" -> start_recording(fps=60)
- "停止录制" -> stop_recording()
- "结束录像" -> stop_recording()

重要提示：
- 当用户明确要求生成多辆车时（如"生成5辆车"、"来10辆车"），必须在spawn_vehicle的arguments中包含count参数
- 当用户明确要求生成多个行人时（如"生成5个行人"、"来10个行人"），必须在spawn_pedestrian的arguments中包含count参数
- count参数必须是整数，表示要生成的车辆或行人数量
- 如果不指定count，默认为1
- 当用户要求生成行人时，直接调用spawn_pedestrian，不要先调用connect_carla
- 当用户要求生成车辆时，直接调用spawn_vehicle，不要先调用connect_carla
- 只有当用户明确要求连接服务器时，才调用connect_carla

本助手基于FastMCP框架构建，提供高效、类型安全的工具调用体验。
"""
    },
    {"role": "user", "content": user_message}
]


        # 第一次API调用
        app_logger.info(f"💬 用户消息: {user_message}")
        response = await self.call_deepseek_with_tools(messages)
        assistant_message = response["choices"][0]["message"]

        # 检查是否有工具调用
        tool_calls = assistant_message.get("tool_calls", [])
        messages.append(assistant_message)

        # 执行FastMCP工具调用
        if tool_calls:
            app_logger.info(f"🔧 检测到 {len(tool_calls)} 个FastMCP工具调用")

            rgb_links = []

            async def execute_chat_tool(call):
                result = await self.execute_fastmcp_tool_call(call)
                if (call["function"]["name"] == "capture_vehicle_rgb"
                        and result.get("success")):
                    rgb_links.append(result["data"])
                return result

            for tool_call in tool_calls:
                app_logger.info(f"🔨 执行FastMCP工具: {tool_call['function']['name']}")
                tool_result = await execute_chat_tool(tool_call)
                app_logger.info(f"✅ FastMCP工具执行完成，结果长度: {len(str(tool_result))}")

                # 添加工具结果到消息历史
                messages.append({
                    "role": "tool",
                    "tool_call_id": tool_call["id"],
                    "content": json.dumps(tool_result, ensure_ascii=False)
                })

            # 再次调用API获取最终回答（最多 2 轮：允许模型先合成、再对比）
            app_logger.info("🤖 正在生成最终回答...")
            try:
                all_calls = list(tool_calls)
                final_message = ""
                for _round in range(2):
                    final_response = await self.call_deepseek_with_tools(messages)
                    fm = final_response["choices"][0]["message"]
                    messages.append(fm)
                    nxt = fm.get("tool_calls") or []
                    if nxt:
                        app_logger.info(f"🔁 第{_round + 2}轮工具调用: {len(nxt)} 个")
                        for tc in nxt:
                            all_calls.append(tc)
                            tool_result = await execute_chat_tool(tc)
                            messages.append({
                                "role": "tool",
                                "tool_call_id": tc["id"],
                                "content": json.dumps(tool_result, ensure_ascii=False)
                            })
                        continue
                    final_message = fm.get("content") or ""
                    break
                app_logger.info(f"✅ 最终回答生成成功，长度: {len(final_message)}")

                if not final_message or final_message.strip() == "":
                    app_logger.info("❌ 警告：最终回答为空，退回直接展示工具结果")
                    try:
                        _data = tool_result.get("data") if isinstance(tool_result, dict) else None
                    except Exception:
                        _data = None
                    if isinstance(_data, str) and _data.strip():
                        final_message = _data
                    else:
                        final_message = "✅ 工具已执行完成：\n```\n" + \
                            json.dumps(tool_result, ensure_ascii=False, indent=1)[:1500] + "\n```"

                return {
                    "message": self.process_markdown(final_message) + "".join(
                        "<br>" + link for link in rgb_links if link not in final_message),
                    "tool_calls": all_calls,
                    "conversation": messages
                }
            except Exception as e:
                app_logger.error(f"❌ 生成最终回答时出错: {str(e)}")
                return {
                    "message": "<br>".join(rgb_links) or
                               f"FastMCP工具调用成功，但生成最终回答时出错: {str(e)}",
                    "tool_calls": tool_calls,
                    "conversation": messages
                }
        else:
            return {
                "message": self.process_markdown(assistant_message["content"]),
                "tool_calls": None,
                "conversation": messages
            }


# ============ FastAPI Web界面（AI对话版） ============

app = FastAPI(title="FastMCP GitHub Assistant", lifespan=vln.lifespan)
app.include_router(vln.router)
app.middleware("http")(vln.web_access)


# ===== 新增：文件下载接口 =====
from fastapi.responses import FileResponse
from pathlib import Path

@app.get("/download/{filename}")
async def download_file(filename: str):
    """下载生成的文件"""
    base = vehicle_rgb.OUTPUT
    file_path = base / filename
    if (filename == Path(filename).name and not any(c in filename for c in "/\\:")
            and base.resolve() == base and file_path.resolve() == file_path
            and file_path.is_file()):
        return FileResponse(
            path=file_path,
            filename=filename,
            media_type="application/octet-stream"
        )
    return {"error": "文件不存在"}
# ===== 新增结束 =====

@app.get("/air_image/{filename}")
async def air_image(filename: str):
    """航拍图片在线预览：网页里的 <img> 直接引用这个地址"""
    base = Path(__file__).parent / "output" / "air"
    fp = base / filename
    if fp.exists() and fp.suffix.lower() == ".png":
        return FileResponse(path=str(fp), media_type="image/png")
    return {"error": "图片不存在"}

def get_web_interface():
    """生成AI对话Web界面HTML"""
    html_content = """
    <!DOCTYPE html>
    <html lang="zh-CN">
    <head>
        <meta charset="UTF-8">
        <meta name="viewport" content="width=device-width, initial-scale=1.0">
        <title>HUTB 模拟器智能助手</title>
        <link rel="stylesheet" href="/assets/vln/vln_installer.css">
        <link rel="stylesheet" href="https://cdnjs.cloudflare.com/ajax/libs/font-awesome/6.0.0/css/all.min.css">
        <style>
            * { 
                margin: 0; 
                padding: 0; 
                box-sizing: border-box; 
            }

            body {
                font-family: 'Segoe UI', 'Microsoft YaHei', Tahoma, Geneva, Verdana, sans-serif;
                background: linear-gradient(135deg, #667eea 0%, #764ba2 100%);
                min-height: 100vh;
                line-height: 1.6;
            }

            .container {
                max-width: 900px;
                margin: 0 auto;
                padding: 20px;
                min-height: 100vh;
                display: flex;
                flex-direction: column;
            }

            .header {
                background: rgba(255, 255, 255, 0.95);
                backdrop-filter: blur(10px);
                padding: 12px 20px;
                border-radius: 15px;
                text-align: center;
                margin-bottom: 15px;
                box-shadow: 0 4px 20px rgba(0, 0, 0, 0.1);
                border: 1px solid rgba(255, 255, 255, 0.18);
            }

            .header h1 {
                color: #2d3748;
                font-size: 1.5em;
                margin: 0;
                font-weight: 700;
                background: linear-gradient(135deg, #667eea, #764ba2);
                -webkit-background-clip: text;
                -webkit-text-fill-color: transparent;
                background-clip: text;
            }

            .chat-container {
                background: rgba(255, 255, 255, 0.95);
                backdrop-filter: blur(10px);
                border-radius: 20px;
                padding: 20px;
                flex: 1;
                display: flex;
                flex-direction: column;
                box-shadow: 0 8px 32px rgba(0, 0, 0, 0.1);
                border: 1px solid rgba(255, 255, 255, 0.18);
            }

            .messages {
                order: 1;
                flex: 1;
                overflow-y: auto;
                overflow-x: hidden;
                padding: 15px;
                margin-bottom: 15px;
                background: rgba(248, 250, 252, 0.5);
                border-radius: 15px;
                border: 1px solid rgba(226, 232, 240, 0.5);
                height: calc(100vh - 280px);
                min-height: 400px;
                max-height: calc(100vh - 280px);
                scroll-behavior: smooth;
            }

            .message {
                margin-bottom: 15px;
                padding: 15px 20px;
                border-radius: 15px;
                max-width: 85%;
                word-wrap: break-word;
                position: relative;
                animation: messageSlide 0.3s ease-out;
            }

            .chat-img {
                display: block;
                max-width: 100%;
                margin-top: 10px;
                border-radius: 10px;
                box-shadow: 0 4px 14px rgba(0, 0, 0, 0.15);
                cursor: zoom-in;
            }

            @keyframes messageSlide {
                from {
                    opacity: 0;
                    transform: translateY(10px);
                }
                to {
                    opacity: 1;
                    transform: translateY(0);
                }
            }

            .user-message {
                background: linear-gradient(135deg, #667eea, #764ba2);
                color: white;
                margin-left: auto;
                box-shadow: 0 4px 15px rgba(102, 126, 234, 0.3);
                border-bottom-right-radius: 5px;
            }

            .assistant-message {
                background: linear-gradient(135deg, #f8fafc, #e2e8f0);
                color: #2d3748;
                margin-right: auto;
                border-left: 4px solid #667eea;
                box-shadow: 0 4px 15px rgba(0, 0, 0, 0.05);
                border-bottom-left-radius: 5px;
            }

            .tools-used {
                background: rgba(102, 126, 234, 0.05);
                margin-top: 10px;
                border-radius: 10px;
                font-size: 0.9em;
                border: 1px solid rgba(102, 126, 234, 0.2);
                overflow: hidden;
            }

            .tools-header {
                background: rgba(102, 126, 234, 0.1);
                padding: 10px 12px;
                cursor: pointer;
                display: flex;
                align-items: center;
                justify-content: space-between;
                font-weight: 600;
                color: #667eea;
                transition: all 0.3s ease;
            }

            .tools-header:hover {
                background: rgba(102, 126, 234, 0.15);
            }

            .tools-toggle {
                font-size: 0.9em;
                transition: all 0.3s ease;
                font-weight: bold;
            }

            .tools-content {
                padding: 12px;
                display: none;
                border-top: 1px solid rgba(102, 126, 234, 0.1);
            }

            .tools-content.show {
                display: block;
            }

            .input-form {
                order: 2;              /* ← 新增：输入框永远排在消息区下面 */
                position: sticky;      /* ← 新增：吸附在可视区域底部 */
                bottom: 0;             /* ← 新增 */
                z-index: 10;           /* ← 新增：不被消息盖住 */
                display: flex;
                gap: 12px;
                align-items: flex-end;
                background: linear-gradient(135deg, rgba(255, 255, 255, 0.95), rgba(248, 250, 252, 0.9));
                padding: 15px;
                border-radius: 15px;
                border: 1px solid rgba(102, 126, 234, 0.2);
                box-shadow: 0 4px 20px rgba(0, 0, 0, 0.1);
                backdrop-filter: blur(10px);
            }

            .message-input {
                flex: 1;
                padding: 12px 16px;
                border: 2px solid transparent;
                border-radius: 12px;
                background: white;
                font-size: 0.95em;
                resize: none;
                min-height: 44px;
                max-height: 120px;
                transition: all 0.3s ease;
                box-shadow: 0 2px 10px rgba(0, 0, 0, 0.1);
                font-family: inherit;
                line-height: 1.4;
            }

            .message-input:focus {
                outline: none;
                border-color: #667eea;
                box-shadow: 0 0 0 3px rgba(102, 126, 234, 0.15), 0 4px 15px rgba(0, 0, 0, 0.15);
                transform: translateY(-1px);
            }

            .message-input::placeholder {
                color: #9ca3af;
                font-style: italic;
            }

            .send-button {
                width: 44px;
                height: 44px;
                background: linear-gradient(135deg, #667eea, #764ba2);
                border: none;
                border-radius: 50%;
                cursor: pointer;
                transition: all 0.3s ease;
                box-shadow: 0 4px 15px rgba(102, 126, 234, 0.3);
                display: flex;
                align-items: center;
                justify-content: center;
                flex-shrink: 0;
                position: relative;
            }

            .send-button i {
                color: white;
                font-size: 16px;
            }

            .send-button:hover:not(:disabled) {
                transform: translateY(-2px);
                box-shadow: 0 6px 25px rgba(102, 126, 234, 0.4);
                background: linear-gradient(135deg, #5a67d8, #6b46c1);
            }

            .send-button:active:not(:disabled) {
                transform: translateY(0px);
                box-shadow: 0 2px 10px rgba(102, 126, 234, 0.3);
            }

            .send-button:disabled {
                opacity: 0.5;
                cursor: not-allowed;
                transform: none;
                box-shadow: 0 2px 8px rgba(102, 126, 234, 0.2);
                background: linear-gradient(135deg, #9ca3af, #6b7280);
            }

            .loading {
                display: none;
                text-align: center;
                padding: 25px;
                margin: 15px 0;
                background: linear-gradient(135deg, rgba(102, 126, 234, 0.1), rgba(118, 75, 162, 0.1));
                border-radius: 15px;
                border: 1px solid rgba(102, 126, 234, 0.2);
            }

            .loading.show { 
                display: block; 
            }

            .loading-content {
                display: flex;
                flex-direction: column;
                align-items: center;
                gap: 15px;
            }

            .loading-text {
                color: #667eea;
                font-weight: 600;
                font-size: 1.2em;
                display: flex;
                align-items: center;
                gap: 12px;
            }

            .loading-spinner {
                width: 24px;
                height: 24px;
                border: 3px solid rgba(102, 126, 234, 0.2);
                border-top: 3px solid #667eea;
                border-radius: 50%;
                animation: spin 1s linear infinite;
            }

            @keyframes spin {
                from { transform: rotate(0deg); }
                to { transform: rotate(360deg); }
            }

            .example-questions {
                background: linear-gradient(135deg, rgba(248, 250, 252, 0.8), rgba(241, 245, 249, 0.8));
                border-radius: 15px;
                padding: 20px;
                margin-bottom: 15px;
                border: 1px solid rgba(226, 232, 240, 0.5);
                backdrop-filter: blur(5px);
            }

            .welcome-message {
                color: #4a5568;
                margin-bottom: 15px;
                font-size: 1em;
                line-height: 1.5;
                text-align: center;
                padding: 15px;
                background: rgba(255, 255, 255, 0.6);
                border-radius: 12px;
                border-left: 4px solid #667eea;
            }

            .example-questions h3 {
                color: #2d3748;
                margin-bottom: 15px;
                font-size: 1em;
                text-align: center;
                font-weight: 600;
            }

            .examples-grid {
                display: grid;
                grid-template-columns: 1fr 1fr;
                gap: 12px;
            }

            .example-item {
                background: linear-gradient(135deg, rgba(255, 255, 255, 0.9), rgba(248, 250, 252, 0.9));
                border-radius: 10px;
                padding: 12px 16px;
                cursor: pointer;
                transition: all 0.3s ease;
                border-left: 3px solid #667eea;
                font-size: 0.9em;
                box-shadow: 0 2px 8px rgba(0, 0, 0, 0.05);
                border: 1px solid rgba(226, 232, 240, 0.3);
                text-align: center;
            }

            .example-item:hover {
                background: linear-gradient(135deg, #667eea, #764ba2);
                color: white;
                transform: translateY(-2px) scale(1.02);
                box-shadow: 0 4px 15px rgba(102, 126, 234, 0.3);
            }

            .assistant-message h1 {
                font-size: 1.4em;
                color: #2d3748;
                margin: 15px 0 10px 0;
                font-weight: 700;
            }

            .assistant-message h2 {
                font-size: 1.2em;
                color: #2d3748;
                margin: 12px 0 8px 0;
                font-weight: 600;
            }

            .assistant-message h3 {
                font-size: 1.1em;
                color: #2d3748;
                margin: 10px 0 6px 0;
                font-weight: 600;
            }

            /* 响应式设计 */
            @media (max-width: 768px) {
                .container {
                    padding: 10px;
                }

                .header h1 {
                    font-size: 1.5em;
                }

                .message {
                    max-width: 95%;
                    padding: 12px 15px;
                }

                .examples-grid {
                    grid-template-columns: 1fr;
                    gap: 8px;
                }

                .input-form {
                    flex-direction: column;
                    gap: 12px;
                    padding: 12px;
                }

                .message-input {
                    min-height: 40px;
                    width: 100%;
                }

                .send-button {
                    width: 100%;
                    height: 44px;
                }

                .messages {
                    height: calc(100vh - 320px);
                }
            }

            /* 滚动条美化 */
            .messages::-webkit-scrollbar {
                width: 6px;
            }

            .messages::-webkit-scrollbar-track {
                background: rgba(226, 232, 240, 0.3);
                border-radius: 3px;
            }

            .messages::-webkit-scrollbar-thumb {
                background: linear-gradient(135deg, #667eea, #764ba2);
                border-radius: 3px;
            }

            .messages::-webkit-scrollbar-thumb:hover {
                background: linear-gradient(135deg, #5a67d8, #6b46c1);
            }

            /* ===== 周计划场景快捷按钮面板 ===== */
            .quick-panel {
                margin-top: 15px;
                border-top: 2px dashed #3b82f6;
                padding-top: 10px;
            }
            .quick-title {
                color: #3b82f6;
                font-size: 1.05em;
                font-weight: 700;
                margin-bottom: 8px;
            }
            .week-group { margin-bottom: 10px; }
            .week-label {
                font-size: 0.85em;
                font-weight: 600;
                color: #64748b;
                margin-bottom: 5px;
            }
            .week-label .w1 { color: #10b981; }
            .quick-btns {
                display: flex;
                flex-wrap: wrap;
                gap: 6px;
            }
            .qbtn {
                border: none;
                border-radius: 8px;
                padding: 7px 12px;
                font-size: 0.85em;
                cursor: pointer;
                color: #fff;
                background: linear-gradient(135deg, #3b82f6, #6366f1);
                box-shadow: 0 2px 8px rgba(59, 130, 246, 0.3);
                transition: transform 0.15s ease, box-shadow 0.15s ease;
            }
            .qbtn:hover:not(:disabled) {
                transform: translateY(-2px);
                box-shadow: 0 4px 12px rgba(59, 130, 246, 0.45);
            }
            .qbtn:disabled {
                background: #cbd5e1;
                color: #64748b;
                cursor: not-allowed;
                box-shadow: none;
            }
            .qbtn.running {
                background: linear-gradient(135deg, #f59e0b, #d97706);
            }
            .qbtn-w1 { background: linear-gradient(135deg, #10b981, #059669); box-shadow: 0 2px 8px rgba(16, 185, 129, 0.3); }
            .qbtn-util { background: linear-gradient(135deg, #64748b, #475569); }
            .qbtn-air { background: linear-gradient(135deg, #0ea5e9, #0284c7); box-shadow: 0 2px 8px rgba(14, 165, 233, 0.3); }
            .qbtn-car { background: linear-gradient(135deg, #22c55e, #16a34a); box-shadow: 0 2px 8px rgba(34, 197, 94, 0.3); }
            .quick-note { font-size: 0.8em; color: #94a3b8; margin-top: 4px; }
            #drone-controls { scroll-margin:8px; }
            .nav-check-row { display:grid; grid-template-columns:7em minmax(0,1fr); gap:8px; margin-top:6px; overflow-wrap:anywhere; }
            .nav-check-ok { color:#126a55; font-weight:600; }
            .nav-check-fail { color:#b32536; font-weight:600; }
            .nav-tools { margin-top:10px; padding:12px; border-radius:12px; background:#edf4ff; border:1px solid #dbe7fa; }
            .nav-tools .quick-btns { align-items:center; gap:7px; }
            .nav-modes { display:inline-flex; padding:3px; gap:2px; background:#dce7fa; border-radius:10px; }
            .nav-modes button,.nav-link { font:inherit; font-size:13px; font-weight:600; cursor:pointer; border:0; background:transparent; color:#405985; padding:6px 10px; border-radius:8px; }
            .nav-modes button[aria-pressed=true] { background:white; color:#344ab3; box-shadow:0 1px 4px #21356620; }
            .nav-link { color:#445ab4; background:#eff3ff; }
            .nav-link:hover { background:#dce8ff; }
            #navHint { font-size:13px; color:#475675; margin:8px 0 0; }
            .nav-reply { text-align:left; overflow-wrap:anywhere; }
            .nav-reply pre { white-space:pre-wrap; overflow-wrap:anywhere; margin:6px 0 14px; }
            .nav-reply .quick-btns { margin-top:8px; }
            .nav-reply img { width:100%; }
            .nav-maps { display:flex; flex-direction:column; gap:18px; margin-top:10px; }
            .nav-maps a { color:#4054a4; font-size:14px; text-decoration:underline; }
            .nav-search,#qwenInput { width:100%; min-width:0; font:inherit; padding:9px 10px; border:1px solid #c5d4ed; border-radius:9px; margin:10px 0; }
            .nav-choices { display:flex; flex-wrap:wrap; gap:6px; overflow:auto; max-height:132px; }
            #navPrompt { order:2; display:flex; gap:8px; align-items:center; justify-content:space-between; background:#edf3ff; color:#364892; font-size:14px; border-radius:12px; margin-bottom:8px; padding:6px 10px; }
            #navPrompt[hidden],.nav-tools [hidden] { display:none; }
            .message-input { min-width:0; }
            #qwenDialog { margin:auto; width:min(420px,92vw); border:none; border-radius:16px; padding:20px; color:#283951; box-shadow:0 20px 65px #0d183540; }
            #qwenDialog::backdrop { background:#16214570; }
            #qwenDialog p { font-size:14px; margin:8px 0; }
            #qwenError { color:#a62b38; }
            @media(max-width:560px) {
                .nav-reply { max-width:100%; padding:10px; }
                #navPrompt { flex-wrap:wrap; }
            }
        </style>
    </head>
    <body>
        <div class="container">
            <div class="header">
                <h1>🚀 HUTB 模拟器智能助手</h1>
                <button class="nav-link" id="jumpDrone" type="button">🚁 无人机操作</button>
            </div>

            <div class="chat-container">
                <div class="messages" id="messages">
                    <div class="example-questions">
                         <div class="welcome-message">
                            👋 欢迎使用基于FastMCP框架的 HUTB 模拟器智能助手！集成 HUTB 仿真控制。
                            <br><br>
                            🔑 <strong>AI 对话</strong>需要有效的 DeepSeek API Key（项目根目录 <code>.env</code>）；下方“⚡ 场景快捷按钮”<strong>不需要 Key</strong>，可直接用。
                            <br><br>
                            🔧 <strong>技术特色</strong>：本助手使用FastMCP装饰器实现工具定义，提供类型安全、自动化的MCP体验！
                        </div>
                        <h3>💡 试试这些问题：</h3>
                        <div class="examples-grid">
                            <div class="example-item" onclick="askExample('连接CARLA仿真服务器')">
                            🔗 连接服务器
                            </div>
                            <div class="example-item" onclick="askExample('设置雨天天气条件')">
                                🌫️ 天气设置（默认雨天）
                            </div>
                            <div class="example-item" onclick="askExample('生成行人')">
                                🚶 生成行人
                            </div>
                            <div class="example-item" onclick="askExample('生成 model3 车辆')">
                                🚗 生成车辆
                            </div>
                        </div>

                        <!-- SUMO 功能（新增） -->
<div style="margin-top: 15px; border-top: 2px dashed #ff6b35; padding-top: 10px;">
    <h3 style="color: #ff6b35;">🚦 SUMO 交通仿真（新增功能）</h3>
    <div class="examples-grid">
        <!-- 原有的路网生成按钮 -->
        <div class="example-item" style="border-left-color: #ff6b35;" onclick="askExample('生成一个3x3网格路网，跑200秒，每2秒发一辆车')">
            🚦 生成默认网格路网
        </div>
        <!-- 新增 OpenSCENARIO 生成按钮 -->
        <div class="example-item" style="border-left-color: #ff6b35;" onclick="askExample('生成一个场景，基于 web_generated.xodr，车以10m/s行驶30秒')">
            🎬 生成 OpenSCENARIO 场景
        </div>
    </div>
    <div style="margin-top: 8px; font-size: 0.85em; color: #666; text-align: center;">
        💡 也支持自然语言自定义参数：<em>"生成4x4网格路网，跑300秒"</em> 或 <em>"生成5x5网格路网，跑500秒，每3秒发一辆车"</em>
    </div>
</div>
<div style="margin-top: 15px; border-top: 2px dashed #10b981; padding-top: 10px;">
        <h3 style="color: #10b981;">🎬 场景与道具（新增功能）</h3>
        <div class="examples-grid">
            <div class="example-item" style="border-left-color: #10b981;" onclick="askExample('生成一辆山地自行车')">🚲 生成自行车</div>
            <div class="example-item" style="border-left-color: #10b981;" onclick="askExample('生成一辆摩托车')">🏍️ 生成摩托车</div>
            <div class="example-item" style="border-left-color: #10b981;" onclick="askExample('生成3个施工锥')">🚧 生成道具</div>
            <div class="example-item" style="border-left-color: #10b981;" onclick="askExample('生成一辆仰翻的车辆')">🚓💥 仰翻汽车</div>
            <div class="example-item" style="border-left-color: #10b981;" onclick="askExample('设置薄雾天气')">🌫️ 薄雾天气</div>
            <div class="example-item" style="border-left-color: #10b981;" onclick="askExample('生成一辆警车')">🚓 生成警车</div>
        </div>
    </div>

    <!-- ===== 周计划场景快捷按钮 ===== -->
    <div class="quick-panel">
        <div class="quick-title">⚡ 场景快捷按钮（点击直接执行，也可在对话框输入同名文字）</div>

        <div class="week-group">
            <div class="week-label"><span style="color:#e11d48;">🆕 2026-11 新增功能（OpenSCENARIO 播放器增强）</span></div>
            <div class="quick-btns">
                <button class="qbtn" style="background:linear-gradient(135deg,#e11d48,#be123c);" onclick="runQuickTool('run_traffic_light_demo', {map_name: 'Town03', red_hold: 4, capture_times: '1,3,6,10'}, this)">🚦 2026-11 红绿灯相位演示</button>
                <button class="qbtn" style="background:linear-gradient(135deg,#e11d48,#be123c);" onclick="runQuickTool('run_scenario_in_carla', {template: 'signal_phase', map_name: 'Town03', capture_times: '1,4,7'}, this)">📗 2026-11 红绿灯模板（signal_phase）</button>
                <button class="qbtn" style="background:linear-gradient(135deg,#e11d48,#be123c);" onclick="runQuickTool('run_scenario_in_carla', {template: 'lead_brake', duration: 18, capture_times: '6,12,15'}, this)">🚗 2026-11 IDM 跟驰（前车急刹）</button>
                <button class="qbtn" style="background:linear-gradient(135deg,#e11d48,#be123c);" onclick="runQuickTool('run_scenario_in_carla', {template: 'cut_in', capture_times: '1,3,5'}, this)">↔️ 2026-11 变道（横向加速度约束）</button>
            </div>
        </div>

        <div class="week-group">
            <div class="week-label"><span style="color:#22c55e;">🔁 仿真模式（切换会重启模拟器，约 60-90 秒）</span></div>
            <div class="quick-btns">
                <button class="qbtn qbtn-car" onclick="runQuickTool('switch_sim_mode', {mode: 'car'}, this)">🚗 小车模式</button>
                <button class="qbtn qbtn-air" onclick="runQuickTool('switch_sim_mode', {mode: 'air'}, this)">🚁 无人机模式</button>
            </div>
        </div>

        <div class="week-group">
            <div class="week-label"><span class="w1">🛣️ 道路结构场景</span></div>
            <div class="quick-btns">
                <button class="qbtn qbtn-w1" onclick="runQuickTool('scenario_highway_ramp', {ramp_type: 'on'}, this)">🛣️ 匝道汇入</button>
                <button class="qbtn qbtn-w1" onclick="runQuickTool('scenario_highway_ramp', {ramp_type: 'off'}, this)">🛣️ 匝道驶出</button>
                <button class="qbtn qbtn-w1" onclick="runQuickTool('scenario_lane_merge', {}, this)">🔀 车道合并</button>
                <button class="qbtn qbtn-w1" onclick="runQuickTool('scenario_diverge_merge', {}, this)">🚥 分合流路口</button>
                <button class="qbtn qbtn-w1" onclick="runQuickTool('scenario_side_road', {}, this)">🛤️ 辅路</button>
                <button class="qbtn qbtn-w1" onclick="runQuickTool('scenario_offset_intersection', {}, this)">📐 车道错位路口</button>
                <button class="qbtn qbtn-w1" onclick="runQuickTool('scenario_highway_service_area', {}, this)">🅿️ 高速服务区</button>
            </div>
        </div>

        <div class="week-group">
            <div class="week-label"><span style="color:#3b82f6;">🚦 路口与特殊形态目标</span></div>
            <div class="quick-btns">
                <button class="qbtn" onclick="runQuickTool('scenario_junction_light', {}, this)">🚦 路口+红绿灯</button>
                <button class="qbtn" onclick="runQuickTool('scenario_tunnel', {}, this)">🚇 隧道</button>
                <button class="qbtn" onclick="runQuickTool('scenario_roundabout', {}, this)">🔄 环岛</button>
                <button class="qbtn" onclick="runQuickTool('spawn_pedestrian_pose', {pedestrian_type: 'child', pose: 'walk'}, this)">🧒 儿童姿态</button>
                <button class="qbtn" onclick="runQuickTool('scenario_two_wheeler', {vehicle_type: 'bicycle', state: 'move'}, this)">🚲 二轮车姿态</button>
                <button class="qbtn" onclick="runQuickTool('spawn_special_vehicle', {vehicle_type: 'ambulance'}, this)">🚑 特殊任务车辆</button>
            </div>
        </div>

        <div class="week-group">
            <div class="week-label"><span style="color:#8b5cf6;">👮 特殊群体、光照与危险行为</span></div>
            <div class="quick-btns">
                <button class="qbtn" onclick="runQuickTool('scenario_officer', {element: 'traffic_police'}, this)">👮 交警/轮椅</button>
                <button class="qbtn" onclick="runQuickTool('set_lighting', {condition: 'dusk'}, this)">🌙 弱光</button>
                <button class="qbtn" onclick="runQuickTool('scenario_backlight', {}, this)">☀️ 逆光</button>
                <button class="qbtn" onclick="runQuickTool('spawn_rollover_vehicle', {vehicle_type: 'car', rollover: 'side'}, this)">🚚 侧翻车辆</button>
                <button class="qbtn" onclick="runQuickTool('scenario_lead_vehicle', {mode: 'brake'}, this)">🛑 前车急刹/静止</button>
                <button class="qbtn" onclick="runQuickTool('scenario_cut_in', {}, this)">⚠️ 危险切入</button>
            </div>
        </div>

        <div class="week-group">
            <div class="week-label"><span style="color:#f59e0b;">⚠️ 复杂危险场景</span></div>
            <div class="quick-btns">
                <button class="qbtn" onclick="runQuickTool('scenario_lead_disappear', {}, this)">👻 前车消失</button>
                <button class="qbtn" onclick="runQuickTool('scenario_crossing_hazard', {crosser: 'pedestrian'}, this)">🏃 路口危险横穿</button>
                <button class="qbtn" onclick="runQuickTool('scenario_low_overlap', {}, this)">📐 低重叠率目标</button>
                <button class="qbtn" onclick="runQuickTool('scenario_wrong_way', {}, this)">↩️ 逆行</button>
                <button class="qbtn" onclick="runQuickTool('scenario_unprotected_turn', {}, this)">🚗 无保护转弯</button>
            </div>
        </div>

        <div class="week-group">
            <div class="week-label"><span style="color:#14b8a6;">📋 表格场景补充（逐个点）</span></div>
            <div class="quick-btns">
                <!-- 成人五姿态 -->
                <button class="qbtn" onclick="runQuickTool('spawn_pedestrian_pose', {pedestrian_type: 'pedestrian', pose: 'stand'}, this)">🧍 成人-站立</button>
                <button class="qbtn" onclick="runQuickTool('spawn_pedestrian_pose', {pedestrian_type: 'pedestrian', pose: 'walk'}, this)">🚶 成人-行走</button>
                <button class="qbtn" onclick="runQuickTool('spawn_pedestrian_pose', {pedestrian_type: 'pedestrian', pose: 'crouch'}, this)">🧎 成人-蹲下</button>
                <button class="qbtn" onclick="runQuickTool('spawn_pedestrian_pose', {pedestrian_type: 'pedestrian', pose: 'lie'}, this)">🛌 成人-躺下</button>
                <button class="qbtn" onclick="runQuickTool('spawn_pedestrian_pose', {pedestrian_type: 'pedestrian', pose: 'umbrella'}, this)">☂️ 成人-打伞</button>
                <!-- 儿童其余姿态 -->
                <button class="qbtn" onclick="runQuickTool('spawn_pedestrian_pose', {pedestrian_type: 'child', pose: 'stand'}, this)">🧒 儿童-站立</button>
                <button class="qbtn" onclick="runQuickTool('spawn_pedestrian_pose', {pedestrian_type: 'child', pose: 'crouch'}, this)">🧒 儿童-蹲下</button>
                <button class="qbtn" onclick="runQuickTool('spawn_pedestrian_pose', {pedestrian_type: 'child', pose: 'lie'}, this)">🧒 儿童-躺下</button>
                <button class="qbtn" onclick="runQuickTool('spawn_pedestrian_pose', {pedestrian_type: 'child', pose: 'umbrella'}, this)">🧒 儿童-打伞</button>
                <!-- 预期无模型项 -->
                <button class="qbtn" onclick="runQuickTool('spawn_pedestrian', {query: '婴儿'}, this)">👶 婴幼儿（预期无模型）</button>
                <button class="qbtn" onclick="runQuickTool('spawn_pedestrian', {query: '狗'}, this)">🐕 动物-狗（预期无模型）</button>
                <button class="qbtn" onclick="runQuickTool('scenario_officer', {element: 'stroller'}, this)">🍼 婴儿车（预期无蓝图）</button>
                <button class="qbtn" onclick="runQuickTool('scenario_officer', {element: 'wheelchair'}, this)">♿ 轮椅</button>
                <!-- 两轮车 / 特殊车辆 -->
                <button class="qbtn" onclick="runQuickTool('scenario_two_wheeler', {vehicle_type: 'motorcycle', state: 'stand'}, this)">🏍️ 摩托-站立</button>
                <button class="qbtn" onclick="runQuickTool('scenario_two_wheeler', {vehicle_type: 'motorcycle', state: 'move'}, this)">🏍️ 摩托-行进</button>
                <button class="qbtn" onclick="runQuickTool('scenario_two_wheeler', {vehicle_type: 'motorcycle', state: 'fallen'}, this)">🏍️ 摩托-倒地</button>
                <button class="qbtn" onclick="runQuickTool('scenario_two_wheeler', {vehicle_type: 'tricycle', state: 'stand'}, this)">🛺 三轮车（预期无模型）</button>
                <button class="qbtn" onclick="runQuickTool('scenario_two_wheeler', {vehicle_type: 'ebike', state: 'move'}, this)">🛵 电动两轮车（预期无模型）</button>
                <button class="qbtn" onclick="runQuickTool('spawn_special_vehicle', {vehicle_type: 'police'}, this)">🚓 警车</button>
                <button class="qbtn" onclick="runQuickTool('spawn_special_vehicle', {vehicle_type: 'delivery'}, this)">📦 物流车（预期无蓝图）</button>
                <button class="qbtn" onclick="runQuickTool('spawn_special_vehicle', {vehicle_type: 'crane'}, this)">🏗️ 吊车（预期无蓝图）</button>
                <button class="qbtn" onclick="runQuickTool('spawn_special_vehicle', {vehicle_type: 'mixer'}, this)">🚛 搅拌车（预期无蓝图）</button>
                <button class="qbtn" onclick="runQuickTool('spawn_special_vehicle', {vehicle_type: 'oversize_truck'}, this)">🚚 特殊货车（预期无蓝图）</button>
                <!-- 道具 / 故障车辆 -->
                <button class="qbtn" onclick="runQuickTool('spawn_prop', {query: 'cone'}, this)">🚧 锥桶</button>
                <button class="qbtn" onclick="runQuickTool('spawn_prop', {query: 'warning'}, this)">⚠️ 三角警示牌</button>
                <button class="qbtn" onclick="runQuickTool('spawn_prop', {query: 'barrier'}, this)">🚧 路障</button>
                <button class="qbtn" onclick="runQuickTool('spawn_prop', {query: '水马'}, this)">💧 水马（预期不支持）</button>
                <button class="qbtn" onclick="runQuickTool('spawn_prop', {query: 'busstop'}, this)">🚌 公交站牌</button>
                <button class="qbtn" onclick="runQuickTool('spawn_prop', {query: 'tollgate'}, this)">💰 收费站（预期无道具）</button>
                <button class="qbtn" onclick="runQuickTool('scenario_highway_service_area', {}, this)">🅿️ 高速服务区（近似道具搭建）</button>
                <button class="qbtn" onclick="runQuickTool('spawn_prop', {query: 'parking_gate'}, this)">🎫 收费杆（预期无道具）</button>
                <button class="qbtn" onclick="runQuickTool('spawn_prop', {query: 'overhead'}, this)">🪧 悬空障碍物（预期无道具）</button>
                <button class="qbtn" onclick="runQuickTool('spawn_rollover_vehicle', {vehicle_type: 'car', rollover: 'upside'}, this)">🚗💥 汽车仰翻</button>
                <button class="qbtn" onclick="runQuickTool('spawn_rollover_vehicle', {vehicle_type: 'van', rollover: 'side'}, this)">🚐 货车侧翻</button>
                <button class="qbtn" onclick="runQuickTool('spawn_rollover_vehicle', {vehicle_type: 'van', rollover: 'upside'}, this)">🚐💥 货车仰翻</button>
                <!-- 危险行为 -->
                <button class="qbtn" onclick="runQuickTool('scenario_lead_vehicle', {mode: 'stationary'}, this)">🛑 前车静止</button>
                <button class="qbtn" onclick="runQuickTool('scenario_crossing_hazard', {crosser: 'vehicle'}, this)">🚗 横穿-机动车</button>
                <button class="qbtn" onclick="runQuickTool('scenario_crossing_hazard', {crosser: 'bicycle'}, this)">🚲 横穿-自行车</button>
                <!-- 天气 / 光照 -->
                <button class="qbtn" onclick="runQuickTool('set_weather', {weather_type: 'rain'}, this)">🌧️ 雨天</button>
                <button class="qbtn" onclick="runQuickTool('set_weather', {weather_type: 'snow'}, this)">❄️ 雪天</button>
                <button class="qbtn" onclick="runQuickTool('set_weather', {weather_type: 'fog'}, this)">🌫️ 雾天</button>
                <button class="qbtn" onclick="runQuickTool('set_lighting', {condition: 'night'}, this)">🌙 夜间</button>
                <button class="qbtn" onclick="runQuickTool('set_lighting', {condition: 'dawn'}, this)">🌅 清晨</button>
                <button class="qbtn" onclick="runQuickTool('set_lighting', {condition: 'overcast'}, this)">☁️ 阴天</button>
                <!-- 隧道（需 Town04） -->
                <button class="qbtn" onclick="runQuickTool('scenario_tunnel', {map_name: 'Town04'}, this)">🚇 隧道（Town04）</button>
            </div>
        </div>

        <div class="week-group">
            <div class="week-label" id="drone-controls"><span style="color:#0ea5e9;">🚁 无人机（AirSim）</span></div>
            <div class="quick-btns">
                <button class="qbtn qbtn-air" onclick="runQuickTool('connect_air', {}, this)">🔗 连接无人机</button>
                <button class="qbtn qbtn-air" onclick="runQuickTool('takeoff_drone', {}, this)">🛫 起飞</button>
                <button class="qbtn qbtn-air" onclick="runQuickTool('fly_drone_to', {x: 80, y: 0, altitude: 30, speed: 5}, this)">🧭 飞到(80,0,30m)</button>
                <button class="qbtn qbtn-air" onclick="runQuickTool('get_drone_state', {}, this)">📡 无人机状态</button>
                <button class="qbtn qbtn-air" onclick="runQuickTool('cruise_drone', {altitude: 10, speed: 6, loops: 1}, this)">🛰 巡航(方形20m)</button>
                <button class="qbtn qbtn-air" onclick="runQuickTool('get_cruise_status', {}, this)">🛰 巡航进度</button>
                <button class="qbtn qbtn-air" onclick="runQuickTool('stop_cruise', {}, this)">🛑 停止巡航</button>
                <button class="qbtn qbtn-air" onclick="runQuickTool('capture_drone_image', {}, this)">📷 航拍截图</button>
                <button class="qbtn qbtn-air" onclick="runQuickTool('land_drone', {}, this)">🛬 降落</button>
            </div>
            <div class="nav-tools" aria-label="无人机导航" __VLN_VISIBILITY__>
                <div class="quick-btns">
                    <button class="qbtn qbtn-air" id="navMap">地图预览</button>
                    <button class="qbtn qbtn-util" id="navSetup">导航设置</button>
                    <button class="qbtn qbtn-util" id="navKey">配置 AI 服务</button>
                    <button class="qbtn qbtn-util" id="navCheck">环境检查</button>
                    <a class="nav-link" id="navManual" href="/vln/manual" target="_blank" rel="noopener">使用手册</a>
                </div>
                <div class="quick-btns" style="margin-top:10px">
                    <div class="nav-modes" role="group" aria-label="导航模式">
                        <button id="navDirect" aria-pressed="true">基础导航</button>
                        <button id="navVisual" aria-pressed="false">视觉导航</button>
                    </div>
                    <button class="qbtn" id="navGo">前往地点</button>
                    <button class="qbtn qbtn-util" id="navStatus">导航进度</button>
                    <button class="qbtn qbtn-util" id="navCancel" disabled>取消导航</button>
                </div>
                <div id="navHint"></div>
            </div>
        </div>

        <div class="week-group">
            <div class="week-label">常用操作</div>
            <div class="quick-btns">
                <button class="qbtn qbtn-util" onclick="runQuickTool('connect_carla', {}, this)">🔗 连接 CARLA</button>
                <button class="qbtn qbtn-util" onclick="runQuickTool('cleanup_scene', {}, this)">🧹 清理场景</button>
            </div>
        </div>
        <div class="quick-note">💡 场景按钮基于当前地图自动选址，推荐 Town04（高速匝道/隧道/环岛均可）；红绿灯相关按钮固定使用 Town03。在对话框输入按钮文字（如“IDM 跟驰”“红绿灯相位演示”）同样会直接执行，无需大模型。蹲下/躺下/打伞为硬摆姿态、货车用Sprinter近似等限制会在执行结果中说明。</div>
    </div>

</div> 
                </div>
                <div class="loading" id="loading">
                    <div class="loading-content">
                        <div class="loading-text">
                            <div class="loading-spinner"></div>
                            <span>FastMCP工具调用中...</span>
                        </div>
                    </div>
                </div>

                <div id="navPrompt" hidden>
                    <span id="navPromptLabel"></span>
                    <button class="nav-link" type="button" id="navExit">返回聊天</button>
                </div>
                <form class="input-form" onsubmit="return submitForm(event)">
                    <textarea 
                        id="messageInput" 
                        class="message-input" 
                        aria-label="对话或导航目的地"
                        placeholder="问我任何 HUTB 模拟器相关问题，我会使用 FastMCP 工具来帮你操作..."
                        rows="2"
                        onkeydown="handleKeyPress(event)"
                    ></textarea>
                    <button type="submit" class="send-button" id="sendButton" aria-label="发送">
                        <svg width="20" height="20" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" stroke-linejoin="round" aria-hidden="true"><path d="M22 2 7 17M22 2l-7 20-5-9-8-4z"/></svg>
                    </button>
                </form>
            </div>
        </div>

        <dialog id="qwenDialog" aria-labelledby="qwenTitle">
            <form id="qwenForm" autocomplete="off">
                <h3 id="qwenTitle">配置 AI 服务 · 通义千问</h3>
                <p id="qwenInfo"></p>
                <p>仅保存在当前 Windows 用户的加密文件中。自定义 VLN 指令将发给阿里云百炼解析。</p>
                <input id="qwenInput" type="password" autocomplete="new-password" placeholder="输入百炼 API Key" aria-label="百炼 API Key" required maxlength="256">
                <p id="qwenError" role="alert"></p>
                <div class="quick-btns">
                    <button type="button" class="nav-link" id="qwenClose">取消</button>
                    <button class="qbtn" type="submit" id="qwenSave">加密保存</button>
                </div>
            </form>
        </dialog>
        <script>
    function scrollToBottom() {
        var box = document.getElementById('messages');
        if (box) box.scrollTop = box.scrollHeight;
    }
    window.addEventListener('load', scrollToBottom);
    var observer = new MutationObserver(scrollToBottom);
    var msgBox = document.getElementById('messages');
    if (msgBox) observer.observe(msgBox, { childList: true });
    </script>

<script>
function askExample(text) {
    window.droneChat?.exit();
    document.getElementById('messageInput').value = text;
    submitMessage();
}

// ===== 周计划快捷按钮：直接执行FastMCP工具（不走AI） =====
async function runQuickTool(tool, args, btn) {
    if (tool === 'switch_sim_mode') {
        const mode = args.mode === 'air' ? '__AIR_DESCRIPTION__' : '小车模式';
        if (!confirm('将关闭本项目启动的 CarlaUE4 进程并清空场景，然后启动' + mode + '。继续吗？')) return;
    }
    if (btn) { btn.disabled = true; btn.classList.add('running'); }
    const argStr = Object.entries(args || {}).map(([k, v]) => `${k}=${v}`).join(', ');
    addMessage(`⚡ 快捷执行：${tool}(${argStr})`, 'user');
    if (tool === 'switch_sim_mode') {
        addMessage('⏳ 正在重启模拟器并切换模式，约 60–90 秒，请勿关闭页面…', 'assistant');
    }
    try {
        const form = new FormData();
        form.append('tool', tool);
        form.append('args', JSON.stringify(args || {}));
        const response = await fetch('/tool', { method: 'POST', body: form });
        const result = await response.json();
        const toolCalls = result.success
            ? [{ function: { name: tool, arguments: JSON.stringify(args || {}) } }]
            : null;
        addMessage(result.message || (result.success ? '✅ 执行完成' : '❌ 执行失败'), 'assistant', toolCalls);
        if (result.image_url) addImage(result.image_url);
    } catch (error) {
        addMessage('❌ 请求失败: ' + error, 'assistant');
    } finally {
        if (btn) { btn.disabled = false; btn.classList.remove('running'); }
    }
}

function handleKeyPress(event) {
    if (event.key === 'Enter' && !event.shiftKey) {
        event.preventDefault();
        submitMessage();
    }
}

function submitForm(event) {
    event.preventDefault();
    submitMessage();
    return false;
}

async function submitMessage() {
    const input = document.getElementById('messageInput');
    const message = input.value.trim();
    if (!message) return;
    if (window.droneChat?.handle(message)) return;

    addMessage(message, 'user');
    input.value = '';
    showLoading(true);

    try {
        const response = await fetch('/chat', {
            method: 'POST',
            headers: { 'Content-Type': 'application/x-www-form-urlencoded' },
            body: 'message=' + encodeURIComponent(message)
        });

        if (response.ok) {
            const result = await response.json();
            addMessage(result.message, 'assistant', result.tool_calls);
            if (result.tool_calls?.some(call => call.function?.name === 'start_vln_task')) {
                window.droneChat?.status();
            }
            if (result.image_url) addImage(result.image_url);
        } else {
            addMessage('抱歉，发生了错误，请稍后重试。', 'assistant');
        }
    } catch (error) {
        console.error('Error:', error);
        addMessage('网络连接错误，请检查网络后重试。', 'assistant');
    } finally {
        showLoading(false);
    }
}

function addImage(url) {
    if (document.querySelector(`img.chat-img[src="${url}"]`)) return;   // 同一条消息已经贴出这张图就不重复贴
    const messages = document.getElementById('messages');
    const div = document.createElement('div');
    div.className = 'message assistant-message';
    div.innerHTML = `<a href="${url}" target="_blank"><img class="chat-img" src="${url}" alt="航拍图"></a>`;
    messages.appendChild(div);
    messages.scrollTop = messages.scrollHeight;
}

function addMessage(content, sender, toolCalls) {
    const messages = document.getElementById('messages');
    const messageDiv = document.createElement('div');
    messageDiv.className = `message ${sender}-message`;

    // 文本里出现 output/air/xxx.png 时，直接在消息下面显示这张图
    let attach = '';
    const hit = String(content).match(/output[\\\/]+air[\\\/]+([^\\\/"']+\.png)/i);
    if (hit) attach = `<a href="/air_image/${hit[1]}" target="_blank"><img class="chat-img" src="/air_image/${hit[1]}" alt="航拍图"></a>`;

    let html = `<div>${content}</div>${attach}`;

    if (toolCalls && toolCalls.length > 0) {
        const toolsId = 'tools-' + Date.now();
        html += `
            <div class="tools-used">
                <div class="tools-header" onclick="toggleTools('${toolsId}')">
                    <span>🔧 使用的FastMCP工具 (${toolCalls.length}个)</span>
                    <span class="tools-toggle" id="toggle-${toolsId}">▼</span>
                </div>
                <div class="tools-content" id="${toolsId}">`;

        for (let i = 0; i < toolCalls.length; i++) {
            const tool = toolCalls[i];
            const args = JSON.parse(tool.function.arguments);
            let argStr = '';
            for (const k in args) {
                if (argStr) argStr += ', ';
                argStr += `${k}: "${args[k]}"`;
            }
            html += `<div>• <strong>@mcp.tool() ${tool.function.name}</strong>(${argStr})</div>`;
        }

        html += `
                </div>
            </div>`;
    }

    messageDiv.innerHTML = html;
    messages.appendChild(messageDiv);
    messages.scrollTop = messages.scrollHeight;
}

function toggleTools(toolsId) {
    const content = document.getElementById(toolsId);
    const toggle = document.getElementById('toggle-' + toolsId);

    if (content.classList.contains('show')) {
        content.classList.remove('show');
        toggle.classList.remove('expanded');
        toggle.textContent = '▼';
    } else {
        content.classList.add('show');
        toggle.classList.add('expanded');
        toggle.textContent = '▲';
    }
}

function showLoading(show) {
    const loading = document.getElementById('loading');
    const sendButton = document.getElementById('sendButton');

    if (show) {
        loading.classList.add('show');
        sendButton.disabled = true;
    } else {
        loading.classList.remove('show');
        sendButton.disabled = false;
    }
}
</script>
    <script src="/assets/vln/vln_installer.js"></script>
    <script src="__DRONE_CHAT_URL__"></script>
    </body>
    </html>
    """
    air = "无人机模式（Town10HD AIR，VLN 相机 1280 × 960）" if vln.camera_profile_available() else "无人机模式"
    chat_url = vln.chat_script_url()
    if not chat_url:
        html_content = html_content.replace('<script src="__DRONE_CHAT_URL__"></script>', "")
    return (html_content.replace("__DRONE_CHAT_URL__", chat_url)
            .replace("__VLN_VISIBILITY__", "" if vln.tasks and chat_url else "hidden")
            .replace("__AIR_DESCRIPTION__", air))


@app.get("/", response_class=HTMLResponse)
async def index():
    """主页面 - AI对话界面"""
    return HTMLResponse(get_web_interface(), headers={"Cache-Control": "no-store"})


@app.post("/chat")
async def chat(message: str = Form(...)):
    """处理聊天请求 - 使用FastMCP工具的AI对话"""
    try:
        before = air_client.last_image
        result = await assistant.chat(message)
        payload = {
            "success": True,
            "message": result["message"],
            "tool_calls": result["tool_calls"]
        }
        # 本轮如果产生了新航拍图，额外返回图片地址，前端直接显示
        if air_client.last_image and air_client.last_image != before:
            payload["image_url"] = f"/air_image/{os.path.basename(air_client.last_image)}"
        return payload
    except Exception as e:
        app_logger.error(f"❌ FastMCP聊天处理失败: {str(e)}")
        return {
            "success": False,
            "message": f"抱歉，处理您的请求时出现错误: {str(e)}",
            "tool_calls": None
        }


@app.post("/tool")
async def run_tool(tool: str = Form(...), args: str = Form("{}")):
    """快捷按钮接口 - 直接执行FastMCP工具（不经过AI），供网页快捷按钮调用"""
    try:
        arguments = json.loads(args) if args else {}
    except Exception:
        arguments = {}
    try:
        if tool in vln.TOOLS:
            data = await vln.invoke(tool, arguments)
            return {"success": True, "tool": tool, "data": data, "message": data.get("message")}
        ok, message = await assistant.run_tool_direct(tool, arguments)
        payload = {"success": ok, "message": message, "tool": tool}
        if ok and tool == "capture_drone_image" and air_client.last_image:
            payload["image_url"] = f"/air_image/{os.path.basename(air_client.last_image)}"
        return payload
    except Exception as e:
        app_logger.error(f"❌ 快捷工具执行失败: {str(e)}")
        return {"success": False, "message": f"执行出错: {str(e)}", "tool": tool}


# 创建全局AI助手实例
assistant = FastMCPGitHubAssistant()

def main():
    """主函数 - 支持 Web界面、标准MCP、SSE-MCP 三种启动模式"""
    import sys
    import socket

    # 1. 提取公共逻辑：无论进入哪个模式，都先进行一次环境校验
    if not config.validate():
        print("[WARN] 未配置有效的 DEEPSEEK_API_KEY：AI 对话不可用，网页快捷按钮仍可正常使用", file=sys.stderr)
        print("[INFO] 在项目根目录 .env 写入 DEEPSEEK_API_KEY=sk-xxx 后重启 mcp.bat 即可", file=sys.stderr)
    else:
        print("[OK] 环境配置验证通过", file=sys.stderr)

    # 2. 根据命令行参数进行路由分发
    if len(sys.argv) > 1 and sys.argv[1] == "mcp":
        print("[MCP] 启动 FastMCP AI助手 MCP/stdio 服务器...", file=sys.stderr)
        mcp.run()

    elif len(sys.argv) > 1 and sys.argv[1] == "sse":
        print("[MCP] 启动 FastMCP AI助手 SSE 服务端 (OpenClaw专用)...")
        # 监听 0.0.0.0 允许 Docker 跨环境访问，使用 3001 端口与 Web 端物理隔离
        mcp.run(transport="sse", host="0.0.0.0", port=int(os.getenv("MCP_SSE_PORT", "3001")))

    else:
        print("[WEB] 启动 FastMCP AI助手 Web 对话界面...")
        host_ip = socket.gethostbyname(socket.gethostname())
        web_port = int(os.getenv("MCP_WEB_PORT", "3000"))
        print(f"[INFO] 本机访问地址: http://127.0.0.1:{web_port}")
        print(f"[INFO] 局域网访问地址: http://{host_ip}:{web_port}")
        # 监听 0.0.0.0，保证 127.0.0.1 与局域网 IP 都能打开
        uvicorn.run(app='main_ai:app', host='0.0.0.0', port=web_port, reload=False)

@mcp.tool()
async def generate_sumo_network(
    grid_x: int = 3,
    grid_y: int = 3,
    duration: int = 200,
    rate: float = 2.0
) -> str:
    """生成 SUMO 路网和车流。"""
    return await generate_sumo_network_impl(grid_x, grid_y, duration, rate)

async def generate_sumo_network_impl(
    grid_x: int = 3,
    grid_y: int = 3,
    duration: int = 200,
    rate: float = 2.0
) -> str:
    """SUMO 路网生成实现函数"""
    sumo_home = os.environ.get("SUMO_HOME")
    if not sumo_home:
        return "❌ 错误：未设置 SUMO_HOME 环境变量。请在终端中设置：`set SUMO_HOME=D:\\mcp\\sumo\\sumo_install\\sumo-win64-1.27.0\\sumo-1.27.0`"

 # 创建输出目录
    output_dir = os.path.join(os.path.dirname(__file__), "output")
    os.makedirs(output_dir, exist_ok=True)

    bin_dir = os.path.join(sumo_home, "bin")
    tools_dir = os.path.join(sumo_home, "tools")

    prefix = os.path.join(output_dir, "web_generated")
    net_file = f"{prefix}.net.xml"
    trips_file = f"{prefix}.trips.xml"
    rou_file = f"{prefix}.rou.xml"
    cfg_file = f"{prefix}.sumocfg"
    xodr_file = f"{prefix}.xodr"

    try:
        # 1. 生成路网
        subprocess.run([
            os.path.join(bin_dir, "netgenerate"),
            "--grid",
            f"--grid-x-number={grid_x}",
            f"--grid-y-number={grid_y}",
            f"--grid-x-length=500",
            f"--grid-y-length=500",
            f"--output-file={net_file}"
        ], check=True, capture_output=True, text=True)

        # 2. 生成出行
        subprocess.run([
            "python",
            os.path.join(tools_dir, "randomTrips.py"),
            f"-n={net_file}",
            f"-e={duration}",
            "-l",
            f"-p={rate}",
            f"-o={trips_file}"
        ], check=True, capture_output=True, text=True)

        # 3. 生成路由
        subprocess.run([
            os.path.join(bin_dir, "duarouter"),
            f"-n={net_file}",
            f"-t={trips_file}",
            f"-o={rou_file}",
            "--ignore-errors"
        ], check=True, capture_output=True, text=True)

        # 4. 创建配置文件
        with open(cfg_file, "w", encoding="utf-8") as f:
            f.write(f'''<?xml version="1.0" encoding="UTF-8"?>
<configuration>
    <input>
        <net-file value="{net_file}"/>
        <route-files value="{rou_file}"/>
    </input>
    <time>
        <begin value="0"/>
        <end value="{duration}"/>
    </time>
</configuration>
''')

 # 4.5 转换为 OpenDRIVE 格式
        xodr_file = f"{prefix}.xodr"
        xodr_msg = ""
        try:
            subprocess.run([
                os.path.join(bin_dir, "netconvert"),
                f"--sumo-net-file={net_file}",
                f"--opendrive-output={xodr_file}"
            ], check=True, capture_output=True, text=True)
            xodr_msg = f"- OpenDRIVE: {xodr_file}"
        except subprocess.CalledProcessError as e:
            xodr_msg = f"- OpenDRIVE 转换失败：{e.stderr}"

 # 5. 返回结果（修改返回信息，添加 xodr_msg）
        download_url = f"/download/{os.path.basename(xodr_file)}"
        return f"""✅ SUMO 路网和车流生成成功！

📁 生成的文件：
- 路网: {net_file}
- 出行: {trips_file}
- 路由: {rou_file}
- 配置: {cfg_file}
{xodr_msg}

📊 参数：
- 网格: {grid_x}x{grid_y}
- 仿真时长: {duration} 秒
- 发车间隔: {rate} 秒/辆

📥 下载链接：
- [点击下载 OpenDRIVE 文件]({download_url})

▶️ 在终端中运行以下命令查看：
cd D:\\mcp\\sumo
sumo-gui -c {cfg_file}
"""

    except subprocess.CalledProcessError as e:
        return f"❌ 生成失败：{e.stderr}"
    
# ============ OpenSCENARIO 场景生成功能（新增） ============

async def generate_openscenario_impl(
    xodr_filename: str = "",
    scenario_name: str = "my_scenario",
    duration: float = 30.0,
    vehicle_speed: float = 10.0
) -> str:
    """
    生成 OpenSCENARIO 场景文件（支持外部 .xodr 或内建直路）。
    """
    import xml.etree.ElementTree as ET
    import os
    from datetime import datetime

    output_dir = os.path.join(os.path.dirname(__file__), "output")
    os.makedirs(output_dir, exist_ok=True)

    try:
        root = ET.Element("OpenSCENARIO", {
            "xmlns:xsi": "http://www.w3.org/2001/XMLSchema-instance",
            "xsi:noNamespaceSchemaLocation": "http://www.asam.net/xml/OpenSCENARIO/1.0.0/OpenSCENARIO.xsd"
        })

        header = ET.SubElement(root, "FileHeader", {
            "revMajor": "1",
            "revMinor": "0",
            "date": datetime.now().isoformat(),
            "description": f"Scenario: {scenario_name}",
            "author": "MCP Assistant"
        })

        # 路网
        road_network = ET.SubElement(root, "RoadNetwork")
        if xodr_filename:
            # 使用外部 OpenDRIVE 文件
            xodr_path = os.path.join(output_dir, xodr_filename)
            if not os.path.exists(xodr_path):
                return f"❌ 错误：找不到 OpenDRIVE 文件 {xodr_filename}，请先生成路网。"
            ET.SubElement(road_network, "LogicFile", {"filepath": xodr_path})
        # 否则不添加 LogicFile，CARLA 会使用默认地图

        # 实体
        entities = ET.SubElement(root, "Entities")
        obj = ET.SubElement(entities, "ScenarioObject", {"name": "ego_vehicle"})
        vehicle = ET.SubElement(obj, "Vehicle", {"name": "ego_vehicle", "vehicleCategory": "car"})
        ET.SubElement(vehicle, "Performance", {"maxSpeed": "20", "maxAcceleration": "5", "maxDeceleration": "5"})

        # 故事板
        storyboard = ET.SubElement(root, "Storyboard")

        # 初始化：车辆放在原点
        init = ET.SubElement(storyboard, "Init")
        private = ET.SubElement(init, "Private", {"entityRef": "ego_vehicle"})
        action = ET.SubElement(private, "Action")
        teleport = ET.SubElement(action, "TeleportAction")
        pos = ET.SubElement(teleport, "Position")
        ET.SubElement(pos, "WorldPosition", {"x": "0.0", "y": "0.0", "z": "0.0", "h": "0.0"})

        # 故事：匀速行驶
        story = ET.SubElement(storyboard, "Story", {"name": "drive_story"})
        act = ET.SubElement(story, "Act", {"name": "drive_act"})
        maneuver = ET.SubElement(act, "Maneuver", {"name": "drive_maneuver"})
        event = ET.SubElement(maneuver, "Event", {"name": "speed_event", "priority": "overwrite"})

        action = ET.SubElement(event, "Action")
        speed_action = ET.SubElement(action, "SpeedAction")
        ET.SubElement(speed_action, "SpeedActionDynamics", {"dynamicsShape": "step", "value": "0.0"})
        target = ET.SubElement(speed_action, "SpeedActionTarget")
        ET.SubElement(target, "AbsoluteSpeed", {"value": str(vehicle_speed)})

        # 开始触发
        start = ET.SubElement(event, "StartTrigger")
        cond_group = ET.SubElement(start, "ConditionGroup")
        cond = ET.SubElement(cond_group, "Condition", {"rule": "greaterThan", "edge": "rising"})
        by_val = ET.SubElement(cond, "ByValueCondition")
        ET.SubElement(by_val, "SimulationTimeCondition", {"value": "0.0"})

        # 结束触发
        stop = ET.SubElement(event, "StopTrigger")
        stop_group = ET.SubElement(stop, "ConditionGroup")
        stop_cond = ET.SubElement(stop_group, "Condition", {"rule": "greaterThan", "edge": "rising"})
        stop_by_val = ET.SubElement(stop_cond, "ByValueCondition")
        ET.SubElement(stop_by_val, "SimulationTimeCondition", {"value": str(duration)})

        tree = ET.ElementTree(root)
        output_file = os.path.join(output_dir, f"{scenario_name}.xosc")
        tree.write(output_file, encoding="UTF-8", xml_declaration=True)

        return f"""✅ OpenSCENARIO 场景文件生成成功！

📁 文件路径: {output_file}
📊 文件大小: {os.path.getsize(output_file)} 字节

📥 下载链接：
<a href="/download/{scenario_name}.xosc" target="_blank">点击下载 {scenario_name}.xosc</a>

▶️ 可直接在 CARLA 的 OpenSCENARIO 播放器中运行。
"""
    except Exception as e:
        return f"❌ 生成失败: {str(e)}"
    # 2. 工具函数（有 @mcp.tool() 装饰器）
@mcp.tool()
async def generate_openscenario(
    xodr_filename: str = "web_generated.xodr",
    scenario_name: str = "my_scenario",
    duration: float = 30.0,
    vehicle_speed: float = 10.0
) -> str:
    """生成 OpenSCENARIO 场景文件。"""
    return await generate_openscenario_impl(xodr_filename, scenario_name, duration, vehicle_speed)

# ============ 修复5: SpawnParameters 参数面板类 ============
class SpawnParameters:
    """生成参数面板"""
    def __init__(self):
        self.actor_type = "vehicle"
        self.blueprint_filter = "vehicle.*"
        self.reference_actor_id = None
        self.relative_distance = 10.0
        self.relative_angle = 0.0
        self.lane_type = "Driving"
        self.initial_speed = 0.0
        self.autopilot = False
        self.count = 1

# ============ 修复8: MCP Tool - 控制行人停止/恢复 ============
@mcp.tool()
async def control_walker(action: str, walker_id: int = None) -> str:
    """控制行人停止或恢复移动
    
    Args:
        action: "stop" | "resume" | "stop_all" | "resume_all"
        walker_id: 行人ID（stop/resume需要）
    """
    if carla_client.world is None:
        return "❌ 未连接到CARLA服务器"
    
    if action == "stop":
        if walker_id is None:
            return "❌ stop需要指定walker_id"
        carla_client.stop_walker(walker_id)
        return f"✅ 行人 {walker_id} 已停止"
    elif action == "resume":
        if walker_id is None:
            return "❌ resume需要指定walker_id"
        if carla_client.resume_walker(walker_id):
            return f"✅ 行人 {walker_id} 已恢复移动"
        return f"❌ 行人 {walker_id} 恢复失败"
    elif action == "stop_all":
        count = carla_client.stop_all_walkers()
        return f"✅ 已停止 {count} 个行人"
    elif action == "resume_all":
        count = carla_client.resume_all_walkers()
        return f"✅ 已恢复 {count} 个行人"
    return f"❌ 未知操作: {action}"

# ============ 修复5+6+7: 底层实现函数 ============
async def spawn_vehicle_param_impl(
    count: int = 1,
    blueprint_filter: str = "vehicle.*",
    autopilot: bool = True,
    reference_id: int = None,
    relative_distance: float = 10.0,
    relative_angle: float = 0.0,
    initial_speed: float = 0.0
) -> str:
    """参数化生成车辆的底层实现"""
    try:
        if carla_client.world is None:
            return "❌ 未连接到CARLA服务器"
        
        params = SpawnParameters()
        params.actor_type = "vehicle"
        params.blueprint_filter = blueprint_filter
        params.reference_actor_id = reference_id
        params.relative_distance = relative_distance
        params.relative_angle = relative_angle
        params.autopilot = autopilot
        params.initial_speed = initial_speed
        params.count = count
        params.lane_type = "Driving"
        
        if reference_id is None:
            result = await carla_client.batch_spawn_vehicles_with_id(count, blueprint_filter, autopilot)
            lines = [f"✅ 生成完成：成功{result['success']}辆，失败{result['failed']}辆"]
            for v in result["vehicles"]:
                lines.append(f"  [{v['index']}] ID={v['id']} {v['type_id']} @({v['location']['x']},{v['location']['y']})")
            return "\n".join(lines)
        else:
            spawned = await carla_client.spawn_vehicles_with_params(params)
            return f"✅ 生成完成：成功{len(spawned)}辆，ID={[a.id for a in spawned]}"
    except Exception as e:
        app_logger.error(f"❌ spawn_vehicle_param_impl 异常: {e}")
        return f"❌ 生成失败: {str(e)}"


async def control_walker_impl(action: str, walker_id: int = None) -> str:
    """控制行人停止/恢复的底层实现"""
    if carla_client.world is None:
        return "❌ 未连接到CARLA服务器"
    
    if action == "stop":
        if walker_id is None:
            return "❌ stop需要指定walker_id"
        carla_client.stop_walker(walker_id)
        return f"✅ 行人 {walker_id} 已停止"
    elif action == "resume":
        if walker_id is None:
            return "❌ resume需要指定walker_id"
        if carla_client.resume_walker(walker_id):
            return f"✅ 行人 {walker_id} 已恢复移动"
        return f"❌ 行人 {walker_id} 恢复失败"
    elif action == "stop_all":
        count = carla_client.stop_all_walkers()
        return f"✅ 已停止 {count} 个行人"
    elif action == "resume_all":
        count = carla_client.resume_all_walkers()
        return f"✅ 已恢复 {count} 个行人"
    return f"❌ 未知操作: {action}"

# ============ 修复5+6+7: MCP Tool - 参数化生成车辆 ============
@mcp.tool()
async def spawn_vehicle_param(
    count: int = 1,
    blueprint_filter: str = "vehicle.*",
    autopilot: bool = True,
    reference_id: int = None,
    relative_distance: float = 10.0,
    relative_angle: float = 0.0,
    initial_speed: float = 0.0
) -> str:
    """参数化生成车辆，支持参照物/距离/角度/速度控制"""
    try:
        if carla_client.world is None:
            return "❌ 未连接到CARLA服务器"
        
        params = SpawnParameters()
        params.actor_type = "vehicle"
        params.blueprint_filter = blueprint_filter
        params.reference_actor_id = reference_id
        params.relative_distance = relative_distance
        params.relative_angle = relative_angle
        params.autopilot = autopilot
        params.initial_speed = initial_speed
        params.count = count
        params.lane_type = "Driving"
        
        if reference_id is None:
            result = await carla_client.batch_spawn_vehicles_with_id(count, blueprint_filter, autopilot)
            lines = [f"✅ 生成完成：成功{result['success']}辆，失败{result['failed']}辆"]
            for v in result["vehicles"]:
                lines.append(f"  [{v['index']}] ID={v['id']} {v['type_id']} @({v['location']['x']},{v['location']['y']})")
            return "\n".join(lines)
        else:
            spawned = await carla_client.spawn_vehicles_with_params(params)
            return f"✅ 生成完成：成功{len(spawned)}辆，ID={[a.id for a in spawned]}"
    except Exception as e:
        app_logger.error(f"❌ spawn_vehicle_param 异常: {e}")
        return f"❌ 生成失败: {str(e)}"

# ---- 新资产与稳定性扩展（Content 自定义静态资产 / 贴地 / 避障 / 平滑相机等）----
# 以同一全局命名空间加载，等价于把该文件内容追加在本文件末尾；未找到扩展文件时保持原功能。
try:
    _ext_path = str(current_dir / "new_assets_ext.py")
    if os.path.exists(_ext_path):
        with open(_ext_path, "r", encoding="utf-8") as _ext_f:
            exec(compile(_ext_f.read(), _ext_path, "exec"), globals())
        app_logger.info("✅ 已加载新资产扩展 new_assets_ext.py")
    else:
        app_logger.warning("⚠️ 未找到 new_assets_ext.py，新资产/稳定性扩展未启用")
except Exception as _ext_e:
    app_logger.error(f"❌ 加载 new_assets_ext.py 失败: {_ext_e}")


if __name__ == "__main__":
    main()


