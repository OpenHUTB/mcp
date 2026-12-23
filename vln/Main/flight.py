"""AirSim flight with CARLA checks for the Town10HD route."""

import math
import os
import socket
from time import monotonic, sleep

import airsim
import carla
import numpy as np


VEHICLE = "SimpleFlight"
CAMERA = "0"
HOST = "127.0.0.1"
AIRSIM_PORT = 41451
CARLA_CACHE = os.getenv("CARLA_CACHE_DIR")
HOVER_LINEAR_LIMIT_MPS = 0.4
HOVER_ANGULAR_LIMIT_RAD_S = math.radians(8)
HOVER_STABLE_SECONDS = 0.3
HOVER_SETTLE_TIMEOUT_SECONDS = 4.0
BRAKE_DURATION_SECONDS = 1.2
MIN_LAUNCH_CLEARANCE_M = 1.5


class NavigationStopped(RuntimeError):
    def __init__(self, status, message):
        super().__init__(message)
        self.status = status


def airsim_xyz(vector):
    return np.array([vector.x_val, vector.y_val, vector.z_val], dtype=float)


class Flight:
    def __init__(self, carla_port, *, rpc_timeout=70):
        try:
            with socket.create_connection((HOST, AIRSIM_PORT), timeout=3):
                pass
        except OSError as error:
            raise RuntimeError(f"AirSim 端口 {AIRSIM_PORT} 不可用。请启动 CarlaAir 空地一体模式。") from error

        carla_client = carla.Client(HOST, carla_port)
        if CARLA_CACHE:
            carla_client.set_files_base_folder(CARLA_CACHE)
        carla_client.set_timeout(min(8, rpc_timeout))
        self.world = carla_client.get_world()
        self.map_name = self.world.get_map().name
        if self.map_name.rsplit("/", 1)[-1] != "Town10HD":
            raise RuntimeError(f"当前导航使用 Town10HD，仿真已加载 {self.map_name}。")
        if self.world.get_settings().synchronous_mode:
            raise RuntimeError("当前为同步模式。请使用 CarlaAir 默认的异步模式运行导航。")

        self.client = airsim.MultirotorClient(HOST, AIRSIM_PORT, timeout_value=rpc_timeout)
        drones = self.world.get_actors().filter("airsim.drone")
        if len(drones) != 1 or VEHICLE not in self.client.listVehicles():
            raise RuntimeError(f"需要在同一 CarlaAir 实例里找到一架 {VEHICLE} 无人机。")

        before = self.position()
        carla_position = drones[0].get_location()
        after = self.position()
        if np.linalg.norm(after - before) > 0.35:
            raise RuntimeError("校准时无人机在移动。请悬停后重新开始。")
        self.origin = np.array([carla_position.x, carla_position.y, carla_position.z]) - self.flip_z((before + after) / 2)
        self.in_control = False
        self.update = None
        self.collision_stamp = self.client.simGetCollisionInfo(vehicle_name=VEHICLE).time_stamp

    @staticmethod
    def flip_z(point):
        return np.asarray(point) * (1, 1, -1)

    def carla_point(self, point):
        return carla.Location(*map(float, self.origin + self.flip_z(point)))

    def position(self):
        return airsim_xyz(self.client.simGetVehiclePose(vehicle_name=VEHICLE).position)

    def linear_velocity(self):
        state = self.client.getMultirotorState(vehicle_name=VEHICLE)
        return airsim_xyz(state.kinematics_estimated.linear_velocity)

    def heading(self):
        orientation = self.client.simGetVehiclePose(vehicle_name=VEHICLE).orientation
        return math.degrees(airsim.to_eularian_angles(orientation)[2])

    def check_collision(self):
        collision = self.client.simGetCollisionInfo(vehicle_name=VEHICLE)
        if collision.time_stamp > self.collision_stamp:
            raise NavigationStopped("collision", f"检测到碰撞：{collision.object_name}。")

    def check_launch_clearance(self, *, landed):
        # NED z increases downwards. Start outside the drone body and sample
        # the landing footprint as well as the centre of the takeoff column.
        point = self.position()
        direction = -1 if landed else 1
        distance = 3.5 if landed else MIN_LAUNCH_CLEARANCE_M
        for x, y in ((0, 0), (.4, 0), (-.4, 0), (0, .4), (0, -.4)):
            start = point + (x, y, direction * .3)
            end = point + (x, y, direction * distance)
            if self.world.cast_ray(self.carla_point(start), self.carla_point(end)):
                reason = "起飞上方有障碍" if landed else "无人机距下方障碍物过近"
                raise NavigationStopped("insufficient_clearance", f"{reason}，请检查净空或重置无人机。")

    def acquire(self):
        if self.update is not None:
            self.update()
        state = self.client.getMultirotorState(vehicle_name=VEHICLE)
        landed = state.landed_state == airsim.LandedState.Landed
        if landed:
            self.check_launch_clearance(landed=True)
        # Re-enabling control mid-hover can reset SimpleFlight's setpoint.
        if not self.client.isApiControlEnabled(vehicle_name=VEHICLE):
            self.client.enableApiControl(True, vehicle_name=VEHICLE)
        self.in_control = True
        if landed:
            if not self.client.armDisarm(True, vehicle_name=VEHICLE):
                raise NavigationStopped("arm_failed", "无人机解锁失败。")
            # Interrupting SimpleFlight just after lift-off leaves it "Flying"
            # only centimetres above the roof. Finish the bounded vertical leg.
            self.client.takeoffAsync(timeout_sec=10, vehicle_name=VEHICLE).get()
            if self.client.getMultirotorState(vehicle_name=VEHICLE).landed_state == airsim.LandedState.Landed:
                raise NavigationStopped("takeoff_failed", "无人机未能起飞。")
        self.hover()
        self.wait_stable(update_preview=False)
        self.check_launch_clearance(landed=False)
        if self.update is not None:
            self.update()

    def hover(self):
        self.client.hoverAsync(vehicle_name=VEHICLE).join()

    def brake(self, *, update_preview=True):
        command = self.client.moveByVelocityAsync(0, 0, 0, BRAKE_DURATION_SECONDS,
                                                  yaw_mode=airsim.YawMode(False, self.heading()),
                                                  vehicle_name=VEHICLE)
        if update_preview:
            self.wait(command)
        else:
            command.get()

    def brake_and_settle(self):
        started = monotonic()
        self.brake()
        self.wait_stable()
        return self.position(), monotonic() - started

    def wait_stable(self, *, update_preview=True):
        brake_finished = monotonic()
        stable_since = None
        while True:
            kinematics = self.client.getMultirotorState(vehicle_name=VEHICLE).kinematics_estimated
            now = monotonic()
            speed = np.linalg.norm(airsim_xyz(kinematics.linear_velocity))
            angular_speed = np.linalg.norm(airsim_xyz(kinematics.angular_velocity))
            if speed <= HOVER_LINEAR_LIMIT_MPS and angular_speed <= HOVER_ANGULAR_LIMIT_RAD_S:
                if stable_since is None:
                    stable_since = now
                elif now - stable_since >= HOVER_STABLE_SECONDS:
                    self.check_collision()
                    return
            else:
                stable_since = None
            if now - brake_finished >= HOVER_SETTLE_TIMEOUT_SECONDS:
                self.check_collision()
                raise NavigationStopped("hover_unstable", "无人机未能在规定时间内停稳。")
            if update_preview and self.update is not None:
                self.update()
            sleep(0.05)

    def wait(self, future, observe=None):
        update = observe if observe is not None else self.update
        sighting = None
        if update is not None:
            finished = False

            def completed(_future):
                nonlocal finished
                finished = True

            future.attach_callback(completed)
            try:
                while not finished:
                    sighting = update()
                    if sighting is not None:
                        if not finished:
                            self.client.cancelLastTask(vehicle_name=VEHICLE)
                        break
                    # Camera capture has its own connection. Pump the flight RPC loop here.
                    self.client.ping()
            except (NavigationStopped, KeyboardInterrupt):
                self.client.cancelLastTask(vehicle_name=VEHICLE)
                raise
        future.get()
        return sighting

    def turn(self, yaw, observe=None):
        sighting = self.wait(self.client.rotateToYawAsync(float(yaw), timeout_sec=8, margin=2,
                                                          vehicle_name=VEHICLE), observe)
        if sighting is not None:
            self.hover()
        self.check_collision()
        return sighting

    def glide(self, velocity, yaw, duration, refresh_after, update):
        self.check_collision()
        refresh_at = monotonic() + refresh_after
        command = self.client.moveByVelocityAsync(*map(float, velocity), duration,
                                                   yaw_mode=airsim.YawMode(False, float(yaw)),
                                                   vehicle_name=VEHICLE)
        finished = False

        def completed(_future):
            nonlocal finished
            finished = True

        command.attach_callback(completed)
        while not finished and monotonic() < refresh_at:
            if update():
                break
            self.client.ping()
        # A new velocity command replaces this one in AirSim. Leave it active during replanning.
        self.check_collision()
        if finished:
            command.get()

    def clear(self, start, end):
        delta = end - start
        length = float(np.linalg.norm(delta))
        if length < 0.2:
            return True
        direction = delta / length
        side = np.cross(direction, (0, 0, 1))
        side_norm = np.linalg.norm(side)
        side = side / side_norm if side_norm > 1e-6 else np.array([1.0, 0.0, 0.0])
        vertical = np.cross(direction, side)
        first = start + direction * min(1.2, length / 2)
        offsets = [np.zeros(3), side, -side, vertical, -vertical]
        # Leave room for lateral tracking error at cruise speed. A single
        # 1 m side sample can miss the museum corner on the P11 -> P10 leg.
        if np.linalg.norm(delta[:2]) > 12:
            offsets.extend([2 * side, -2 * side, 3 * side, -3 * side])
        for offset in offsets:
            if self.world.cast_ray(self.carla_point(first + offset), self.carla_point(end + offset)):
                return False
        return True

    def route(self, target):
        start = self.position()
        if self.clear(start, target):
            return [target]
        for clearance in (12, 25, 45, 70):
            cruise_z = min(start[2], target[2]) - clearance
            climb = np.array([start[0], start[1], cruise_z])
            above = np.array([target[0], target[1], cruise_z])
            route = [start, climb, above, target]
            if all(self.clear(a, b) for a, b in zip(route, route[1:])):
                return route[1:]
        raise NavigationStopped("route_blocked", "没有找到通往目标坐标的可通行直航或抬高航线。")

    def move(self, target, speed, yaw, observe=None):
        actual = self.position()
        error = float(np.linalg.norm(actual - target))
        if error < 0.4:
            return actual, None
        for velocity in (speed, min(1.5, speed)):
            self.check_collision()
            if not self.clear(actual, target):
                raise NavigationStopped("route_blocked", "下一段航线有障碍，停止飞行。")
            timeout = min(60, max(8, math.ceil(error / velocity) + 12))
            sighting = self.wait(self.client.moveToPositionAsync(
                *map(float, target), velocity=velocity, timeout_sec=timeout,
                yaw_mode=airsim.YawMode(False, float(yaw)), vehicle_name=VEHICLE,
            ), observe)
            self.hover()
            self.check_collision()
            actual = self.position()
            error = float(np.linalg.norm(actual - target))
            if sighting is not None or error <= 1.4:
                return actual, sighting
        raise NavigationStopped("movement_failed", f"飞行未到达预定位置，误差 {error:.1f} 米。")
