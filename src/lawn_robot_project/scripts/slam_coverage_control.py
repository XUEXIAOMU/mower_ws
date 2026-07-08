#!/usr/bin/env python3
"""
割草机器人主控制器节点
功能：整合所有模块，实现完整的割草机器人控制流程（探索建图→路径规划→割草作业）

节点名称：slam_coverage_control
启动方式：在slam_coverage.launch.py中启动

订阅话题：
- /scan (sensor_msgs/LaserScan): 激光雷达扫描数据
- /odom (nav_msgs/Odometry): 里程计数据
- /map (nav_msgs/OccupancyGrid): 地图数据（SLAM建图）

发布话题：
- cmd_vel (geometry_msgs/Twist): 速度控制指令

服务调用：
- /save_map (std_srvs/Trigger): 保存地图服务

参数列表：
- use_sim_time: 是否使用仿真时间（默认True）
- exploration_time: 探索时间（默认50.0秒）
- mowing_speed: 割草线速度（默认1.8米/秒）
- turning_speed: 转向角速度（默认2.0弧度/秒）
- safe_distance: 避障安全距离（默认0.6米）
- warning_distance: 避障警告距离（默认1.0米）

状态机：
- EXPLORING: 探索状态（初次运行时）
- LOADING_MAP: 加载地图状态（已有地图时）
- GOING_TO_START: 前往起点状态
- ALIGNING: 方向对齐状态
- MOWING: 割草状态
- AVOIDING: 避障状态
- RETURNING: 返回原点状态
- STOPPED: 停止状态

方法列表：
- __init__(): 初始化节点，创建订阅者、发布者、服务客户端和定时器
- _create_subscriptions(): 创建ROS话题订阅者
- _create_publishers(): 创建ROS话题发布者
- _create_services(): 创建ROS服务客户端
- _init_modules(): 初始化所有功能模块
- _init_state(): 初始化状态变量
- scan_callback(msg): 激光雷达数据回调
- odom_callback(msg): 里程计数据回调
- map_callback(msg): 地图数据回调
- save_map(): 调用保存地图服务
- plan_mowing_path(): 规划割草路径
- load_map_from_file(): 从文件加载静态地图
- save_mowing_image(): 保存割草路径可视化图片
- control_loop(): 主控制循环（每100ms执行一次）
- _log_status(): 打印当前状态日志
- _handle_exploration_complete(current_time): 处理探索完成逻辑

依赖模块：
- utils/tf_utils.py: 坐标变换工具
- utils/map_loader.py: 地图加载工具
- utils/visualization.py: 可视化工具
- sensors/obstacle_detector.py: 障碍物检测
- planners/coverage_planner.py: 路径规划
- controllers/exploration_controller.py: 探索控制
- controllers/mowing_controller.py: 割草控制
"""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry, OccupancyGrid
from std_srvs.srv import Trigger
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
import tf2_ros
import tf2_geometry_msgs
from geometry_msgs.msg import TransformStamped, PointStamped
from tf2_ros import Buffer, TransformListener, StaticTransformBroadcaster

import sys
import os
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from utils.tf_utils import quaternion_to_euler, normalize_angle
from utils.map_loader import MapLoader
from utils.visualization import MowingVisualization
from sensors.obstacle_detector import ObstacleDetector
from planners.coverage_planner import CoveragePlanner
from controllers.exploration_controller import ExplorationController
from controllers.mowing_controller import MowingController


class SlamCoverageController(Node):
    def __init__(self):
        super().__init__('slam_coverage_controller')

        if not self.has_parameter('use_sim_time'):
            self.declare_parameter('use_sim_time', True)
        self.declare_parameter('exploration_time', 50.0)
        self.declare_parameter('mowing_speed', 0.6)
        self.declare_parameter('turning_speed', 1.2)
        self.declare_parameter('safe_distance', 0.4)
        self.declare_parameter('warning_distance', 1.0)

        exploration_time_value = self.get_parameter('exploration_time').value
        self.exploration_time = float(exploration_time_value) if exploration_time_value is not None else 50.0
        self.linear_speed = self.get_parameter('mowing_speed').value
        self.angular_speed = self.get_parameter('turning_speed').value
        self.safe_distance = self.get_parameter('safe_distance').value
        self.warning_distance = self.get_parameter('warning_distance').value

        self.get_logger().info(f"探索定时器设置: {self.exploration_time}秒")
        self.get_logger().info(f"use_sim_time 参数值: {self.get_parameter('use_sim_time').value}")

        self._create_subscriptions()
        self._create_publishers()
        self._create_services()

        self.control_timer = self.create_timer(0.1, self.control_loop)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.static_tf_broadcaster = StaticTransformBroadcaster(self)

        self._init_modules()
        self._init_state()

        self.get_logger().info("割草机器人控制器初始化完成")

    def _create_subscriptions(self):
        map_qos = QoSProfile(depth=1)
        map_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        map_qos.reliability = ReliabilityPolicy.RELIABLE

        self.scan_subscriber = self.create_subscription(
            LaserScan, 'scan', self.scan_callback, 10
        )
        self.odom_subscriber = self.create_subscription(
            Odometry, '/odom', self.odom_callback, 10
        )
        self.map_subscriber = self.create_subscription(
            OccupancyGrid, '/map', self.map_callback, map_qos
        )

    def _create_publishers(self):
        self.cmd_vel_publisher = self.create_publisher(Twist, 'cmd_vel', 10)
        map_qos = QoSProfile(depth=1)
        map_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        map_qos.reliability = ReliabilityPolicy.RELIABLE
        self.map_publisher = self.create_publisher(OccupancyGrid, '/map', map_qos)

    def _create_services(self):
        self.save_map_client = self.create_client(Trigger, '/save_map')
        self.lock_map_client = self.create_client(Trigger, '/lock_map')
        self.get_logger().info('等待 /save_map 服务...')

    def _init_modules(self):
        self.obstacle_detector = ObstacleDetector(
            safe_distance=self.safe_distance,
            warning_distance=self.warning_distance
        )
        self.coverage_planner = CoveragePlanner(
            coverage_width=0.5,
            robot_radius=max(0.55, self.safe_distance)
        )
        self.exploration_controller = ExplorationController(
            linear_speed=self.linear_speed * 1.2,
            angular_speed=self.angular_speed * 1.2,
            safe_distance=self.safe_distance,
            warning_distance=1.0,
            logger=self.get_logger()
        )
        self.mowing_controller = MowingController(
            linear_speed=self.linear_speed,
            angular_speed=self.angular_speed,
            logger=self.get_logger()
        )
        self.map_loader = MapLoader()
        self.visualization = MowingVisualization()

    def _init_state(self):
        self.exploration_start_time = None
        self.current_yaw = 0.0
        self.position = None
        self.scan_data = None
        self.current_map = None
        self.map_origin = None
        self.map_resolution = 0.05
        self.map_width = 0
        self.map_height = 0

        self.origin_position = None
        self.origin_position_odom = None
        self.path_points = []
        self.loaded_static_map = False
        self.static_map_to_odom_published = False

        self.exploration_done = False
        self.map_save_requested = False
        self.map_saved = False
        self.map_updates_locked = False
        self.path_planning_done = False

        self.last_image_save_time = 0.0
        self.image_save_interval = 3.0

        self.last_status_log_time = self.get_clock().now().nanoseconds / 1e9
        self.status_log_period = 5.0

        if self.map_loader.map_exists():
            self.get_logger().info(f"=== 发现已存在的地图文件 ===")
            self.get_logger().info(f"跳过探索阶段，直接加载地图进行割草")
            self.state = 'LOADING_MAP'
        else:
            self.get_logger().info("SlamCoverageController 初始化完成，进入探索模式")
            self.get_logger().info(f"探索时间: {self.exploration_time}秒")
            self.get_logger().info(f"割草速度: {self.linear_speed} 米/秒")
            self.state = 'EXPLORING'
            self.obstacle_detector.set_safe_distance(0.5)
            self.obstacle_detector.set_warning_distance(1.0)
            self.get_logger().info("探索阶段：设置安全距离0.5m，警告距离1.0m")

    def scan_callback(self, msg):
        self.scan_data = msg
        self.obstacle_detector.analyze_scan(msg)

    def odom_callback(self, msg):
        self.position = msg.pose.pose.position
        orientation_q = msg.pose.pose.orientation
        _, _, yaw = quaternion_to_euler(orientation_q)
        self.current_yaw = normalize_angle(yaw)

        if self.origin_position is None:
            self.origin_position_odom = self.position

    def get_map_position(self):
        if self.position is None:
            return None, None

        if not self._ensure_map_odom_transform():
            return None, None

        try:
            transform = self.tf_buffer.lookup_transform(
                'map',
                'odom',
                rclpy.time.Time()
            )

            point_in_odom = PointStamped()
            point_in_odom.header.frame_id = 'odom'
            point_in_odom.point.x = self.position.x
            point_in_odom.point.y = self.position.y
            point_in_odom.point.z = 0.0

            point_in_map = tf2_geometry_msgs.do_transform_point(
                point_in_odom,
                transform
            )

            _, _, map_yaw = quaternion_to_euler(transform.transform.rotation)
            map_yaw += self.current_yaw
            map_yaw = normalize_angle(map_yaw)

            return point_in_map.point, map_yaw
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException) as e:
            self.get_logger().warn(f"TF变换失败: {str(e)}")
            return None, None

    def _ensure_map_odom_transform(self):
        try:
            self.tf_buffer.lookup_transform('map', 'odom', rclpy.time.Time())
            return True
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException):
            pass

        if not self.loaded_static_map:
            self.get_logger().warn("map->odom TF not available; waiting instead of mixing map and odom coordinates")
            return False

        if not self.static_map_to_odom_published:
            transform = TransformStamped()
            transform.header.stamp = self.get_clock().now().to_msg()
            transform.header.frame_id = 'map'
            transform.child_frame_id = 'odom'
            transform.transform.translation.x = 0.0
            transform.transform.translation.y = 0.0
            transform.transform.translation.z = 0.0
            transform.transform.rotation.x = 0.0
            transform.transform.rotation.y = 0.0
            transform.transform.rotation.z = 0.0
            transform.transform.rotation.w = 1.0
            self.static_tf_broadcaster.sendTransform(transform)
            self.static_map_to_odom_published = True
            self.get_logger().warn("Published identity map->odom TF for loaded static map mode")

        return True

    def map_callback(self, msg):
        if self.map_updates_locked:
            return

        if self.state not in ('EXPLORING', 'LOADING_MAP'):
            return

        self.current_map = msg
        self.map_resolution = msg.info.resolution
        self.map_width = msg.info.width
        self.map_height = msg.info.height
        self.map_origin = (
            msg.info.origin.position.x,
            msg.info.origin.position.y
        )
        
        if not (self.state == 'EXPLORING' and self.exploration_done):
            self.coverage_planner.set_map(msg)

    def save_map(self):
        try:
            req = Trigger.Request()
            future = self.save_map_client.call_async(req)
            future.add_done_callback(self._save_map_callback)
            self.get_logger().info("地图保存请求已发送")
        except Exception as e:
            self.get_logger().error(f"调用 save_map 服务失败: {str(e)}")

    def lock_map(self):
        try:
            req = Trigger.Request()
            future = self.lock_map_client.call_async(req)
            future.add_done_callback(self._lock_map_callback)
            self.get_logger().info("地图锁定请求已发送")
        except Exception as e:
            self.get_logger().error(f"调用 lock_map 服务失败: {str(e)}")

    def _lock_map_callback(self, future):
        try:
            result = future.result()
            if result.success:
                self.get_logger().info(f"地图锁定成功: {result.message}")
            else:
                self.get_logger().error(f"地图锁定失败: {result.message}")
        except Exception as e:
            self.get_logger().error(f"地图锁定回调失败: {str(e)}")

    def _save_map_callback(self, future):
        try:
            result = future.result()
            if result.success:
                self.get_logger().info(f"地图保存成功: {result.message}")
                self.map_saved = True
                self.lock_map()
            else:
                self.get_logger().error(f"地图保存失败: {result.message}")
        except Exception as e:
            self.get_logger().error(f"保存地图服务调用失败: {str(e)}")

    def plan_mowing_path(self):
        if self.current_map is None:
            self.get_logger().error("没有可用的地图数据进行路径规划")
            return

        map_position, _ = self.get_map_position()
        if map_position is None:
            self.get_logger().warn("Robot map pose is not available; skip mowing path planning for now")
            return
        path = self.coverage_planner.plan_path(map_position)
        self.path_points = path
        self.mowing_controller.set_path(path)
        self.get_logger().info(f"路径规划完成: {len(path)} 个航点")

    def load_map_from_file(self):
        map_msg, error = self.map_loader.load_map()
        if error:
            self.get_logger().error(f"加载地图失败: {error}")
            return False

        self.current_map = map_msg
        self.current_map.header.frame_id = 'map'
        self.current_map.header.stamp = self.get_clock().now().to_msg()
        self.loaded_static_map = True
        self.map_publisher.publish(self.current_map)
        self._ensure_map_odom_transform()
        self.coverage_planner.set_map(map_msg)
        self.map_resolution = map_msg.info.resolution
        self.map_width = map_msg.info.width
        self.map_height = map_msg.info.height
        self.map_origin = (
            map_msg.info.origin.position.x,
            map_msg.info.origin.position.y
        )

        self.get_logger().info(f"地图加载成功: {self.map_width}x{self.map_height}, 分辨率={self.map_resolution}")
        return True

    def save_mowing_image(self):
        try:
            traveled_path = self.mowing_controller.get_traveled_path()
            origin_pos = (self.origin_position.x, self.origin_position.y) if self.origin_position else None

            image_path = self.visualization.save_mowing_image(
                self.current_map.data if self.current_map else None,
                self.map_resolution,
                self.map_width,
                self.map_height,
                self.map_origin,
                self.path_points,
                traveled_path,
                origin_pos
            )

            if image_path:
                self.get_logger().info(f"割草路径图片已保存: {image_path}")
        except Exception as e:
            self.get_logger().error(f"保存割草路径图片失败: {str(e)}")

    def control_loop(self):
        if self.scan_data is None or self.position is None:
            self.get_logger().info(f"等待数据 - scan_data: {'有' if self.scan_data else '无'}, position: {'有' if self.position else '无'}")
            return

        if self.state == 'LOADING_MAP':
            twist = Twist()
            if self.load_map_from_file():
                self.get_logger().info("地图加载成功，开始路径规划...")
                self.plan_mowing_path()
                if self.path_points:
                    self.mowing_controller.set_state('GOING_TO_START')
                    self.state = 'GOING_TO_START'
                    self.get_logger().info("路径规划完成，正在前往起点...")
                else:
                    self.get_logger().warn("Path planning is not ready; waiting for map pose")
            else:
                self.get_logger().warn("地图加载失败，尝试重新加载...")
            self.cmd_vel_publisher.publish(twist)
            return

        if self.state == 'EXPLORING' and self.exploration_start_time is None:
            self.exploration_start_time = self.get_clock().now().nanoseconds / 1e9
            self.get_logger().info(f"探索开始，目标时间: {self.exploration_time}秒")

        current_time = self.get_clock().now().nanoseconds / 1e9

        if self.state == 'EXPLORING' and not self.exploration_done:
            elapsed = current_time - self.exploration_start_time
            if elapsed >= self.exploration_time:
                self.get_logger().info("=== 探索时间已到达 ===")
                self.exploration_done = True
            elif elapsed > 0 and int(elapsed) % 5 == 0 and not hasattr(self, f'log_{int(elapsed)}'):
                setattr(self, f'log_{int(elapsed)}', True)
                self.get_logger().info(f"探索中... 已过 {int(elapsed)}秒, 目标 {self.exploration_time}秒")

        if current_time - self.last_status_log_time >= self.status_log_period:
            self.last_status_log_time = current_time
            self._log_status()

        if self.exploration_done and self.state == 'EXPLORING':
            self._handle_exploration_complete(current_time)
            return

        twist = Twist()

        if self.state == 'EXPLORING':
            twist = self.exploration_controller.control(
                self.position, self.current_yaw,
                self.obstacle_detector.obstacle_front,
                self.obstacle_detector.obstacle_left,
                self.obstacle_detector.obstacle_right,
                self.obstacle_detector.front_dist
            )
        elif self.state in ('GOING_TO_START', 'ALIGNING', 'MOWING', 'AVOIDING', 'RETURNING'):
            map_position, map_yaw = self.get_map_position()
            if map_position is None:
                self.cmd_vel_publisher.publish(Twist())
                return
            
            if self.origin_position_odom is not None and self.origin_position is None:
                try:
                    transform = self.tf_buffer.lookup_transform(
                        'map',
                        'odom',
                        rclpy.time.Time()
                    )
                    
                    point_in_odom = PointStamped()
                    point_in_odom.header.frame_id = 'odom'
                    point_in_odom.point.x = self.origin_position_odom.x
                    point_in_odom.point.y = self.origin_position_odom.y
                    point_in_odom.point.z = 0.0
                    
                    point_in_map = tf2_geometry_msgs.do_transform_point(
                        point_in_odom,
                        transform
                    )
                    self.origin_position = point_in_map.point
                except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException) as e:
                    if self.loaded_static_map:
                        self.origin_position = self.origin_position_odom
            
            twist = self.mowing_controller.control(
                current_position=map_position,
                current_yaw=map_yaw,
                obstacle_front=self.obstacle_detector.obstacle_front,
                front_dist=self.obstacle_detector.front_dist,
                origin_position=self.origin_position
            )
            self.state = self.mowing_controller.get_state()

            if self.state in ('GOING_TO_START', 'MOWING'):
                if current_time - self.last_image_save_time >= self.image_save_interval:
                    self.save_mowing_image()
                    self.last_image_save_time = current_time

        self.cmd_vel_publisher.publish(twist)

    def _log_status(self):
        if self.state == 'EXPLORING':
            self.get_logger().info("地图检测中...")
        elif self.state == 'GOING_TO_START':
            self.get_logger().info("正在前往起点...")
        elif self.state == 'ALIGNING':
            self.get_logger().info("正在摆正方向...")
        elif self.state == 'MOWING':
            self.get_logger().info("正在割草中...")
        elif self.state == 'RETURNING':
            self.get_logger().info("正在返回原点...")
        elif self.state == 'STOPPED':
            self.get_logger().info("已停止")

    def _handle_exploration_complete(self, current_time):
        if self.current_map is None:
            self.get_logger().warn("探索完成但地图数据尚未到达，等待中...")
            twist = Twist()
            self.cmd_vel_publisher.publish(twist)
            return

        if not self.map_save_requested:
            self.get_logger().info("探索完成，正在保存地图并规划路径...")
            self.map_updates_locked = True
            self.cmd_vel_publisher.publish(Twist())
            self.save_map()
            self.map_save_requested = True
            return

        if not self.map_saved:
            self.cmd_vel_publisher.publish(Twist())
            return

        if not self.path_planning_done:
            if not self.loaded_static_map and not self.load_map_from_file():
                self.get_logger().warn("已请求保存地图，但地图文件还未准备好，等待重新加载...")
                self.cmd_vel_publisher.publish(Twist())
                return

            self.plan_mowing_path()

            if self.path_points and len(self.path_points) > 0:
                self.path_planning_done = True
                self.mowing_controller.set_state('GOING_TO_START')
                self.state = 'GOING_TO_START'
                self.get_logger().info("路径规划完成，正在前往起点...")
            else:
                self.get_logger().warn("路径规划失败，正在重试...")


def main(args=None):
    rclpy.init(args=args)
    controller = SlamCoverageController()
    rclpy.spin(controller)
    controller.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
