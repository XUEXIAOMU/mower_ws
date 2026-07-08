#!/usr/bin/env python3
"""
地图管理器节点
功能：管理地图的保存、加载和自动保存，提供地图服务接口

节点名称：map_manager
启动方式：在slam_coverage.launch.py中启动

订阅话题：
- /map (nav_msgs/OccupancyGrid): SLAM建图生成的地图数据

发布话题：
- /map_manager/map (nav_msgs/OccupancyGrid): 加载的地图数据
- /initialpose (geometry_msgs/PoseWithCovarianceStamped): 初始位姿

服务：
- /save_map (std_srvs/Trigger): 保存地图服务
- /load_map (std_srvs/Trigger): 加载地图服务

参数列表：
- use_sim_time: 是否使用仿真时间（默认True）
- map_file: 地图文件名前缀（默认garden_map）
- auto_save_interval: 自动保存间隔（默认3.0秒）
- save_on_shutdown: 关机前是否保存地图（默认True）

方法列表：
- __init__(): 初始化节点，创建订阅者、发布者、服务和定时器
- map_callback(msg): 地图数据回调，更新当前地图
- check_map_and_save(): 检查并自动保存地图
- save_map_service(request, response): 保存地图服务回调
- load_map_service(request, response): 加载地图服务回调
- save_map(): 保存地图到文件（YAML+PGM格式）
- load_map(): 从文件加载地图
- destroy_node(): 节点销毁时保存地图（如果启用）
"""
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from nav_msgs.msg import OccupancyGrid
from std_srvs.srv import Trigger
from geometry_msgs.msg import PoseWithCovarianceStamped, Quaternion
import os
import yaml
import math
from ament_index_python.packages import get_package_share_directory


class MapManager(Node):
    def __init__(self):
        super().__init__('map_manager')

        # 避免与 launch 文件中的参数重复声明
        if not self.has_parameter('use_sim_time'):
            self.declare_parameter('use_sim_time', True)
        self.declare_parameter('map_file', 'garden_map')
        self.declare_parameter('auto_save_interval', 3.0)   #自动保存间隔：3
        self.declare_parameter('save_on_shutdown', True)

        self.map_file_name = self.get_parameter('map_file').value
        self.auto_save_interval = self.get_parameter('auto_save_interval').value
        self.save_on_shutdown = self.get_parameter('save_on_shutdown').value

        self.map_dir = self._default_map_dir()
        self.get_logger().info(f'使用地图目录: {self.map_dir}')

        os.makedirs(self.map_dir, exist_ok=True)

        self.map_path = os.path.join(self.map_dir, self.map_file_name)
        self.pgm_path = self.map_path + '.pgm'
        self.yaml_path = self.map_path + '.yaml'

        self.current_map = None
        self.map_resolution = 0.05

        map_qos = QoSProfile(depth=1)
        map_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        map_qos.reliability = ReliabilityPolicy.RELIABLE

        self.map_subscriber = self.create_subscription(
            OccupancyGrid,
            '/map',
            self.map_callback,
            map_qos
        )

        self.save_service = self.create_service(
            Trigger,
            '/save_map',
            self.save_map_service
        )

        self.load_service = self.create_service(
            Trigger,
            '/load_map',
            self.load_map_service
        )

        self.lock_service = self.create_service(
            Trigger,
            '/lock_map',
            self.lock_map_service
        )

        self.unlock_service = self.create_service(
            Trigger,
            '/unlock_map',
            self.unlock_map_service
        )

        self.map_publisher = self.create_publisher(
            OccupancyGrid,
            '/map_manager/map',
            map_qos
        )

        self.initial_pose_publisher = self.create_publisher(
            PoseWithCovarianceStamped,
            '/initialpose',
            10
        )

        self.save_timer = self.create_timer(1.0, self.check_map_and_save)

        self.last_save_time = self._now_seconds()
        self.map_received = False
        self.map_count = 0
        self.map_locked = False

        self.get_logger().info(f'地图管理器初始化完成')
        self.get_logger().info(f'地图目录: {self.map_dir}')
        self.get_logger().info(f'地图文件前缀: {self.map_file_name}')
        self.get_logger().info(f'自动保存间隔: {self.auto_save_interval}秒')

        if os.path.exists(self.pgm_path):
            self.get_logger().info(f'发现已存在的地图: {self.map_file_name}')
            self.map_locked = True
            self.get_logger().info('已有地图文件，启动后锁定地图，禁止自动覆盖')
        else:
            self.get_logger().info('未发现已存在的地图，等待地图数据...')

    def _default_map_dir(self):
        env_map_dir = os.environ.get('LAWN_ROBOT_MAP_DIR')
        if env_map_dir:
            return os.path.abspath(env_map_dir)

        package_share_dir = get_package_share_directory('lawn_robot_project')
        workspace_root = os.path.abspath(
            os.path.join(package_share_dir, '..', '..', '..', '..')
        )
        source_map_dir = os.path.join(
            workspace_root,
            'src',
            'lawn_robot_project',
            'maps'
        )
        if os.path.isdir(os.path.dirname(source_map_dir)):
            return source_map_dir

        return os.path.join(package_share_dir, 'maps')

    def _now_seconds(self):
        return self.get_clock().now().nanoseconds / 1e9

    def map_callback(self, msg):
        if self.map_locked:
            return
        self.current_map = msg
        self.map_received = True
        self.map_resolution = msg.info.resolution
        self.map_count += 1

        if self.map_count % 50 == 0:
            self.get_logger().info(f'接收到地图 #{self.map_count}: {msg.info.width}x{msg.info.height}, 分辨率={msg.info.resolution}')

    def check_map_and_save(self):
        if self.auto_save_interval <= 0.0:
            return
        if self.map_locked:
            return
        if self.current_map is not None and self.map_received:
            current_time = self._now_seconds()
            elapsed = current_time - self.last_save_time
            if elapsed < 0.0:
                self.get_logger().warn('检测到时间回跳，重置自动保存计时')
                self.last_save_time = current_time
                return
            if elapsed >= self.auto_save_interval:
                self.get_logger().info(f'自动保存地图触发 (达到保存间隔)')
                self.save_map()

    def lock_map_service(self, request, response):
        if self.map_locked:
            response.success = True
            response.message = '地图已锁定'
            return response
        self.map_locked = True
        self.get_logger().info(f'地图已锁定，禁止修改')
        response.success = True
        response.message = '地图锁定成功'
        return response

    def unlock_map_service(self, request, response):
        if not self.map_locked:
            response.success = True
            response.message = '地图未锁定'
            return response
        self.map_locked = False
        self.get_logger().info(f'地图已解锁，允许修改')
        response.success = True
        response.message = '地图解锁成功'
        return response

    def save_map_service(self, request, response):
        if self.map_locked:
            self.get_logger().warn(f'保存地图服务被调用，但地图已锁定')
            response.success = False
            response.message = '地图已锁定，禁止修改'
            return response
        self.get_logger().info(f'保存地图服务被调用')
        success = self.save_map()
        response.success = success
        if success:
            response.message = f'Map saved to {self.map_path}'
        else:
            response.message = 'Failed to save map'
        return response

    def load_map_service(self, request, response):
        success = self.load_map()
        response.success = success
        if success:
            response.message = f'Map loaded from {self.map_path}'
        else:
            response.message = 'Failed to load map'
        return response

    def save_map(self):
        if self.current_map is None:
            self.get_logger().warn('没有可用的地图数据可保存')
            return False

        try:
            width = self.current_map.info.width
            height = self.current_map.info.height
            resolution = self.current_map.info.resolution
            origin_x = self.current_map.info.origin.position.x
            origin_y = self.current_map.info.origin.position.y
            origin_theta = 0.0

            q = self.current_map.info.origin.orientation
            siny_cosp = 2 * (q.w * q.z + q.x * q.y)
            cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z)
            origin_theta = math.atan2(siny_cosp, cosy_cosp)

            yaml_data = {
                'image': self.map_file_name + '.pgm',
                'resolution': resolution,
                'origin': [origin_x, origin_y, origin_theta],
                'negate': 0,
                'occupied_thresh': 0.65,
                'free_thresh': 0.196
            }

            with open(self.yaml_path, 'w') as f:
                yaml.dump(yaml_data, f, default_flow_style=False)

            self.get_logger().info(f'YAML 文件已保存: {self.yaml_path}')

            data = self.current_map.data
            rows = []
            for y in range(height):
                row = []
                for x in range(width):
                    idx = (height - 1 - y) * width + x
                    if idx < len(data):
                        val = data[idx]
                    else:
                        val = -1
                    if val == 0:
                        row.append(254)
                    elif val == 100:
                        row.append(0)
                    else:
                        row.append(205)
                rows.append(bytes(row))

            with open(self.pgm_path, 'wb') as f:
                f.write(b'P5\n')
                f.write(f'{width} {height}\n'.encode())
                f.write(b'255\n')
                for row in rows:
                    f.write(row)

            self.get_logger().info(f'PGM 文件已保存: {self.pgm_path}')
            self.get_logger().info(f'地图保存成功: {width}x{height}, {resolution}米/像素')
            self.last_save_time = self._now_seconds()
            return True

        except Exception as e:
            self.get_logger().error(f'地图保存失败: {str(e)}')
            import traceback
            self.get_logger().error(f'堆栈跟踪: {traceback.format_exc()}')
            return False

    def load_map(self):
        try:
            if not os.path.exists(self.yaml_path) or not os.path.exists(self.pgm_path):
                self.get_logger().warn(f'地图文件未找到: {self.map_path}')
                return False

            with open(self.yaml_path, 'r') as f:
                yaml_data = yaml.safe_load(f)

            resolution = yaml_data['resolution']
            origin = yaml_data['origin']
            origin_x = origin[0]
            origin_y = origin[1]
            origin_theta = origin[2] if len(origin) > 2 else 0.0

            with open(self.pgm_path, 'rb') as f:
                header = f.readline()
                while header.startswith(b'#'):
                    header = f.readline()
                dims = f.readline().decode().strip().split()
                width = int(dims[0])
                height = int(dims[1])
                max_val = int(f.readline().decode().strip())
                pixel_data = f.read()

            map_data = []
            for y in range(height):
                for x in range(width):
                    idx = (height - 1 - y) * width + x
                    val = pixel_data[idx]
                    if val == 0:
                        map_data.append(100)
                    elif val == 254:
                        map_data.append(0)
                    else:
                        map_data.append(-1)

            map_msg = OccupancyGrid()
            map_msg.header.stamp = self.get_clock().now().to_msg()
            map_msg.header.frame_id = 'map'
            map_msg.info.resolution = resolution
            map_msg.info.width = width
            map_msg.info.height = height
            map_msg.info.origin.position.x = origin_x
            map_msg.info.origin.position.y = origin_y
            map_msg.info.origin.position.z = 0.0

            q = Quaternion()
            q.z = math.sin(origin_theta / 2.0)
            q.w = math.cos(origin_theta / 2.0)
            map_msg.info.origin.orientation = q

            map_msg.data = map_data

            self.map_publisher.publish(map_msg)
            self.current_map = map_msg

            self.get_logger().info(f'地图加载成功: {width}x{height}, {resolution}米/像素')
            self.get_logger().info(f'原点: ({origin_x}, {origin_y}, {origin_theta})')
            return True

        except Exception as e:
            self.get_logger().error(f'地图加载失败: {str(e)}')
            import traceback
            self.get_logger().error(f'堆栈跟踪: {traceback.format_exc()}')
            return False

    def destroy_node(self):
        if self.save_on_shutdown and self.current_map is not None and self.map_received:
            self.get_logger().info('关机前保存地图...')
            self.save_map()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    map_manager = MapManager()

    try:
        rclpy.spin(map_manager)
    except KeyboardInterrupt:
        pass
    finally:
        map_manager.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
