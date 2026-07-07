#!/usr/bin/env python3
"""
路径跟踪节点
功能：跟踪机器人的运动轨迹，将里程计数据转换为Path消息并发布，用于可视化

节点名称：coverage_tracker
启动方式：在slam_coverage.launch.py中启动

订阅话题：
- /odom (nav_msgs/Odometry): 机器人里程计数据

发布话题：
- /robot_path (nav_msgs/Path): 累积的机器人运动轨迹

参数列表：
- use_sim_time: 是否使用仿真时间（默认True）
- max_path_points: 最大路径点数量（默认10000）

方法列表：
- __init__(): 初始化节点，创建订阅者和发布者
- odom_callback(msg): 里程计数据回调，更新路径
- publish_robot_path(): 发布机器人路径
"""
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import PoseStamped

class CoverageTracker(Node):
    def __init__(self):
        super().__init__('coverage_tracker')

        if not self.has_parameter('use_sim_time'):
            self.declare_parameter('use_sim_time', True)
        self.declare_parameter('max_path_points', 10000)

        self.robot_path = Path()
        self.max_path_points = self.get_parameter('max_path_points').value

        self.path_publisher = self.create_publisher(Path, '/robot_path', 10)

        self.pose_subscription = self.create_subscription(
            Odometry,
            '/odom',
            self.odom_callback,
            10
        )

    def odom_callback(self, msg):
        if self.robot_path.poses:
            last_pose = self.robot_path.poses[-1].pose
            dx = msg.pose.pose.position.x - last_pose.position.x
            dy = msg.pose.pose.position.y - last_pose.position.y
            if dx * dx + dy * dy < 0.001:
                return

        pose_stamped = PoseStamped()
        pose_stamped.pose = msg.pose.pose
        pose_stamped.header = msg.header
        self.robot_path.poses.append(pose_stamped)

        if len(self.robot_path.poses) > self.max_path_points:
            self.robot_path.poses = self.robot_path.poses[-self.max_path_points:]

        self.publish_robot_path()

    def publish_robot_path(self):
        self.robot_path.header.stamp = self.get_clock().now().to_msg()
        self.robot_path.header.frame_id = 'odom'
        self.path_publisher.publish(self.robot_path)

def main(args=None):
    rclpy.init(args=args)
    coverage_tracker = CoverageTracker()
    rclpy.spin(coverage_tracker)
    coverage_tracker.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
