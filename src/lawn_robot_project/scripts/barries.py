#!/usr/bin/env python3
"""
障碍物检测节点
功能：分析激光雷达数据，检测机器人前方、左侧、右侧的障碍物并发布检测结果

节点名称：obstacle_detection
启动方式：在slam_coverage.launch.py中启动

订阅话题：
- scan (sensor_msgs/LaserScan): 激光雷达扫描数据

发布话题：
- /obstacle_detection (std_msgs/String): 障碍物检测结果，格式为 "detected|side|distance" 或 "clear|none|distance"

参数列表：
- use_sim_time: 是否使用仿真时间（默认True）

方法列表：
- __init__(): 初始化节点，创建订阅者和发布者
- scan_callback(msg): 激光雷达数据回调，分析障碍物状态
- publish_obstacle(side, distance): 发布障碍物检测结果
"""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
import math


class ObstacleDetection(Node):
    def __init__(self):
        super().__init__('obstacle_detection')

        if not self.has_parameter('use_sim_time'):
            self.declare_parameter('use_sim_time', True)

        self.obstacle_publisher = self.create_publisher(String, '/obstacle_detection', 10)

        self.scan_subscriber = self.create_subscription(
            LaserScan,
            'scan',
            self.scan_callback,
            10
        )

        self.safe_distance = self.declare_parameter('safe_distance', 0.6).get_parameter_value().double_value
        self.last_detection = None

    def scan_callback(self, msg):
        ranges = msg.ranges
        angle_min = msg.angle_min
        angle_increment = msg.angle_increment
        num_points = len(ranges)

        front_start_idx = int((-math.pi / 6 - angle_min) / angle_increment)
        front_end_idx = int((math.pi / 6 - angle_min) / angle_increment)
        front_start_idx = max(0, min(num_points - 1, front_start_idx))
        front_end_idx = max(0, min(num_points - 1, front_end_idx))

        left_start_idx = int((math.pi / 6 - angle_min) / angle_increment)
        left_end_idx = int((math.pi / 2 - angle_min) / angle_increment)
        left_start_idx = max(0, min(num_points - 1, left_start_idx))
        left_end_idx = max(0, min(num_points - 1, left_end_idx))

        right_start_idx = int((-math.pi / 2 - angle_min) / angle_increment)
        right_end_idx = int((-math.pi / 6 - angle_min) / angle_increment)
        right_start_idx = max(0, min(num_points - 1, right_start_idx))
        right_end_idx = max(0, min(num_points - 1, right_end_idx))

        front_min = float('inf')
        left_min = float('inf')
        right_min = float('inf')

        for i in range(front_start_idx, front_end_idx + 1):
            if i < num_points:
                r = ranges[i]
                if msg.range_min < r < msg.range_max and not math.isinf(r) and not math.isnan(r):
                    front_min = min(front_min, r)

        for i in range(left_start_idx, left_end_idx + 1):
            if i < num_points:
                r = ranges[i]
                if msg.range_min < r < msg.range_max and not math.isinf(r) and not math.isnan(r):
                    left_min = min(left_min, r)

        for i in range(right_start_idx, right_end_idx + 1):
            if i < num_points:
                r = ranges[i]
                if msg.range_min < r < msg.range_max and not math.isinf(r) and not math.isnan(r):
                    right_min = min(right_min, r)

        if front_min < self.safe_distance:
            self.publish_obstacle('front', front_min)
        elif left_min < self.safe_distance:
            self.publish_obstacle('left', left_min)
        elif right_min < self.safe_distance:
            self.publish_obstacle('right', right_min)
        else:
            self.publish_obstacle('none', float('inf'))

    def publish_obstacle(self, side, distance):
        msg = String()
        if side != 'none':
            msg.data = f"detected|{side}|{distance:.2f}"
            self.last_detection = (side, distance)
        else:
            msg.data = f"clear|none|{distance:.2f}"
        self.obstacle_publisher.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    obstacle_detection = ObstacleDetection()
    rclpy.spin(obstacle_detection)
    obstacle_detection.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
