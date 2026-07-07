#!/usr/bin/env python3
"""
B模式边界线控制器节点
功能：基于边界线传感器的割草机器人控制器，遵循边界线在指定区域内作业，支持障碍物避障

节点名称：garden_robot_controller
启动方式：未在slam_coverage.launch.py中启动（独立运行或其他launch文件）

订阅话题：
- /boundary_wire_distances (lawn_robot_project/BoundaryDistances): 边界线传感器信号（左、中、右）
- /odometry/filtered (nav_msgs/Odometry): 滤波后的里程计数据
- /obstacle_detection (std_msgs/String): 障碍物检测结果

发布话题：
- /cmd_vel (geometry_msgs/Twist): 速度控制指令

状态机：
- INITIAL: 初始状态
- DRIVE_STRAIGHT: 直行状态
- STRAIGHTEN: 方向对齐状态（沿边界线）
- CHECK_ROT1: 第一次转向检查状态
- REVERSE_STRAIGHT: 倒车直行状态
- CHECK_ROT2: 第二次转向检查状态
- AVOID_OBSTACLE: 避障状态
- CHECK_AVOID_ROT1: 避障第一次转向检查
- AVOID_STRAIGHT: 避障直行状态
- CHECK_AVOID_ROT2: 避障第二次转向检查
- RESUME_PATH: 恢复原方向状态

方法列表：
- __init__(): 初始化节点，创建订阅者、发布者和定时器
- boundary_callback(msg): 边界线传感器数据回调
- obstacle_callback(msg): 障碍物检测结果回调
- odom_callback(msg): 里程计数据回调
- quaternion_to_euler(q): 四元数转欧拉角
- control_loop(): 主控制循环（每100ms执行一次）
- drive_straight(): 直行控制
- straighten(): 方向对齐控制
- initiate_rotation(deg): 启动转向
- check_rotation(target_rotation_rad): 检查转向是否完成
- initiate_straight_reverse(dist): 启动倒车直行
- check_reverse_straight(target_dist): 检查倒车是否完成
- avoid_obstacle(): 避障控制
- check_avoid_straight(target_dist): 检查避障直行是否完成
- resume_original_direction(): 恢复原方向
- stop_robot(): 停止机器人
- normalize_angle(angle): 角度归一化
- calculate_distance(start, current): 计算两点距离
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32, String
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from lawn_robot_project.msg import BoundaryDistances
from random import uniform
import math

class Controller_b_pattern(Node):
    def __init__(self):
        super().__init__('garden_robot_controller')

        if not self.has_parameter('use_sim_time'):
            self.declare_parameter('use_sim_time', True)
        
        # Robot state variables
        self.current_yaw = 0.0
        self.target_rotation = None
        self.wire_detected = False
        self.distance_traveled = 0.0
        self.boundary_signals = {'left': 0.0, 'middle': 0.0, 'right': 0.0}
        self.initial_position = None
        self.position = None
        self.target_dist = 0.0
        self.safe_distance = 0.97
        self.last_rot_dir = 'left'
        self.moving_straight = False

        # Obstacle avoidance variables
        self.obstacle_detected = False
        self.obstacle_distance = float('inf')
        self.obstacle_side = None
        self.obstacle_avoid_distance = 0.8  # Increased from 0.3 to 0.8 meters
        self.original_yaw = None

        # Publishers and subscribers
        self.cmd_vel_publisher = self.create_publisher(Twist, '/cmd_vel', 10)
        self.boundary_subscriber = self.create_subscription(
            BoundaryDistances, '/boundary_wire_distances', self.boundary_callback, 10
        )
        self.odom_subscriber = self.create_subscription(
            Odometry, '/odometry/filtered', self.odom_callback, 10
        )
        self.obstacle_subscriber = self.create_subscription(
            String, '/obstacle_detection', self.obstacle_callback, 10
        )

        # Timer for main control loop
        self.control_timer = self.create_timer(0.1, self.control_loop)

        # Internal control state
        self.state = 'INITIAL'

        # Debug mode
        self.debug = False

    def log_debug(self, message):
        if self.debug:
            self.get_logger().info(f"DEBUG: {message}")

    def boundary_callback(self, msg):
        self.boundary_signals['left'] = msg.signal_left
        self.boundary_signals['middle'] = msg.signal_middle
        self.boundary_signals['right'] = msg.signal_right

        if msg.signal_left > self.safe_distance or msg.signal_middle > self.safe_distance or msg.signal_right > self.safe_distance:
            if self.state == 'DRIVE_STRAIGHT' or self.state == 'INITIAL':
                self.wire_detected = True
                self.log_debug(f"Boundary wire detected. Signals - Left: {msg.signal_left}, Middle: {msg.signal_middle}, Right: {msg.signal_right}")

    def obstacle_callback(self, msg):
        data = msg.data.split('|')
        if len(data) >= 3 and data[0] == 'detected':
            if self.state == 'DRIVE_STRAIGHT' or self.state == 'INITIAL':
                self.obstacle_detected = True
                self.obstacle_side = data[1]
                self.obstacle_distance = float(data[2])
                self.get_logger().info(f"检测到障碍物: {self.obstacle_side} 侧，距离 {self.obstacle_distance:.2f}米")

    def odom_callback(self, msg):
        # Update current yaw and distance traveled
        self.position = msg.pose.pose.position
        orientation_q = msg.pose.pose.orientation
        _, _, self.current_yaw = self.quaternion_to_euler(orientation_q)
        # self.log_debug(f"Current yaw updated: {self.current_yaw}")

    def quaternion_to_euler(self, q):
        # Convert quaternion to Euler angles
        t0 = +2.0 * (q.w * q.x + q.y * q.z)
        t1 = +1.0 - 2.0 * (q.x * q.x + q.y * q.y)
        roll = math.atan2(t0, t1)

        t2 = +2.0 * (q.w * q.y - q.z * q.x)
        t2 = +1.0 if t2 > +1.0 else t2
        t2 = -1.0 if t2 < -1.0 else t2
        pitch = math.asin(t2)

        t3 = +2.0 * (q.w * q.z + q.x * q.y)
        t4 = +1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        yaw = math.atan2(t3, t4)

        return roll, pitch, yaw

    def control_loop(self):
        self.log_debug(f"Control loop state: {self.state}")
        if self.state == 'INITIAL':
            self.drive_straight()
        if self.state == 'DRIVE_STRAIGHT':
            self.drive_straight()
        elif self.state == 'STRAIGHTEN':
            self.straighten()
        elif self.state == 'CHECK_ROT1':
            self.check_rotation(self.target_rotation)
        elif self.state == 'REVERSE_STRAIGHT':
            self.check_reverse_straight(self.target_dist)
        elif self.state == 'CHECK_ROT2':
            self.check_rotation(self.target_rotation)
        elif self.state == 'AVOID_OBSTACLE':
            self.avoid_obstacle()
        elif self.state == 'CHECK_AVOID_ROT1':
            self.check_rotation(self.target_rotation)
        elif self.state == 'AVOID_STRAIGHT':
            self.check_avoid_straight(self.obstacle_avoid_distance)
        elif self.state == 'CHECK_AVOID_ROT2':
            self.check_rotation(self.target_rotation)
        elif self.state == 'RESUME_PATH':
            self.resume_original_direction()

    def drive_straight(self):
        if self.wire_detected:
            self.wire_detected = False
            self.stop_robot()
            self.get_logger().info("检测到边界线。")
            if self.state == 'INITIAL':
                self.state = 'STRAIGHTEN'
            else:
                self.get_logger().info("检测到边界。转换到倒车状态。")
                self.state = 'CHECK_ROT1'
                self.initiate_rotation(88)
        elif self.obstacle_detected:
            self.obstacle_detected = False
            self.stop_robot()
            self.get_logger().info(f"在 {self.obstacle_side} 侧检测到障碍物，距离 {self.obstacle_distance:.2f}米。开始避障。")
            self.original_yaw = self.current_yaw
            self.state = 'AVOID_OBSTACLE'
        else:
            twist = Twist()
            twist.linear.x = 0.3
            self.cmd_vel_publisher.publish(twist)

    def straighten(self):
        #self.log_debug("Straightening robot based on boundary sensor values.")
        twist = Twist()

        if self.boundary_signals['left'] > self.boundary_signals['right']:
            twist.angular.z = 0.1  # Rotate slightly to the right
        elif self.boundary_signals['right'] > self.boundary_signals['left']:
            twist.angular.z = -0.1  # Rotate slightly to the left
        else:
            twist.angular.z = 0.0  # Already aligned

        self.cmd_vel_publisher.publish(twist)

        if abs(self.boundary_signals['left'] - self.boundary_signals['right']) < 0.03:
            self.get_logger().info("对齐完成。转换到倒车状态。")
            self.state = 'CHECK_ROT1'
            self.initiate_rotation(88)
            
            

    def initiate_rotation(self, deg):
        # Normalize the current yaw to be within the range 0 to 2π
        normalized_current_yaw = self.normalize_angle(self.current_yaw)
        if self.last_rot_dir == 'right':
            random_rotation_rad = deg * math.pi / 180
            # Calculate the target rotation angle and ensure it's within the range 0 to 2π
            self.target_rotation = normalized_current_yaw + random_rotation_rad

            # Normalize the target rotation angle to ensure it's within the range 0 to 2π
            self.target_rotation = self.normalize_angle(self.target_rotation)

            self.log_debug(f"Initiated random rotation: {deg} degrees ({random_rotation_rad} radians). Target rotation: {self.target_rotation}")
            # Give command to rotate
            twist = Twist()
            twist.angular.z = 0.50
            # Publish the velocity command
            self.cmd_vel_publisher.publish(twist)
            if self.state == 'CHECK_ROT2':
                self.last_rot_dir = 'left'
        
        elif self.last_rot_dir == 'left':
            random_rotation_rad = -deg * math.pi / 180
            # Calculate the target rotation angle and ensure it's within the range 0 to 2π
            self.target_rotation = normalized_current_yaw + random_rotation_rad

            # Normalize the target rotation angle to ensure it's within the range 0 to 2π
            self.target_rotation = self.normalize_angle(self.target_rotation)

            self.log_debug(f"Initiated random rotation: {deg} degrees ({random_rotation_rad} radians). Target rotation: {self.target_rotation}")
            # Give command to rotate
            twist = Twist()
            twist.angular.z = -0.50
            # Publish the velocity command
            self.cmd_vel_publisher.publish(twist)
            if self.state == 'CHECK_ROT2':
                self.last_rot_dir = 'right'

    def check_rotation(self, target_rotation_rad):
        # Check if the robot has rotated enough using the odom data
        #self.get_logger().info(f"{self.current_yaw}")
        current_rotation_rad = self.current_yaw  # The robot's current orientation (yaw)
        # Calculate the rotation difference and ensure it's within the target range
        rotation_diff = abs(self.normalize_angle(current_rotation_rad - target_rotation_rad))  # Get the absolute rotation (in radians)

        if rotation_diff <= 0.05:
            twist = Twist()
            twist.angular.z = 0.0
            # Publish the velocity command
            self.cmd_vel_publisher.publish(twist)
            if self.state == 'CHECK_ROT1':
                self.initiate_straight_reverse(0.2)
                self.state = 'REVERSE_STRAIGHT'
            elif self.state == 'CHECK_ROT2':
                self.state = 'DRIVE_STRAIGHT'
            elif self.state == 'CHECK_AVOID_ROT1':
                self.initial_position = self.position
                self.state = 'AVOID_STRAIGHT'
                twist = Twist()
                twist.linear.x = 0.3
                self.cmd_vel_publisher.publish(twist)
            elif self.state == 'CHECK_AVOID_ROT2':
                self.state = 'RESUME_PATH'
        

    def initiate_straight_reverse(self, dist):
        self.initial_position = self.position
        self.target_dist = dist

        self.log_debug(f"Initiated straight reverse move: {dist} m.")
        twist = Twist()
        twist.angular.z = 0.0
        twist.linear.x = -0.30  # Reverse direction (negative value)
        self.cmd_vel_publisher.publish(twist)

    def check_reverse_straight(self, target_dist):
        current_position = self.position
        distance_traveled = self.calculate_distance(self.initial_position, current_position)

        self.log_debug(f"Distance travelled so far: {distance_traveled} m.")

        if distance_traveled >= target_dist:
            self.stop_robot()
            self.state = 'CHECK_ROT2'
            self.initiate_rotation(88)  # Perform 90-degree turn

    def avoid_obstacle(self):
        self.get_logger().info(f"正在躲避 {self.obstacle_side} 侧的障碍物。")
        avoid_angle = 60
        if self.obstacle_side == 'left':
            self.last_rot_dir = 'left'
        else:
            self.last_rot_dir = 'right'
        self.initiate_rotation(avoid_angle)
        self.state = 'CHECK_AVOID_ROT1'

    def check_avoid_straight(self, target_dist):
        current_position = self.position
        distance_traveled = self.calculate_distance(self.initial_position, current_position)

        self.log_debug(f"Avoid distance travelled so far: {distance_traveled} m.")

        if distance_traveled >= target_dist:
            self.stop_robot()
            self.state = 'CHECK_AVOID_ROT2'
            avoid_back_angle = 60
            if self.obstacle_side == 'left':
                self.last_rot_dir = 'right'
            else:
                self.last_rot_dir = 'left'
            self.initiate_rotation(avoid_back_angle)
        else:
            twist = Twist()
            twist.linear.x = 0.3
            twist.angular.z = 0.0
            self.cmd_vel_publisher.publish(twist)

    def resume_original_direction(self):
        self.get_logger().info("恢复原始方向。")
        normalized_original = self.normalize_angle(self.original_yaw)
        current_normalized = self.normalize_angle(self.current_yaw)
        rotation_diff = abs(self.normalize_angle(normalized_original - current_normalized))

        if rotation_diff <= 0.1:
            self.get_logger().info("已回到原始方向。继续前进。")
            self.state = 'DRIVE_STRAIGHT'
            self.obstacle_detected = False
        else:
            twist = Twist()
            twist.angular.z = 0.3 if self.normalize_angle(normalized_original - current_normalized) > 0 else -0.3
            self.cmd_vel_publisher.publish(twist)

    def stop_robot(self):
        self.log_debug("Stopping the robot.")
        twist = Twist()
        twist.linear.x = 0.0
        twist.angular.z = 0.0
        self.cmd_vel_publisher.publish(twist)

        self.moving_straight = False

    def normalize_angle(self,angle):
        while angle > math.pi:
            angle -= 2 * math.pi
        while angle < -math.pi:
            angle += 2 * math.pi
        return angle
    
    def calculate_distance(self, start, current):
        dx = current.x - start.x
        dy = current.y - start.y
        distance = math.sqrt(dx**2 + dy**2)
        self.log_debug(f"Calculating distance: Start=({start.x}, {start.y}), Current=({current.x}, {current.y}), Distance={distance:.3f}")
        return distance

def main(args=None):
    rclpy.init(args=args)
    controller = Controller_b_pattern()
    rclpy.spin(controller)
    controller.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
