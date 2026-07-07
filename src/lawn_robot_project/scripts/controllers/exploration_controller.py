"""
探索控制器模块
功能：实现探索状态机，管理机器人探索环境的逻辑（随机行走、障碍物避障）

节点状态：非ROS节点，纯工具类模块
启动方式：由slam_coverage_control.py导入使用，不在launch文件中单独启动

类：ExplorationController
状态列表：
- EXPLORING: 探索状态（直行或随机转向）
- STOP_EXPLORE: 停止探索状态（遇到障碍物时）
- AVOID_RIGHT_EXPLORE: 向右避障状态
- AVOID_LEFT_EXPLORE: 向左避障状态
- BACKUP_EXPLORE: 后退避障状态
- TURN_EXPLORE: 转向状态

方法列表：
- __init__(linear_speed, angular_speed, safe_distance, warning_distance):
  初始化控制器，设置速度参数和避障距离
- set_state(state): 设置当前状态
- get_state(): 获取当前状态
- log_debug(message): 打印调试日志
- control(current_position, current_yaw, obstacle_front, obstacle_left, obstacle_right, front_dist):
  根据当前位置、航向和障碍物状态计算控制指令(Twist)

私有方法：
- _state_exploring(): 探索状态处理
- _state_stop_explore(): 停止探索状态处理
- _state_backup_explore(): 后退避障状态处理
- _state_turn_explore(): 转向状态处理
- _state_avoid_left_explore(): 向左避障状态处理
- _state_avoid_right_explore(): 向右避障状态处理
"""
import math
import random
import sys
import os
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from geometry_msgs.msg import Twist
from utils.tf_utils import normalize_angle, calculate_distance


class ExplorationController:
    def __init__(self, linear_speed=1.8, angular_speed=2.0, safe_distance=0.6, warning_distance=1.0, logger=None):
        self.linear_speed = linear_speed
        self.angular_speed = angular_speed
        self.kp_angular = 1.5
        self.max_angular_speed = angular_speed * 0.6
        self.max_linear_speed = min(linear_speed * 0.8, 0.7)
        self.safe_distance = safe_distance
        self.warning_distance = warning_distance

        self.state = 'EXPLORING'
        self.state_timer = 0
        self.backup_distance = 0.3
        self.start_position = None
        self.target_yaw = None
        self.turn_direction = 1

        self.explore_step_count = 0
        self.explore_turn_interval = 50
        
        self.startup_protection_count = 20

        self.debug = True
        self.logger = logger

        self.last_linear_speed = 0.0
        self.last_angular_speed = 0.0
        self.smoothing_alpha = 0.7

    def set_state(self, state):
        self.state = state

    def get_state(self):
        return self.state

    def log_debug(self, message):
        if self.debug:
            if self.logger is not None:
                self.logger.info(f"[EXPLORE {self.state}] {message}")
            else:
                print(f"[EXPLORE {self.state}] {message}")

    def _smooth_speed(self, target_linear, target_angular):
        smoothed_linear = self.smoothing_alpha * target_linear + (1 - self.smoothing_alpha) * self.last_linear_speed
        smoothed_angular = self.smoothing_alpha * target_angular + (1 - self.smoothing_alpha) * self.last_angular_speed
        self.last_linear_speed = smoothed_linear
        self.last_angular_speed = smoothed_angular
        return smoothed_linear, smoothed_angular

    def control(self, current_position, current_yaw, obstacle_front, obstacle_left, obstacle_right, front_dist):
        twist = Twist()

        if self.state == 'EXPLORING':
            twist = self._state_exploring(current_yaw, obstacle_front, obstacle_left, obstacle_right, front_dist)
        elif self.state == 'STOP_EXPLORE':
            twist = self._state_stop_explore(current_position, current_yaw, obstacle_front)
        elif self.state == 'AVOID_RIGHT_EXPLORE':
            twist = self._state_avoid_right_explore(obstacle_right, obstacle_front)
        elif self.state == 'AVOID_LEFT_EXPLORE':
            twist = self._state_avoid_left_explore(obstacle_left, obstacle_front)
        elif self.state == 'BACKUP_EXPLORE':
            twist = self._state_backup_explore(current_position, current_yaw)
        elif self.state == 'TURN_EXPLORE':
            twist = self._state_turn_explore(current_yaw)

        return twist

    def _state_exploring(self, yaw, obstacle_front, obstacle_left, obstacle_right, front_dist):
        twist = Twist()

        if self.startup_protection_count > 0:
            self.startup_protection_count -= 1
            if obstacle_front or front_dist < self.warning_distance:
                self.state = 'STOP_EXPLORE'
                self.state_timer = 0
                self.turn_direction = random.choice([1, -1])
                self.last_linear_speed = 0.0
                self.last_angular_speed = 0.0
                self.log_debug("启动保护期间前方距离过近，停止并转向")
                return twist
            linear_cmd = self.max_linear_speed * 0.5
            twist.linear.x = linear_cmd
            twist.angular.z = 0.0
            twist.linear.x, twist.angular.z = self._smooth_speed(twist.linear.x, twist.angular.z)
            if self.startup_protection_count == 0:
                self.log_debug("启动保护结束，开始正常障碍物检测")
            return twist

        if obstacle_front:
            self.state = 'STOP_EXPLORE'
            self.state_timer = 0
            if obstacle_left and obstacle_right:
                self.turn_direction = random.choice([1, -1])
            elif obstacle_left:
                self.turn_direction = -1
            elif obstacle_right:
                self.turn_direction = 1
            else:
                self.turn_direction = -1
            self.log_debug(f"遇到边界线，停止并准备旋转88度，转向方向: {'左' if self.turn_direction == -1 else '右'}")
            return twist

        if obstacle_left and obstacle_right:
            self.state = 'STOP_EXPLORE'
            self.state_timer = 0
            self.turn_direction = random.choice([1, -1])
            self.log_debug(f"左右两侧都有障碍物，停止并准备旋转90度，转向方向: {'左' if self.turn_direction == -1 else '右'}")
            return twist

        if obstacle_left:
            self.state = 'AVOID_RIGHT_EXPLORE'
            self.state_timer = 0
            self.log_debug("左侧有障碍物，向右避障")
            return twist

        if obstacle_right:
            self.state = 'AVOID_LEFT_EXPLORE'
            self.state_timer = 0
            self.log_debug("右侧有障碍物，向左避障")
            return twist

        linear_cmd = self.max_linear_speed

        if front_dist < self.warning_distance:
            linear_cmd = 0.1

        twist.linear.x = linear_cmd
        twist.angular.z = 0.0

        twist.linear.x, twist.angular.z = self._smooth_speed(twist.linear.x, twist.angular.z)

        return twist

    def _state_stop_explore(self, position, yaw, obstacle_front):
        twist = Twist()
        self.state_timer += 1

        if self.state_timer > 5:
            self.target_yaw = normalize_angle(yaw + self.turn_direction * 88 * math.pi / 180)
            self.state = 'TURN_EXPLORE'
            self.state_timer = 0
            self.log_debug(f"开始旋转88度，目标角度: {self.target_yaw:.3f}")

        return twist

    def _state_backup_explore(self, position, yaw):
        twist = Twist()
        twist.linear.x = -self.max_linear_speed * 0.5
        twist.angular.z = 0.0
        self.state_timer += 1

        backup_timeout = 15

        if self.state_timer > backup_timeout:
            self.log_debug(f"后退完成，开始向左转88度")
            self.target_yaw = normalize_angle(yaw + self.turn_direction * 88 * math.pi / 180)
            self.state = 'TURN_EXPLORE'
            self.state_timer = 0

        twist.linear.x, twist.angular.z = self._smooth_speed(twist.linear.x, twist.angular.z)

        return twist

    def _state_turn_explore(self, yaw):
        twist = Twist()

        if self.target_yaw is not None:
            angle_diff = normalize_angle(self.target_yaw - yaw)

            if abs(angle_diff) < 0.05:
                self.state = 'EXPLORING'
                self.explore_step_count = self.explore_turn_interval - 10
                self.log_debug("转向完成，恢复探索")
                return twist

            angular_cmd = self.kp_angular * angle_diff
            angular_cmd = max(-self.max_angular_speed, min(self.max_angular_speed, angular_cmd))
            twist.angular.z = angular_cmd
            twist.linear.x = 0.0

            twist.linear.x, twist.angular.z = self._smooth_speed(twist.linear.x, twist.angular.z)

        return twist

    def _state_avoid_left_explore(self, obstacle_left, obstacle_front):
        twist = Twist()
        if obstacle_front:
            self.state = 'STOP_EXPLORE'
            self.state_timer = 0
            return twist

        twist.linear.x = self.max_linear_speed * 0.5
        angular_cmd = self.kp_angular * 0.5
        angular_cmd = max(-self.max_angular_speed, min(self.max_angular_speed, angular_cmd))
        twist.angular.z = angular_cmd

        twist.linear.x, twist.angular.z = self._smooth_speed(twist.linear.x, twist.angular.z)

        if not obstacle_left:
            self.state = 'EXPLORING'

        return twist

    def _state_avoid_right_explore(self, obstacle_right, obstacle_front):
        twist = Twist()
        if obstacle_front:
            self.state = 'STOP_EXPLORE'
            self.state_timer = 0
            return twist

        twist.linear.x = self.max_linear_speed * 0.5
        angular_cmd = -self.kp_angular * 0.5
        angular_cmd = max(-self.max_angular_speed, min(self.max_angular_speed, angular_cmd))
        twist.angular.z = angular_cmd

        twist.linear.x, twist.angular.z = self._smooth_speed(twist.linear.x, twist.angular.z)

        if not obstacle_right:
            self.state = 'EXPLORING'

        return twist
