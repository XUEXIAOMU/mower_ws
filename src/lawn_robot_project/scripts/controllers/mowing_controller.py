"""
割草控制器模块
功能：实现割草状态机，管理机器人割草过程中的各种状态（前往起点、对齐方向、割草、避障、返回原点）

节点状态：非ROS节点，纯工具类模块
启动方式：由slam_coverage_control.py导入使用，不在launch文件中单独启动

类：MowingController
状态列表：
- STOPPED: 停止状态
- GOING_TO_START: 前往起点状态
- ALIGNING: 方向对齐状态
- MOWING: 割草状态
- AVOIDING: 避障状态
- RETURNING: 返回原点状态

方法列表：
- __init__(linear_speed, angular_speed): 初始化控制器，设置线速度和角速度
- set_path(path_points): 设置割草路径点列表
- set_state(state): 设置当前状态
- get_state(): 获取当前状态
- log_debug(message): 打印调试日志
- control(current_position, current_yaw, obstacle_front, origin_position):
  根据当前位置、航向和障碍物状态计算控制指令(Twist)
- get_traveled_path(): 获取已走过的路径

私有方法：
- _state_going_to_start(): 前往起点状态处理
- _state_aligning(): 方向对齐状态处理
- _state_mowing(): 割草状态处理
- _state_avoiding(): 避障状态处理
- _state_returning(): 返回原点状态处理
- _state_stopped(): 停止状态处理
"""
import math
import sys
import os
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from geometry_msgs.msg import Twist
from utils.tf_utils import normalize_angle, calculate_distance


class MowingController:
    def __init__(self, linear_speed=1.8, angular_speed=2.0, logger=None):
        self.linear_speed = linear_speed
        self.angular_speed = angular_speed
        self.kp_angular = 1.5
        self.max_angular_speed = angular_speed * 0.6
        self.max_linear_speed = min(linear_speed * 0.8, 0.7)
        self.min_linear_speed = 0.15
        self.state = 'STOPPED'
        self.current_path_index = 0
        self.path_points = []
        self.traveled_path = []
        self.mowing_start_yaw = 0.0

        self.avoid_path_index = 0
        self.avoid_start_position = None
        self.avoid_direction = 1
        self.avoid_timer = 0
        self.resume_state_after_avoid = 'MOWING'
        self.go_to_start_avoid_count = 0
        self.max_go_to_start_avoids = 3

        self.return_avoid_timer = 0
        self.return_avoid_direction = 1
        self.return_avoid_start_position = None

        self.target_yaw_at_corner = 0.0
        self.is_turning_at_corner = False

        self.debug = True
        self.logger = logger

        self.last_linear_speed = 0.0
        self.last_angular_speed = 0.0
        self.smoothing_alpha = 0.7

    def set_path(self, path_points):
        self.path_points = path_points
        self.current_path_index = 0

    def set_state(self, state):
        self.state = state

    def get_state(self):
        return self.state

    def log_debug(self, message):
        if self.debug:
            if self.logger is not None:
                self.logger.info(f"[MOWING {self.state}] {message}")
            else:
                print(f"[MOWING {self.state}] {message}")

    def _smooth_speed(self, target_linear, target_angular):
        smoothed_linear = self.smoothing_alpha * target_linear + (1 - self.smoothing_alpha) * self.last_linear_speed
        smoothed_angular = self.smoothing_alpha * target_angular + (1 - self.smoothing_alpha) * self.last_angular_speed
        self.last_linear_speed = smoothed_linear
        self.last_angular_speed = smoothed_angular
        return smoothed_linear, smoothed_angular

    def find_target_point(self, position, lookahead_distance=0.5):
        if not self.path_points:
            return None, -1

        for i in range(self.current_path_index, len(self.path_points)):
            px, py = self.path_points[i]
            dx = px - position.x
            dy = py - position.y
            dist = math.sqrt(dx**2 + dy**2)
            if dist >= lookahead_distance:
                return (px, py), i

        return self.path_points[-1], len(self.path_points) - 1

    def control(self, current_position, current_yaw, obstacle_front, origin_position=None):
        twist = Twist()

        if self.state == 'GOING_TO_START':
            twist = self._state_going_to_start(current_position, current_yaw, obstacle_front)
        elif self.state == 'ALIGNING':
            twist = self._state_aligning(current_yaw)
        elif self.state == 'MOWING':
            twist = self._state_mowing(current_position, current_yaw, obstacle_front)
        elif self.state == 'AVOIDING':
            twist = self._state_avoiding(current_position, obstacle_front)
        elif self.state == 'RETURNING':
            twist = self._state_returning(current_position, current_yaw, obstacle_front, origin_position)
        elif self.state == 'STOPPED':
            twist = self._state_stopped()

        if current_position is not None and self.state in ('GOING_TO_START', 'MOWING'):
            self.traveled_path.append((current_position.x, current_position.y))

        return twist

    def _state_going_to_start(self, position, yaw, obstacle_front):
        twist = Twist()

        if not self.path_points or len(self.path_points) < 2:
            self.state = 'STOPPED'
            return twist

        if obstacle_front:
            self.avoid_path_index = 0
            self.avoid_start_position = (position.x, position.y)
            self.avoid_direction = 1 if self.avoid_direction == -1 else -1
            self.avoid_timer = 0
            self.resume_state_after_avoid = 'GOING_TO_START'
            self.state = 'AVOIDING'
            return twist

        start_x, start_y = self.path_points[0]
        dx = start_x - position.x
        dy = start_y - position.y
        distance = math.sqrt(dx ** 2 + dy ** 2)

        if distance < 0.3:
            self.go_to_start_avoid_count = 0
            second_point_x, second_point_y = self.path_points[1]
            self.mowing_start_yaw = math.atan2(second_point_y - start_y, second_point_x - start_x)
            self.state = 'ALIGNING'
            return twist

        target_yaw = math.atan2(dy, dx)
        angle_diff = normalize_angle(target_yaw - yaw)

        if abs(angle_diff) > 0.05:
            angular_cmd = self.kp_angular * angle_diff
            angular_cmd = max(-self.max_angular_speed, min(self.max_angular_speed, angular_cmd))
            twist.angular.z = angular_cmd
            twist.linear.x = 0.0
        else:
            linear_cmd = self.max_linear_speed
            if abs(angle_diff) > 0.02:
                linear_cmd *= (1.0 - abs(angle_diff) / (math.pi / 3))
            twist.linear.x = linear_cmd
            twist.angular.z = self.kp_angular * angle_diff

        twist.linear.x, twist.angular.z = self._smooth_speed(twist.linear.x, twist.angular.z)
        return twist

    def _state_aligning(self, yaw):
        twist = Twist()

        angle_diff = normalize_angle(self.mowing_start_yaw - yaw)

        if abs(angle_diff) < 0.02:
            self.current_path_index = 1
            self.state = 'MOWING'
            return twist

        angular_cmd = self.kp_angular * angle_diff
        angular_cmd = max(-self.max_angular_speed, min(self.max_angular_speed, angular_cmd))
        twist.angular.z = angular_cmd
        twist.linear.x = 0.0

        twist.linear.x, twist.angular.z = self._smooth_speed(twist.linear.x, twist.angular.z)
        return twist

    def _state_mowing(self, position, yaw, obstacle_front):
        twist = Twist()

        if obstacle_front:
            self.avoid_path_index = self.current_path_index
            self.avoid_start_position = (position.x, position.y)
            self.avoid_direction = 1 if self.avoid_direction == -1 else -1
            self.avoid_timer = 0
            self.resume_state_after_avoid = 'MOWING'
            self.state = 'AVOIDING'
            self.log_debug("前方有障碍物，进入避障状态")
            return twist

        if len(self.path_points) == 0:
            self.state = 'RETURNING'
            return twist

        if self.current_path_index >= len(self.path_points):
            self.log_debug("到达终点")
            self.state = 'RETURNING'
            return twist

        current_target_x, current_target_y = self.path_points[self.current_path_index]
        dx = current_target_x - position.x
        dy = current_target_y - position.y
        distance_to_target = math.sqrt(dx**2 + dy**2)

        if distance_to_target < 0.3:
            self.current_path_index += 1
            self.log_debug(f"已到达路径点{self.current_path_index}/{len(self.path_points)}")

            if self.current_path_index >= len(self.path_points):
                self.log_debug("到达终点")
                self.state = 'RETURNING'
                return twist

            next_target_x, next_target_y = self.path_points[self.current_path_index]
            self.target_yaw_at_corner = math.atan2(next_target_y - current_target_y, next_target_x - current_target_x)
            self.is_turning_at_corner = True
            self.log_debug(f"正在摆正身体前往下一个路径点{self.current_path_index + 1}/{len(self.path_points)}...")
            twist.linear.x = 0.0
            twist.angular.z = 0.0
            return twist

        if self.is_turning_at_corner:
            angle_diff = normalize_angle(self.target_yaw_at_corner - yaw)
            
            if abs(angle_diff) < 0.05:
                self.is_turning_at_corner = False
                self.log_debug(f"前往路径点{self.current_path_index + 1}/{len(self.path_points)}中")
                twist.linear.x = self.max_linear_speed
                twist.angular.z = 0.0
            else:
                twist.linear.x = 0.0
                angular_cmd = self.kp_angular * angle_diff
                angular_cmd = max(-self.max_angular_speed, min(self.max_angular_speed, angular_cmd))
                twist.angular.z = angular_cmd

            twist.linear.x, twist.angular.z = self._smooth_speed(twist.linear.x, twist.angular.z)
            return twist

        current_target_x, current_target_y = self.path_points[self.current_path_index]
        target_yaw = math.atan2(current_target_y - position.y, current_target_x - position.x)
        angle_diff = normalize_angle(target_yaw - yaw)

        if abs(angle_diff) > 0.05:
            linear_cmd = self.max_linear_speed * 0.5
            angular_cmd = self.kp_angular * angle_diff
            angular_cmd = max(-self.max_angular_speed, min(self.max_angular_speed, angular_cmd))
        else:
            linear_cmd = self.max_linear_speed
            angular_cmd = self.kp_angular * angle_diff

        twist.linear.x = linear_cmd
        twist.angular.z = angular_cmd

        end_x, end_y = self.path_points[-1]
        dist_to_end = math.sqrt((end_x - position.x)**2 + (end_y - position.y)**2)
        if dist_to_end < 0.3:
            self.log_debug("到达终点")
            self.state = 'RETURNING'

        twist.linear.x, twist.angular.z = self._smooth_speed(twist.linear.x, twist.angular.z)
        return twist

    def _state_avoiding(self, position, obstacle_front):
        twist = Twist()

        if obstacle_front:
            self.avoid_timer += 1
            if self.avoid_timer < 10:
                twist.linear.x = -self.linear_speed * 0.5
                return twist
            else:
                twist.angular.z = self.angular_speed * 0.6 * self.avoid_direction
                return twist
        else:
            self.avoid_timer += 1
            if self.avoid_timer > 30:
                twist.linear.x = self.linear_speed * 0.5
                if self.avoid_start_position is not None:
                    sx, sy = self.avoid_start_position
                    distance = math.sqrt((sx - position.x)**2 + (sy - position.y)**2)
                    if distance > 0.8:
                        if self.resume_state_after_avoid == 'MOWING':
                            self.current_path_index = self._nearest_path_index(position, self.avoid_path_index)
                        elif self.resume_state_after_avoid == 'GOING_TO_START':
                            self.go_to_start_avoid_count += 1
                            if self.go_to_start_avoid_count >= self.max_go_to_start_avoids:
                                self._drop_blocked_start_point()
                                self.go_to_start_avoid_count = 0
                        self.state = self.resume_state_after_avoid
                        self.log_debug(f"avoid complete, resume {self.resume_state_after_avoid}")
                return twist
            else:
                twist.angular.z = self.angular_speed * 0.6 * self.avoid_direction
                return twist

        return twist

    def _state_returning(self, position, yaw, obstacle_front, origin_position):
        twist = Twist()

        if obstacle_front:
            if self.return_avoid_timer == 0:
                self.return_avoid_direction = 1 if self.return_avoid_direction == -1 else -1
                self.return_avoid_start_position = position

            self.return_avoid_timer += 1

            if self.return_avoid_timer < 10:
                twist.linear.x = -self.linear_speed * 0.5
                return twist
            elif self.return_avoid_timer < 30:
                twist.angular.z = self.angular_speed * 0.8 * self.return_avoid_direction
                return twist
            else:
                twist.linear.x = self.linear_speed * 0.5
                if self.return_avoid_start_position is not None:
                    distance = calculate_distance(self.return_avoid_start_position, position)
                    if distance > 1.0:
                        self.return_avoid_timer = 0
                return twist

        if self.return_avoid_timer > 0:
            self.return_avoid_timer = 0

        if origin_position is None:
            self.state = 'STOPPED'
            return twist

        dx = origin_position.x - position.x
        dy = origin_position.y - position.y
        distance = math.sqrt(dx ** 2 + dy ** 2)

        if distance < 0.3:
            self.state = 'STOPPED'
            return twist

        target_yaw = math.atan2(dy, dx)
        angle_diff = normalize_angle(target_yaw - yaw)

        if abs(angle_diff) > 0.1:
            angular_cmd = self.kp_angular * angle_diff
            angular_cmd = max(-self.max_angular_speed, min(self.max_angular_speed, angular_cmd))
            twist.angular.z = angular_cmd
            twist.linear.x = 0.0
        else:
            linear_cmd = self.max_linear_speed
            if abs(angle_diff) > 0.02:
                linear_cmd *= (1.0 - abs(angle_diff) / (math.pi / 3))
            twist.linear.x = linear_cmd
            twist.angular.z = self.kp_angular * angle_diff

        twist.linear.x, twist.angular.z = self._smooth_speed(twist.linear.x, twist.angular.z)
        return twist

    def _state_stopped(self):
        return Twist()

    def _nearest_path_index(self, position, start_index=0):
        if not self.path_points:
            return 0

        start_index = max(0, min(start_index, len(self.path_points) - 1))
        best_index = start_index
        best_distance = float('inf')

        for index in range(start_index, len(self.path_points)):
            px, py = self.path_points[index]
            distance = math.sqrt((px - position.x) ** 2 + (py - position.y) ** 2)
            if distance < best_distance:
                best_distance = distance
                best_index = index

        return best_index

    def _drop_blocked_start_point(self):
        if len(self.path_points) <= 2:
            return

        blocked_start = self.path_points[0]
        self.path_points = self.path_points[1:]
        self.current_path_index = 0
        self.is_turning_at_corner = False
        self.log_debug(
            f"blocked start {blocked_start}, switch to next endpoint {self.path_points[0]}"
        )

    def get_traveled_path(self):
        return self.traveled_path
