"""
Conservative waypoint follower for the mowing phase.

The controller follows the planned boustrophedon path point by point. It avoids
the previous wide spiral behavior by rotating in place when heading error is
large and by never jumping to a distant "nearest" waypoint.
"""
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from geometry_msgs.msg import Twist
from utils.tf_utils import normalize_angle


class MowingController:
    def __init__(self, linear_speed=0.6, angular_speed=1.2, logger=None):
        self.linear_speed = linear_speed
        self.angular_speed = angular_speed
        self.max_linear_speed = min(linear_speed, 0.35)
        self.min_linear_speed = 0.08
        self.max_angular_speed = min(angular_speed, 0.75)
        self.kp_angular = 1.2

        self.state = 'STOPPED'
        self.current_path_index = 0
        self.path_points = []
        self.traveled_path = []
        self.mowing_start_yaw = 0.0

        self.waypoint_tolerance = 0.25
        self.final_tolerance = 0.30
        self.rotate_only_error = 0.35
        self.slow_down_error = 0.18
        self.emergency_stop_distance = 0.16
        self.obstacle_slow_distance = 0.45
        self.return_avoid_timer = 0
        self.return_avoid_direction = 1
        self.return_avoid_start_position = None

        self.debug = True
        self.logger = logger
        self.last_log_index = None

    def set_path(self, path_points):
        self.path_points = list(path_points) if path_points else []
        self.current_path_index = 0
        self.traveled_path = []
        self.last_log_index = None

    def set_state(self, state):
        self.state = state

    def get_state(self):
        return self.state

    def log_debug(self, message):
        if not self.debug:
            return
        if self.logger is not None:
            self.logger.info(f"[MOWING {self.state}] {message}")
        else:
            print(f"[MOWING {self.state}] {message}")

    def control(self, current_position, current_yaw, obstacle_front=False, front_dist=float('inf'), origin_position=None):
        if not isinstance(front_dist, (int, float)) or math.isnan(front_dist):
            front_dist = float('inf')

        if current_position is not None and self.state in ('GOING_TO_START', 'MOWING'):
            self.traveled_path.append((current_position.x, current_position.y))

        if self.state == 'GOING_TO_START':
            return self._state_going_to_start(current_position, current_yaw, front_dist)
        if self.state == 'ALIGNING':
            return self._state_aligning(current_yaw)
        if self.state == 'MOWING':
            return self._state_mowing(current_position, current_yaw, front_dist)
        if self.state == 'RETURNING':
            return self._state_returning(current_position, current_yaw, front_dist, origin_position)

        return Twist()

    def _state_going_to_start(self, position, yaw, front_dist):
        if not self.path_points or len(self.path_points) < 2:
            self.state = 'STOPPED'
            return Twist()

        target = self.path_points[0]
        twist, reached = self._drive_to_point(position, yaw, target, self.final_tolerance, front_dist)
        if reached:
            next_point = self.path_points[1]
            self.mowing_start_yaw = math.atan2(next_point[1] - target[1], next_point[0] - target[0])
            self.state = 'ALIGNING'
            self.log_debug('reached path start; aligning with first mowing row')
            return Twist()

        return twist

    def _state_aligning(self, yaw):
        twist = Twist()
        angle_diff = normalize_angle(self.mowing_start_yaw - yaw)

        if abs(angle_diff) < 0.05:
            self.current_path_index = 1
            self.state = 'MOWING'
            self.log_debug('alignment complete; start mowing')
            return twist

        twist.angular.z = self._clamp(self.kp_angular * angle_diff, -self.max_angular_speed, self.max_angular_speed)
        return twist

    def _state_mowing(self, position, yaw, front_dist):
        if not self.path_points:
            self.state = 'RETURNING'
            return Twist()

        if self.current_path_index >= len(self.path_points):
            self.state = 'RETURNING'
            self.log_debug('finished all waypoints; returning')
            return Twist()

        target = self.path_points[self.current_path_index]
        tolerance = self.final_tolerance if self.current_path_index == len(self.path_points) - 1 else self.waypoint_tolerance
        twist, reached = self._drive_to_point(position, yaw, target, tolerance, front_dist)

        if reached:
            self.current_path_index += 1
            self.log_debug(f'reached waypoint {self.current_path_index}/{len(self.path_points)}')
            if self.current_path_index >= len(self.path_points):
                self.state = 'RETURNING'
                return Twist()

        return twist

    def _drive_to_point(self, position, yaw, target, tolerance, front_dist=float('inf')):
        twist = Twist()
        dx = target[0] - position.x
        dy = target[1] - position.y
        distance = math.sqrt(dx * dx + dy * dy)

        if distance <= tolerance:
            return twist, True

        target_yaw = math.atan2(dy, dx)
        angle_diff = normalize_angle(target_yaw - yaw)
        angular_cmd = self._clamp(self.kp_angular * angle_diff, -self.max_angular_speed, self.max_angular_speed)

        if abs(angle_diff) > self.rotate_only_error:
            twist.linear.x = 0.0
            twist.angular.z = angular_cmd
            return twist, False

        if front_dist < self.emergency_stop_distance:
            twist.linear.x = 0.0
            twist.angular.z = angular_cmd
            self.log_debug(f'emergency front distance {front_dist:.2f}m; allow turning but block forward motion')
            return twist, False

        speed_scale = max(0.0, 1.0 - abs(angle_diff) / self.rotate_only_error)
        linear_cmd = self.min_linear_speed + (self.max_linear_speed - self.min_linear_speed) * speed_scale

        if abs(angle_diff) > self.slow_down_error:
            linear_cmd *= 0.45
        if front_dist < self.obstacle_slow_distance:
            linear_cmd *= max(0.25, front_dist / self.obstacle_slow_distance)

        twist.linear.x = min(linear_cmd, distance * 0.7)
        twist.angular.z = angular_cmd
        return twist, False

    def _state_returning(self, position, yaw, front_dist, origin_position):
        if origin_position is None:
            self.state = 'STOPPED'
            return Twist()

        target = (origin_position.x, origin_position.y)
        twist, reached = self._drive_to_point(position, yaw, target, self.final_tolerance, front_dist)
        if reached:
            self.state = 'STOPPED'
        return twist

    def get_traveled_path(self):
        return self.traveled_path

    @staticmethod
    def _clamp(value, min_value, max_value):
        return max(min_value, min(max_value, value))
