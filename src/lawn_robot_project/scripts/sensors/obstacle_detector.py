"""
障碍物检测模块
功能：分析激光雷达数据，检测机器人前方、左侧、右侧的障碍物

节点状态：非ROS节点，纯工具类模块
启动方式：由slam_coverage_control.py导入使用，不在launch文件中单独启动

类：ObstacleDetector
方法列表：
- __init__(safe_distance, warning_distance): 初始化检测器，设置安全距离和警告距离
- analyze_scan(scan): 分析激光雷达扫描数据，更新障碍物状态
- _get_indices_in_angle_range(angle_start, angle_end, angle_min, angle_increment, num_points):
  获取指定角度范围内的雷达数据索引
- _get_min_valid_range(ranges, indices, range_min, range_max): 获取指定索引范围内的最小有效距离
- has_obstacle(): 返回是否检测到任何方向的障碍物
- has_front_obstacle(): 返回是否检测到前方障碍物
- has_side_obstacle(): 返回是否检测到侧方障碍物

属性：
- obstacle_front: 前方是否有障碍物
- obstacle_left: 左侧是否有障碍物
- obstacle_right: 右侧是否有障碍物
- front_dist: 前方最小距离
- left_dist: 左侧最小距离
- right_dist: 右侧最小距离
"""
import math


class ObstacleDetector:
    def __init__(self, safe_distance=0.6, warning_distance=1.0):
        self.safe_distance = safe_distance
        self.warning_distance = warning_distance
        self.obstacle_front = False
        self.obstacle_left = False
        self.obstacle_right = False
        self.front_dist = float('inf')
        self.left_dist = float('inf')
        self.right_dist = float('inf')

    def analyze_scan(self, scan):
        ranges = scan.ranges
        angle_min = scan.angle_min
        angle_increment = scan.angle_increment

        front_angle = 30 * math.pi / 180
        side_angle = 60 * math.pi / 180

        front_indices = self._get_indices_in_angle_range(
            -front_angle, front_angle, angle_min, angle_increment, len(ranges)
        )
        left_indices = self._get_indices_in_angle_range(
            front_angle, side_angle + front_angle, angle_min, angle_increment, len(ranges)
        )
        right_indices = self._get_indices_in_angle_range(
            -side_angle - front_angle, -front_angle, angle_min, angle_increment, len(ranges)
        )

        self.front_dist = self._get_min_valid_range(ranges, front_indices, scan.range_min, scan.range_max)
        self.left_dist = self._get_min_valid_range(ranges, left_indices, scan.range_min, scan.range_max)
        self.right_dist = self._get_min_valid_range(ranges, right_indices, scan.range_min, scan.range_max)

        self.obstacle_front = self.front_dist < self.safe_distance
        self.obstacle_left = self.left_dist < self.safe_distance
        self.obstacle_right = self.right_dist < self.safe_distance

    def _get_indices_in_angle_range(self, angle_start, angle_end, angle_min, angle_increment, num_points):
        start_idx = int((angle_start - angle_min) / angle_increment)
        end_idx = int((angle_end - angle_min) / angle_increment)
        start_idx = max(0, min(num_points - 1, start_idx))
        end_idx = max(0, min(num_points - 1, end_idx))
        if start_idx <= end_idx:
            return list(range(start_idx, end_idx + 1))
        else:
            return list(range(start_idx, num_points)) + list(range(0, end_idx + 1))

    def _get_min_valid_range(self, ranges, indices, range_min, range_max):
        valid_ranges = []
        for i in indices:
            if i < len(ranges):
                r = ranges[i]
                if range_min < r < range_max and not math.isinf(r) and not math.isnan(r):
                    valid_ranges.append(r)
        if valid_ranges:
            return min(valid_ranges)
        return float('inf')

    def has_obstacle(self):
        return self.obstacle_front or self.obstacle_left or self.obstacle_right

    def has_front_obstacle(self):
        return self.obstacle_front

    def has_side_obstacle(self):
        return self.obstacle_left or self.obstacle_right

    def set_safe_distance(self, safe_distance):
        self.safe_distance = safe_distance

    def set_warning_distance(self, warning_distance):
        self.warning_distance = warning_distance
