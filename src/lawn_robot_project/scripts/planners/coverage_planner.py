"""
全覆盖路径规划模块
功能：根据地图数据生成割草全覆盖路径，采用栅格扫描线算法

节点状态：非ROS节点，纯工具类模块
启动方式：由slam_coverage_control.py导入使用，不在launch文件中单独启动

类：CoveragePlanner
方法列表：
- __init__(coverage_width, robot_radius): 初始化规划器，设置割草宽度和机器人半径
- set_map(map_msg): 设置地图数据（OccupancyGrid格式）
- plan_path(): 根据地图生成全覆盖路径，返回路径点列表
- _find_passable_segments(y, min_x, max_x): 在指定y坐标处查找可通行的线段
- _is_valid_position(x, y): 检查指定位置是否可通行（考虑机器人半径）
- detect_boundary_direction(): 检测地图边界的主方向（用于优化路径方向）

属性：
- coverage_width: 割草覆盖宽度
- robot_radius: 机器人半径
- map_data: 地图数据数组
- map_resolution: 地图分辨率（米/像素）
- map_width: 地图宽度（像素）
- map_height: 地图高度（像素）
- map_origin: 地图原点坐标（x, y）
- path_points: 生成的路径点列表
"""
import math
import numpy as np


class CoveragePlanner:
    def __init__(self, coverage_width=0.5, robot_radius=0.3):
        self.coverage_width = coverage_width
        self.robot_radius = robot_radius
        self.map_data = None
        self.map_resolution = 0.05
        self.map_width = 0
        self.map_height = 0
        self.map_origin = (0.0, 0.0)
        self.path_points = []
        self.allowed_free_cells = None

    def set_map(self, map_msg):
        self.map_data = map_msg.data
        self.map_resolution = map_msg.info.resolution
        self.map_width = map_msg.info.width
        self.map_height = map_msg.info.height
        self.map_origin = (
            map_msg.info.origin.position.x,
            map_msg.info.origin.position.y
        )
        self.allowed_free_cells = None

    def plan_path(self, current_position=None):
        if self.map_data is None:
            return []

        self.allowed_free_cells = self._connected_free_cells(current_position)

        min_x = self.map_origin[0]
        max_x = self.map_origin[0] + self.map_width * self.map_resolution
        min_y = self.map_origin[1]
        max_y = self.map_origin[1] + self.map_height * self.map_resolution

        rows = []
        current_y = min_y

        while current_y <= max_y:
            segments = self._find_passable_segments(current_y, min_x, max_x)
            if segments:
                rows.append((current_y, segments))
            current_y += self.coverage_width

        if not rows:
            return []

        path = self._build_boustrophedon_path(rows)

        if not path:
            return []

        if current_position is not None:
            path = self._orient_path_from_nearest_endpoint(path, current_position)

        self.path_points = path
        return path

    def _connected_free_cells(self, current_position):
        if current_position is None:
            return None

        start_x = int((current_position.x - self.map_origin[0]) / self.map_resolution)
        start_y = int((current_position.y - self.map_origin[1]) / self.map_resolution)
        if not self._grid_cell_is_free(start_x, start_y):
            return None

        start = (start_x, start_y)
        visited = {start}
        queue = [start]
        head = 0
        neighbors = ((1, 0), (-1, 0), (0, 1), (0, -1))

        while head < len(queue):
            cell_x, cell_y = queue[head]
            head += 1
            for dx, dy in neighbors:
                next_x = cell_x + dx
                next_y = cell_y + dy
                next_cell = (next_x, next_y)
                if next_cell in visited:
                    continue
                if not self._grid_cell_is_free(next_x, next_y):
                    continue
                visited.add(next_cell)
                queue.append(next_cell)

        return visited

    def _grid_cell_is_free(self, grid_x, grid_y):
        if grid_x < 0 or grid_x >= self.map_width or grid_y < 0 or grid_y >= self.map_height:
            return False
        index = grid_y * self.map_width + grid_x
        return index < len(self.map_data) and self.map_data[index] == 0

    def _build_boustrophedon_path(self, rows):
        path = []

        for row_idx, (row_y, segments) in enumerate(rows):
            if len(segments) == 0:
                continue

            if row_idx % 2 == 0:
                for seg_start, seg_end in segments:
                    path.append((seg_start, row_y))
                    path.append((seg_end, row_y))
            else:
                for seg_start, seg_end in reversed(segments):
                    path.append((seg_end, row_y))
                    path.append((seg_start, row_y))

            if row_idx < len(rows) - 1:
                next_row_y, next_segments = rows[row_idx + 1]

                if len(next_segments) == 0:
                    continue

                if row_idx % 2 == 0:
                    current_end_x = segments[-1][1]
                else:
                    current_end_x = segments[0][0]
                path.append((current_end_x, next_row_y))

        return path

    def _orient_path_from_nearest_endpoint(self, path, current_position):
        if len(path) < 2:
            return path

        start_distance = self._distance_to_position(path[0], current_position)
        end_distance = self._distance_to_position(path[-1], current_position)

        if end_distance < start_distance:
            return list(reversed(path))

        return path

    def _distance_to_position(self, point, position):
        dx = point[0] - position.x
        dy = point[1] - position.y
        return math.sqrt(dx * dx + dy * dy)

    def _line_is_valid(self, x1, y1, x2, y2):
        distance = math.sqrt((x2 - x1) ** 2 + (y2 - y1) ** 2)
        if distance == 0.0:
            return self._is_valid_position(x1, y1)

        step = max(self.map_resolution, 0.05)
        steps = max(1, int(distance / step))

        for i in range(steps + 1):
            t = i / steps
            x = x1 + (x2 - x1) * t
            y = y1 + (y2 - y1) * t
            if not self._is_valid_position(x, y):
                return False

        return True

    def _find_passable_segments(self, y, min_x, max_x):
        segments = []
        in_segment = False
        segment_start = None

        step = self.map_resolution * 2
        x = min_x

        while x <= max_x:
            if self._is_valid_position(x, y):
                if not in_segment:
                    in_segment = True
                    segment_start = x
            else:
                if in_segment:
                    in_segment = False
                    if segment_start is not None and x - segment_start > 0.5:
                        segments.append((segment_start, x - step))
                    segment_start = None
            x += step

        if in_segment and segment_start is not None:
            if max_x - segment_start > 0.5:
                segments.append((segment_start, max_x))

        return segments

    def _is_valid_position(self, x, y):
        if self.map_data is None:
            return True

        grid_x = int((x - self.map_origin[0]) / self.map_resolution)
        grid_y = int((y - self.map_origin[1]) / self.map_resolution)

        if grid_x < 0 or grid_x >= self.map_width or grid_y < 0 or grid_y >= self.map_height:
            return False

        if self.allowed_free_cells is not None and (grid_x, grid_y) not in self.allowed_free_cells:
            return False

        center_idx = grid_y * self.map_width + grid_x
        if center_idx < len(self.map_data):
            center_val = self.map_data[center_idx]
            if center_val != 0:
                return False

        check_radius = int(self.robot_radius / self.map_resolution) + 1
        radius_sq = check_radius * check_radius

        min_gy = max(0, grid_y - check_radius)
        max_gy = min(self.map_height, grid_y + check_radius + 1)

        for gy in range(min_gy, max_gy):
            dy = gy - grid_y
            dy_sq = dy * dy
            max_dx = int((radius_sq - dy_sq) ** 0.5)
            min_gx = max(0, grid_x - max_dx)
            max_gx = min(self.map_width, grid_x + max_dx + 1)

            for gx in range(min_gx, max_gx):
                idx = gy * self.map_width + gx
                if idx < len(self.map_data) and self.map_data[idx] == 100:
                    return False

        return True

    def detect_boundary_direction(self):
        if self.map_data is None:
            return 0.0

        boundary_points = []

        for grid_y in range(self.map_height):
            for grid_x in range(self.map_width):
                index = grid_y * self.map_width + grid_x
                if index >= len(self.map_data):
                    continue

                if self.map_data[index] == 0:
                    neighbors = [
                        (grid_x - 1, grid_y),
                        (grid_x + 1, grid_y),
                        (grid_x, grid_y - 1),
                        (grid_x, grid_y + 1),
                        (grid_x - 1, grid_y - 1),
                        (grid_x + 1, grid_y - 1),
                        (grid_x - 1, grid_y + 1),
                        (grid_x + 1, grid_y + 1),
                    ]

                    has_obstacle = False
                    for nx, ny in neighbors:
                        if 0 <= nx < self.map_width and 0 <= ny < self.map_height:
                            n_index = ny * self.map_width + nx
                            if n_index < len(self.map_data) and self.map_data[n_index] >= 50:
                                has_obstacle = True
                                break

                    if has_obstacle:
                        world_x = self.map_origin[0] + grid_x * self.map_resolution
                        world_y = self.map_origin[1] + grid_y * self.map_resolution
                        boundary_points.append((world_x, world_y))

        if len(boundary_points) < 2:
            return 0.0

        points = np.array(boundary_points)
        centroid = np.mean(points, axis=0)
        centered_points = points - centroid

        cov_matrix = np.cov(centered_points, rowvar=False)
        eigenvalues, eigenvectors = np.linalg.eig(cov_matrix)

        max_eigenvalue_index = np.argmax(eigenvalues)
        main_direction = eigenvectors[:, max_eigenvalue_index]

        angle = math.atan2(main_direction[1], main_direction[0])

        return angle
