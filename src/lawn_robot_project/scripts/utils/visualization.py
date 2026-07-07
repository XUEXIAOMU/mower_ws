"""
可视化工具模块
功能：生成并保存割草路径可视化图片，包含地图、规划路径、实际路径和起点/终点标记

节点状态：非ROS节点，纯工具类模块
启动方式：由slam_coverage_control.py导入使用，不在launch文件中单独启动

类：MowingVisualization
方法列表：
- __init__(map_dir): 初始化可视化工具，指定图片保存目录
- save_mowing_image(map_data, map_resolution, map_width, map_height, map_origin, path_points, traveled_path, origin_position):
  生成割草路径图并保存为PNG文件
"""
import os
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

try:
    from ament_index_python.packages import get_package_share_directory
except ImportError:
    get_package_share_directory = None


class MowingVisualization:
    def __init__(self, map_dir=None):
        if map_dir is None:
            map_dir = self._default_map_dir()
        self.map_dir = map_dir
        os.makedirs(self.map_dir, exist_ok=True)

    def _default_map_dir(self):
        env_map_dir = os.environ.get('LAWN_ROBOT_MAP_DIR')
        if env_map_dir:
            return os.path.abspath(env_map_dir)

        if get_package_share_directory is not None:
            try:
                share_dir = get_package_share_directory('lawn_robot_project')
                workspace_root = os.path.abspath(
                    os.path.join(share_dir, '..', '..', '..', '..')
                )
                source_map_dir = os.path.join(
                    workspace_root,
                    'src',
                    'lawn_robot_project',
                    'maps'
                )
                if os.path.isdir(os.path.dirname(source_map_dir)):
                    return source_map_dir

                return os.path.join(share_dir, 'maps')
            except Exception:
                pass

        return os.path.abspath(
            os.path.join(os.path.dirname(__file__), '..', '..', 'maps')
        )

    def save_mowing_image(self, map_data, map_resolution, map_width, map_height, map_origin,
                          path_points=None, traveled_path=None, origin_position=None):
        try:
            fig, ax = plt.subplots(figsize=(10, 10))

            if map_data is not None:
                map_array = np.array(map_data).reshape((map_height, map_width))
                map_array = np.flipud(map_array)
                cmap = plt.cm.gray
                ax.imshow(map_array, cmap=cmap, extent=[
                    map_origin[0],
                    map_origin[0] + map_width * map_resolution,
                    map_origin[1],
                    map_origin[1] + map_height * map_resolution
                ])

            if path_points:
                path_x = [p[0] for p in path_points]
                path_y = [p[1] for p in path_points]
                ax.plot(path_x, path_y, 'b--', linewidth=1, label='规划路径')
                
                ax.plot(path_x, path_y, 'yo', markersize=6, label='路径点')

            if traveled_path:
                traveled_x = [p[0] for p in traveled_path]
                traveled_y = [p[1] for p in traveled_path]
                ax.plot(traveled_x, traveled_y, 'r-', linewidth=2, label='实际路径')

            if origin_position is not None:
                ax.plot(origin_position[0], origin_position[1], 'go', markersize=10, label='起点')

            if path_points:
                ax.plot(path_points[-1][0], path_points[-1][1], 'mo', markersize=10, label='终点')

            ax.set_xlabel('X (m)')
            ax.set_ylabel('Y (m)')
            ax.set_title('割草路径图')
            ax.legend()
            ax.grid(True, alpha=0.3)

            image_path = os.path.join(self.map_dir, 'garden_mowing_path.png')
            plt.savefig(image_path, dpi=150, bbox_inches='tight')
            plt.close(fig)

            return image_path

        except Exception as e:
            return None
