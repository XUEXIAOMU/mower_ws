"""
Visualization helper for saving mowing path debug images.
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
                          path_points=None, traveled_path=None, origin_position=None,
                          boundary_points=None, coverage_boundary_points=None):
        try:
            fig, ax = plt.subplots(figsize=(10, 10))

            if map_data is not None:
                map_array = np.array(map_data).reshape((map_height, map_width))
                map_array = np.flipud(map_array)
                ax.imshow(map_array, cmap=plt.cm.gray, extent=[
                    map_origin[0],
                    map_origin[0] + map_width * map_resolution,
                    map_origin[1],
                    map_origin[1] + map_height * map_resolution
                ])

            if boundary_points:
                boundary_x = [p[0] for p in boundary_points]
                boundary_y = [p[1] for p in boundary_points]
                ax.plot(boundary_x, boundary_y, 'k-', linewidth=2, label='fence boundary')

            if coverage_boundary_points:
                coverage_x = [p[0] for p in coverage_boundary_points]
                coverage_y = [p[1] for p in coverage_boundary_points]
                ax.plot(coverage_x, coverage_y, color='0.45', linestyle='--',
                        linewidth=1.5, label='lawn boundary')

            if path_points:
                path_x = [p[0] for p in path_points]
                path_y = [p[1] for p in path_points]
                ax.plot(path_x, path_y, 'b--', linewidth=1, label='planned path')
                ax.plot(path_x, path_y, 'yo', markersize=6, label='waypoints')
                ax.plot(path_points[0][0], path_points[0][1], 'go', markersize=10, label='path start')
                ax.plot(path_points[-1][0], path_points[-1][1], 'mo', markersize=10, label='path end')

            if traveled_path:
                traveled_x = [p[0] for p in traveled_path]
                traveled_y = [p[1] for p in traveled_path]
                ax.plot(traveled_x, traveled_y, 'r-', linewidth=2, label='actual path')

            if origin_position is not None:
                ax.plot(origin_position[0], origin_position[1], 'co', markersize=8, label='robot origin')

            ax.set_xlabel('X (m)')
            ax.set_ylabel('Y (m)')
            ax.set_title('Mowing path')
            ax.legend()
            ax.grid(True, alpha=0.3)
            ax.set_aspect('equal', adjustable='box')

            if map_data is None and boundary_points:
                all_x = [p[0] for p in boundary_points]
                all_y = [p[1] for p in boundary_points]
                if coverage_boundary_points:
                    all_x.extend(p[0] for p in coverage_boundary_points)
                    all_y.extend(p[1] for p in coverage_boundary_points)
                if path_points:
                    all_x.extend(p[0] for p in path_points)
                    all_y.extend(p[1] for p in path_points)
                if traveled_path:
                    all_x.extend(p[0] for p in traveled_path)
                    all_y.extend(p[1] for p in traveled_path)
                if origin_position is not None:
                    all_x.append(origin_position[0])
                    all_y.append(origin_position[1])

                pad = 0.6
                ax.set_xlim(min(all_x) - pad, max(all_x) + pad)
                ax.set_ylim(min(all_y) - pad, max(all_y) + pad)

            image_path = os.path.join(self.map_dir, 'garden_mowing_path.png')
            plt.savefig(image_path, dpi=150, bbox_inches='tight')
            plt.close(fig)

            return image_path

        except Exception:
            return None
