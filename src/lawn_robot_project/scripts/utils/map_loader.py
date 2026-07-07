"""
地图加载器模块
功能：从文件系统加载静态地图（PGM图像文件+YAML配置文件）

节点状态：非ROS节点，纯工具类模块
启动方式：由slam_coverage_control.py导入使用，不在launch文件中单独启动

类：MapLoader
方法列表：
- __init__(map_dir, map_file_name): 初始化地图加载器，指定地图目录和文件名
- load_map(): 加载地图文件，返回OccupancyGrid消息和错误信息（如果有）
- map_exists(): 检查地图文件是否存在
"""
import os
import yaml
from nav_msgs.msg import OccupancyGrid

try:
    from ament_index_python.packages import get_package_share_directory
except ImportError:
    get_package_share_directory = None


class MapLoader:
    def __init__(self, map_dir=None, map_file_name='garden_map'):
        if map_dir is None:
            map_dir = self._default_map_dir()
        self.map_dir = map_dir
        self.map_file_name = map_file_name
        self.yaml_path = os.path.join(map_dir, map_file_name + '.yaml')
        self.pgm_path = os.path.join(map_dir, map_file_name + '.pgm')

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

    def load_map(self):
        try:
            with open(self.yaml_path, 'r') as f:
                map_info = yaml.safe_load(f)

            resolution = map_info.get('resolution', 0.05)
            origin = map_info.get('origin', [0.0, 0.0, 0.0])
            image_path = map_info.get('image', '')

            pgm_full_path = os.path.join(self.map_dir, image_path)
            if not os.path.exists(pgm_full_path):
                pgm_full_path = self.pgm_path

            with open(pgm_full_path, 'rb') as f:
                pgm_data = f.read()

            offset = 0
            magic = ''
            while offset < len(pgm_data) and pgm_data[offset] != 0x0A:
                magic += chr(pgm_data[offset])
                offset += 1
            offset += 1

            if magic != 'P5':
                return None, f"不支持的 PGM 格式: {magic}"

            while offset < len(pgm_data):
                if pgm_data[offset] == 0x23:
                    while offset < len(pgm_data) and pgm_data[offset] != 0x0A:
                        offset += 1
                    offset += 1
                    continue

                line_end = offset
                while line_end < len(pgm_data) and pgm_data[line_end] != 0x0A:
                    line_end += 1
                line = pgm_data[offset:line_end].decode('ascii').strip()
                offset = line_end + 1

                if line:
                    parts = line.split()
                    if len(parts) >= 2:
                        width = int(parts[0])
                        height = int(parts[1])
                        break

            max_val_line_end = offset
            while max_val_line_end < len(pgm_data) and pgm_data[max_val_line_end] != 0x0A:
                max_val_line_end += 1
            offset = max_val_line_end + 1

            raw_data = pgm_data[offset:]
            expected_size = width * height
            if len(raw_data) < expected_size:
                return None, f"PGM 数据不足: 期望 {expected_size} 字节, 实际 {len(raw_data)} 字节"

            occupancy_data = []
            for i in range(expected_size):
                byte = raw_data[i]
                if byte == 0:
                    occupancy_data.append(100)
                elif byte == 254:
                    occupancy_data.append(0)
                else:
                    occupancy_data.append(-1)

            map_msg = OccupancyGrid()
            map_msg.info.resolution = resolution
            map_msg.info.width = width
            map_msg.info.height = height
            map_msg.info.origin.position.x = origin[0]
            map_msg.info.origin.position.y = origin[1]
            map_msg.info.origin.position.z = 0.0
            map_msg.info.origin.orientation.w = 1.0
            map_msg.info.origin.orientation.x = 0.0
            map_msg.info.origin.orientation.y = 0.0
            map_msg.info.origin.orientation.z = 0.0
            map_msg.data = occupancy_data

            return map_msg, None

        except Exception as e:
            return None, str(e)

    def map_exists(self):
        return os.path.exists(self.pgm_path)
