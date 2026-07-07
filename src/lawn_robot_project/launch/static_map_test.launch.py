"""
静态地图测试启动文件
功能：用于测试静态地图定位和路径跟踪，不启动SLAM建图节点，使用预建地图

启动参数：
- use_sim_time: 是否使用仿真时间，默认true

启动的节点列表：
1. Gazebo仿真节点 (ros_gz_sim)
   - 启动Gazebo仿真环境，加载garden.sdf世界文件

2. 机器人状态发布节点 (robot_state_publisher)
   - 发布TF变换（base_link→各个关节）

3. 模型生成节点 (ros_gz_sim/create)
   - 将URDF模型生成到Gazebo仿真环境中

4. ROS-Gazebo桥接节点 (ros_gz_bridge/parameter_bridge)
   - 桥接ROS和Gazebo之间的消息

5. EKF滤波节点 (robot_localization/ekf_node)
   - 禁用TF发布（publish_tf: False），避免与静态TF冲突

6. 静态TF发布器 (tf2_ros/static_transform_publisher)
   - 发布map→odom的静态变换（零偏移）

7. 割草控制器节点 (lawn_robot_project/slam_coverage_control.py)
   - 主控制器，加载静态地图进行割草

8. 地图管理节点 (lawn_robot_project/map_manager.py)
   - 地图自动保存和管理

未启动的节点（与slam_coverage.launch.py相比）：
- slam_toolbox: SLAM建图节点（本launch不启动）
- rviz2: RViz可视化节点（本launch不启动）
- obstacle_detection: 障碍物检测节点（本launch不启动）
- path_tracking: 路径跟踪节点（本launch不启动）

用途：用于测试静态地图加载和路径跟踪功能，验证坐标系对齐和轨迹与地图边界的重合性
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node, SetParameter
import xacro


def generate_launch_description():
    robot_name = "robot"
    package_name = "lawn_robot_project"

    model_file_path = os.path.join(
        get_package_share_directory(package_name),
        "description",
        "robot.urdf.xacro"
    )

    world_file_path = os.path.join(
        get_package_share_directory(package_name),
        "worlds",
        "garden.sdf"
    )

    gui_config_path = os.path.join(
        get_package_share_directory(package_name),
        "worlds",
        "gui.config"
    )

    robot_description = xacro.process_file(model_file_path).toxml()

    use_sim_time = LaunchConfiguration('use_sim_time')

    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation (Gazebo) clock if true'
    )

    gazebo_launch = PythonLaunchDescriptionSource(
        os.path.join(
            get_package_share_directory('ros_gz_sim'),
            'launch',
            'gz_sim.launch.py'
        )
    )

    gazebo_node = IncludeLaunchDescription(
        gazebo_launch,
        launch_arguments={
            'gz_args': f'{world_file_path} -r -v -v4 --gui-config {gui_config_path}',
            'on_exit_shutdown': 'true',
            'use_sim_time': use_sim_time,
        }.items()
    )

    spawn_model_node = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-name', robot_name,
            '-topic', 'robot_description',
        ],
        output='screen',
    )

    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': use_sim_time
        }]
    )

    bridge_params = os.path.join(
        get_package_share_directory(package_name),
        'parameters',
        'bridge_parameters.yaml'
    )

    gazebo_ros_bridge_node = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '--ros-args',
            '-p',
            f'config_file:={bridge_params}',
        ],
        output='screen',
    )

    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[
            os.path.join(get_package_share_directory(package_name), 'parameters', 'ekf.yaml'),
            {'use_sim_time': use_sim_time},
            {'publish_tf': False}
        ]
    )

    static_transform_publisher_node = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_map_to_odom',
        arguments=[
            '0', '0', '0',
            '0', '0', '0',
            'map', 'odom'
        ],
        parameters=[{'use_sim_time': use_sim_time}]
    )

    slam_coverage_control_node = Node(
        package='lawn_robot_project',
        executable='slam_coverage_control.py',
        name='slam_coverage_control',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time
        }]
    )

    map_manager_node = Node(
        package='lawn_robot_project',
        executable='map_manager.py',
        name='map_manager',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'map_file': 'garden_map',
            'auto_save_interval': 60.0,
            'save_on_shutdown': True
        }]
    )

    ld = LaunchDescription()

    ld.add_action(declare_use_sim_time)
    ld.add_action(SetParameter(name='use_sim_time', value=use_sim_time))
    ld.add_action(gazebo_node)
    ld.add_action(robot_state_publisher_node)
    ld.add_action(spawn_model_node)
    ld.add_action(gazebo_ros_bridge_node)
    ld.add_action(ekf_node)
    ld.add_action(static_transform_publisher_node)
    ld.add_action(slam_coverage_control_node)
    ld.add_action(map_manager_node)

    return ld
