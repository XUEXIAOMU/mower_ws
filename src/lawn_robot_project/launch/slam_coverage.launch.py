"""
割草机器人主启动文件
功能：启动完整的割草机器人仿真系统，包含Gazebo仿真、SLAM建图、路径规划和割草控制

启动参数：
- exploration_time: 探索时间（秒），默认50.0
- use_sim_time: 是否使用仿真时间，默认true

启动的节点列表：
1. Gazebo仿真节点 (ros_gz_sim)
   - 启动Gazebo仿真环境，加载garden.sdf世界文件

2. 机器人状态发布节点 (robot_state_publisher)
   - 发布TF变换（base_link→各个关节）
   - 发布robot_description话题

3. 模型生成节点 (ros_gz_sim/create)
   - 将URDF模型生成到Gazebo仿真环境中

4. ROS-Gazebo桥接节点 (ros_gz_bridge/parameter_bridge)
   - 桥接ROS和Gazebo之间的消息（传感器数据、速度指令等）

5. EKF滤波节点 (robot_localization/ekf_node)
   - 融合IMU和里程计数据，提供更精确的位姿估计
   - 发布map→odom的TF变换

6. SLAM建图节点 (slam_toolbox/async_slam_toolbox_node)
   - 基于激光雷达数据进行实时建图
   - 发布map→odom的TF变换

7. 割草控制器节点 (lawn_robot_project/slam_coverage_control.py)
   - 主控制器，整合所有模块
   - 订阅：/scan, /odom, /map
   - 发布：cmd_vel

8. 障碍物检测节点 (lawn_robot_project/barries.py)
   - 额外的障碍物检测节点

9. 路径跟踪节点 (lawn_robot_project/path_tracking.py)
   - 额外的路径跟踪节点

10. 地图管理节点 (lawn_robot_project/map_manager.py)
    - 地图自动保存和管理

11. RViz可视化节点 (rviz2)
    - 可视化机器人模型、TF树、激光雷达数据、地图等

事件处理：
- OnProcessStart: slam_toolbox启动后自动配置(lifecycle configure)
- TimerAction: 延迟8秒后激活slam_toolbox(lifecycle activate)

未在本文件中启动的脚本（独立运行或其他launch文件）：
- scripts/utils/tf_utils.py: 工具模块，由其他模块导入使用
- scripts/utils/map_loader.py: 工具模块，由其他模块导入使用
- scripts/utils/visualization.py: 工具模块，由其他模块导入使用
- scripts/sensors/obstacle_detector.py: 工具模块，由其他模块导入使用
- scripts/planners/coverage_planner.py: 工具模块，由其他模块导入使用
- scripts/controllers/mowing_controller.py: 工具模块，由其他模块导入使用
- scripts/controllers/exploration_controller.py: 工具模块，由其他模块导入使用
- scripts/scan_to_range.py: 激光雷达数据转换脚本（未启动）
- scripts/control_b_pattern.py: B模式控制脚本（未启动）
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument, RegisterEventHandler, ExecuteProcess, TimerAction
from launch.event_handlers import OnProcessStart
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node, SetParameter
import xacro


def get_map_dir(package_name):
    env_map_dir = os.environ.get('LAWN_ROBOT_MAP_DIR')
    if env_map_dir:
        return os.path.abspath(env_map_dir)

    package_share_dir = get_package_share_directory(package_name)
    workspace_root = os.path.abspath(
        os.path.join(package_share_dir, '..', '..', '..', '..')
    )
    source_map_dir = os.path.join(
        workspace_root,
        'src',
        package_name,
        'maps'
    )
    if os.path.isdir(source_map_dir):
        return source_map_dir

    return os.path.join(package_share_dir, 'maps')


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

    default_map_dir = get_map_dir(package_name)
    map_dir = LaunchConfiguration('map_dir')

    declare_map_dir = DeclareLaunchArgument(
        'map_dir',
        default_value=default_map_dir,
        description='地图文件目录'
    )

    saved_map_path = os.path.join(default_map_dir, "garden_map.pgm")
    has_saved_map = os.path.exists(saved_map_path)

    robot_description = xacro.process_file(model_file_path).toxml()

    exploration_time = LaunchConfiguration('exploration_time')

    declare_exploration_time = DeclareLaunchArgument(
        'exploration_time',
        default_value='50.0',
        description='探索时间（秒）'
    )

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
        parameters=[{'use_sim_time': use_sim_time}]
    )

    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[
            os.path.join(get_package_share_directory(package_name), 'parameters', 'ekf.yaml'),
            {'use_sim_time': use_sim_time}
        ]
    )

    slam_toolbox_node = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        parameters=[
            os.path.join(get_package_share_directory(package_name), 'parameters', 'slam_toolbox.yaml'),
            {'use_sim_time': use_sim_time}
        ]
    )

    slam_toolbox_configure_event = TimerAction(
        period=5.0,
        actions=[
            ExecuteProcess(
                cmd=['ros2', 'lifecycle', 'set', '/slam_toolbox', 'configure'],
                output='screen'
            )
        ]
    )

    slam_toolbox_activate_event = TimerAction(
        period=10.0,
        actions=[
            ExecuteProcess(
                cmd=['ros2', 'lifecycle', 'set', '/slam_toolbox', 'activate'],
                output='screen'
            )
        ]
    )

    slam_coverage_control_node = Node(
        package='lawn_robot_project',
        executable='slam_coverage_control.py',
        name='slam_coverage_control',
        output='screen',
        parameters=[
            {'exploration_time': LaunchConfiguration('exploration_time')},
            {'map_dir': map_dir},
            {'use_sim_time': use_sim_time}
        ]
    )

    obstacle_detection_node = Node(
        package='lawn_robot_project',
        executable='barries.py',
        name='obstacle_detection',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}]
    )

    path_tracking_node = Node(
        package='lawn_robot_project',
        executable='path_tracking.py',
        name='path_tracking',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}]
    )

    map_manager_node = Node(
        package='lawn_robot_project',
        executable='map_manager.py',
        name='map_manager',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'map_file': 'garden_map',
            'map_dir': map_dir,
            'auto_save_interval': 3.0,
            'save_on_shutdown': True,
            'lock_existing_map': False
        }]
    )

    rviz_config_path = os.path.join(
        get_package_share_directory(package_name),
        'rviz',
        'robot_display.rviz'
    )

    if not os.path.exists(rviz_config_path):
        rviz_config_path = ''

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config_path] if rviz_config_path else [],
        parameters=[{'use_sim_time': use_sim_time}]
    )

    ld = LaunchDescription()

    ld.add_action(declare_map_dir)
    ld.add_action(declare_exploration_time)
    ld.add_action(declare_use_sim_time)
    ld.add_action(SetParameter(name='use_sim_time', value=use_sim_time))
    ld.add_action(gazebo_node)
    ld.add_action(robot_state_publisher_node)
    ld.add_action(spawn_model_node)
    ld.add_action(gazebo_ros_bridge_node)
    ld.add_action(rviz_node)
    ld.add_action(ekf_node)
    ld.add_action(slam_toolbox_node)
    ld.add_action(slam_toolbox_configure_event)
    ld.add_action(slam_toolbox_activate_event)
    ld.add_action(slam_coverage_control_node)
    ld.add_action(obstacle_detection_node)
    ld.add_action(path_tracking_node)
    ld.add_action(map_manager_node)

    return ld
