"""Blind robot bringup using ros2_control C++ hardware instead of Python motor/control gate."""
import os
from pathlib import Path
import yaml

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory

from blind_robot_clean.session_lock import acquire_process_lock


def start(context):
    acquire_process_lock('robot_launch_ros2_control')

    def arg(name):
        return LaunchConfiguration(name).perform(context)

    phase = arg('phase')
    if phase not in ('base', 'mapping', 'localization', 'navigation'):
        raise RuntimeError('phase must be base/mapping/localization/navigation')

    pkg = Path(get_package_share_directory('blind_robot_clean'))
    motor_port = arg('motor_port')
    lidar_port = arg('lidar_port')
    use_ekf = arg('use_ekf').lower() == 'true'
    use_lidar = arg('use_lidar').lower() == 'true' or phase != 'base'
    if phase != 'base' and not use_ekf:
        raise RuntimeError('ros2_control v1 requires use_ekf:=true for mapping/localization/navigation')

    ports = [motor_port, lidar_port] if use_lidar else [motor_port]
    for port in ports:
        if not os.path.exists(port):
            raise RuntimeError('Missing serial device: ' + port)
    if use_lidar and os.path.realpath(motor_port) == os.path.realpath(lidar_port):
        raise RuntimeError('Motor and LiDAR cannot share one device')

    map_file = None
    if phase in ('localization', 'navigation'):
        map_file = Path(arg('map')).expanduser().resolve()
        if not map_file.is_file():
            raise RuntimeError('Supply map:=/absolute/path/map.yaml')
        meta = yaml.safe_load(map_file.read_text())
        if not isinstance(meta, dict) or not isinstance(meta.get('image'), str):
            raise RuntimeError('Invalid map YAML')
        image = Path(meta['image']).expanduser()
        if not image.is_absolute():
            image = map_file.parent / image
        if not image.is_file():
            raise RuntimeError('Missing map image: ' + str(image))

    robot_description = ParameterValue(
        Command([
            'xacro ', str(pkg / 'urdf/robot.urdf.xacro'),
            ' motor_port:=', motor_port,
            ' motor_baud:=115200',
        ]),
        value_type=str,
    )
    controller_config = str(pkg / 'config' / (
        'ros2_controllers_ekf.yaml' if use_ekf else 'ros2_controllers_raw.yaml'))

    nodes = [
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{'robot_description': robot_description}],
        ),
        Node(
            package='controller_manager',
            executable='ros2_control_node',
            name='controller_manager',
            output='screen',
            parameters=[controller_config],
        ),
        Node(
            package='controller_manager', executable='spawner', output='screen',
            arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager',
                       '--controller-manager-timeout', '20'],
        ),
        Node(
            package='controller_manager', executable='spawner', output='screen',
            arguments=['imu_sensor_broadcaster', '--controller-manager', '/controller_manager',
                       '--controller-manager-timeout', '20'],
        ),
        Node(
            package='controller_manager', executable='spawner', output='screen',
            arguments=['diff_drive_controller', '--controller-manager', '/controller_manager',
                       '--controller-manager-timeout', '20'],
        ),
        Node(
            package='twist_mux', executable='twist_mux', name='twist_mux', output='screen',
            parameters=[str(pkg / 'config/twist_mux.yaml')],
            remappings=[('cmd_vel_out', '/safety/cmd_vel_in')],
        ),
    ]

    if use_ekf:
        nodes.append(Node(
            package='robot_localization', executable='ekf_node', name='ekf_filter_node',
            output='screen', parameters=[str(pkg / 'config/ekf.yaml')],
            remappings=[('odometry/filtered', '/odom')],
        ))

    if use_lidar:
        nodes.append(Node(
            package='sllidar_ros2', executable='sllidar_node', name='sllidar_node', output='screen',
            parameters=[{
                'channel_type': 'serial', 'serial_port': lidar_port, 'serial_baudrate': 115200,
                'frame_id': 'laser', 'inverted': False, 'angle_compensate': True,
                'scan_mode': 'Standard',
            }],
        ))

    if phase == 'mapping':
        nodes.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('slam_toolbox'), 'launch', 'online_async_launch.py')),
            launch_arguments={
                'slam_params_file': str(pkg / 'config/slam.yaml'),
                'use_sim_time': 'false', 'autostart': 'true',
            }.items(),
        ))

    if phase in ('localization', 'navigation'):
        nodes.extend([
            Node(
                package='nav2_map_server', executable='map_server', name='map_server', output='screen',
                parameters=[{'yaml_filename': str(map_file), 'use_sim_time': False}],
            ),
            Node(
                package='nav2_amcl', executable='amcl', name='amcl', output='screen',
                parameters=[str(pkg / 'config/amcl.yaml')],
            ),
            Node(
                package='nav2_lifecycle_manager', executable='lifecycle_manager',
                name='localization_manager', output='screen',
                parameters=[{'autostart': True, 'use_sim_time': False,
                             'node_names': ['map_server', 'amcl']}],
            ),
        ])

    if phase == 'navigation':
        nodes.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(pkg / 'launch/nav_servers_dwb_smac_safe.launch.py'))))

    if arg('use_rviz').lower() == 'true':
        nodes.append(Node(
            package='rviz2', executable='rviz2', output='screen',
            arguments=['-d', str(pkg / 'rviz/robot.rviz'), '-f',
                       'odom' if phase == 'base' else 'map'],
        ))

    return nodes


def generate_launch_description():
    defaults = {
        'phase': 'base',
        'map': '',
        'motor_port': '/dev/robot_motor',
        'lidar_port': '/dev/robot_lidar',
        'use_ekf': 'true',
        'use_lidar': 'false',
        'use_rviz': 'false',
    }
    return LaunchDescription(
        [DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()] +
        [OpaqueFunction(function=start)])
