from pathlib import Path
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    params=str(Path(get_package_share_directory('blind_robot_clean'))/'config/nav2_dwb_smac_safe.yaml')
    servers=[('nav2_controller','controller_server'),('nav2_planner','planner_server'),
             ('nav2_smoother','smoother_server'),('nav2_behaviors','behavior_server'),
             ('nav2_bt_navigator','bt_navigator'),('nav2_velocity_smoother','velocity_smoother')]
    nodes=[]
    for package,name in servers:
        remaps=[]
        if name in ('controller_server','behavior_server'):remaps=[('cmd_vel','/nav/cmd_vel_raw')]
        if name=='velocity_smoother':remaps=[('cmd_vel','/nav/cmd_vel_raw'),('cmd_vel_smoothed','/nav/cmd_vel')]
        extra = [{'default_nav_to_pose_bt_xml': str(Path(get_package_share_directory('blind_robot_clean')) / 'config/nav_to_pose_dwb_smac_safe.xml')}] if name == 'bt_navigator' else []
        nodes.append(Node(package=package,executable=name,name=name,output='screen',parameters=[params]+extra,remappings=remaps))
    nodes.append(Node(package='nav2_collision_monitor',executable='collision_monitor',name='collision_monitor',
                      output='screen',parameters=[str(Path(get_package_share_directory('blind_robot_clean'))/
                                              'config/collision_monitor_dwb_smac_safe.yaml')]))
    nodes.append(Node(package='nav2_lifecycle_manager',executable='lifecycle_manager',name='navigation_manager',
                      output='screen',parameters=[{'autostart':True,'use_sim_time':False,'node_names':[n for _,n in servers]+['collision_monitor']}]))
    return LaunchDescription(nodes)
