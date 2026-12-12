"""CUTE-Planner terrain stack (ROS 2): local height mapping + heuristic traversability (/travel_map).
global_mapping:=true runs the global mapper instead of the local one, as in CUTE's run.launch."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory('height_mapping'), 'config')
    sim = {'use_sim_time': LaunchConfiguration('use_sim_time')}
    dbg = {'node.debug_mode': LaunchConfiguration('debug_mode')}
    gm = LaunchConfiguration('global_mapping')
    return LaunchDescription([
        DeclareLaunchArgument('global_mapping', default_value='false'),
        DeclareLaunchArgument('debug_mode', default_value='false'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        Node(package='height_mapping', executable='height_mapping_node', name='height_mapping_local', output='screen',
             parameters=[os.path.join(cfg, 'height_mapping_node.yaml'), dbg, sim], condition=UnlessCondition(gm)),
        Node(package='height_mapping', executable='global_mapping_node', name='height_mapping_global', output='screen',
             parameters=[os.path.join(cfg, 'global_mapping_node.yaml'), dbg, sim], condition=IfCondition(gm)),
        Node(package='terrain_travel', executable='heuristic_travel', name='heuristic_travel', output='screen',
             parameters=[sim]),
    ])
