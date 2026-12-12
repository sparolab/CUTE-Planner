"""CUTE-Planner (ROS 2): GBPlanner (gbplanner3, PlanningParams/cute_enable) + PCI, local height mapping
and heuristic traversability (/travel_map).

  ros2 launch height_mapping cute_planner.launch.py config_folder:=ugv/cute_smb \\
      odometry_topic:=/odometry pointcloud_topic:=/velodyne_points
  ros2 service call /planner_control_interface/std_srvs/automatic_planning std_srvs/srv/Trigger
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    args = ['config_folder', 'map_config_file', 'odometry_topic', 'pointcloud_topic', 'trajectory_topic', 'use_sim_time']
    defaults = {'config_folder': 'ugv/cute_smb', 'map_config_file': 'voxblox_sim_config.yaml',
                'odometry_topic': '/odometry', 'pointcloud_topic': '/velodyne_points',
                'trajectory_topic': 'command/trajectory', 'use_sim_time': 'true'}
    gb = os.path.join(get_package_share_directory('gbplanner'), 'launch', 'gbplanner_ros2.launch.py')
    hm = os.path.join(get_package_share_directory('height_mapping'), 'launch', 'height_mapping.launch.py')
    return LaunchDescription(
        [DeclareLaunchArgument(a, default_value=defaults[a]) for a in args] + [
            IncludeLaunchDescription(PythonLaunchDescriptionSource(gb),
                                     launch_arguments={a: LaunchConfiguration(a) for a in args}.items()),
            IncludeLaunchDescription(PythonLaunchDescriptionSource(hm),
                                     launch_arguments={'use_sim_time': LaunchConfiguration('use_sim_time')}.items()),
        ])
