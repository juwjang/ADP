"""Apply a shared external ROS clock without editing the simulator launch/code."""
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch_ros.actions import SetParameter
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
 return LaunchDescription([SetParameter(name='use_sim_time',value=True),IncludeLaunchDescription(AnyLaunchDescriptionSource(os.path.join(get_package_share_directory('stack_master'),'launch','base_system_launch.xml')),launch_arguments={'rviz':'false','racecar_version':'SIM','pose_source':'pf'}.items())])
