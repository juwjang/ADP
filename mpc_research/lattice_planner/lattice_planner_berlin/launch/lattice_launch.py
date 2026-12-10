from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    return LaunchDescription([Node(package='lattice_planner_berlin',executable='lattice_planner',parameters=[os.path.join(get_package_share_directory('lattice_planner_berlin'),'config','planner.yaml')],output='screen')])
