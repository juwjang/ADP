from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('speed_scale',default_value='1.0'),Node(package='mpc_controller',executable='mpc',name='mpc_controller',output='screen',parameters=[os.path.join(get_package_share_directory('mpc_controller'),'config','mpc.yaml'),{'speed_scale':LaunchConfiguration('speed_scale')}])])
