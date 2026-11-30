from launch import LaunchDescription
from launch_ros.actions import Node
def generate_launch_description():
    return LaunchDescription([Node(package="adp_mppi_racer",executable="mppi_racer_cpp",output="screen")])
