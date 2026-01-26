import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    # Get the path to the YAML parameter file
    config = os.path.join(
        get_package_share_directory('elfin_planner'),
    )

    return LaunchDescription([
        Node(
            package='elfin_planner',
            executable='elfin_gui.py',
            name='elfin_gui',
            output='screen',
        ),
    ])