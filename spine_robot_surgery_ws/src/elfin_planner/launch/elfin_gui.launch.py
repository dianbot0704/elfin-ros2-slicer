import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    # Get the path to the YAML parameter file
    config = os.path.join(
        get_package_share_directory('elfin_planner'),
    )

    joy_node = Node(
        package='joy',
        executable='joy_node',
        name='joy_node',
        parameters=[{
            'dev': '/dev/input/js0',
            'deadzone': 0.1,
            'autorepeat_rate': 20.0,
        }],
        # This keeps the node alive/retrying if joystick is missing
        respawn=True,
        respawn_delay=0.5,
        output='screen'
    )    

    return LaunchDescription([
        joy_node,
        
        Node(
            package='elfin_planner',
            executable='elfin_gui.py',
            name='elfin_gui',
            output='screen',
        ),
    ])