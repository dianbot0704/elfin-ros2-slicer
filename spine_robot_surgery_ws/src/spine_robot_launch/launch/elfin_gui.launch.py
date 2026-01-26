import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

def generate_launch_description():
    spine_robot_dir = get_package_share_directory('spine_robot_launch')
    elfin10_l_ros2_moveit2_dir = get_package_share_directory('elfin10_l_ros2_moveit2')
    elfin_planner_dir = get_package_share_directory('elfin_planner')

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

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(elfin10_l_ros2_moveit2_dir, 'launch', 'elfin10_l.launch.py')
            )
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(elfin10_l_ros2_moveit2_dir, 'launch', 'elfin10_l_basic_api.launch.py')
            )
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(elfin_planner_dir, 'launch', 'elfin_gui.launch.py')
            )
        ),
    ])
