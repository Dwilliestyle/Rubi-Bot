from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():

    keyboard_node = Node(
        package='teleop_twist_keyboard',
        executable='teleop_twist_keyboard',
        name='teleop_twist_keyboard',
        output='screen',
        prefix='xterm -e',
        parameters=[{'stamped': True, 'frame_id': 'base_link'}],
        remappings=[('/cmd_vel', '/diff_drive_controller/cmd_vel')],
    )

    return LaunchDescription([keyboard_node])