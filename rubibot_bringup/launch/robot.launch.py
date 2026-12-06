import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():

    hardware_interface = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("rubibot_firmware"),
                "launch",
                "hardware_interface.launch.py"
            )
        ),
    )

    controller = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("rubibot_controller"),
                "launch",
                "controller.launch.py"
            )
        ),
    )

    teleop = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("rubibot_controller"),
                "launch",
                "teleop.launch.py"
            )
        ),
    )

    return LaunchDescription([
        hardware_interface,
        controller,
        teleop,
    ])