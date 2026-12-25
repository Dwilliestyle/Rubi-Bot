import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():

    use_diff_controller_arg = DeclareLaunchArgument(
        "use_diff_controller",
        default_value="False",
        description="True: diff_controller.py, False: diff_drive_controller",
    )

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
        launch_arguments={
            "use_diff_controller": LaunchConfiguration("use_diff_controller"),
        }.items(),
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
        use_diff_controller_arg,
        hardware_interface,
        controller,
        teleop,
    ])