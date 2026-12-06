import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.substitutions import Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    xacro_file = os.path.join(
        get_package_share_directory("rubibot_description"),
        "urdf", "rubibot.urdf.xacro")
    controller_yaml = os.path.join(
        get_package_share_directory("rubibot_controller"),
        "config", "rubibot_controller.yaml")

    robot_description = ParameterValue(
        Command(["xacro ", xacro_file, " is_sim:=False"]), value_type=str)

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{"robot_description": robot_description,
                     "use_sim_time": False}],
    )

    controller_manager = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[controller_yaml, {"use_sim_time": False}],
        remappings=[("~/robot_description", "/robot_description")],
    )

    mpu_driver = Node(
        package="rubibot_firmware",
        executable="mpu_driver_node",
        parameters=[{"dlpf_cfg": 6}],
    )

    return LaunchDescription([
        robot_state_publisher,
        controller_manager,
        mpu_driver
    ])