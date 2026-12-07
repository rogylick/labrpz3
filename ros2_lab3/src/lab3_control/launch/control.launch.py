import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory("lab3_control")
    urdf_path = os.path.join(pkg_share, "urdf", "sim_joint.urdf")
    controllers_yaml = os.path.join(pkg_share, "config", "controllers.yaml")

    with open(urdf_path, "r", encoding="utf-8") as f:
        robot_description = f.read()

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{"robot_description": robot_description}],
        output="screen",
    )

    control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[controllers_yaml],
        remappings=[("~/robot_description", "/robot_description")],
        output="both",
    )

    p_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["p_controller", "--controller-manager", "/controller_manager"],
        output="screen",
    )

    p_controller_comp_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "p_controller_compensated",
            "--inactive",
            "--controller-manager",
            "/controller_manager",
        ],
        output="screen",
    )

    return LaunchDescription([
        robot_state_publisher,
        control_node,
        p_controller_spawner,
        p_controller_comp_spawner,
    ])
