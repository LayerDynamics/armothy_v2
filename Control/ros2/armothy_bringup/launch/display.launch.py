"""Launch robot_state_publisher, joint_state_publisher_gui, and RViz2."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.substitutions import Command
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory("armothy_bringup")
    xacro_path = os.path.join(pkg, "urdf", "armothy_ur_coaxial_6dof.urdf.xacro")
    rviz_path = os.path.join(pkg, "rviz", "armothy.rviz")
    robot_description = {"robot_description": Command(["xacro ", xacro_path])}

    return LaunchDescription([
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            output="screen",
            parameters=[robot_description],
        ),
        Node(
            package="joint_state_publisher_gui",
            executable="joint_state_publisher_gui",
            output="screen",
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            output="screen",
            arguments=["-d", rviz_path],
        ),
    ])
