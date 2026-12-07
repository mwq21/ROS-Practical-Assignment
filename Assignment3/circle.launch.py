"""Spawn the official PiPER-L in Gazebo and visualize its joint feedback."""

from pathlib import Path
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# ros2 launch loads standalone launch files without adding their directory to sys.path.
ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT))
try:
    from piper_model import JOINTS, TOPIC, robot_description
finally:
    sys.path.pop(0)


def generate_launch_description():
    gazebo_gui = LaunchConfiguration("gazebo_gui")
    gazebo = ["gz", "sim", "-r"]
    world = str(ROOT / "arm.sdf")
    return LaunchDescription([
        DeclareLaunchArgument("gazebo_gui", default_value="false"),
        DeclareLaunchArgument("rviz", default_value="true"),
        ExecuteProcess(cmd=[*gazebo, "-s", world], condition=UnlessCondition(gazebo_gui)),
        ExecuteProcess(cmd=[*gazebo, world], condition=IfCondition(gazebo_gui)),
        Node(
            package="ros_gz_sim",
            executable="create",
            arguments=[
                "-world", "arm_circle", "-name", "piper_l",
                "-string", robot_description(simulated=True),
            ],
            output="screen",
        ),
        Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            arguments=[
                *(f"{TOPIC}/{joint}/command@std_msgs/msg/Float64]gz.msgs.Double" for joint in JOINTS),
                f"{TOPIC}/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model",
            ],
            output="screen",
        ),
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[{"robot_description": robot_description(), "publish_frequency": 50.0}],
            remappings=[("joint_states", f"{TOPIC}/joint_states")],
            output="screen",
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            arguments=["-d", str(ROOT / "circle.rviz")],
            condition=IfCondition(LaunchConfiguration("rviz")),
            output="screen",
        ),
    ])
